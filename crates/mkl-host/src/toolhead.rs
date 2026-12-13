// The planning core's toolhead, cartesian kinematics and homing.
//
// Follows Klipper's klippy/toolhead.py, klippy/kinematics/cartesian.py,
// klippy/extras/homing.py and the endstop and trsync parts of klippy/mcu.py
// (Copyright (C) 2016-2024 Kevin O'Connor <kevin@koconnor.net>), GPLv3. The
// timeline itself lives in the motion core; this side plans moves and
// decides when they are handed on.

use crate::clock::now;
use crate::msgs::*;
use crate::printer::{PResult, Printer};
use mkl_motion::lookahead::Move;
use mkl_motion::trapq::{mm64_to_pos, part_ticks, Pos};
use mkl_time::{ms, HOST_HZ};

const BUFFER_TIME_LOW: u64 = HOST_HZ;
const BUFFER_TIME_HIGH: u64 = 2 * HOST_HZ;
const BUFFER_TIME_START: u64 = ms(250);
const SDS_CHECK_TIME: u64 = ms(1); // the motion core's kin_flush_delay
const HOMING_START_DELAY: u64 = ms(1);
const ENDSTOP_SAMPLE_TIME: f64 = 0.000015;
const ENDSTOP_SAMPLE_COUNT: i64 = 4;
const TRSYNC_SINGLE_MCU_TIMEOUT: f64 = 0.250;
const TRSYNC_TIMEOUT: f64 = 0.025;
const REASON_ENDSTOP_HIT: u8 = 1;

/// MCU_trsync's reasons other than an endstop hit: (host request, past end time, comms timeout).
/// Klipper v0.13 renumbered them (the mainline profile); the Creality profiles keep v0.11's.
fn trsync_reasons(creality: bool) -> (u8, u8, u8) {
    if creality {
        (3, 4, 2)
    } else {
        (2, 3, 4)
    }
}
const DISABLE_STALL_TIME: u64 = ms(100);

pub fn pos_mm(p: Pos) -> f64 {
    p as f64 / 1e9
}

struct StepperPosition {
    stepper: usize,
    endstop_name: String,
    start_pos: i64,
    halt_pos: i64,
    trig_pos: i64,
}

impl Printer {
    // ---------------------------------------------------------------
    // handing moves on

    fn process_moves(&mut self, moves: Vec<Move>) {
        if moves.is_empty() {
            return;
        }
        let special = self.th.special_queuing_state;
        let calc = !special.is_empty();
        if !special.is_empty() && special != "Drip" {
            self.th.special_queuing_state = "";
            self.th.need_check_pause = None;
        }
        let drip = self.th.special_queuing_state == "Drip";
        // the print time these moves end at, as the motion core will reach it: _process_moves()
        // advances Klippy's print_time at once, while the motion core here works on its own thread
        let mut next = self.planned_print_time();
        if calc {
            next = next.max(self.est_print_time(now()) + BUFFER_TIME_START);
        }
        for m in &moves {
            next += part_ticks(m.accel_t) + part_ticks(m.cruise_t) + part_ticks(m.decel_t);
        }
        self.th.planned_pt = next;
        let planned: Vec<PlannedMove> = moves
            .iter()
            .map(|m| PlannedMove {
                accel_t: m.accel_t,
                cruise_t: m.cruise_t,
                decel_t: m.decel_t,
                start_pos: [m.start_pos[0], m.start_pos[1], m.start_pos[2]],
                axes_r: [m.axes_r[0], m.axes_r[1], m.axes_r[2]],
                start_v: m.start_v,
                cruise_v: m.cruise_v,
                accel: m.accel,
                kinematic: m.is_kinematic_move,
                e_move: m.axes_d[3] != 0.0,
                e_start: m.start_pos[3],
                e_r: m.axes_r[3],
                e_with_xy: m.axes_d[0] != 0.0 || m.axes_d[1] != 0.0,
                fans: self.move_callbacks.remove(&m.tag).unwrap_or_default(),
            })
            .collect();
        self.motion(ToMotion::ProcessMoves {
            moves: planned,
            calc_print_time: calc,
            drip,
        });
    }

    fn lookahead_flush(&mut self, lazy: bool) {
        let moves = self.th.lookahead.flush(lazy);
        self.process_moves(moves);
    }

    fn flush_lookahead(&mut self) {
        self.lookahead_flush(false);
        self.th.special_queuing_state = "NeedPrime";
        self.th.need_check_pause = None;
        self.th.lookahead.set_flush_time(2.0);
        self.th.check_stall_time = 0;
        self.th.priming_at = None;
    }

    /// The print time queued moves end at: the motion core's, or what it will be once it has
    /// taken the moves already handed to it.
    pub fn planned_print_time(&self) -> u64 {
        self.shared.lock().unwrap().print_time.max(self.th.planned_pt)
    }

    pub fn flush_step_generation(&mut self) {
        self.flush_lookahead();
        self.motion(ToMotion::FlushStepGeneration);
    }

    pub fn get_last_move_time(&mut self) -> u64 {
        if !self.th.special_queuing_state.is_empty() {
            self.flush_lookahead();
            self.motion(ToMotion::CalcPrintTime);
        } else {
            self.lookahead_flush(false);
        }
        self.sync(None).print_time
    }

    pub fn set_position(&mut self, newpos: [Pos; 4], homing_axes: &[usize]) {
        self.flush_step_generation();
        self.th.commanded_pos = newpos;
        for &a in homing_axes {
            let r = &self.rails[a];
            self.th.limits[a] = (r.position_min, r.position_max);
        }
        self.motion(ToMotion::SetPosition {
            pos: [newpos[0], newpos[1], newpos[2]],
        });
    }

    fn check_move(&self, m: &mut Move) -> PResult<()> {
        let end = m.end_pos;
        let outside = |i: usize| {
            let e = pos_mm(end[i]);
            e < self.th.limits[i].0 || e > self.th.limits[i].1
        };
        let check_endstops = |m: &Move| -> PResult<()> {
            for i in 0..3 {
                if m.axes_d[i] != 0.0 && outside(i) {
                    if self.th.limits[i].0 > self.th.limits[i].1 {
                        return Err(format!(
                            "Must home axis first: {:.3} {:.3} {:.3} [{:.3}]",
                            pos_mm(end[0]),
                            pos_mm(end[1]),
                            pos_mm(end[2]),
                            pos_mm(end[3])
                        ));
                    }
                    return Err(format!(
                        "Move out of range: {:.3} {:.3} {:.3} [{:.3}]",
                        pos_mm(end[0]),
                        pos_mm(end[1]),
                        pos_mm(end[2]),
                        pos_mm(end[3])
                    ));
                }
            }
            Ok(())
        };
        if outside(0) || outside(1) {
            check_endstops(m)?;
        }
        if m.axes_d[2] == 0.0 {
            return Ok(());
        }
        check_endstops(m)?;
        let z_ratio = m.move_d / m.axes_d[2].abs();
        m.limit_speed(self.th.max_z_velocity as f32 * z_ratio, self.th.max_z_accel as f32 * z_ratio);
        Ok(())
    }

    /// toolhead.move()
    pub fn move_to(&mut self, newpos: [Pos; 4], speed: f64) -> PResult<()> {
        self.record_z_pos(pos_mm(newpos[2]));
        let mut m = Move::new(&self.th.lim, self.th.commanded_pos, newpos, speed as f32);
        if m.move_d == 0.0 {
            return Ok(());
        }
        if m.is_kinematic_move {
            self.check_lent_move(&m.axes_d, m.end_pos)?;
            self.check_move(&mut m)?;
        }
        if m.axes_d[3] != 0.0 {
            self.extruder_check_move(&mut m)?;
        }
        m.tag = self.next_move_tag;
        self.next_move_tag = self.next_move_tag.wrapping_add(1).max(1);
        self.th.commanded_pos = m.end_pos;
        // the extruder's junction limit (extruder.calc_junction())
        let v2 = match (self.th.lookahead.queue.last(), &self.ext) {
            (Some(prev), Some(e)) if m.axes_r[3] != prev.axes_r[3] => {
                let v = e.instant_corner_v as f32 / (m.axes_r[3] - prev.axes_r[3]).abs();
                v * v
            }
            _ => m.max_cruise_v2,
        };
        let done = self.th.lookahead.add_move(m, v2);
        self.process_moves(done);
        let pt = self.planned_print_time();
        if self.th.need_check_pause.is_none_or(|t| pt > t) {
            self.check_pause();
        }
        Ok(())
    }

    /// extruder.check_move(): heat, extrude-only limits and the cross-section limit.
    fn extruder_check_move(&self, m: &mut Move) -> PResult<()> {
        let Some(e) = &self.ext else {
            return Err("Extrude when no extruder present".into());
        };
        let axis_r = m.axes_r[3] as f64;
        if !self.can_extrude() {
            return Err("Extrude below minimum temp\nSee the 'min_extrude_temp' config option for details".into());
        }
        if (m.axes_d[0] == 0.0 && m.axes_d[1] == 0.0) || axis_r < 0. {
            if (m.axes_d[3] as f64).abs() > e.max_e_dist {
                return Err(format!(
                    "Extrude only move too long ({:.3}mm vs {:.3}mm)\nSee the 'max_extrude_only_distance' config option for details",
                    m.axes_d[3], e.max_e_dist
                ));
            }
            let inv = 1. / axis_r.abs();
            m.limit_speed((e.max_e_velocity * inv) as f32, (e.max_e_accel * inv) as f32);
        } else if axis_r > e.max_extrude_ratio {
            if (m.axes_d[3] as f64) <= e.nozzle_diameter * e.max_extrude_ratio {
                return Ok(());
            }
            return Err(format!(
                "Move exceeds maximum extrusion ({:.3}mm^2 vs {:.3}mm^2)\nSee the 'max_extrude_cross_section' config option for details",
                axis_r * e.filament_area,
                e.max_extrude_ratio * e.filament_area
            ));
        }
        Ok(())
    }

    /// register_lookahead_callback() for a fan's speed: when the look-ahead's last move ends,
    /// or now when it is empty.
    pub fn fan_at_last_move(&mut self, fan: usize, value: f32) {
        match self.th.lookahead.queue.last() {
            Some(m) => self.move_callbacks.entry(m.tag).or_default().push((fan, value)),
            None => {
                let _ = self.get_last_move_time();
                self.motion(ToMotion::FanSpeed { fan, value });
            }
        }
    }

    /// SET_VELOCITY_LIMIT: the limits new moves are planned with (_calc_junction_deviation()).
    pub fn set_velocity_limit(&mut self, velocity: f64, accel: f64, scv: f64, min_cruise_ratio: f64) {
        self.th.max_velocity = velocity;
        self.th.max_accel = accel;
        self.th.square_corner_velocity = scv;
        self.th.min_cruise_ratio = min_cruise_ratio;
        if !self.profile.creality {
            // v0.14's mcr_pseudo_accel, kept under v0.11's name
            self.th.max_accel_to_decel = accel * (1. - min_cruise_ratio);
        }
        self.th.lim = mkl_motion::lookahead::Limits::new(velocity as f32, accel as f32, scv as f32, min_cruise_ratio as f32);
    }

    pub fn dwell(&mut self, delay: u64) {
        let pt = self.get_last_move_time();
        self.th.planned_pt = self.th.planned_pt.max(pt) + delay;
        self.motion(ToMotion::Dwell { delay });
        self.check_pause();
    }

    pub fn wait_moves(&mut self) {
        self.flush_lookahead();
        loop {
            let pt = self.sync(None).print_time;
            if pt < self.est_print_time(now()) {
                break;
            }
            self.pause(ms(100));
        }
    }

    /// _check_pause(): keeps at most two seconds queued, and primes the
    /// look-ahead flush.
    fn check_pause(&mut self) {
        let t = now();
        let est = self.est_print_time(t);
        let mut pt = self.planned_print_time();
        let buffer_time = pt.saturating_sub(est);
        if !self.th.special_queuing_state.is_empty() {
            if self.th.check_stall_time != 0 {
                if est < self.th.check_stall_time {
                    self.th.print_stall += 1;
                }
                self.th.check_stall_time = 0;
            }
            self.th.special_queuing_state = "Priming";
            self.th.need_check_pause = None;
            self.th.priming_at = Some(t + ms(100).max(buffer_time.saturating_sub(BUFFER_TIME_LOW)));
        }
        loop {
            let est = self.est_print_time(now());
            if pt <= est + BUFFER_TIME_HIGH {
                break;
            }
            let wait = (pt - est - BUFFER_TIME_HIGH).min(HOST_HZ);
            self.pause(wait);
            self.idle_tasks();
            pt = self.planned_print_time();
        }
        if self.th.special_queuing_state.is_empty() {
            self.th.need_check_pause = Some(self.est_print_time(now()) + BUFFER_TIME_HIGH + ms(100));
        }
    }

    /// The planning side's timers: the priming flush, and the look-ahead
    /// flush when the queued time runs low (_flush_handler's first half).
    pub fn idle_tasks(&mut self) {
        let t = now();
        if self.th.special_queuing_state == "Priming" {
            if self.th.priming_at.is_some_and(|p| t >= p) {
                self.th.priming_at = None;
                self.flush_lookahead();
                self.th.check_stall_time = self.shared.lock().unwrap().print_time;
            }
        } else if self.th.special_queuing_state.is_empty() {
            let est = self.est_print_time(t);
            let pt = self.planned_print_time();
            if pt <= est + BUFFER_TIME_LOW {
                self.flush_lookahead();
                let npt = self.sync(None).print_time;
                if npt != pt {
                    self.th.check_stall_time = npt;
                }
            }
        }
    }

    /// drip_move(): a move given out in small pieces until an endstop
    /// triggers. Returns true if it was stopped by the trigger.
    fn drip_move(&mut self, newpos: [Pos; 4], speed: f64) -> PResult<bool> {
        self.dwell(SDS_CHECK_TIME);
        self.lookahead_flush(false);
        self.th.special_queuing_state = "Drip";
        self.th.need_check_pause = Some(u64::MAX);
        self.motion(ToMotion::BackgroundFlush(false));
        self.th.lookahead.set_flush_time(2.0);
        self.th.check_stall_time = 0;
        self.drip_done = None;
        if let Err(e) = self.move_to(newpos, speed) {
            self.motion(ToMotion::BackgroundFlush(true));
            self.flush_step_generation();
            return Err(e);
        }
        self.lookahead_flush(false);
        let r = self.wait_for(600 * HOST_HZ, |p, _| p.drip_done);
        let triggered = r.unwrap_or(false);
        if triggered {
            self.th.lookahead.reset();
        }
        self.motion(ToMotion::BackgroundFlush(true));
        self.flush_step_generation();
        Ok(triggered)
    }

    // ---------------------------------------------------------------
    // endstops and trsync (mcu.MCU_endstop, mcu.MCU_trsync)

    pub fn home_start(&mut self, e: usize, print_time: u64, rest_time: f64, triggered: bool) -> PResult<()> {
        let mcu = self.endstops[e].mcu;
        let clock = self.print_time_to_clock(mcu, print_time);
        let rest_ticks = self.print_time_to_clock(mcu, print_time + mkl_time::secs(rest_time)) as i64 - clock as i64;
        self.endstops[e].rest_ticks = rest_ticks;
        let ntr = self.endstops[e].trsyncs.len();
        let expire_timeout = if ntr == 1 { TRSYNC_SINGLE_MCU_TIMEOUT } else { TRSYNC_TIMEOUT };
        self.triggered = None;
        let mut setups = Vec::new();
        let mut sends = Vec::new();
        for (i, &ti) in self.endstops[e].trsyncs.iter().enumerate() {
            let tr = &self.trsyncs[ti];
            let m = &self.mcus[tr.mcu];
            let tclock = self.print_time_to_clock(tr.mcu, print_time);
            let expire_ticks = m.seconds_to_clock(expire_timeout) as u64;
            let expire_clock = tclock + expire_ticks;
            // Creality's K1 Klippy has the older MCU_trsync.start(): reports every 0.4 of the
            // timeout from the start clock (no per-MCU offset), extended after 0.8 of that
            let (report_ticks, report_clock, min_extend_ticks) = if self.profile.creality {
                let rt = m.seconds_to_clock(expire_timeout * 0.4) as u64;
                (rt, tclock, m.seconds_to_clock(expire_timeout * 0.4 * 0.8) as u64)
            } else {
                let rt = m.seconds_to_clock(expire_timeout * 0.3) as u64;
                let report_offset = i as f64 / ntr as f64;
                (
                    rt,
                    tclock + (rt as f64 * report_offset + 0.5) as u64,
                    (rt as f64 * 0.8 + 0.5) as u64,
                )
            };
            setups.push(TrsyncSetup {
                board: m.board,
                oid: tr.oid,
                queue: tr.queue,
                clock: tclock,
                expire_clock,
                expire_ticks,
                min_extend_ticks,
            });
            let d = &m.dict;
            let mut cmds = vec![(
                d.encode_text(&format!(
                    "trsync_start oid={} report_clock={report_clock} report_ticks={report_ticks} expire_reason={}",
                    tr.oid,
                    trsync_reasons(self.profile.creality).2
                ))
                .map_err(|e| e.to_string())?,
                report_clock,
            )];
            for &s in &tr.steppers {
                let so = self.steppers[s].oid;
                cmds.push((
                    d.encode_text(&format!("stepper_stop_on_trigger oid={so} trsync_oid={}", tr.oid))
                        .map_err(|e| e.to_string())?,
                    0,
                ));
            }
            cmds.push((
                d.encode_text(&format!("trsync_set_timeout oid={} clock={expire_clock}", tr.oid))
                    .map_err(|e| e.to_string())?,
                expire_clock,
            ));
            sends.push((tr.mcu, tr.queue, cmds));
        }
        // the dispatch is set up before the first report can come
        self.motion(ToMotion::TrsyncStart {
            trsyncs: setups,
            reason_host: trsync_reasons(self.profile.creality).0,
            reason_past_end: trsync_reasons(self.profile.creality).1,
        });
        for (mcu_i, q, cmds) in sends {
            for (data, req) in cmds {
                self.send(mcu_i, data, 0, req, q);
            }
        }
        let es = &self.endstops[e];
        let etr = &self.trsyncs[es.trsyncs[0]];
        let m = &self.mcus[mcu];
        let text = format!(
            "endstop_home oid={} clock={clock} sample_ticks={} sample_count={ENDSTOP_SAMPLE_COUNT} rest_ticks={rest_ticks} pin_value={} trsync_oid={} trigger_reason={REASON_ENDSTOP_HIT}",
            es.oid,
            m.seconds_to_clock(ENDSTOP_SAMPLE_TIME),
            (triggered ^ es.invert) as i32,
            etr.oid
        );
        let data = m.dict.encode_text(&text).map_err(|e| e.to_string())?;
        let q = etr.queue;
        self.send(mcu, data, 0, clock, q);
        Ok(())
    }

    /// home_wait(): the trigger time (print time), 0 if the move ended
    /// without a trigger, None on a communication timeout.
    pub fn home_wait(&mut self, e: usize, home_end_time: u64) -> PResult<Option<u64>> {
        let mcu = self.endstops[e].mcu;
        let end_clock = self.print_time_to_clock(mcu, home_end_time);
        self.motion(ToMotion::SetHomeEndTime { clock: end_clock });
        if self.wait_for(600 * HOST_HZ, |p, _| p.triggered).is_none() {
            return Err("No answer from the endstop's trigger".into());
        }
        let es_oid = self.endstops[e].oid;
        let etr = self.endstops[e].trsyncs[0];
        let q = self.trsyncs[etr].queue;
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("endstop_home oid={es_oid} clock=0 sample_ticks=0 sample_count=0 rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0"))
            .map_err(|e| e.to_string())?;
        self.send(mcu, data, 0, 0, q);
        self.motion(ToMotion::TrsyncStop);
        // trsync.stop() for each
        let mut res = Vec::new();
        for ti in self.endstops[e].trsyncs.clone() {
            let (tm, toid, tq) = (self.trsyncs[ti].mcu, self.trsyncs[ti].oid, self.trsyncs[ti].queue);
            let data = self.mcus[tm]
                .dict
                .encode_text(&format!(
                    "trsync_trigger oid={toid} reason={}",
                    trsync_reasons(self.profile.creality).0
                ))
                .map_err(|e| e.to_string())?;
            let p = self.query(tm, data, "trsync_state", Some(toid as i64), tq, 0, 0)?;
            for s in self.trsyncs[ti].steppers.clone() {
                self.note_homing_end(s)?;
            }
            res.push(p.int("trigger_reason") as u8);
        }
        if res.contains(&trsync_reasons(self.profile.creality).2) {
            return Ok(None);
        }
        if res[0] != REASON_ENDSTOP_HIT {
            return Ok(Some(0));
        }
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("endstop_query_state oid={es_oid}"))
            .map_err(|e| e.to_string())?;
        let p = self.query(mcu, data, "endstop_state", Some(es_oid as i64), q, 0, 0)?;
        let next_clock = self.clock32_to_clock64(mcu, p.int("next_clock") as u32);
        let rest = self.endstops[e].rest_ticks;
        Ok(Some(self.clock_to_print_time(mcu, (next_clock as i64 - rest) as u64)))
    }

    /// MCU_endstop.query_endstop(print_time): the pin's state at that time.
    pub fn endstop_query(&mut self, e: usize, print_time: u64) -> PResult<bool> {
        let (mcu, oid, invert) = (self.endstops[e].mcu, self.endstops[e].oid, self.endstops[e].invert);
        let ti = self.endstops[e].trsyncs[0];
        let q = self.trsyncs[ti].queue;
        let clock = self.print_time_to_clock(mcu, print_time);
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("endstop_query_state oid={oid}"))
            .map_err(|e| e.to_string())?;
        let p = self.query(mcu, data, "endstop_state", Some(oid as i64), q, clock, 0)?;
        Ok((p.int("pin_value") != 0) ^ invert)
    }

    fn note_homing_end(&mut self, s: usize) -> PResult<()> {
        let (mcu, oid) = (self.steppers[s].mcu, self.steppers[s].oid);
        let reset = self.mcus[mcu]
            .dict
            .encode_text(&format!("reset_step_clock oid={oid} clock=0"))
            .map_err(|e| e.to_string())?;
        self.motion(ToMotion::StepperHomingEnd {
            stepper: self.steppers[s].motion,
            reset_cmd: reset,
        });
        self.query_mcu_position(s)
    }

    // ---------------------------------------------------------------
    // homing (homing.HomingMove, homing.Homing, cartesian.home_axis)

    pub fn stepper_state(&mut self, s: usize, clock: u64) -> MotionState {
        self.sync(Some((self.steppers[s].motion, clock)))
    }

    fn homing_move(&mut self, endstops: &[(usize, String)], movepos: [Pos; 4], speed: f64, probe_pos: bool) -> PResult<[Pos; 4]> {
        // homing:homing_move_begin: a probe lowers its pin (probe.probe_prepare())
        let probe_e = endstops.iter().any(|(e, _)| self.is_bltouch_endstop(*e));
        if probe_e {
            self.bltouch_probe_prepare()?;
        }
        self.flush_step_generation();
        // the steppers' commanded positions before the move
        let all: Vec<usize> = self.rails.iter().flat_map(|r| r.steppers.clone()).collect();
        let mut kin_spos = std::collections::HashMap::new();
        for &s in &all {
            kin_spos.insert(s, self.stepper_state(s, 0).commanded_pos);
        }
        let mut sps: Vec<StepperPosition> = Vec::new();
        for (e, name) in endstops {
            for &ti in &self.endstops[*e].trsyncs.clone() {
                for s in self.trsyncs[ti].steppers.clone() {
                    let st = self.stepper_state(s, 0);
                    sps.push(StepperPosition {
                        stepper: s,
                        endstop_name: name.clone(),
                        start_pos: st.mcu_pos,
                        halt_pos: 0,
                        trig_pos: 0,
                    });
                }
            }
        }
        // homing:homing_move_begin: StallGuard set up on the drivers whose virtual endstops home
        for (e, _) in endstops {
            if let Some(d) = self.endstops[*e].tmc {
                self.tmc_homing(d, true)?;
            }
        }
        let print_time = self.get_last_move_time();
        for (e, _) in endstops {
            // _calc_endstop_rate()
            let startpos = self.th.commanded_pos;
            let d: Vec<f64> = (0..3).map(|i| pos_mm(movepos[i] - startpos[i])).collect();
            let move_d = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            let move_t = move_d / speed;
            let mut max_steps: f64 = 0.;
            for &ti in &self.endstops[*e].trsyncs {
                for &s in &self.trsyncs[ti].steppers {
                    let k = self.steppers[s].kin;
                    let c = |p: [Pos; 4]| k.from_coord([p[0], p[1], p[2]]);
                    max_steps = max_steps.max(pos_mm(c(startpos) - c(movepos)).abs() / self.steppers[s].step_dist());
                }
            }
            let rest_time = if max_steps <= 0. { 0.001 } else { move_t / max_steps };
            let rest_time = self.bltouch_rest_time(*e, rest_time);
            self.home_start(*e, print_time, rest_time, true)?;
        }
        self.dwell(HOMING_START_DELAY);
        let mut error: Option<String> = None;
        let first = endstops.first().map(|(_, n)| n.clone()).unwrap_or_default();
        if let Err(e) = self.drip_move(movepos, speed) {
            error = Some(self.homing_error(20, &first, &e));
        }
        // a drip move stopped by its trigger ends before the time it was planned to end at
        self.th.planned_pt = 0;
        let move_end_print_time = self.get_last_move_time();
        let tmc_end: Vec<usize> = endstops.iter().filter_map(|(e, _)| self.endstops[*e].tmc).collect();
        let mut trigger_times = std::collections::HashMap::new();
        for (e, name) in endstops {
            match self.home_wait(*e, move_end_print_time)? {
                Some(t) if t > 0 => {
                    trigger_times.insert(name.clone(), t);
                }
                None => {
                    if error.is_none() {
                        error = Some(self.homing_error(21, &first, name));
                    }
                }
                Some(_) => {
                    if error.is_none() {
                        error = Some(self.homing_error(22, &first, name));
                    }
                }
            }
        }
        self.flush_step_generation();
        for sp in sps.iter_mut() {
            let tt = *trigger_times.get(&sp.endstop_name).unwrap_or(&move_end_print_time);
            let clock = self.print_time_to_clock(self.steppers[sp.stepper].mcu, tt);
            let st = self.stepper_state(sp.stepper, clock);
            sp.halt_pos = st.mcu_pos;
            sp.trig_pos = st.past_mcu_pos;
        }
        let mut trigpos = movepos;
        let mut haltpos = movepos;
        let over: Vec<(usize, i64)> = sps.iter().map(|sp| (sp.stepper, sp.halt_pos - sp.trig_pos)).collect();
        if probe_pos {
            // the position at the trigger (and at the halt) from the steps each stepper took
            let trig: Vec<(usize, i64)> = sps.iter().map(|sp| (sp.stepper, sp.trig_pos - sp.start_pos)).collect();
            let halt: Vec<(usize, i64)> = sps.iter().map(|sp| (sp.stepper, sp.halt_pos - sp.start_pos)).collect();
            trigpos = self.calc_toolhead_pos(&kin_spos, &trig, movepos[3]);
            haltpos = trigpos;
            if trig != halt {
                haltpos = self.calc_toolhead_pos(&kin_spos, &halt, movepos[3]);
            }
        } else if over.iter().any(|(_, o)| *o != 0) {
            self.set_position(movepos, &[]);
            // calc_toolhead_pos(halt_kin_spos, over_steps): every kinematic stepper's position
            // with its overshoot, back to the toolhead's
            let mut kin_spos = [0i64; 3];
            let kin_steppers: Vec<usize> = self.rails.iter().flat_map(|r| r.steppers.clone()).collect();
            for s in kin_steppers {
                let st = self.stepper_state(s, 0);
                let o = over.iter().find(|(x, _)| *x == s).map(|(_, o)| *o).unwrap_or(0);
                let dist = (o as i128 * self.steppers[s].rd_pm() as i128 / self.steppers[s].steps_per_rotation as i128) as i64;
                kin_spos[self.steppers[s].axis] = st.commanded_pos + dist;
            }
            let mut pos = self.th.commanded_pos;
            if self.corexy {
                pos[0] = (kin_spos[0] + kin_spos[1]) / 2;
                pos[1] = (kin_spos[0] - kin_spos[1]) / 2;
                pos[2] = kin_spos[2];
            } else {
                pos[..3].copy_from_slice(&kin_spos);
            }
            haltpos = pos;
        }
        self.set_position(haltpos, &[]);
        self.homing_positions = sps.iter().map(|sp| (sp.stepper, sp.start_pos, sp.trig_pos)).collect();
        // homing:homing_move_end: the probe's pin up again and its check (probe.probe_finish())
        if probe_e {
            let no_movement = sps.iter().any(|sp| sp.start_pos == sp.trig_pos);
            if let Err(e) = self.bltouch_probe_finish(no_movement) {
                if error.is_none() {
                    error = Some(e);
                }
            }
        }
        if let Some(e) = error {
            return Err(e);
        }
        // homing:homing_move_end
        for d in tmc_end {
            self.tmc_homing(d, false)?;
        }
        Ok(trigpos)
    }

    /// HomingMove.calc_toolhead_pos(kin_spos, offsets): each kinematic stepper's position at the
    /// move's start plus its steps, back through the kinematics.
    fn calc_toolhead_pos(&self, kin_spos: &std::collections::HashMap<usize, Pos>, offsets: &[(usize, i64)], e: Pos) -> [Pos; 4] {
        let mut spos = [0i64; 3];
        for r in &self.rails {
            for &s in &r.steppers {
                let o = offsets.iter().find(|(x, _)| *x == s).map(|(_, o)| *o).unwrap_or(0);
                let dist = (o as i128 * self.steppers[s].rd_pm() as i128 / self.steppers[s].steps_per_rotation as i128) as i64;
                spos[self.steppers[s].axis] = kin_spos.get(&s).copied().unwrap_or(0) + dist;
            }
        }
        let mut pos = self.th.commanded_pos;
        if self.corexy {
            pos[0] = (spos[0] + spos[1]) / 2;
            pos[1] = (spos[0] - spos[1]) / 2;
            pos[2] = spos[2];
        } else {
            pos[..3].copy_from_slice(&spos);
        }
        pos[3] = e;
        pos
    }

    /// homing.probing_move(mcu_probe, pos, speed): a homing move on the probe's endstop that
    /// returns the position at the trigger.
    pub fn probing_move(&mut self, e: usize, pos: [Pos; 4], speed: f64, check_movement: bool) -> PResult<[f64; 3]> {
        let endstops = vec![(e, "probe".to_string())];
        let epos = match self.homing_move(&endstops, pos, speed, true) {
            Ok(p) => p,
            Err(err) => {
                if self.shutdown.is_some() {
                    let msg = "Probing failed due to printer shutdown";
                    return Err(self.cx_raw(format!(r#"{{"code": "key5", "msg": "{msg}"}}"#), msg.into()));
                }
                return Err(err);
            }
        };
        if check_movement && self.homing_positions.iter().any(|(_, start, trig)| start == trig) {
            let msg = "Probe triggered prior to movement";
            return Err(self.cx_raw(format!(r#"{{"code": "key6", "msg": "{msg}"}}"#), msg.into()));
        }
        Ok([pos_mm(epos[0]), pos_mm(epos[1]), pos_mm(epos[2])])
    }

    /// homing.py's errors: upstream's texts; Creality's JSON objects, keyed per axis (from the first
    /// endstop's name) on the K1 line and key20 to key23 on the Nebula line. The K1 line's key23 has
    /// its code unquoted, as stock writes it.
    fn homing_error(&self, kind: u32, first: &str, arg: &str) -> String {
        if !self.profile.creality {
            return match kind {
                20 => format!("Error during homing move: {arg}"),
                21 => format!("Communication timeout during homing {arg}"),
                22 => format!("No trigger on {arg} after full movement"),
                _ => format!("Endstop {arg} still triggered after retract"),
            };
        }
        let axis_key = |base: u32| match first {
            "x" => format!("key{}", 573 + kind - 20),
            "y" => format!("key{}", 577 + kind - 20),
            "z" => format!("key{}", 581 + kind - 20),
            _ => format!("key{base}"),
        };
        let key = if self.profile.nebula {
            format!("key{kind}")
        } else {
            axis_key(kind)
        };
        match kind {
            20 => format!(r#"{{"code":"{key}", "msg":"Error during homing move: {arg}", "values": [{arg}]}}"#),
            21 => format!(r#"{{"code":"{key}", "msg":"Communication timeout during homing {arg}", "values": ["{arg}"]}}"#),
            22 => format!(r#"{{"code":"{key}", "msg":"No trigger on {arg} after full movement", "values": ["{arg}"]}}"#),
            _ if self.profile.nebula => {
                format!(r#"{{"code":"{key}", "msg":"Endstop {arg} still triggered after retract", "values": ["{arg}"]}}"#)
            }
            _ => format!(r#"{{"code":{key}, "msg":"Endstop {arg} still triggered after retract", "values": ["{arg}"]}}"#),
        }
    }

    pub(crate) fn fill_coord(&self, coord: [Option<Pos>; 4]) -> [Pos; 4] {
        let mut c = self.th.commanded_pos;
        for i in 0..4 {
            if let Some(v) = coord[i] {
                c[i] = v;
            }
        }
        c
    }

    fn home_rails(&mut self, rail: usize, forcepos: [Option<Pos>; 4], movepos: [Option<Pos>; 4]) -> PResult<()> {
        // homing:home_rails_begin / _end: a rail that homes on the probe brackets it in
        // multi_probe_begin() / multi_probe_end()
        let pe = self.probe_endstop().map(|(e, _)| e);
        let on_probe = self.rails[rail].endstops.iter().any(|(e, _)| Some(*e) == pe);
        // mainline v0.14 homes Z on the probe by probing (Homing._do_home_z_via_probe); the
        // Creality profiles home on it as on an endstop (Klipper v0.11)
        if on_probe && !self.profile.creality {
            return self.home_z_via_probe(rail, forcepos, movepos);
        }
        if on_probe {
            self.probe_multi_probe_begin()?;
        }
        self.home_rails_moves(rail, forcepos, movepos)?;
        if on_probe {
            self.probe_multi_probe_end()?;
        }
        Ok(())
    }

    fn home_rails_moves(&mut self, rail: usize, forcepos: [Option<Pos>; 4], movepos: [Option<Pos>; 4]) -> PResult<()> {
        let homing_axes: Vec<usize> = (0..3).filter(|&a| forcepos[a].is_some()).collect();
        let startpos = self.fill_coord(forcepos);
        let homepos = self.fill_coord(movepos);
        self.set_position(startpos, &homing_axes);
        let endstops = self.rails[rail].endstops.clone();
        let (speed, retract_dist, retract_speed, second_speed) = {
            let r = &self.rails[rail];
            (
                r.homing_speed,
                r.homing_retract_dist,
                r.homing_retract_speed,
                r.second_homing_speed,
            )
        };
        self.homing_move(&endstops, homepos, speed, false)?;
        if retract_dist != 0. {
            let startpos = self.fill_coord(forcepos);
            let homepos = self.fill_coord(movepos);
            let axes_d: Vec<f64> = (0..4).map(|i| pos_mm(homepos[i] - startpos[i])).collect();
            let move_d = (axes_d[0] * axes_d[0] + axes_d[1] * axes_d[1] + axes_d[2] * axes_d[2]).sqrt();
            let retract_r = (retract_dist / move_d).min(1.);
            let mut retractpos = [0; 4];
            let mut newstart = [0; 4];
            for i in 0..4 {
                retractpos[i] = homepos[i] - mm64_to_pos(axes_d[i] * retract_r);
                newstart[i] = retractpos[i] - mm64_to_pos(axes_d[i] * retract_r);
            }
            self.move_to(retractpos, retract_speed)?;
            self.set_position(newstart, &[]);
            self.homing_move(&endstops, homepos, second_speed, false)?;
            let still: Option<String> = self
                .homing_positions
                .iter()
                .find(|(_, start, trig)| start == trig)
                .map(|(s, _, _)| self.steppers[*s].name.trim_start_matches("stepper_").to_string());
            if let Some(name) = still {
                let first = endstops.first().map(|(_, n)| n.clone()).unwrap_or_default();
                return Err(self.homing_error(23, &first, &name));
            }
        }
        self.flush_step_generation();
        Ok(())
    }

    /// G28: home the given axes (all if none), in X, Y, Z order.
    pub fn home(&mut self, axes: &[usize]) -> PResult<()> {
        self.pc_homing(true);
        let r = self.home_axes(axes);
        self.pc_homing(false);
        r
    }

    fn home_axes(&mut self, axes: &[usize]) -> PResult<()> {
        for &axis in axes {
            let r = &self.rails[axis];
            let mut homepos = [None; 4];
            homepos[axis] = Some(mm64_to_pos(r.position_endstop));
            let mut forcepos = homepos;
            let pe = r.position_endstop;
            forcepos[axis] = Some(mm64_to_pos(if r.homing_positive_dir {
                pe - 1.5 * (pe - r.position_min)
            } else {
                pe + 1.5 * (r.position_max - pe)
            }));
            if let Err(e) = self.home_rails(axis, forcepos, homepos) {
                if let Some(s) = &self.shutdown {
                    return Err(format!("Homing failed due to printer shutdown ({s})"));
                }
                self.motor_off();
                return Err(e);
            }
        }
        Ok(())
    }

    /// M84: steppers off (stepper_enable.motor_off()).
    pub fn motor_off(&mut self) {
        self.end_lease("a motor-off");
        self.dwell(DISABLE_STALL_TIME);
        let _ = self.get_last_move_time();
        self.motion(ToMotion::MotorOff);
        self.dwell(DISABLE_STALL_TIME);
        self.th.limits = [(1.0, -1.0); 3];
    }
}
