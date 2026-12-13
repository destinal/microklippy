// The motion core: board lines, clock sync, the trapezoid queue, step
// generation, step compression, the boards' move queues and the homing
// trigger dispatch. It runs on its own thread (its own core on an ESP32-P4)
// and never waits for the planning core: it reads one input queue and
// answers on another.
//
// The timing follows Klipper's klippy/toolhead.py (_advance_flush_time,
// _advance_move_time, _calc_print_time, _flush_handler, the drip mode) and
// klippy/chelper/trdispatch.c (Copyright (C) 2016-2024 Kevin O'Connor
// <kevin@koconnor.net>), GPLv3.

use crate::clock::now;
use crate::msgs::*;
use crate::wirelog::WireLog;
use mkl_link::{Link, Message, QueueId, Received};
use mkl_motion::itersolve::{Kin, Stepper};
use mkl_motion::stepcompress::{StepCmd, StepCompress};
use mkl_motion::steppersync::StepperSync;
use mkl_motion::trapq::{TrapMove, TrapQ};
use mkl_proto::{Dictionary, MsgFormat};
use mkl_time::{ms, ClockMap, ClockSync, HOST_HZ};
use std::collections::HashMap;
use std::io::Write;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

// toolhead.py's constants, in host ticks
const BUFFER_TIME_START: u64 = ms(250);
const BGFLUSH_LOW_TIME: u64 = ms(200);
const BGFLUSH_BATCH_TIME: u64 = ms(200);
const BGFLUSH_EXTRA_TIME: u64 = ms(250);
const MIN_KIN_TIME: u64 = ms(100);
const MOVE_BATCH_TIME: u64 = ms(500);
const STEPCOMPRESS_FLUSH_TIME: u64 = ms(50);
const SDS_CHECK_TIME: u64 = ms(1);
const MOVE_HISTORY_EXPIRE: u64 = 30 * HOST_HZ;
const DRIP_SEGMENT_TIME: u64 = ms(50);
const DRIP_TIME: u64 = ms(100);
// clocksync.py
const CLOCK_QUERY_INTERVAL: u64 = 983_900_000;

pub enum MotionIn {
    Cmd(ToMotion),
    Bytes { board: BoardId, data: Vec<u8>, t: u64 },
    Closed { board: BoardId, why: String },
}

enum SyncState {
    Off,
    Uptime { sent_at: u64 },
    Initial { left: u32, next_at: u64, waiting: bool },
    Running,
}

struct MBoard {
    name: String,
    writer: Box<dyn Write + Send>,
    link: Link,
    dict: Arc<Dictionary>,
    q_default: QueueId,
    q_steps: QueueId,
    q_clock: QueueId,
    queues: HashMap<usize, QueueId>,
    clock: Option<ClockSync>,
    sync: SyncState,
    next_clock_query: u64,
    queries_pending: u32,
    freq: u64,
    print_map: ClockMap,
    ssync: Option<StepperSync>,
    cmd_queue_step: Option<Arc<MsgFormat>>,
    cmd_set_dir: Option<Arc<MsgFormat>>,
    cmd_digital_out: Option<Arc<MsgFormat>>,
    cmd_trsync_timeout: Option<Arc<MsgFormat>>,
    cmd_trsync_trigger: Option<Arc<MsgFormat>>,
    get_clock: Vec<u8>,
    get_uptime: Vec<u8>,
    next_wake: Option<u64>,
    /// SecondarySync's last_sync_time (print time).
    last_sync_time: u64,
}

impl MBoard {
    fn queue(&self, q: Queue) -> QueueId {
        match q {
            Queue::Default => self.q_default,
            Queue::Own(i) => *self.queues.get(&i).unwrap_or(&self.q_default),
        }
    }
}

struct MStepper {
    board: BoardId,
    kin: Stepper,
    sc: StepCompress,
    mcu_position_offset: i64,
    enable: Option<usize>,
    enabled: bool,
    want_active_callback: bool,
    /// Lent to a module: the board steps it by itself, its step solver is not run.
    lent: bool,
}

impl MStepper {
    fn is_extruder(&self) -> bool {
        matches!(self.kin.kin, Kin::Extruder { .. })
    }

    /// get_mcu_position(): the commanded position in whole board steps.
    fn mcu_position(&self) -> i64 {
        let dist = self.kin.commanded_pos() as i128 + self.mcu_position_offset as i128;
        let num = dist * self.kin.spr as i128;
        let rd = self.kin.rd_pm as i128;
        // round half away from zero, as int(x + .5) / int(x - .5)
        (if num >= 0 {
            (2 * num + rd) / (2 * rd)
        } else {
            -((-2 * num + rd) / (2 * rd))
        }) as i64
    }

    fn set_mcu_position(&mut self, mcu_pos: i64) {
        let dist = (mcu_pos as i128 * self.kin.rd_pm as i128 / self.kin.spr as i128) as i64;
        self.mcu_position_offset = dist - self.kin.commanded_pos();
    }
}

/// One move of a queue, as the trapq log has it: the queue (k: toolhead, e: extruder), then
/// print_time accel_t cruise_t decel_t start_pos[3] axes_r[3] start_v cruise_v accel.
fn log_trapq(log: &mut Option<(String, Vec<String>)>, q: char, m: &TrapMove) {
    if let Some((_, lines)) = log.as_mut() {
        lines.push(format!(
            "{q} {} {:?} {:?} {:?} {} {} {} {:?} {:?} {:?} {:?} {:?} {:?}",
            m.print_time,
            m.accel_t,
            m.cruise_t,
            m.decel_t,
            m.start_pos[0],
            m.start_pos[1],
            m.start_pos[2],
            m.axes_r[0],
            m.axes_r[1],
            m.axes_r[2],
            m.start_v,
            m.cruise_v,
            m.accel
        ));
    }
}

/// A fan and its state (fan.py's last_fan_time, last_fan_value; MCU_pwm's last clock).
struct MFan {
    s: FanSetup,
    last_time: u64,
    last_value: f32,
}

struct MEnable {
    board: BoardId,
    oid: u8,
    invert: bool,
    queue: Queue,
    count: u32,
    last_clock: u64,
}

struct TdMcu {
    board: BoardId,
    oid: u8,
    queue: Queue,
    last_status_clock: u64,
    expire_clock: u64,
    expire_ticks: u64,
    min_extend_ticks: u64,
}

struct TrDispatch {
    active: bool,
    can_trigger: bool,
    reason_host: u8,
    reason_past_end: u8,
    mcus: Vec<TdMcu>,
    /// The first trsync's completion is waiting (MCU_trsync._trigger_completion).
    completion: bool,
    home_end_clock: Option<u64>,
}

pub struct MotionCore {
    rx: Receiver<MotionIn>,
    tx: Sender<FromMotion>,
    shared: Arc<Mutex<Shared>>,
    boards: Vec<MBoard>,
    steppers: Vec<MStepper>,
    enables: Vec<MEnable>,
    fans: Vec<MFan>,
    trapq: TrapQ,
    /// The extruder's own queue (extruder.py's trapq).
    e_trapq: TrapQ,
    print_time: u64,
    last_flush_time: u64,
    min_restart_time: u64,
    need_flush_time: u64,
    step_gen_time: u64,
    clear_history_time: u64,
    kin_flush_delay: u64,
    bg_flush: bool,
    drip: Option<u64>,
    drip_triggered: bool,
    td: Option<TrDispatch>,
    next_stats: u64,
    log: Option<WireLog>,
    quit: bool,
    debug: bool,
    /// MKL_RAW_STEPS=FILE: every stepper's steps before compression, and the board positions
    /// the steppers were told, written there at the end.
    raw_steps: Option<(String, Vec<String>)>,
    /// MKL_TRAPQ_LOG=FILE: every move put on the toolhead's and the extruder's queues, for replaying
    /// them through another solver (tools/klipper-check --replay).
    trapq_log: Option<(String, Vec<String>)>,
}

impl MotionCore {
    pub fn new(rx: Receiver<MotionIn>, tx: Sender<FromMotion>, shared: Arc<Mutex<Shared>>, log: Option<WireLog>) -> Self {
        MotionCore {
            rx,
            tx,
            shared,
            boards: Vec::new(),
            steppers: Vec::new(),
            enables: Vec::new(),
            fans: Vec::new(),
            trapq: TrapQ::new(),
            e_trapq: TrapQ::new(),
            print_time: 0,
            last_flush_time: 0,
            min_restart_time: 0,
            need_flush_time: 0,
            step_gen_time: 0,
            clear_history_time: 0,
            kin_flush_delay: SDS_CHECK_TIME,
            bg_flush: true,
            drip: None,
            drip_triggered: false,
            td: None,
            next_stats: 0,
            log,
            quit: false,
            debug: std::env::var_os("MKL_DEBUG").is_some(),
            raw_steps: std::env::var("MKL_RAW_STEPS").ok().map(|p| (p, Vec::new())),
            trapq_log: std::env::var("MKL_TRAPQ_LOG").ok().map(|p| (p, Vec::new())),
        }
    }

    /// Adds a board line before the core starts; its reader thread feeds Bytes.
    pub fn add_board(&mut self, name: &str, writer: Box<dyn Write + Send>) -> BoardId {
        let mut link = Link::new();
        let q_default = link.alloc_queue();
        let q_steps = link.alloc_queue();
        let q_clock = link.alloc_queue();
        self.boards.push(MBoard {
            name: name.to_string(),
            writer,
            link,
            dict: Arc::new(Dictionary::default_messages()),
            q_default,
            q_steps,
            q_clock,
            queues: HashMap::new(),
            clock: None,
            sync: SyncState::Off,
            next_clock_query: 0,
            queries_pending: 0,
            freq: 0,
            print_map: ClockMap::nominal(1),
            ssync: None,
            cmd_queue_step: None,
            cmd_set_dir: None,
            cmd_digital_out: None,
            cmd_trsync_timeout: None,
            cmd_trsync_trigger: None,
            get_clock: Vec::new(),
            get_uptime: Vec::new(),
            next_wake: Some(0),
            last_sync_time: 0,
        });
        self.boards.len() - 1
    }

    /// The recorded steps into the raw file's lines (MKL_RAW_STEPS).
    fn raw_flush(&mut self) {
        let Some((_, lines)) = self.raw_steps.as_mut() else { return };
        for s in self.steppers.iter_mut() {
            if let Some(r) = s.sc.record.as_mut() {
                for (c, d) in r.drain(..) {
                    lines.push(format!("s {} {c} {d}", s.sc.oid));
                }
            }
        }
    }

    pub fn run(mut self) {
        while !self.quit {
            let t = now();
            let wake = self.step(t);
            let wait = wake.map(|w| w.saturating_sub(now())).unwrap_or(ms(100)).min(ms(100));
            match self.rx.recv_timeout(Duration::from_nanos(wait.max(1))) {
                Ok(m) => self.input(m),
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
            if self.raw_steps.as_ref().is_some_and(|(_, l)| l.len() > 1_000_000) {
                self.raw_flush();
            }
            // take whatever else is queued before the next round
            while let Ok(m) = self.rx.try_recv() {
                self.input(m);
                if self.quit {
                    break;
                }
            }
        }
        self.raw_flush();
        for (path, lines) in self.trapq_log.take().into_iter().chain(self.raw_steps.take()) {
            let mut text = lines.join("\n");
            text.push('\n');
            if let Err(e) = std::fs::write(&path, text) {
                eprintln!("microklippy: {path}: {e}");
            }
        }
    }

    fn send_up(&self, m: FromMotion) {
        let _ = self.tx.send(m);
    }

    fn input(&mut self, m: MotionIn) {
        match m {
            MotionIn::Cmd(c) => self.command(c),
            MotionIn::Bytes { board, data, t } => self.receive(board, &data, t),
            MotionIn::Closed { board, why } => {
                let name = self.boards[board].name.clone();
                self.send_up(FromMotion::Error(format!("Lost communication with MCU '{name}': {why}")));
            }
        }
    }

    // ---- times

    fn main_board(&self) -> Option<&MBoard> {
        self.boards.first()
    }

    /// estimated_print_time(): the main board's clock now, as print time.
    fn est_print_time(&self, t: u64) -> u64 {
        match self.main_board() {
            Some(b) => match &b.clock {
                Some(cs) => b.print_map.time(cs.clock_at(t)),
                None => 0,
            },
            None => 0,
        }
    }

    fn publish(&self) {
        if let Ok(mut s) = self.shared.try_lock() {
            if let Some(b) = self.main_board() {
                if let Some(cs) = &b.clock {
                    s.est = Some(cs.estimate());
                    s.mcu_freq = b.freq;
                    s.synced = matches!(b.sync, SyncState::Running);
                }
            }
            s.print_time = self.print_time;
            s.last_flush_time = self.last_flush_time;
            for (i, b) in self.boards.iter().enumerate().take(MAX_BOARDS) {
                s.maps[i] = b.print_map;
                s.ests[i] = b.clock.as_ref().map(|c| c.estimate());
            }
        }
    }

    // ---- force_move.manual_move()

    /// One stepper moved `dist` mm on a queue of its own, from where it is; the toolhead's
    /// position stays as it was (its board position follows the move).
    fn force_move(&mut self, i: usize, dist: f32, speed: f32, accel: f32) {
        // flush_step_generation(), then the print time as get_last_move_time() leaves it
        self.advance_flush_time(self.step_gen_time);
        self.calc_print_time();
        let pt = self.print_time;
        // calc_move_time()
        let mut d = dist.abs();
        let axis_r = if dist < 0. { -1.0 } else { 1.0 };
        let (mut accel_t, mut cruise_t, mut cruise_v) = (0f32, d / speed, speed);
        if accel > 0. {
            let max_cruise_v2 = d * accel;
            if max_cruise_v2 < speed * speed {
                cruise_v = max_cruise_v2.sqrt();
            }
            accel_t = cruise_v / accel;
            let accel_decel_d = accel_t * cruise_v;
            cruise_t = (d - accel_decel_d) / cruise_v;
        }
        if d == 0. {
            d = 0.;
            cruise_t = 0.;
        }
        let _ = d;
        let s = &mut self.steppers[i];
        let mcu_pos = s.mcu_position();
        let mut tmp = Stepper::new(Kin::Axis(0), s.kin.rd_pm, s.kin.spr, s.kin.clock_map);
        tmp.set_position([0, 0, 0]);
        tmp.last_flush_time = pt;
        let mut tq = TrapQ::new();
        let m = TrapMove {
            print_time: pt,
            accel_t,
            cruise_t,
            decel_t: accel_t,
            start_pos: [0, 0, 0],
            axes_r: [axis_r, 0., 0.],
            start_v: 0.,
            cruise_v,
            accel,
        };
        let end = tq.append(&m);
        if let Err(e) = tmp.generate(&tq, end, &mut s.sc) {
            let _ = self
                .tx
                .send(FromMotion::Error(format!("Internal error in stepcompress: {e}")));
        }
        // the board moved by the solver's whole steps; the commanded position stays
        let moved = tmp.commanded_pos();
        let steps = (moved as i128 * s.kin.spr as i128 / s.kin.rd_pm as i128) as i64;
        let new_pos = mcu_pos + steps;
        s.set_mcu_position(new_pos);
        if !self.steppers[i].enabled {
            self.motor_enable(i, pt);
        }
        self.note_activity(end + self.kin_flush_delay, true);
        self.advance_move_time(end);
    }

    // ---- secondary boards (clocksync.SecondarySync)

    /// connect(): the board's clock tied to the main board's print time now.
    fn secondary_connect(&mut self, board: BoardId, t: u64) {
        let main_pt = self.est_print_time(t);
        let b = &mut self.boards[board];
        let Some(cs) = &b.clock else { return };
        let local = cs.clock_at(t);
        b.print_map = ClockMap {
            t0: main_pt,
            c0: local,
            num: b.freq.max(1),
            den: HOST_HZ,
        };
        self.secondary_calibrate(board, 0, t);
    }

    /// calibrate_clock(): the line from print time to this board's clock, re-fitted so that it
    /// meets the board's own clock estimate a few seconds ahead.
    fn secondary_calibrate(&mut self, board: BoardId, print_time: u64, t: u64) {
        let Some(main) = self
            .boards
            .first()
            .and_then(|b| b.clock.as_ref().map(|c| (c.estimate(), b.print_map)))
        else {
            return;
        };
        let (mest, mmap) = main;
        let est_pt = mmap.time(mest.clock_at(t).max(0) as u64);
        let sync1 = print_time.max(est_pt);
        let ahead = (print_time as i128 + (print_time as i128 - est_pt as i128) * 5 / 2).max(0) as u64;
        let b = &mut self.boards[board];
        let sync2 = (sync1 + 4 * HOST_HZ).max(b.last_sync_time).max(ahead);
        let sync2_sys = mest.time_of(mmap.clock(sync2) as i128);
        let Some(cs) = &b.clock else { return };
        let sync1_clock = b.print_map.clock(sync1);
        let sync2_clock = cs.clock_at(sync2_sys);
        if sync2_clock <= sync1_clock || sync2 <= sync1 {
            return;
        }
        let map = ClockMap {
            t0: sync1,
            c0: sync1_clock,
            num: sync2_clock - sync1_clock,
            den: sync2 - sync1,
        };
        b.print_map = map;
        b.last_sync_time = sync2;
        for s in self.steppers.iter_mut().filter(|s| s.board == board) {
            s.kin.set_clock_map(map);
        }
    }

    // ---- commands from planning

    fn command(&mut self, c: ToMotion) {
        match c {
            ToMotion::SetDictionary { board, dict } => {
                let b = &mut self.boards[board];
                if let Some(baud) = dict.constant_f64("SERIAL_BAUD") {
                    b.link.set_wire_frequency(baud as u64);
                }
                if let Some(w) = dict.constant_f64("RECEIVE_WINDOW") {
                    b.link.set_receive_window(w as usize);
                }
                b.freq = dict.constant_f64("CLOCK_FREQ").unwrap_or(0.0) as u64;
                b.print_map = ClockMap::nominal(b.freq.max(1));
                b.cmd_queue_step = dict.lookup_command("queue_step oid=%c interval=%u count=%hu add=%hi").ok();
                b.cmd_set_dir = dict.lookup_command("set_next_step_dir oid=%c dir=%c").ok();
                b.cmd_digital_out = dict.lookup_command("queue_digital_out oid=%c clock=%u on_ticks=%u").ok();
                b.cmd_trsync_timeout = dict.lookup_command("trsync_set_timeout oid=%c clock=%u").ok();
                b.cmd_trsync_trigger = dict.lookup_command("trsync_trigger oid=%c reason=%c").ok();
                b.get_clock = dict.encode_text("get_clock").unwrap_or_default();
                b.get_uptime = dict.encode_text("get_uptime").unwrap_or_default();
                if let Some(log) = &mut self.log {
                    log.set_dict(board, dict.clone());
                }
                b.dict = dict;
            }
            ToMotion::StartClockSync { board } => {
                let t = now();
                let b = &mut self.boards[board];
                let data = b.get_uptime.clone();
                b.link.send(b.q_default, Message::new(data, 0, 0));
                b.sync = SyncState::Uptime { sent_at: t };
                b.next_wake = Some(0);
            }
            ToMotion::AllocQueue { board, id } => {
                let b = &mut self.boards[board];
                let q = b.link.alloc_queue();
                b.queues.insert(id, q);
            }
            ToMotion::Send {
                board,
                data,
                min_clock,
                req_clock,
                queue,
                notify,
            } => {
                let b = &mut self.boards[board];
                let q = b.queue(queue);
                b.link.send(
                    q,
                    Message {
                        data,
                        min_clock,
                        req_clock,
                        notify,
                    },
                );
                b.next_wake = Some(0);
            }
            ToMotion::AddEnable(e) => {
                self.enables.push(MEnable {
                    board: e.board,
                    oid: e.oid,
                    invert: e.invert,
                    queue: e.queue,
                    count: 0,
                    last_clock: 0,
                });
            }
            ToMotion::AddStepper(s) => {
                let b = &self.boards[s.board];
                let sds = b.print_map.ticks(ms(1) * 3 / 4); // SDS_FILTER_TIME 0.000750
                let mut sc = StepCompress::new(s.oid, s.max_error_ticks, sds);
                sc.set_invert_sdir(s.invert_dir);
                if self.raw_steps.is_some() {
                    sc.record = Some(Vec::new());
                }
                let kin = Stepper::new(s.kin, s.rd_pm, s.spr, b.print_map);
                self.steppers.push(MStepper {
                    board: s.board,
                    kin,
                    sc,
                    mcu_position_offset: 0,
                    enable: s.enable,
                    enabled: false,
                    want_active_callback: true,
                    lent: false,
                });
            }
            ToMotion::AddFan(f) => self.fans.push(MFan {
                s: f,
                last_time: 0,
                last_value: 0.0,
            }),
            ToMotion::FanSpeed { fan, value } => self.fan_speed(fan, self.print_time, value),
            ToMotion::FanSpeedAt { fan, print_time, value } => self.fan_speed(fan, print_time, value),
            ToMotion::ForceMove {
                stepper,
                dist,
                speed,
                accel,
            } => self.force_move(stepper, dist, speed, accel),
            ToMotion::SetMoveCount { board, moves } => {
                self.boards[board].ssync = Some(StepperSync::new(moves));
            }
            ToMotion::StepperLastPosition { stepper, clock, pos } => {
                let s = &mut self.steppers[stepper];
                if let Err(e) = s.sc.set_last_position(clock, pos) {
                    self.send_up(FromMotion::Error(e.to_string()));
                }
                let s = &mut self.steppers[stepper];
                s.set_mcu_position(pos);
                let oid = s.sc.oid;
                self.raw_flush();
                if let Some((_, lines)) = self.raw_steps.as_mut() {
                    lines.push(format!("p {oid} {pos}"));
                }
            }
            ToMotion::StepperHomingEnd { stepper, reset_cmd } => {
                let s = &mut self.steppers[stepper];
                let r = s.sc.reset(0).and_then(|_| s.sc.queue_msg(reset_cmd));
                if let Err(e) = r {
                    self.send_up(FromMotion::Error(e.to_string()));
                }
            }
            ToMotion::EnableSteppers {
                steppers,
                on,
                print_time,
            } => {
                for i in steppers {
                    if on {
                        self.motor_enable(i, print_time);
                    } else {
                        self.motor_disable(i, print_time);
                    }
                }
            }
            ToMotion::LendSteppers { steppers, lent } => {
                if lent {
                    self.advance_flush_time(self.step_gen_time);
                }
                for i in steppers {
                    self.steppers[i].lent = lent;
                }
            }
            ToMotion::SetPosition { pos } => {
                for s in self.steppers.iter_mut().filter(|s| !s.is_extruder()) {
                    let mcu_pos = s.mcu_position();
                    s.kin.set_position(pos);
                    s.set_mcu_position(mcu_pos);
                }
            }
            ToMotion::SetShaper { axis, pulses } => {
                for s in self.steppers.iter_mut() {
                    s.kin.set_shaper(axis, pulses);
                }
                self.update_kin_flush_delay();
            }
            ToMotion::SetPhase {
                stepper,
                filter,
                max_error_ticks,
            } => {
                let s = &mut self.steppers[stepper];
                s.kin.phase = filter;
                s.sc.set_max_error(max_error_ticks);
            }
            ToMotion::PhaseMute { mute } => {
                for s in self.steppers.iter_mut() {
                    if let Some(f) = s.kin.phase.as_mut() {
                        f.mute = mute;
                    }
                }
            }
            ToMotion::SetPressureAdvance { pa, smooth_time } => {
                let hst = if pa != 0.0 { 0.5 * smooth_time } else { 0.0 };
                for s in self.steppers.iter_mut().filter(|s| s.is_extruder()) {
                    s.kin.kin = Kin::Extruder { pa, hst };
                }
                self.update_kin_flush_delay();
            }
            ToMotion::ProcessMoves {
                moves,
                calc_print_time,
                drip,
            } => self.process_moves(&moves, calc_print_time, drip),
            ToMotion::CalcPrintTime => self.calc_print_time(),
            ToMotion::Dwell { delay } => {
                let npt = self.print_time + delay;
                self.advance_move_time(npt);
            }
            ToMotion::FlushStepGeneration => {
                self.advance_flush_time(self.step_gen_time);
                self.min_restart_time = self.min_restart_time.max(self.print_time);
            }
            ToMotion::BackgroundFlush(on) => self.bg_flush = on,
            ToMotion::TrsyncStart {
                trsyncs,
                reason_host,
                reason_past_end,
            } => {
                let mcus = trsyncs
                    .into_iter()
                    .map(|t| TdMcu {
                        board: t.board,
                        oid: t.oid,
                        queue: t.queue,
                        last_status_clock: t.clock,
                        expire_clock: t.expire_clock,
                        expire_ticks: t.expire_ticks,
                        min_extend_ticks: t.min_extend_ticks,
                    })
                    .collect();
                self.td = Some(TrDispatch {
                    active: true,
                    can_trigger: true,
                    reason_host,
                    reason_past_end,
                    mcus,
                    completion: true,
                    home_end_clock: None,
                });
                self.drip_triggered = false;
            }
            ToMotion::SetHomeEndTime { clock } => {
                if let Some(td) = &mut self.td {
                    td.home_end_clock = Some(clock);
                }
            }
            ToMotion::TrsyncStop => {
                self.td = None;
            }
            ToMotion::MotorOff => {
                let pt = self.print_time;
                for i in 0..self.steppers.len() {
                    self.motor_disable(i, pt);
                }
            }
            ToMotion::Sync { token, stepper_query } => {
                let mut st = MotionState {
                    print_time: self.print_time,
                    ..Default::default()
                };
                if let Some((i, clock)) = stepper_query {
                    let s = &self.steppers[i];
                    st.commanded_pos = s.kin.commanded_pos();
                    st.mcu_pos = s.mcu_position();
                    st.past_mcu_pos = s.sc.find_past_position(clock);
                    st.origin = -s.mcu_position_offset;
                }
                self.send_up(FromMotion::Reply { token, state: st });
            }
            ToMotion::Quit => self.quit = true,
        }
    }

    // ---- the toolhead's timeline

    /// note_step_generation_scan_time(): the longest window any stepper may step before or
    /// after its moves (input shaping, pressure advance's smoothing), at least SDS_CHECK_TIME.
    fn update_kin_flush_delay(&mut self) {
        let w = self.steppers.iter().map(|s| s.kin.generation_window()).fold(0f32, f32::max);
        self.kin_flush_delay = SDS_CHECK_TIME.max((w as f64 * 1e9).round() as u64);
    }

    fn calc_print_time(&mut self) {
        let est = self.est_print_time(now());
        let kin_time = (est + MIN_KIN_TIME).max(self.min_restart_time) + self.kin_flush_delay;
        let min_print_time = (est + BUFFER_TIME_START).max(kin_time);
        if min_print_time > self.print_time {
            self.print_time = min_print_time;
        }
    }

    fn note_activity(&mut self, mq_time: u64, set_step_gen_time: bool) {
        self.need_flush_time = self.need_flush_time.max(mq_time);
        if set_step_gen_time {
            self.step_gen_time = self.step_gen_time.max(mq_time);
        }
    }

    fn process_moves(&mut self, moves: &[PlannedMove], calc: bool, drip: bool) {
        if calc {
            self.calc_print_time();
        }
        let mut next = self.print_time;
        for m in moves {
            let tm = TrapMove {
                print_time: next,
                accel_t: m.accel_t,
                cruise_t: m.cruise_t,
                decel_t: m.decel_t,
                start_pos: m.start_pos,
                axes_r: m.axes_r,
                start_v: m.start_v,
                cruise_v: m.cruise_v,
                accel: m.accel,
            };
            if m.e_move {
                // extruder.move(): filament on axis 0, the pressure advance flag on axis 1
                let e = TrapMove {
                    start_pos: [m.e_start, 0, 0],
                    axes_r: [1.0, (m.e_r > 0.0 && m.e_with_xy) as u8 as f32, 0.0],
                    start_v: m.start_v * m.e_r,
                    cruise_v: m.cruise_v * m.e_r,
                    accel: m.accel * m.e_r,
                    ..tm
                };
                self.e_trapq.append(&e);
                log_trapq(&mut self.trapq_log, 'e', &e);
            }
            if m.kinematic {
                log_trapq(&mut self.trapq_log, 'k', &tm);
                next = self.trapq.append(&tm);
            } else {
                next += tm.total_ticks();
            }
            for &(fan, value) in &m.fans {
                self.fan_speed(fan, next, value);
            }
        }
        if drip {
            self.drip = Some(next);
            self.drip_triggered = false;
            self.drip_step();
            return;
        }
        self.note_activity(next + self.kin_flush_delay, true);
        self.advance_move_time(next);
    }

    fn advance_move_time(&mut self, next_print_time: u64) {
        let pt_delay = self.kin_flush_delay + STEPCOMPRESS_FLUSH_TIME;
        let mut flush_time = self.last_flush_time.max(self.print_time.saturating_sub(pt_delay));
        self.print_time = self.print_time.max(next_print_time);
        let want = flush_time.max(self.print_time.saturating_sub(pt_delay));
        loop {
            flush_time = (flush_time + MOVE_BATCH_TIME).min(want);
            self.advance_flush_time(flush_time);
            if flush_time >= want {
                break;
            }
        }
    }

    fn advance_flush_time(&mut self, flush_time: u64) {
        let flush_time = flush_time.max(self.last_flush_time);
        let sg_want = (flush_time + STEPCOMPRESS_FLUSH_TIME).min(self.print_time.saturating_sub(self.kin_flush_delay));
        let sg_flush_time = sg_want.max(flush_time);
        for i in 0..self.steppers.len() {
            self.generate_steps(i, sg_flush_time);
        }
        self.min_restart_time = self.min_restart_time.max(sg_flush_time);
        let free_time = sg_flush_time.saturating_sub(self.kin_flush_delay);
        self.trapq.finalize(free_time, self.clear_history_time);
        self.e_trapq.finalize(free_time, self.clear_history_time);
        for b in 0..self.boards.len() {
            self.flush_moves(b, flush_time, self.clear_history_time);
        }
        self.last_flush_time = flush_time;
    }

    fn generate_steps(&mut self, i: usize, flush_time: u64) {
        if self.steppers[i].lent {
            return;
        }
        let tq = if self.steppers[i].is_extruder() {
            &self.e_trapq
        } else {
            &self.trapq
        };
        if self.steppers[i].want_active_callback {
            if let Some(t) = self.steppers[i].kin.check_active(tq, flush_time) {
                self.steppers[i].want_active_callback = false;
                self.motor_enable(i, t);
            }
        }
        let tq = if self.steppers[i].is_extruder() {
            &self.e_trapq
        } else {
            &self.trapq
        };
        let s = &mut self.steppers[i];
        // phase correction: the electrical angle's origin is where the board's step count is 0
        // (homing and SET_KINEMATIC_POSITION move it)
        let origin = -s.mcu_position_offset;
        if let Some(f) = s.kin.phase.as_mut() {
            f.origin = origin;
        }
        if let Err(e) = s.kin.generate(tq, flush_time, &mut s.sc) {
            let _ = self
                .tx
                .send(FromMotion::Error(format!("Internal error in stepcompress: {e}")));
        }
    }

    /// fan.set_speed(): at `print_time`, at least FAN_MIN_TIME after the last change, with a kick
    /// at full power first when starting from still or speeding up a lot.
    fn fan_speed(&mut self, fan: usize, print_time: u64, value: f32) {
        const FAN_MIN_TIME: u64 = ms(100);
        let Some(f) = self.fans.get(fan) else { return };
        let value = if value < f.s.off_below { 0.0 } else { value };
        let value = (value * f.s.max_power).clamp(0.0, f.s.max_power);
        if value == f.last_value {
            return;
        }
        let mut pt = print_time.max(f.last_time + FAN_MIN_TIME);
        let max_power = f.s.max_power;
        if let Some(e) = f.s.enable {
            if value > 0.0 && f.last_value == 0.0 {
                self.set_digital(e, pt, true);
            } else if value == 0.0 && f.last_value > 0.0 {
                self.set_digital(e, pt, false);
            }
        }
        let f = &self.fans[fan];
        if value > 0.0 && value < max_power && f.s.kick_start > 0 && (f.last_value == 0.0 || value - f.last_value > 0.5) {
            self.fan_pwm(fan, pt, max_power);
            pt += self.fans[fan].s.kick_start;
        }
        self.fan_pwm(fan, pt, value);
        let f = &mut self.fans[fan];
        f.last_time = pt;
        f.last_value = value;
    }

    /// MCU_pwm.set_pwm() of a fan (each of its pins): queue_digital_out at the print time.
    fn fan_pwm(&mut self, fan: usize, print_time: u64, value: f32) {
        let f = &self.fans[fan];
        let v = if f.s.invert { 1.0 - value as f64 } else { value as f64 };
        let on = (v.clamp(0.0, 1.0) * f.s.pwm_max + 0.5) as i64;
        let mut pins: Vec<(BoardId, u8, Queue, u64)> = vec![(f.s.board, f.s.oid, f.s.queue, f.s.last_clock)];
        pins.extend(f.s.more.iter().copied());
        let mut clocks = Vec::new();
        for (board, oid, queue, last) in pins {
            let b = &mut self.boards[board];
            let clock = b.print_map.clock(print_time);
            clocks.push(clock);
            let Some(fmt) = &b.cmd_digital_out else { continue };
            if let Ok(data) = b.dict.encode(fmt, &[oid as i64, clock as i64, on]) {
                let q = b.queue(queue);
                b.link.send(q, Message::new(data, last, clock));
                b.next_wake = Some(0);
            }
        }
        let f = &mut self.fans[fan];
        f.s.last_clock = clocks[0];
        for (m, c) in f.s.more.iter_mut().zip(clocks.iter().skip(1)) {
            m.3 = *c;
        }
    }

    fn set_digital(&mut self, e: usize, print_time: u64, value: bool) {
        let en = &self.enables[e];
        let b = &mut self.boards[en.board];
        let clock = b.print_map.clock(print_time);
        let Some(fmt) = &b.cmd_digital_out else { return };
        let v = (value ^ en.invert) as i64;
        if let Ok(data) = b.dict.encode(fmt, &[en.oid as i64, clock as i64, v]) {
            let q = b.queue(en.queue);
            b.link.send(q, Message::new(data, en.last_clock, clock));
            b.next_wake = Some(0);
        }
        self.enables[e].last_clock = clock;
    }

    fn motor_enable(&mut self, i: usize, print_time: u64) {
        if self.steppers[i].enabled {
            return;
        }
        if let Some(e) = self.steppers[i].enable {
            if self.enables[e].count == 0 {
                self.set_digital(e, print_time, true);
            }
            self.enables[e].count += 1;
        }
        self.steppers[i].enabled = true;
        self.send_up(FromMotion::StepperEnable {
            stepper: i,
            on: true,
            print_time,
        });
    }

    fn motor_disable(&mut self, i: usize, print_time: u64) {
        if !self.steppers[i].enabled {
            return;
        }
        if let Some(e) = self.steppers[i].enable {
            self.enables[e].count = self.enables[e].count.saturating_sub(1);
            if self.enables[e].count == 0 {
                self.set_digital(e, print_time, false);
            }
        }
        self.steppers[i].enabled = false;
        self.steppers[i].want_active_callback = true;
        self.send_up(FromMotion::StepperEnable {
            stepper: i,
            on: false,
            print_time,
        });
    }

    fn flush_moves(&mut self, board: BoardId, flush_time: u64, clear_history_time: u64) {
        let b = &mut self.boards[board];
        let Some(ssync) = &mut b.ssync else { return };
        let clock = b.print_map.clock(flush_time);
        let clear_clock = b.print_map.clock(clear_history_time);
        let mut scs: Vec<&mut StepCompress> = self
            .steppers
            .iter_mut()
            .filter(|s| s.board == board)
            .map(|s| &mut s.sc)
            .collect();
        let cmds = match ssync.flush(&mut scs, clock) {
            Ok(c) => c,
            Err(e) => {
                let _ = self.tx.send(FromMotion::Error(format!(
                    "Internal error in MCU '{}' stepcompress: {e}",
                    b.name
                )));
                return;
            }
        };
        for sc in scs.iter_mut() {
            sc.expire_history(clear_clock);
        }
        if cmds.is_empty() {
            return;
        }
        let mut msgs = Vec::with_capacity(cmds.len());
        for q in cmds {
            let data = match q.cmd {
                StepCmd::QueueStep {
                    oid,
                    interval,
                    count,
                    add,
                } => b.cmd_queue_step.as_ref().and_then(|f| {
                    b.dict
                        .encode(f, &[oid as i64, interval as i64, count as i64, add as i64])
                        .ok()
                }),
                StepCmd::SetNextStepDir { oid, dir } => b
                    .cmd_set_dir
                    .as_ref()
                    .and_then(|f| b.dict.encode(f, &[oid as i64, dir as i64]).ok()),
                StepCmd::Other(d) => Some(d),
            };
            if let Some(data) = data {
                msgs.push(Message::new(data, q.min_clock, q.req_clock));
            }
        }
        b.link.send_batch(b.q_steps, msgs);
        b.next_wake = Some(0);
    }

    // ---- homing moves given out in pieces (_update_drip_move_time)

    fn drip_step(&mut self) {
        let Some(end) = self.drip else { return };
        loop {
            if self.drip_triggered {
                // DripModeEndSignal: the rest of the move is dropped
                self.drip = None;
                self.trapq.clear_pending();
                self.send_up(FromMotion::DripDone { triggered: true });
                return;
            }
            if self.print_time >= end {
                self.drip = None;
                self.note_activity(end + self.kin_flush_delay, true);
                self.advance_move_time(end);
                self.send_up(FromMotion::DripDone { triggered: false });
                return;
            }
            let flush_delay = DRIP_TIME + STEPCOMPRESS_FLUSH_TIME + self.kin_flush_delay;
            let est = self.est_print_time(now());
            if self.print_time > est + flush_delay {
                return; // later
            }
            let npt = (self.print_time + DRIP_SEGMENT_TIME).min(end);
            self.note_activity(npt + self.kin_flush_delay, true);
            self.advance_move_time(npt);
        }
    }

    fn drip_wake(&self) -> Option<u64> {
        self.drip?;
        let flush_delay = DRIP_TIME + STEPCOMPRESS_FLUSH_TIME + self.kin_flush_delay;
        let est = self.est_print_time(now());
        let wait = self.print_time.saturating_sub(est + flush_delay);
        Some(now() + wait)
    }

    // ---- the background flush (_flush_handler's second half)

    fn background_flush(&mut self, t: u64) -> Option<u64> {
        if !self.bg_flush || self.drip.is_some() {
            return None;
        }
        let est = self.est_print_time(t);
        if est == 0 {
            return None;
        }
        loop {
            let end_flush = self.need_flush_time + BGFLUSH_EXTRA_TIME;
            if self.last_flush_time >= end_flush {
                return None;
            }
            let buffer_time = self.last_flush_time.saturating_sub(est);
            if self.last_flush_time > est && buffer_time > BGFLUSH_LOW_TIME {
                return Some(t + buffer_time - BGFLUSH_LOW_TIME);
            }
            let ftime = est + BGFLUSH_LOW_TIME + BGFLUSH_BATCH_TIME;
            self.advance_flush_time(end_flush.min(ftime));
        }
    }

    // ---- input from the boards

    fn receive(&mut self, board: BoardId, data: &[u8], t: u64) {
        if self.debug {
            eprintln!(
                "[motion {:.6}] rx {}",
                t as f64 / 1e9,
                data.iter().map(|b| format!("{b:02x}")).collect::<String>()
            );
        }
        let got = self.boards[board].link.receive(t, data);
        for r in got {
            match r {
                Received::Ack {
                    notify,
                    sent_time,
                    receive_time,
                } => {
                    self.send_up(FromMotion::Ack {
                        board,
                        notify,
                        sent_time,
                        receive_time,
                    });
                }
                Received::Block {
                    payload,
                    sent_time,
                    receive_time,
                } => {
                    let msgs = match self.boards[board].dict.decode_payload(&payload) {
                        Ok(m) => m,
                        Err(e) => {
                            // serialhdl: a message the default dictionary doesn't know while the
                            // board is identified is only a debug line (a board configured by an
                            // earlier host keeps sending its reports until it is restarted)
                            if self.boards[board].dict.version.is_empty() {
                                if self.debug {
                                    eprintln!("MCU '{}': {e} while identifying", self.boards[board].name);
                                }
                            } else {
                                self.send_up(FromMotion::Warning(format!("MCU '{}': {e}", self.boards[board].name)));
                            }
                            continue;
                        }
                    };
                    if let Some(log) = &mut self.log {
                        log.received(board, receive_time, &msgs);
                    }
                    for m in msgs {
                        self.handle_msg(board, m, sent_time, receive_time);
                    }
                }
            }
        }
        self.boards[board].next_wake = Some(0);
    }

    fn handle_msg(&mut self, board: BoardId, m: mkl_proto::Msg, sent_time: u64, receive_time: u64) {
        match m.name() {
            "uptime" => {
                let b = &mut self.boards[board];
                if let SyncState::Uptime { .. } = b.sync {
                    let clock = ((m.int("high") as u64) << 32) | m.int("clock") as u64;
                    b.clock = Some(ClockSync::new(b.freq, clock, sent_time));
                    b.sync = SyncState::Initial {
                        left: 8,
                        next_at: receive_time + ms(50),
                        waiting: false,
                    };
                }
            }
            "clock" => {
                let b = &mut self.boards[board];
                b.queries_pending = 0;
                if let Some(cs) = &mut b.clock {
                    cs.handle_clock(m.int("clock") as u32, sent_time, receive_time);
                    let te = cs.transport_estimate();
                    b.link.set_clock_est(te);
                }
                if let SyncState::Initial { left, waiting: true, .. } = b.sync {
                    if left <= 1 {
                        b.sync = SyncState::Running;
                        b.next_clock_query = receive_time;
                        if board > 0 {
                            self.secondary_connect(board, receive_time);
                        }
                        self.publish();
                        self.send_up(FromMotion::ClockSynced { board });
                    } else {
                        b.sync = SyncState::Initial {
                            left: left - 1,
                            next_at: receive_time + ms(50),
                            waiting: false,
                        };
                    }
                }
                // also to the planning core: a module may ask a board its clock (get_clock), as
                // Klippy's clock replies reach whoever waits for them besides the clock sync
                self.send_up(FromMotion::Msg {
                    board,
                    msg: m,
                    sent_time,
                    receive_time,
                });
            }
            "trsync_state" => {
                self.handle_trsync_state(board, &m);
                self.send_up(FromMotion::Msg {
                    board,
                    msg: m,
                    sent_time,
                    receive_time,
                });
            }
            _ => self.send_up(FromMotion::Msg {
                board,
                msg: m,
                sent_time,
                receive_time,
            }),
        }
    }

    fn send_trsync_trigger(&mut self, board: BoardId, oid: u8, queue: Queue, reason: u8) {
        let b = &mut self.boards[board];
        if let Some(f) = &b.cmd_trsync_trigger {
            if let Ok(data) = b.dict.encode(f, &[oid as i64, reason as i64]) {
                let q = b.queue(queue);
                b.link.send(q, Message::new(data, 0, 0));
                b.next_wake = Some(0);
            }
        }
    }

    /// trdispatch.c's handle_trsync_state() and MCU_trsync._handle_trsync_state().
    fn handle_trsync_state(&mut self, board: BoardId, m: &mkl_proto::Msg) {
        let oid = m.int("oid") as u8;
        let can_trigger = m.int("can_trigger") != 0;
        let clock32 = m.int("clock") as u32;
        let Some(td) = &mut self.td else { return };
        let Some(idx) = td.mcus.iter().position(|x| x.board == board && x.oid == oid) else {
            return;
        };
        // the planning side's part: completion and the end of the homing move
        if !can_trigger {
            if td.completion {
                td.completion = false;
                let reason = m.int("trigger_reason") as u8;
                self.drip_triggered = true;
                let _ = self.tx.send(FromMotion::Triggered { reason });
            }
        } else if let Some(end) = td.home_end_clock {
            let clock = self.boards[board]
                .clock
                .as_ref()
                .map(|c| c.clock32_to_clock64(clock32))
                .unwrap_or(0);
            if idx == 0 && clock >= end {
                td.home_end_clock = None;
                let (b, o, q) = (td.mcus[0].board, td.mcus[0].oid, td.mcus[0].queue);
                let r = td.reason_past_end;
                self.send_trsync_trigger(b, o, q, r);
            }
        }
        // the fast dispatch
        let Some(td) = &mut self.td else { return };
        if !td.active || !td.can_trigger {
            return;
        }
        if !can_trigger {
            td.can_trigger = false;
            let reason = td.reason_host;
            let targets: Vec<(BoardId, u8, Queue)> = td.mcus.iter().map(|x| (x.board, x.oid, x.queue)).collect();
            for (b, o, q) in targets {
                self.send_trsync_trigger(b, o, q, reason);
            }
            return;
        }
        let clock = self.boards[board]
            .clock
            .as_ref()
            .map(|c| c.clock32_to_clock64(clock32))
            .unwrap_or(0);
        let td = self.td.as_mut().unwrap();
        td.mcus[idx].last_status_clock = clock;
        // the earliest and second earliest status times, in host time
        let times: Vec<u64> = td
            .mcus
            .iter()
            .map(|x| {
                self.boards[x.board]
                    .clock
                    .as_ref()
                    .map(|c| c.time_of(x.last_status_clock))
                    .unwrap_or(0)
            })
            .collect();
        let mut min_time = u64::MAX;
        let mut next_min_time = u64::MAX;
        let mut min_idx = usize::MAX;
        for (i, &st) in times.iter().enumerate() {
            if st < next_min_time {
                next_min_time = st;
                if st < min_time {
                    next_min_time = min_time;
                    min_time = st;
                    min_idx = i;
                }
            }
        }
        if next_min_time == u64::MAX {
            next_min_time = min_time;
        }
        let mut sends = Vec::new();
        for (i, x) in td.mcus.iter_mut().enumerate() {
            let status_time = if i == min_idx { next_min_time } else { min_time };
            let Some(cs) = self.boards[x.board].clock.as_ref() else {
                continue;
            };
            let te = cs.transport_estimate();
            let expire = te.clock_at(status_time).max(0) as u64 + x.expire_ticks;
            if expire as i64 - x.expire_clock as i64 >= x.min_extend_ticks as i64 {
                x.expire_clock = expire;
                sends.push((x.board, x.oid, x.queue, expire));
            }
        }
        for (b, o, q, expire) in sends {
            let bb = &mut self.boards[b];
            if let Some(f) = &bb.cmd_trsync_timeout {
                if let Ok(data) = bb.dict.encode(f, &[o as i64, expire as i64]) {
                    let qq = bb.queue(q);
                    bb.link.send(qq, Message::new(data, 0, expire));
                    bb.next_wake = Some(0);
                }
            }
        }
    }

    // ---- one round: timers, flushing, writing

    fn step(&mut self, t: u64) -> Option<u64> {
        let mut wake: Option<u64> = None;
        let mut at = |w: Option<u64>| {
            if let Some(w) = w {
                wake = Some(wake.map_or(w, |x: u64| x.min(w)));
            }
        };
        // clock queries
        for i in 0..self.boards.len() {
            let b = &mut self.boards[i];
            match b.sync {
                SyncState::Uptime { sent_at } => {
                    if t > sent_at + ms(500) {
                        // no answer: ask again
                        let data = b.get_uptime.clone();
                        b.link.send(b.q_default, Message::new(data, 0, 0));
                        b.sync = SyncState::Uptime { sent_at: t };
                        b.next_wake = Some(0);
                    }
                    at(Some(t + ms(50)));
                }
                SyncState::Initial { left, next_at, waiting } => {
                    if !waiting && t >= next_at {
                        if let Some(cs) = &mut b.clock {
                            cs.forget_prediction();
                        }
                        let data = b.get_clock.clone();
                        b.link.send(b.q_default, Message::new(data, 0, 0));
                        b.sync = SyncState::Initial {
                            left,
                            next_at: t + ms(500),
                            waiting: true,
                        };
                        b.next_wake = Some(0);
                    } else if waiting && t >= next_at {
                        b.sync = SyncState::Initial {
                            left,
                            next_at: t,
                            waiting: false,
                        };
                    }
                    at(Some(t + ms(10)));
                }
                SyncState::Running => {
                    if t >= b.next_clock_query {
                        let data = b.get_clock.clone();
                        b.link.send(b.q_clock, Message::new(data, 0, 0));
                        b.next_wake = Some(0);
                        b.queries_pending += 1;
                        b.next_clock_query = t + CLOCK_QUERY_INTERVAL;
                        if b.queries_pending > 4 {
                            let name = b.name.clone();
                            let _ = self
                                .tx
                                .send(FromMotion::Error(format!("Lost communication with MCU '{name}'")));
                        }
                    }
                    at(Some(b.next_clock_query));
                }
                SyncState::Off => {}
            }
        }
        // once a second: what Klipper's stats timer does for motion
        if t >= self.next_stats {
            self.next_stats = t + HOST_HZ;
            let est = self.est_print_time(t);
            self.clear_history_time = est.saturating_sub(MOVE_HISTORY_EXPIRE);
            // toolhead.stats() -> mcu.check_active() -> calibrate_clock() of each secondary board
            let pt = self.print_time.max(self.last_flush_time);
            for b in 1..self.boards.len() {
                if matches!(self.boards[b].sync, SyncState::Running) {
                    self.secondary_calibrate(b, pt, t);
                }
            }
        }
        at(Some(self.next_stats));
        if self.drip.is_some() {
            self.drip_step();
            at(self.drip_wake());
        }
        at(self.background_flush(t));
        // the lines
        for i in 0..self.boards.len() {
            let b = &mut self.boards[i];
            if b.next_wake.is_some_and(|w| w <= t) {
                let (bytes, next) = b.link.poll(t);
                if !bytes.is_empty() {
                    if self.debug {
                        eprintln!(
                            "[motion {:.6}] tx {}",
                            t as f64 / 1e9,
                            bytes.iter().map(|b| format!("{b:02x}")).collect::<String>()
                        );
                    }
                    if let Err(e) = b.writer.write_all(&bytes) {
                        let name = b.name.clone();
                        let _ = self.tx.send(FromMotion::Error(format!("MCU '{name}' write failed: {e}")));
                    }
                    let _ = b.writer.flush();
                    if let Some(log) = &mut self.log {
                        log.sent(i, t, &bytes);
                    }
                }
                b.next_wake = next;
            }
            at(self.boards[i].next_wake);
        }
        self.publish();
        wake
    }
}
