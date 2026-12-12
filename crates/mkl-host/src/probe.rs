// The probe object as the K1 family's firmware has it: Klipper's
// klippy/extras/probe.py (Copyright (C) 2017-2021 Kevin O'Connor
// <kevin@koconnor.net>, GPLv3) with Creality's changes in firmware 1.3.3.46
// (its JSON error texts, Z_OFFSET_APPLY_PROBE's z_offset kept in the status,
// probing handed to prtouch through homing's probing_move, ProbePointsHelper
// travelling through prtouch's run_to_next).
//
// The probe's "mcu_probe" on the K1 family is prtouch (crate::prtouch); the
// section is [prtouch_v2], whose loader adds this object as `probe`.

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::mm64_to_pos;

const PROBE_HINT_TIMEOUT: &str = "
If the probe did not move far enough to trigger, then
consider reducing the Z axis minimum position so the probe
can travel further (the Z minimum position can be negative).
";

#[derive(Clone, Copy, PartialEq)]
pub enum SamplesResult {
    Median,
    Average,
}

pub struct Probe {
    /// The config section (Klippy's config.get_name(): "prtouch_v2").
    pub name: String,
    pub speed: f64,
    pub lift_speed: f64,
    pub x_offset: f64,
    pub y_offset: f64,
    pub z_offset: f64,
    pub z_offset_calibrate: f64,
    pub z_offset_change_flag: bool,
    pub multi_probe_pending: bool,
    pub last_state: bool,
    pub last_z_result: f64,
    /// stepper_z's position_min: where a probing move heads
    pub z_position: f64,
    pub sample_count: i64,
    pub sample_retract_dist: f64,
    pub samples_result: SamplesResult,
    pub samples_tolerance: f64,
    pub samples_retries: i64,
    /// PROBE_CALIBRATE's probed height
    pub probe_calibrate_z: f64,
}

impl Printer {
    /// probe.PrinterProbe(config, mcu_probe), made by [prtouch_v2]'s loader.
    pub fn load_probe(&mut self, sec: &str) -> PResult<()> {
        let speed = self.cfg.get_f64(sec, "speed", Some(5.0))?;
        let lift_speed = self.cfg.get_f64(sec, "lift_speed", Some(speed))?;
        let x_offset = self.cfg.get_f64(sec, "x_offset", Some(0.))?;
        let y_offset = self.cfg.get_f64(sec, "y_offset", Some(0.))?;
        let z_offset = self.cfg.get_f64(sec, "z_offset", None)?;
        let z_position = if self.cfg.has_section("stepper_z") {
            self.cfg.get_f64("stepper_z", "position_min", Some(0.))?
        } else {
            self.cfg.get_f64("printer", "minimum_z_position", Some(0.))?
        };
        let sample_count = self.cfg.get_i64(sec, "samples", Some(1))?.max(1);
        let sample_retract_dist = self.cfg.get_f64(sec, "sample_retract_dist", Some(2.))?;
        let samples_result = match self.cfg.get(sec, "samples_result").unwrap_or("average") {
            "median" => SamplesResult::Median,
            "average" => SamplesResult::Average,
            v => {
                return Err(format!(
                    "Choice '{v}' for option 'samples_result' in section '{sec}' is not a valid choice"
                ))
            }
        };
        let samples_tolerance = self.cfg.get_f64(sec, "samples_tolerance", Some(0.100))?;
        let samples_retries = self.cfg.get_i64(sec, "samples_tolerance_retries", Some(0))?;
        self.probe = Some(Probe {
            name: sec.to_string(),
            speed,
            lift_speed,
            x_offset,
            y_offset,
            z_offset,
            z_offset_calibrate: 0.,
            z_offset_change_flag: false,
            multi_probe_pending: false,
            last_state: false,
            last_z_result: 0.,
            z_position,
            sample_count,
            sample_retract_dist,
            samples_result,
            samples_tolerance,
            samples_retries,
            probe_calibrate_z: 0.,
        });
        self.load_manual_probe()?;
        self.register_command("PROBE", cmd_probe, false, Some("Probe Z-height at current XY position"))?;
        self.register_command(
            "QUERY_PROBE",
            cmd_query_probe,
            false,
            Some("Return the status of the z-probe"),
        )?;
        self.register_command(
            "PROBE_CALIBRATE",
            cmd_probe_calibrate,
            false,
            Some("Calibrate the probe's z_offset"),
        )?;
        self.register_command(
            "PROBE_ACCURACY",
            cmd_probe_accuracy,
            false,
            Some("Probe Z-height accuracy at current XY position"),
        )?;
        self.register_command(
            "Z_OFFSET_APPLY_PROBE",
            cmd_z_offset_apply_probe,
            false,
            Some("Adjust the probe's z_offset"),
        )?;
        Ok(())
    }

    fn pr(&self) -> &Probe {
        self.probe.as_ref().expect("probe")
    }

    fn pr_mut(&mut self) -> &mut Probe {
        self.probe.as_mut().expect("probe")
    }

    pub fn probe_multi_probe_begin(&mut self) -> PResult<()> {
        if self.bltouch.is_some() {
            self.bltouch_multi_probe_begin();
        } else {
            self.prtouch_multi_probe_begin()?;
        }
        self.pr_mut().multi_probe_pending = true;
        Ok(())
    }

    pub fn probe_multi_probe_end(&mut self) -> PResult<()> {
        if self.pr().multi_probe_pending {
            self.pr_mut().multi_probe_pending = false;
            if self.bltouch.is_some() {
                self.bltouch_multi_probe_end()?;
            } else {
                self.prtouch_multi_probe_end()?;
            }
        }
        Ok(())
    }

    /// gcode:command_error's handler: multi_probe_end(), errors only logged.
    pub fn probe_handle_command_error(&mut self) {
        if self.probe.is_some() {
            if let Err(e) = self.probe_multi_probe_end() {
                crate::klog!("Multi-probe end: {e}");
            }
        }
    }

    /// probe._probe(): homing's probing_move (the K1 line hands it to prtouch's run_G29_Z).
    /// `z_offset_auto`: the command line starts with Z_OFFSET_AUTO (the Nebula line's message).
    fn probe_once(&mut self, speed: f64, z_offset_auto: bool) -> PResult<[f64; 3]> {
        if self.th.limits[2].0 > self.th.limits[2].1 {
            return Err(r#"{"code":"key96", "msg": "Must home before probe", "values": []}"#.into());
        }
        if let Some(e) = self.bltouch.as_ref().map(|b| b.endstop) {
            let mut pos = self.th.commanded_pos;
            pos[2] = mm64_to_pos(self.pr().z_position);
            let epos = match self.probing_move(e, pos, speed) {
                Ok(p) => p,
                Err(err) => {
                    if err.contains("Timeout during endstop homing") {
                        return Err(err + PROBE_HINT_TIMEOUT);
                    }
                    return Err(err);
                }
            };
            // the Nebula line reports the height less the probe's z_offset
            let z = if self.profile.nebula {
                epos[2] - self.pr().z_offset
            } else {
                epos[2]
            };
            let head = if z_offset_auto { "Z_OFFSET_AUTO probe at" } else { "probe at" };
            self.respond_info(&format!("{head} {:.3},{:.3} is z={z:.6}", epos[0], epos[1]), true);
            return Ok(epos);
        }
        let epos = match self.prtouch_run_g29_z() {
            Ok(p) => p,
            Err(e) => {
                if self.shutdown.is_some() {
                    return Err(r#"{"code": "key5", "msg": "Probing failed due to printer shutdown"}"#.into());
                }
                return Err(e);
            }
        };
        self.respond_info(&format!("probe at {:.3},{:.3} is z={:.6}", epos[0], epos[1], epos[2]), true);
        Ok(epos)
    }

    /// toolhead.manual_move(): None keeps an axis where it is.
    pub fn manual_move(&mut self, coord: [Option<f64>; 3], speed: f64) -> PResult<()> {
        let mut pos = self.th.commanded_pos;
        for (i, c) in coord.iter().enumerate() {
            if let Some(v) = c {
                pos[i] = mm64_to_pos(*v);
            }
        }
        self.move_to(pos, speed)?;
        // toolhead:manual_move's handler: gcode_move.reset_last_position()
        self.reset_last_position();
        Ok(())
    }

    /// probe.get_lift_speed(gcmd)
    pub fn probe_get_lift_speed(&self, g: Option<&GCmd>) -> PResult<f64> {
        let lift = self.pr().lift_speed;
        match g {
            Some(g) => g.get_float_lim(self, "LIFT_SPEED", Some(lift), None, None, Some(0.), None),
            None => Ok(lift),
        }
    }

    /// probe.get_offsets()
    pub fn probe_get_offsets(&self) -> [f64; 3] {
        let p = self.pr();
        [p.x_offset, p.y_offset, p.z_offset]
    }

    fn calc_mean(positions: &[[f64; 3]]) -> [f64; 3] {
        let n = positions.len() as f64;
        let mut r = [0.; 3];
        for (i, v) in r.iter_mut().enumerate() {
            *v = positions.iter().map(|p| p[i]).sum::<f64>() / n;
        }
        r
    }

    fn calc_median(positions: &[[f64; 3]]) -> [f64; 3] {
        let mut z = positions.to_vec();
        z.sort_by(|a, b| a[2].total_cmp(&b[2]));
        let middle = z.len() / 2;
        if z.len() & 1 == 1 {
            return z[middle];
        }
        Self::calc_mean(&z[middle - 1..middle + 1])
    }

    /// probe.run_probe()
    pub fn probe_run(&mut self, g: &GCmd) -> PResult<[f64; 3]> {
        let pr = self.pr();
        let (d_speed, d_lift, d_count, d_retract, d_tol, d_retries, d_result) = (
            pr.speed,
            pr.lift_speed,
            pr.sample_count,
            pr.sample_retract_dist,
            pr.samples_tolerance,
            pr.samples_retries,
            pr.samples_result,
        );
        let speed = g.get_float_lim(self, "PROBE_SPEED", Some(d_speed), None, None, Some(0.), None)?;
        let lift_speed = g.get_float_lim(self, "LIFT_SPEED", Some(d_lift), None, None, Some(0.), None)?;
        let sample_count = g.get_int_lim(self, "SAMPLES", Some(d_count), Some(1), None)?;
        let sample_retract_dist = g.get_float_lim(self, "SAMPLE_RETRACT_DIST", Some(d_retract), None, None, Some(0.), None)?;
        let samples_tolerance = g.get_float_lim(self, "SAMPLES_TOLERANCE", Some(d_tol), Some(0.), None, None, None)?;
        let samples_retries = g.get_int_lim(self, "SAMPLES_TOLERANCE_RETRIES", Some(d_retries), Some(0), None)?;
        let samples_result = match g.get(self, "SAMPLES_RESULT", None).ok().as_deref() {
            Some("median") => SamplesResult::Median,
            Some(_) => SamplesResult::Average,
            None => d_result,
        };
        let must_notify = !self.pr().multi_probe_pending;
        if must_notify {
            self.probe_multi_probe_begin()?;
        }
        let probexy = [pos_mm(self.th.commanded_pos[0]), pos_mm(self.th.commanded_pos[1])];
        let mut retries = 0;
        let mut positions: Vec<[f64; 3]> = Vec::new();
        let z_offset_auto = g.commandline.starts_with("Z_OFFSET_AUTO");
        while (positions.len() as i64) < sample_count {
            let pos = match self.probe_once(speed, z_offset_auto) {
                Ok(p) => p,
                // the Nebula line: up to five more tries after a communication timeout
                Err(reason) if self.profile.nebula => {
                    crate::klog!("{reason}");
                    let mut got = None;
                    if reason.contains("Communication timeout during homing") {
                        for _ in 0..5 {
                            self.manual_move(
                                [Some(probexy[0]), Some(probexy[1]), Some(2. + sample_retract_dist)],
                                lift_speed,
                            )?;
                            self.pause(5 * mkl_time::HOST_HZ);
                            match self.probe_once(speed, false) {
                                Ok(p) => {
                                    got = Some(p);
                                    break;
                                }
                                Err(e) => crate::klog!("{e}"),
                            }
                        }
                    }
                    got.ok_or(reason)?
                }
                Err(e) => return Err(e),
            };
            positions.push(pos);
            let zmax = positions.iter().map(|p| p[2]).fold(f64::MIN, f64::max);
            let zmin = positions.iter().map(|p| p[2]).fold(f64::MAX, f64::min);
            if zmax - zmin > samples_tolerance {
                if retries >= samples_retries {
                    return Err("Probe samples exceed samples_tolerance".into());
                }
                self.respond_info("Probe samples exceed tolerance. Retrying...", true);
                retries += 1;
                positions.clear();
            }
            if (positions.len() as i64) < sample_count {
                self.manual_move(
                    [Some(probexy[0]), Some(probexy[1]), Some(pos[2] + sample_retract_dist)],
                    lift_speed,
                )?;
            }
        }
        if must_notify {
            self.probe_multi_probe_end()?;
        }
        Ok(if samples_result == SamplesResult::Median {
            Self::calc_median(&positions)
        } else {
            Self::calc_mean(&positions)
        })
    }

    /// The `probe` status.
    pub fn probe_status(&self) -> Option<mkl_jinja::Value> {
        use mkl_jinja::Value;
        let p = self.probe.as_ref()?;
        Some(Value::dict(vec![
            ("last_query", Value::Bool(p.last_state)),
            ("last_z_result", Value::Float(p.last_z_result)),
            (
                "z_offset",
                Value::Float(if p.z_offset_change_flag {
                    p.z_offset_calibrate
                } else {
                    p.z_offset
                }),
            ),
        ]))
    }
}

/// PROBE
fn cmd_probe(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let pos = p.probe_run(g)?;
    p.respond_info(&format!("Result is z={:.6}", pos[2]), true);
    p.pr_mut().last_z_result = pos[2];
    Ok(())
}

/// QUERY_PROBE
fn cmd_query_probe(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let pt = p.get_last_move_time();
    let res = if p.bltouch.is_some() {
        p.bltouch_query()?
    } else {
        p.prtouch_query_endstop(pt)?
    };
    p.pr_mut().last_state = res;
    p.respond_info(&format!("probe: {}", if res { "TRIGGERED" } else { "open" }), true);
    Ok(())
}

/// PROBE_ACCURACY
fn cmd_probe_accuracy(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let (d_speed, d_lift, d_retract) = (p.pr().speed, p.pr().lift_speed, p.pr().sample_retract_dist);
    let speed = g.get_float_lim(p, "PROBE_SPEED", Some(d_speed), None, None, Some(0.), None)?;
    let lift_speed = g.get_float_lim(p, "LIFT_SPEED", Some(d_lift), None, None, Some(0.), None)?;
    let sample_count = g.get_int_lim(p, "SAMPLES", Some(10), Some(1), None)?;
    let sample_retract_dist = g.get_float_lim(p, "SAMPLE_RETRACT_DIST", Some(d_retract), None, None, Some(0.), None)?;
    let c = p.th.commanded_pos;
    p.respond_info(
        &format!(
            "PROBE_ACCURACY at X:{:.3} Y:{:.3} Z:{:.3} (samples={} retract={:.3} speed={:.1} lift_speed={:.1})\n",
            pos_mm(c[0]),
            pos_mm(c[1]),
            pos_mm(c[2]),
            sample_count,
            sample_retract_dist,
            speed,
            lift_speed
        ),
        true,
    );
    p.probe_multi_probe_begin()?;
    let mut positions: Vec<[f64; 3]> = Vec::new();
    while (positions.len() as i64) < sample_count {
        let pos = p.probe_once(speed, false)?;
        positions.push(pos);
        p.manual_move([None, None, Some(pos[2] + sample_retract_dist)], lift_speed)?;
    }
    p.probe_multi_probe_end()?;
    let max = positions.iter().map(|q| q[2]).fold(f64::MIN, f64::max);
    let min = positions.iter().map(|q| q[2]).fold(f64::MAX, f64::min);
    let avg = Printer::calc_mean(&positions)[2];
    let median = Printer::calc_median(&positions)[2];
    let mut dev = 0.;
    for q in &positions {
        dev += (q[2] - avg).powf(2.);
    }
    let sigma = (dev / positions.len() as f64).powf(0.5);
    p.respond_info(
        &format!(
            "probe accuracy results: maximum {max:.6}, minimum {min:.6}, range {:.6}, average {avg:.6}, median {median:.6}, standard deviation {sigma:.6}",
            max - min
        ),
        true,
    );
    Ok(())
}

/// PROBE_CALIBRATE: a probe, then the nozzle over the point and the manual helper.
fn cmd_probe_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.verify_no_manual_probe()?;
    let lift_speed = g.get_float_lim(p, "LIFT_SPEED", Some(p.pr().lift_speed), None, None, Some(0.), None)?;
    let mut cur = p.probe_run(g)?;
    p.pr_mut().probe_calibrate_z = cur[2];
    cur[2] += 5.;
    p.manual_move([Some(cur[0]), Some(cur[1]), Some(cur[2])], lift_speed)?;
    cur[0] += p.pr().x_offset;
    cur[1] += p.pr().y_offset;
    let speed = p.pr().speed;
    p.manual_move([Some(cur[0]), Some(cur[1]), Some(cur[2])], speed)?;
    p.manual_probe_start(g, crate::manual_probe::Finalize::ProbeCalibrate)
}

impl Printer {
    /// probe_calibrate_finalize(kin_pos)
    pub fn probe_calibrate_finalize(&mut self, kin_pos: [f64; 3]) {
        let z_offset = self.pr().probe_calibrate_z - kin_pos[2];
        let name = self.pr().name.clone();
        self.respond_info(
            &format!("{name}: z_offset: {z_offset:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
            true,
        );
        self.configfile_set(&name, "z_offset", &format!("{z_offset:.3}"));
    }
}

/// Z_OFFSET_APPLY_PROBE: the probe's z_offset less the G-code Z offset, staged for SAVE_CONFIG.
fn cmd_z_offset_apply_probe(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let offset = pos_mm(p.gm.homing_position[2]);
    if p.profile.nebula && offset == 0. {
        p.respond_info("Nothing to do: Z Offset is 0", true);
        return Ok(());
    }
    let mut new = p.pr().z_offset - offset;
    if p.profile.nebula && new < 0. {
        new = 0.;
    }
    let name = p.pr().name.clone();
    p.respond_info(
        &format!("{name}: z_offset: {new:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
        true,
    );
    p.configfile_set(&name, "z_offset", &format!("{new:.3}"));
    let pr = p.pr_mut();
    pr.z_offset_calibrate = new;
    pr.z_offset_change_flag = true;
    // record_gcode_offset_when_printing(): kept for a power-loss resume
    if p.profile.creality && !p.profile.nebula && p.is_printing() {
        p.print_file_name_set("SET_GCODE_OFFSET", serde_json::json!(new));
    }
    Ok(())
}

// ---- ProbePointsHelper: probes a series of points and reports the position at each.
//
// Creality's 1.3.3.46 version (probe.py): with a [prtouch_v2] section the travel to each
// point goes through prtouch's run_to_next and there is no lift to horizontal_move_z; the
// error texts key98 and key15 are JSON.

/// The owner's ProbePointsHelper, borrowed for a moment (nothing is held across a wait).
pub type PointsAccess = fn(&mut Printer) -> &mut ProbePointsHelper;
/// finalize_callback(offsets, positions): Ok(true) asks for a retry ("retry" in Klippy).
pub type PointsFinalize = fn(&mut Printer, [f64; 3], Vec<[f64; 3]>) -> PResult<bool>;

pub struct ProbePointsHelper {
    /// config.get_name()
    pub name: String,
    pub finalize_callback: PointsFinalize,
    pub probe_points: Vec<[f64; 2]>,
    pub horizontal_move_z: f64,
    pub speed: f64,
    pub use_offsets: bool,
    // Internal probing state
    pub lift_speed: f64,
    pub probe_offsets: [f64; 3],
    pub results: Vec<[f64; 3]>,
    /// "prtouch_v2", "bltouch" or ""
    pub probe_type: &'static str,
}

/// minimum_points()'s check: key98 with fewer than `n` points.
fn need_points(p: &Printer, have: usize, n: usize, name: &str) -> PResult<()> {
    if have < n {
        return Err(p.cx_raw(
            format!(r#"{{"code":"key98", "msg": "Need at least {n} probe points for {name}", "values": [{n}, "{name}"]}}"#),
            format!("Need at least {n} probe points for {name}"),
        ));
    }
    Ok(())
}

impl ProbePointsHelper {
    /// An empty helper, for an owner that makes the real one once it knows its points.
    pub fn placeholder(finalize: PointsFinalize) -> Self {
        ProbePointsHelper {
            name: String::new(),
            finalize_callback: finalize,
            probe_points: Vec::new(),
            horizontal_move_z: 5.,
            speed: 50.,
            use_offsets: false,
            lift_speed: 50.,
            probe_offsets: [0.; 3],
            results: Vec::new(),
            probe_type: "",
        }
    }

    /// ProbePointsHelper(config, finalize_callback, default_points)
    /// `handover`: the K1 line's travel through prtouch (Printer::prtouch_handover()).
    pub fn new(
        cfg: &mkl_config::Config,
        sec: &str,
        finalize: PointsFinalize,
        default_points: Option<Vec<[f64; 2]>>,
        handover: bool,
    ) -> PResult<Self> {
        // Read config settings
        let mut probe_points = default_points.clone().unwrap_or_default();
        if default_points.is_none() || cfg.get(sec, "points").is_some() {
            let pts = crate::bed_mesh::cfg_lists_f64(cfg, sec, "points", Some(2))?
                .ok_or_else(|| format!("Option 'points' in section '{sec}' must be specified"))?;
            probe_points = pts.into_iter().map(|v| [v[0], v[1]]).collect();
        }
        let horizontal_move_z = cfg.get_f64(sec, "horizontal_move_z", Some(5.))?;
        let speed = crate::bed_mesh::cfg_float(cfg, sec, "speed", Some(50.), None, None, Some(0.))?;
        let probe_type = if handover {
            "prtouch_v2"
        } else if cfg.has_section("bltouch") {
            "bltouch"
        } else {
            ""
        };
        Ok(ProbePointsHelper {
            name: sec.to_string(),
            finalize_callback: finalize,
            probe_points,
            horizontal_move_z,
            speed,
            use_offsets: false,
            lift_speed: speed,
            probe_offsets: [0.; 3],
            results: Vec::new(),
            probe_type,
        })
    }

    /// minimum_points(n): a config error (key98) with fewer points.
    pub fn minimum_points(&self, p: &Printer, n: usize) -> PResult<()> {
        need_points(p, self.probe_points.len(), n, &self.name)
    }

    pub fn use_xy_offsets(&mut self, use_offsets: bool) {
        self.use_offsets = use_offsets;
    }

    pub fn get_lift_speed(&self) -> f64 {
        self.lift_speed
    }
}

impl Printer {
    /// update_probe_points(points, min_points)
    pub fn pph_update_probe_points(&mut self, h: PointsAccess, points: Vec<[f64; 2]>, min_points: usize) -> PResult<()> {
        h(self).probe_points = points;
        let (have, name) = {
            let x = h(self);
            (x.probe_points.len(), x.name.clone())
        };
        need_points(self, have, min_points, &name)
    }

    /// _move_next(): lift (not with prtouch), finalize when every point is probed, else go to
    /// the next point. True when done.
    fn pph_move_next(&mut self, h: PointsAccess) -> PResult<bool> {
        let (speed, prtouch, hmz) = {
            let x = h(self);
            // Use full speed to first probe position
            let speed = if x.results.is_empty() { x.speed } else { x.lift_speed };
            (speed, x.probe_type == "prtouch_v2", x.horizontal_move_z)
        };
        // Lift toolhead
        if !prtouch {
            self.manual_move([None, None, Some(hmz)], speed)?;
        }
        // Check if done probing
        let (done, finalize, offsets, results) = {
            let x = h(self);
            (
                x.results.len() >= x.probe_points.len(),
                x.finalize_callback,
                x.probe_offsets,
                x.results.clone(),
            )
        };
        if done {
            self.get_last_move_time();
            let retry = finalize(self, offsets, results)?;
            if !retry {
                return Ok(true);
            }
            h(self).results.clear();
        }
        // Move to next XY probe point
        let (mut nextpos, use_offsets, offsets, speed) = {
            let x = h(self);
            let n = *x
                .probe_points
                .get(x.results.len())
                .ok_or_else(|| "list index out of range".to_string())?;
            (n, x.use_offsets, x.probe_offsets, x.speed)
        };
        if use_offsets {
            nextpos[0] -= offsets[0];
            nextpos[1] -= offsets[1];
        }
        if prtouch {
            // probe.mcu_probe.run_to_next(nextpos)
            self.prtouch_run_to_next(nextpos)?;
        } else {
            self.manual_move([Some(nextpos[0]), Some(nextpos[1]), None], speed)?;
        }
        Ok(false)
    }

    /// start_probe(gcmd)
    pub fn pph_start_probe(&mut self, h: PointsAccess, g: &GCmd) -> PResult<()> {
        self.verify_no_manual_probe()?;
        // Lookup objects
        let method = g.get(self, "METHOD", Some("automatic"))?.to_lowercase();
        h(self).results.clear();
        if self.probe.is_none() || method != "automatic" {
            // Manual probe
            let x = h(self);
            x.lift_speed = x.speed;
            x.probe_offsets = [0.; 3];
            return Err("ProbePointsHelper: manual probing needs manual_probe, which is not ported yet".into());
        }
        // Perform automatic probing
        let lift_speed = self.probe_get_lift_speed(Some(g))?;
        let offsets = self.probe_get_offsets();
        let hmz = {
            let x = h(self);
            x.lift_speed = lift_speed;
            x.probe_offsets = offsets;
            x.horizontal_move_z
        };
        if hmz < offsets[2] {
            return Err(self.cx_raw(
                r#"{"code": "key15", "msg": "horizontal_move_z can't be less than probe's z_offset"}"#.into(),
                "horizontal_move_z can't be less than probe's z_offset".into(),
            ));
        }
        self.probe_multi_probe_begin()?;
        loop {
            if self.pph_move_next(h)? {
                break;
            }
            let pos = self.probe_run(g)?;
            h(self).results.push(pos);
        }
        self.probe_multi_probe_end()
    }
}
