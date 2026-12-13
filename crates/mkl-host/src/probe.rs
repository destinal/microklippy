// Z probes: Klipper's klippy/extras/probe.py, mainline v0.14 (Copyright (C)
// 2017-2026 Kevin O'Connor <kevin@koconnor.net>, GPLv3): probe sessions,
// ProbeResult, the commands' helper, ProbePointsHelper, [probe] itself and
// homing Z through the probe.
//
// Three kinds of probe sit behind it: a plain endstop probe ([probe]), a
// BLTouch or Creality's CR-Touch ([bltouch], crate::bltouch) and, on the K1
// family, prtouch (crate::prtouch, the [prtouch_v2] section's loader).
//
// Creality's probe.py on the K1 line (1.3.3.46) and the Nebula Pad line
// (1.1.0.x) is v0.11's with changes of its own. Both are switched by the
// profile (modules.md 3.2), each place marked with the profile(s) it is for:
// - what clients see of Klipper v0.11 (`profile.creality`): the texts "probe
//   at X,Y is z=" and "Result is z=" with the probed height, the probe status
//   without name and last_probe_position, PROBE_ACCURACY's figures of the
//   probed height, the means and the retract heights computed as v0.11 does,
//   no HORIZONTAL_MOVE_Z, MANUAL_METHOD or METHOD=automatic-only check,
//   Z homing on the probe as a plain homing move (v0.14 homes Z by probing);
// - Creality's own changes: JSON error texts (key96, key98, key15), the
//   probe's z_offset in its status and kept by Z_OFFSET_APPLY_PROBE, and on
//   the K1 line probing handed to prtouch (its run_to_next between mesh
//   points, no lift) and Z_OFFSET_APPLY_PROBE recorded for a power-loss
//   resume; on the Nebula line the probed height less z_offset in the probe
//   message (with a Z_OFFSET_AUTO form), five more tries after a
//   communication timeout, and Z_OFFSET_APPLY_PROBE's z_offset at least 0.

use crate::gcode::GCmd;
use crate::manual_probe::Finalize;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::{mm64_to_pos, Pos};

const HINT_TIMEOUT: &str = "
If the probe did not move far enough to trigger, then
consider reducing the Z axis minimum position so the probe
can travel further (the Z minimum position can be negative).
";

/// manual_probe.ProbeResult: if the toolhead is commanded to (bed_x, bed_y) and descends, the
/// nozzle meets the bed at a toolhead Z of bed_z; the probe's test was made with the toolhead at
/// (test_x, test_y, test_z).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProbeResult {
    pub bed_x: f64,
    pub bed_y: f64,
    pub bed_z: f64,
    pub test_x: f64,
    pub test_y: f64,
    pub test_z: f64,
}

impl ProbeResult {
    /// manual_probe.create_probe_result(test_pos, offsets)
    pub fn new(test: [f64; 3], offsets: [f64; 3]) -> Self {
        ProbeResult {
            bed_x: test[0] + offsets[0],
            bed_y: test[1] + offsets[1],
            bed_z: test[2] - offsets[2],
            test_x: test[0],
            test_y: test[1],
            test_z: test[2],
        }
    }

    pub fn test(&self) -> [f64; 3] {
        [self.test_x, self.test_y, self.test_z]
    }

    fn fields(&self) -> [f64; 6] {
        [self.bed_x, self.bed_y, self.bed_z, self.test_x, self.test_y, self.test_z]
    }

    fn from_fields(f: [f64; 6]) -> Self {
        ProbeResult {
            bed_x: f[0],
            bed_y: f[1],
            bed_z: f[2],
            test_x: f[3],
            test_y: f[4],
            test_z: f[5],
        }
    }
}

/// calc_probe_z_average(positions, method). `v011`: Klipper v0.11's _calc_mean / _calc_median (a
/// mean of the probed positions divided by the count, the result's bed values from it), for the
/// Creality profiles.
pub fn calc_probe_z_average(positions: &[ProbeResult], method: &str, v011: Option<[f64; 3]>) -> ProbeResult {
    if method != "median" {
        let n = positions.len() as f64;
        if let Some(offsets) = v011 {
            let mut t = [0f64; 3];
            for (i, v) in t.iter_mut().enumerate() {
                *v = positions.iter().map(|p| p.test()[i]).sum::<f64>() / n;
            }
            return ProbeResult::new(t, offsets);
        }
        // Use mean average
        let inv_count = 1. / n;
        let mut f = [0f64; 6];
        for (i, v) in f.iter_mut().enumerate() {
            *v = positions.iter().map(|p| p.fields()[i]).sum::<f64>() * inv_count;
        }
        return ProbeResult::from_fields(f);
    }
    // Use median
    let mut z_sorted = positions.to_vec();
    z_sorted.sort_by(|a, b| a.bed_z.total_cmp(&b.bed_z));
    let middle = positions.len() / 2;
    if positions.len() & 1 == 1 {
        // odd number of samples
        return z_sorted[middle];
    }
    // even number of samples
    calc_probe_z_average(&z_sorted[middle - 1..middle + 1], "average", v011)
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum ProbeKind {
    /// [probe]: an endstop pin (ProbeEndstopWrapper)
    Endstop,
    /// [bltouch] (BLTouchProbe)
    BLTouch,
    /// the K1 line's [prtouch_v2]
    Prtouch,
}

#[derive(Clone, Copy, PartialEq)]
enum Multi {
    Off,
    First,
    On,
}

/// ProbeEndstopWrapper's own state ([probe]).
pub struct EndstopProbe {
    pub endstop: usize,
    stow_on_each_sample: bool,
    activate_gcode: usize,
    deactivate_gcode: usize,
    multi: Multi,
}

/// get_probe_params(gcmd)
#[derive(Clone, Debug)]
pub struct ProbeParams {
    pub probe_speed: f64,
    pub lift_speed: f64,
    pub samples: i64,
    pub sample_retract_dist: f64,
    pub samples_tolerance: f64,
    pub samples_tolerance_retries: i64,
    pub samples_result: String,
}

pub struct Probe {
    /// The config section (Klippy's config.get_name()).
    pub name: String,
    pub kind: ProbeKind,
    pub endstop_probe: Option<EndstopProbe>,
    // ProbeOffsetsHelper
    pub x_offset: f64,
    pub y_offset: f64,
    pub z_offset: f64,
    // ProbeParameterHelper
    pub speed: f64,
    pub lift_speed: f64,
    pub sample_count: i64,
    pub sample_retract_dist: f64,
    pub samples_result: String,
    pub samples_tolerance: f64,
    pub samples_retries: i64,
    /// lookup_minimum_z(): where a probing move heads
    pub z_min_position: f64,
    // SampleAveragingHelper: the session
    pub session: bool,
    pub results: Vec<ProbeResult>,
    // ProbeCommandHelper
    pub last_state: bool,
    pub last_z_result: f64,
    pub last_probe_position: [f64; 3],
    probe_calibrate_info: Option<(ProbeResult, [f64; 3])>,
    // Creality: Z_OFFSET_APPLY_PROBE's z_offset, kept for the status
    pub z_offset_calibrate: f64,
    pub z_offset_change_flag: bool,
}

impl Printer {
    /// [probe]: PrinterProbe(config) with a ProbeEndstopWrapper.
    pub fn load_probe_section(&mut self, sec: &str) -> PResult<()> {
        let stow_on_each_sample = self
            .cfg
            .get_bool(sec, "deactivate_on_each_sample", Some(true))?
            .unwrap_or(true);
        let act = self.cfg.get(sec, "activate_gcode").unwrap_or("").to_string();
        let activate_gcode = self.add_template(&format!("{sec}:activate_gcode"), &act)?;
        let deact = self.cfg.get(sec, "deactivate_gcode").unwrap_or("").to_string();
        let deactivate_gcode = self.add_template(&format!("{sec}:deactivate_gcode"), &deact)?;
        let pin = self.cfg.get_str(sec, "pin")?;
        let endstop = self.setup_endstop(&pin, "probe")?;
        self.load_probe(sec, ProbeKind::Endstop)?;
        self.pr_mut().endstop_probe = Some(EndstopProbe {
            endstop,
            stow_on_each_sample,
            activate_gcode,
            deactivate_gcode,
            multi: Multi::Off,
        });
        Ok(())
    }

    /// The probe object (ProbeOffsetsHelper, ProbeParameterHelper, ProbeCommandHelper), made by
    /// [probe], [bltouch] or the K1 line's [prtouch_v2].
    pub fn load_probe(&mut self, sec: &str, kind: ProbeKind) -> PResult<()> {
        let x_offset = self.cfg.get_f64(sec, "x_offset", Some(0.))?;
        let y_offset = self.cfg.get_f64(sec, "y_offset", Some(0.))?;
        let z_offset = self.cfg.get_f64(sec, "z_offset", None)?;
        let speed = self.cfg_float(sec, "speed", 5.0, None, Some(0.))?;
        let lift_speed = self.cfg_float(sec, "lift_speed", speed, None, Some(0.))?;
        let sample_count = self.cfg.get_i64(sec, "samples", Some(1))?;
        if sample_count < 1 {
            return Err(format!("Option 'samples' in section '{sec}' must have minimum of 1"));
        }
        let sample_retract_dist = self.cfg_float(sec, "sample_retract_dist", 2., None, Some(0.))?;
        let samples_result = match self.cfg.get(sec, "samples_result").unwrap_or("average") {
            v @ ("median" | "average") => v.to_string(),
            v => {
                return Err(format!(
                    "Choice '{v}' for option 'samples_result' in section '{sec}' is not a valid choice"
                ))
            }
        };
        let samples_tolerance = self.cfg_float(sec, "samples_tolerance", 0.100, Some(0.), None)?;
        let samples_retries = self.cfg.get_i64(sec, "samples_tolerance_retries", Some(0))?;
        if samples_retries < 0 {
            return Err(format!(
                "Option 'samples_tolerance_retries' in section '{sec}' must have minimum of 0"
            ));
        }
        // lookup_minimum_z()
        let z_min_position = if self.cfg.has_section("stepper_z") {
            self.cfg.get_f64("stepper_z", "position_min", Some(0.))?
        } else {
            self.cfg.get_f64("printer", "minimum_z_position", Some(0.))?
        };
        self.probe = Some(Probe {
            name: sec.to_string(),
            kind,
            endstop_probe: None,
            x_offset,
            y_offset,
            z_offset,
            speed,
            lift_speed,
            sample_count,
            sample_retract_dist,
            samples_result,
            samples_tolerance,
            samples_retries,
            z_min_position,
            session: false,
            results: Vec::new(),
            last_state: false,
            last_z_result: 0.,
            last_probe_position: [0.; 3],
            probe_calibrate_info: None,
            z_offset_calibrate: 0.,
            z_offset_change_flag: false,
        });
        self.load_manual_probe()?;
        self.register_command(
            "QUERY_PROBE",
            cmd_query_probe,
            false,
            Some("Return the status of the z-probe"),
        )?;
        self.register_command("PROBE", cmd_probe, false, Some("Probe Z-height at current XY position"))?;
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

    /// config.getfloat() with minval / above.
    fn cfg_float(&self, sec: &str, opt: &str, default: f64, minval: Option<f64>, above: Option<f64>) -> PResult<f64> {
        let v = self.cfg.get_f64(sec, opt, Some(default))?;
        if let Some(m) = minval {
            if v < m {
                return Err(format!("Option '{opt}' in section '{sec}' must have minimum of {m:?}"));
            }
        }
        if let Some(a) = above {
            if v <= a {
                return Err(format!("Option '{opt}' in section '{sec}' must be above {a:?}"));
            }
        }
        Ok(v)
    }

    fn pr(&self) -> &Probe {
        self.probe.as_ref().expect("probe")
    }

    fn pr_mut(&mut self) -> &mut Probe {
        self.probe.as_mut().expect("probe")
    }

    /// The probe's endstop, for a probe that has one ([probe], [bltouch]).
    pub fn probe_endstop(&self) -> Option<(usize, f64)> {
        let p = self.probe.as_ref()?;
        let e = match p.kind {
            ProbeKind::Endstop => p.endstop_probe.as_ref()?.endstop,
            ProbeKind::BLTouch => self.bltouch.as_ref()?.endstop,
            ProbeKind::Prtouch => return None,
        };
        Some((e, p.z_offset))
    }

    /// LookupZSteppers (klippy:mcu_identify): the Z steppers stop on the probe's trigger.
    pub fn probe_add_z_steppers(&mut self) {
        let Some((e, _)) = self.probe_endstop() else { return };
        let steppers = self.rails.get(2).map(|r| r.steppers.clone()).unwrap_or_default();
        for s in steppers {
            let mcu = self.steppers[s].mcu;
            let Some(&ti) = self.endstops[e].trsyncs.iter().find(|&&t| self.trsyncs[t].mcu == mcu) else {
                continue;
            };
            if !self.trsyncs[ti].steppers.contains(&s) {
                self.trsyncs[ti].steppers.push(s);
            }
        }
    }

    /// get_probe_params(gcmd)
    pub fn probe_get_params(&self, g: Option<&GCmd>) -> PResult<ProbeParams> {
        let pr = self.pr();
        let mut r = ProbeParams {
            probe_speed: pr.speed,
            lift_speed: pr.lift_speed,
            samples: pr.sample_count,
            sample_retract_dist: pr.sample_retract_dist,
            samples_tolerance: pr.samples_tolerance,
            samples_tolerance_retries: pr.samples_retries,
            samples_result: pr.samples_result.clone(),
        };
        let Some(g) = g else { return Ok(r) };
        r.probe_speed = g.get_float_lim(self, "PROBE_SPEED", Some(r.probe_speed), None, None, Some(0.), None)?;
        r.lift_speed = g.get_float_lim(self, "LIFT_SPEED", Some(r.lift_speed), None, None, Some(0.), None)?;
        r.samples = g.get_int_lim(self, "SAMPLES", Some(r.samples), Some(1), None)?;
        r.sample_retract_dist = g.get_float_lim(
            self,
            "SAMPLE_RETRACT_DIST",
            Some(r.sample_retract_dist),
            None,
            None,
            Some(0.),
            None,
        )?;
        r.samples_tolerance = g.get_float_lim(
            self,
            "SAMPLES_TOLERANCE",
            Some(r.samples_tolerance),
            Some(0.),
            None,
            None,
            None,
        )?;
        r.samples_tolerance_retries = g.get_int_lim(
            self,
            "SAMPLES_TOLERANCE_RETRIES",
            Some(r.samples_tolerance_retries),
            Some(0),
            None,
        )?;
        r.samples_result = g.get(self, "SAMPLES_RESULT", Some(&r.samples_result))?;
        Ok(r)
    }

    /// get_offsets()
    pub fn probe_get_offsets(&self) -> [f64; 3] {
        let p = self.pr();
        [p.x_offset, p.y_offset, p.z_offset]
    }

    /// The offsets for v0.11's arithmetic (the Creality profiles), None for mainline's.
    fn v011_offsets(&self) -> Option<[f64; 3]> {
        self.profile.creality.then(|| self.probe_get_offsets())
    }

    // ---- the probe's own session (the mcu_probe's start/end_probe_session)

    /// The device's session start: several probes follow (multi_probe_begin in Klipper v0.11).
    pub fn probe_multi_probe_begin(&mut self) -> PResult<()> {
        match self.pr().kind {
            ProbeKind::Prtouch => self.prtouch_multi_probe_begin()?,
            ProbeKind::BLTouch => self.bltouch_multi_probe_begin(),
            ProbeKind::Endstop => {
                let ep = self.pr_mut().endstop_probe.as_mut().expect("endstop probe");
                if !ep.stow_on_each_sample {
                    ep.multi = Multi::First;
                }
            }
        }
        Ok(())
    }

    /// The device's session end (multi_probe_end in Klipper v0.11).
    pub fn probe_multi_probe_end(&mut self) -> PResult<()> {
        match self.pr().kind {
            ProbeKind::Prtouch => self.prtouch_multi_probe_end(),
            ProbeKind::BLTouch => self.bltouch_multi_probe_end(),
            ProbeKind::Endstop => {
                let stow = self.pr().endstop_probe.as_ref().expect("endstop probe").stow_on_each_sample;
                if !stow {
                    self.endstop_probe_raise()?;
                    self.pr_mut().endstop_probe.as_mut().unwrap().multi = Multi::Off;
                }
                Ok(())
            }
        }
    }

    /// ProbeEndstopWrapper._raise_probe(): the deactivate_gcode script, which may not move the toolhead.
    fn endstop_probe_raise(&mut self) -> PResult<()> {
        let t = self.pr().endstop_probe.as_ref().unwrap().deactivate_gcode;
        self.endstop_probe_script(t, "deactivate_gcode")
    }

    /// ProbeEndstopWrapper._lower_probe()
    fn endstop_probe_lower(&mut self) -> PResult<()> {
        let t = self.pr().endstop_probe.as_ref().unwrap().activate_gcode;
        self.endstop_probe_script(t, "activate_gcode")
    }

    fn endstop_probe_script(&mut self, t: usize, what: &str) -> PResult<()> {
        let start_pos = self.th.commanded_pos;
        let script = self.render_template_simple(t)?;
        self.run_script(&script)?;
        if self.th.commanded_pos[..3] != start_pos[..3] {
            return Err(format!("Toolhead moved during probe {what} script"));
        }
        Ok(())
    }

    // ---- SampleAveragingHelper

    /// gcode:command_error: the session ends, errors only logged.
    pub fn probe_handle_command_error(&mut self) {
        if self.probe.as_ref().is_some_and(|p| p.session) {
            if let Err(e) = self.probe_end_session() {
                crate::klog!("Multi-probe end: {e}");
            }
        }
    }

    /// start_probe_session(gcmd)
    pub fn probe_start_session(&mut self) -> PResult<()> {
        if self.pr().session {
            return Err("Internal probe error - start/end probe session mismatch".into());
        }
        self.probe_multi_probe_begin()?;
        let p = self.pr_mut();
        p.session = true;
        p.results.clear();
        Ok(())
    }

    /// end_probe_session()
    pub fn probe_end_session(&mut self) -> PResult<()> {
        if !self.pr().session {
            return Err("Internal probe error - start/end probe session mismatch".into());
        }
        let p = self.pr_mut();
        p.results.clear();
        p.session = false;
        self.probe_multi_probe_end()
    }

    /// pull_probed_results()
    pub fn probe_pull_results(&mut self) -> Vec<ProbeResult> {
        std::mem::take(&mut self.pr_mut().results)
    }

    /// The device's run_probe(): one descent until the probe triggers; the toolhead's position
    /// at the trigger.
    fn probe_descend(&mut self, g: &GCmd) -> PResult<[f64; 3]> {
        match self.pr().kind {
            // the K1 line: probe.mcu_probe.run_G29_Z()
            ProbeKind::Prtouch => self.prtouch_run_g29_z().map_err(|e| {
                if self.shutdown.is_some() {
                    self.cx_raw(
                        r#"{"code": "key5", "msg": "Probing failed due to printer shutdown"}"#.into(),
                        "Probing failed due to printer shutdown".into(),
                    )
                } else {
                    e
                }
            }),
            // BLTouchProbe: its pin goes down and up around the move (homing_move's hooks)
            ProbeKind::BLTouch => self.descend_until_trigger(g, true),
            ProbeKind::Endstop => {
                // ProbeEndstopWrapper.run_probe(): _probe_prepare, descend, _probe_finish
                let m = self.pr().endstop_probe.as_ref().unwrap().multi;
                if m == Multi::Off || m == Multi::First {
                    self.endstop_probe_lower()?;
                    if m == Multi::First {
                        self.pr_mut().endstop_probe.as_mut().unwrap().multi = Multi::On;
                    }
                }
                let r = self.descend_until_trigger(g, false);
                if self.pr().endstop_probe.as_ref().unwrap().multi == Multi::Off {
                    let f = self.endstop_probe_raise();
                    if r.is_ok() {
                        f?;
                    }
                }
                r
            }
        }
    }

    /// DescendToEndstopHelper.descend_until_trigger(gcmd)
    fn descend_until_trigger(&mut self, g: &GCmd, always_check_movement: bool) -> PResult<[f64; 3]> {
        let (e, _) = self.probe_endstop().expect("probe endstop");
        let mut pos = self.th.commanded_pos;
        pos[2] = mm64_to_pos(self.pr().z_min_position);
        let speed = self.probe_get_params(Some(g))?.probe_speed;
        // homing.check_probe_first_home(gcmd); Klipper v0.11 checks every probing move
        let first_home = g.command == "G28" && g.get_raw("HOME_ATTEMPT_NUM") == Some("1");
        let check_movement = always_check_movement || !first_home || self.profile.creality;
        self.probing_move(e, pos, speed, check_movement)
    }

    /// SampleAveragingHelper._probe(gcmd). `z_offset_auto`: the Nebula line's message form for
    /// Z_OFFSET_AUTO (its first try only, as stock).
    fn probe_once(&mut self, g: &GCmd, z_offset_auto: bool) -> PResult<ProbeResult> {
        if self.th.limits[2].0 > self.th.limits[2].1 {
            return Err(self.cx_raw(
                r#"{"code":"key96", "msg": "Must home before probe", "values": []}"#.into(),
                "Must home before probe".into(),
            ));
        }
        let test = match self.probe_descend(g) {
            Ok(p) => p,
            Err(mut reason) => {
                if reason.contains("Timeout during endstop homing") {
                    reason += HINT_TIMEOUT;
                }
                return Err(reason);
            }
        };
        let epos = ProbeResult::new(test, self.probe_get_offsets());
        // Report results
        if self.profile.creality {
            // Klipper v0.11's text with the probed height; the Nebula line's less z_offset
            let z = if self.profile.nebula {
                test[2] - self.pr().z_offset
            } else {
                test[2]
            };
            let head = if z_offset_auto && self.profile.nebula {
                "Z_OFFSET_AUTO probe at"
            } else {
                "probe at"
            };
            self.respond_info(&format!("{head} {:.3},{:.3} is z={z:.6}", test[0], test[1]), true);
        } else if g.command != "G28" {
            self.respond_info(
                &format!(
                    "probe: at {:.3},{:.3} bed will contact at z={:.6}",
                    epos.bed_x, epos.bed_y, epos.bed_z
                ),
                true,
            );
        }
        Ok(epos)
    }

    /// SampleAveragingHelper.run_probe(gcmd): `samples` overrides SAMPLES (PROBE_ACCURACY's
    /// SAMPLES=1 command).
    pub fn probe_session_run(&mut self, g: &GCmd, samples: Option<i64>) -> PResult<()> {
        if !self.pr().session {
            return Err("Internal probe error - start/end probe session mismatch".into());
        }
        let mut params = self.probe_get_params(Some(g))?;
        if let Some(n) = samples {
            params.samples = n;
        }
        let probexy = [pos_mm(self.th.commanded_pos[0]), pos_mm(self.th.commanded_pos[1])];
        let v011 = self.v011_offsets();
        let z_offset_auto = g.commandline.starts_with("Z_OFFSET_AUTO");
        let mut retries = 0;
        let mut positions: Vec<ProbeResult> = Vec::new();
        while (positions.len() as i64) < params.samples {
            // Probe position
            let pos = match self.probe_once(g, z_offset_auto) {
                Ok(p) => p,
                // creality-nebula: up to five more tries after a communication timeout
                Err(reason) if self.profile.nebula => {
                    crate::klog!("{reason}");
                    let mut got = None;
                    if reason.contains("Communication timeout during homing") {
                        for _ in 0..5 {
                            self.manual_move(
                                [Some(probexy[0]), Some(probexy[1]), Some(2. + params.sample_retract_dist)],
                                params.lift_speed,
                            )?;
                            self.pause(5 * mkl_time::HOST_HZ);
                            match self.probe_once(g, false) {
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
            // Check samples tolerance (v0.11: of the probed heights)
            let z = |p: &ProbeResult| if v011.is_some() { p.test_z } else { p.bed_z };
            let zmax = positions.iter().map(z).fold(f64::MIN, f64::max);
            let zmin = positions.iter().map(z).fold(f64::MAX, f64::min);
            if zmax - zmin > params.samples_tolerance {
                if retries >= params.samples_tolerance_retries {
                    return Err("Probe samples exceed samples_tolerance".into());
                }
                self.respond_info("Probe samples exceed tolerance. Retrying...", true);
                retries += 1;
                positions.clear();
            }
            // Retract (v0.11: from the probed height; the K1's prtouch may have lifted since)
            if (positions.len() as i64) < params.samples {
                let cur_z = if v011.is_some() {
                    pos.test_z
                } else {
                    pos_mm(self.th.commanded_pos[2])
                };
                self.manual_move(
                    [Some(probexy[0]), Some(probexy[1]), Some(cur_z + params.sample_retract_dist)],
                    params.lift_speed,
                )?;
            }
        }
        // Calculate result
        let epos = calc_probe_z_average(&positions, &params.samples_result, v011);
        self.pr_mut().results.push(epos);
        Ok(())
    }

    /// run_single_probe(probe, gcmd). Inside a running session (Klipper v0.11's run_probe with a
    /// multi-probe already begun) it probes within that session.
    pub fn run_single_probe(&mut self, g: &GCmd) -> PResult<ProbeResult> {
        if self.pr().session {
            self.probe_session_run(g, None)?;
            return Ok(self.probe_pull_results()[0]);
        }
        self.probe_start_session()?;
        self.probe_session_run(g, None)?;
        let pos = self.probe_pull_results()[0];
        self.probe_end_session()?;
        Ok(pos)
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

    /// The `probe` status: mainline's; Klipper v0.11's fields and Creality's z_offset on the
    /// Creality profiles.
    pub fn probe_status(&self) -> Option<mkl_jinja::Value> {
        use mkl_jinja::Value;
        let p = self.probe.as_ref()?;
        if self.profile.creality {
            return Some(Value::dict(vec![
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
            ]));
        }
        let lp = p.last_probe_position;
        Some(Value::dict(vec![
            ("name", Value::from(p.name.as_str())),
            ("last_query", Value::Bool(p.last_state)),
            ("last_probe_position", crate::status::coord([lp[0], lp[1], lp[2], 0.])),
            ("last_z_result", Value::Float(p.last_z_result)),
        ]))
    }

    /// Homing._do_home_z_via_probe(): mainline v0.14 homes Z on probe:z_virtual_endstop by probing
    /// (the Creality profiles home on it as on an endstop, as Klipper v0.11 does).
    pub fn home_z_via_probe(&mut self, rail: usize, forcepos: [Option<Pos>; 4], movepos: [Option<Pos>; 4]) -> PResult<()> {
        if movepos[0].is_some() || movepos[1].is_some() {
            return Err("Can only home Z with probe:z_virtual_endstop".into());
        }
        let (speed, retract_dist, retract_speed, second_speed) = {
            let r = &self.rails[rail];
            (
                r.homing_speed,
                r.homing_retract_dist,
                r.homing_retract_speed,
                r.second_homing_speed,
            )
        };
        // Create probe session
        self.probe_start_session()?;
        // Alter kinematics class to think printer is at forcepos
        let homing_axes: Vec<usize> = (0..3).filter(|&a| forcepos[a].is_some()).collect();
        let startpos = self.fill_coord(forcepos);
        self.set_position(startpos, &homing_axes);
        // Perform first home
        self.probing_home(1, speed)?;
        // Perform second home
        if retract_dist != 0. {
            // _retract_move()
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
            // Home again
            self.probing_home(2, second_speed)?;
        }
        self.probe_end_session()
    }

    /// Homing._probing_home(): one probe, then the toolhead's Z less the bed's contact height.
    fn probing_home(&mut self, attempt_num: u32, probe_speed: f64) -> PResult<()> {
        // _create_probe_gcmd()
        let g = GCmd {
            command: "G28".into(),
            commandline: String::new(),
            params: vec![
                ("HOME_ATTEMPT_NUM".into(), attempt_num.to_string()),
                ("SAMPLES".into(), "1".into()),
                ("PROBE_SPEED".into(), mkl_jinja::pyfmt::float_repr(probe_speed)),
            ],
            arg: 0,
        };
        self.probe_session_run(&g, None)?;
        let ppos = self.probe_pull_results()[0];
        // Update toolhead position
        let mut curpos = self.th.commanded_pos;
        curpos[2] -= mm64_to_pos(ppos.bed_z);
        self.set_position(curpos, &[]);
        Ok(())
    }
}

/// QUERY_PROBE
fn cmd_query_probe(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let pt = p.get_last_move_time();
    let res = match p.pr().kind {
        ProbeKind::Prtouch => p.prtouch_query_endstop(pt)?,
        ProbeKind::BLTouch | ProbeKind::Endstop => {
            let (e, _) = p.probe_endstop().expect("probe endstop");
            p.endstop_query(e, pt)?
        }
    };
    p.pr_mut().last_state = res;
    p.respond_info(&format!("probe: {}", if res { "TRIGGERED" } else { "open" }), true);
    Ok(())
}

/// PROBE
fn cmd_probe(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let pos = p.run_single_probe(g)?;
    if p.profile.creality {
        // Klipper v0.11
        p.respond_info(&format!("Result is z={:.6}", pos.test_z), true);
        p.pr_mut().last_z_result = pos.test_z;
        return Ok(());
    }
    p.respond_info(
        &format!(
            "Result: at {:.3},{:.3} estimate contact at z={:.6}",
            pos.bed_x, pos.bed_y, pos.bed_z
        ),
        true,
    );
    let z_offset = p.pr().z_offset;
    let pr = p.pr_mut();
    pr.last_probe_position = [pos.bed_x, pos.bed_y, pos.bed_z];
    pr.last_z_result = pos.bed_z + z_offset; // Deprecated
    Ok(())
}

/// PROBE_CALIBRATE: a probe, then the nozzle over the point and the manual helper.
fn cmd_probe_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.verify_no_manual_probe()?;
    let params = p.probe_get_params(Some(g))?;
    // Perform initial probe
    let ppos = p.run_single_probe(g)?;
    // Move away from the bed (Klipper v0.11: from the probed position; the K1's prtouch may
    // have lifted since)
    let mut curpos = if p.profile.creality {
        ppos.test()
    } else {
        let c = p.th.commanded_pos;
        [pos_mm(c[0]), pos_mm(c[1]), pos_mm(c[2])]
    };
    curpos[2] += 5.;
    p.manual_move([Some(curpos[0]), Some(curpos[1]), Some(curpos[2])], params.lift_speed)?;
    // Move the nozzle over the probe point
    curpos[0] = ppos.bed_x;
    curpos[1] = ppos.bed_y;
    p.manual_move([Some(curpos[0]), Some(curpos[1]), Some(curpos[2])], params.probe_speed)?;
    // Start manual probe
    let offsets = p.probe_get_offsets();
    p.pr_mut().probe_calibrate_info = Some((ppos, offsets));
    p.manual_probe_start(g, Finalize::ProbeCalibrate)
}

impl Printer {
    /// probe_calibrate_finalize(mpresult)
    pub fn probe_calibrate_finalize(&mut self, mpresult: Option<ProbeResult>) {
        let Some(mp) = mpresult else { return };
        let Some((ppos, offsets)) = self.pr().probe_calibrate_info else {
            return;
        };
        let z_offset = if self.profile.creality {
            // Klipper v0.11: the probed height less the accepted one
            ppos.test_z - mp.bed_z
        } else {
            offsets[2] - mp.bed_z + ppos.bed_z
        };
        let name = self.pr().name.clone();
        self.respond_info(
            &format!("{name}: z_offset: {z_offset:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
            true,
        );
        self.configfile_set(&name, "z_offset", &format!("{z_offset:.3}"));
    }
}

/// PROBE_ACCURACY
fn cmd_probe_accuracy(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let params = p.probe_get_params(Some(g))?;
    let sample_count = g.get_int_lim(p, "SAMPLES", Some(10), Some(1), None)?;
    let c = p.th.commanded_pos;
    let start_pos = [pos_mm(c[0]), pos_mm(c[1]), pos_mm(c[2])];
    p.respond_info(
        &format!(
            "PROBE_ACCURACY at X:{:.3} Y:{:.3} Z:{:.3} (samples={} retract={:.3} speed={:.1} lift_speed={:.1})\n",
            start_pos[0],
            start_pos[1],
            start_pos[2],
            sample_count,
            params.sample_retract_dist,
            params.probe_speed,
            params.lift_speed
        ),
        true,
    );
    // Probe bed sample_count times, one sample each (the SAMPLES=1 command)
    let v011 = p.profile.creality;
    p.probe_start_session()?;
    let mut probe_num = 0;
    let mut positions = Vec::new();
    while probe_num < sample_count {
        // Probe position
        p.probe_session_run(g, Some(1))?;
        probe_num += 1;
        // Retract (Klipper v0.11: from the probed height, X and Y untouched)
        if v011 {
            let pos = *p.pr().results.last().unwrap();
            positions.push(pos);
            p.manual_move([None, None, Some(pos.test_z + params.sample_retract_dist)], params.lift_speed)?;
        } else {
            let lift_z = pos_mm(p.th.commanded_pos[2]) + params.sample_retract_dist;
            p.manual_move([Some(start_pos[0]), Some(start_pos[1]), Some(lift_z)], params.lift_speed)?;
        }
    }
    if !v011 {
        positions = p.probe_pull_results();
    }
    p.probe_end_session()?;
    // Calculate maximum, minimum and average values (v0.11: of the probed heights)
    let z: Vec<f64> = positions.iter().map(|q| if v011 { q.test_z } else { q.bed_z }).collect();
    let max = z.iter().copied().fold(f64::MIN, f64::max);
    let min = z.iter().copied().fold(f64::MAX, f64::min);
    let off = p.v011_offsets();
    let pick = |r: ProbeResult| if v011 { r.test_z } else { r.bed_z };
    let avg = pick(calc_probe_z_average(&positions, "average", off));
    let median = pick(calc_probe_z_average(&positions, "median", off));
    // calculate the standard deviation
    let mut dev = 0.;
    for v in &z {
        dev += (v - avg).powf(2.);
    }
    let sigma = (dev / z.len() as f64).powf(0.5);
    p.respond_info(
        &format!(
            "probe accuracy results: maximum {max:.6}, minimum {min:.6}, range {:.6}, average {avg:.6}, median {median:.6}, standard deviation {sigma:.6}",
            max - min
        ),
        true,
    );
    Ok(())
}

/// Z_OFFSET_APPLY_PROBE: the probe's z_offset less the G-code Z offset, staged for SAVE_CONFIG.
fn cmd_z_offset_apply_probe(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let offset = pos_mm(p.gm.homing_position[2]);
    // creality-k1 (Klipper v0.11): no such check
    if offset == 0. && (!p.profile.creality || p.profile.nebula) {
        p.respond_info("Nothing to do: Z Offset is 0", true);
        return Ok(());
    }
    let mut new = p.pr().z_offset - offset;
    // creality-nebula: at least 0
    if p.profile.nebula && new < 0. {
        new = 0.;
    }
    let name = p.pr().name.clone();
    p.respond_info(
        &format!("{name}: z_offset: {new:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
        true,
    );
    p.configfile_set(&name, "z_offset", &format!("{new:.3}"));
    if p.profile.creality {
        // Creality: the status's z_offset follows
        let pr = p.pr_mut();
        pr.z_offset_calibrate = new;
        pr.z_offset_change_flag = true;
        // creality-k1: record_gcode_offset_when_printing(), kept for a power-loss resume
        if !p.profile.nebula && p.is_printing() {
            p.print_file_name_set("SET_GCODE_OFFSET", serde_json::json!(new));
        }
    }
    Ok(())
}

// ---- ProbePointsHelper: probes a series of points and reports the position at each.

/// The owner's ProbePointsHelper, borrowed for a moment (nothing is held across a wait).
pub type PointsAccess = fn(&mut Printer) -> &mut ProbePointsHelper;
/// finalize_callback(results): Ok(true) asks for a retry ("retry" in Klippy).
pub type PointsFinalize = fn(&mut Printer, Vec<ProbeResult>) -> PResult<bool>;

pub struct ProbePointsHelper {
    /// config.get_name()
    pub name: String,
    pub finalize_callback: PointsFinalize,
    pub probe_points: Vec<[f64; 2]>,
    pub default_horizontal_move_z: f64,
    pub horizontal_move_z: f64,
    pub speed: f64,
    pub use_offsets: bool,
    // Internal probing state
    pub lift_speed: f64,
    pub probe_offsets: [f64; 3],
    pub manual_results: Vec<ProbeResult>,
    /// creality-k1: travel between points through prtouch's run_to_next, no lift
    pub prtouch_travel: bool,
}

/// minimum_points()'s check (key98 on the Creality profiles).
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
            default_horizontal_move_z: 5.,
            horizontal_move_z: 5.,
            speed: 50.,
            use_offsets: false,
            lift_speed: 50.,
            probe_offsets: [0.; 3],
            manual_results: Vec::new(),
            prtouch_travel: false,
        }
    }

    /// ProbePointsHelper(config, finalize_callback, default_points). `handover`: the K1 line's
    /// travel through prtouch (Printer::prtouch_handover()).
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
        let def_move_z = cfg.get_f64(sec, "horizontal_move_z", Some(5.))?;
        let speed = crate::bed_mesh::cfg_float(cfg, sec, "speed", Some(50.), None, None, Some(0.))?;
        Ok(ProbePointsHelper {
            name: sec.to_string(),
            finalize_callback: finalize,
            probe_points,
            default_horizontal_move_z: def_move_z,
            horizontal_move_z: def_move_z,
            speed,
            use_offsets: false,
            lift_speed: speed,
            probe_offsets: [0.; 3],
            manual_results: Vec::new(),
            prtouch_travel: handover,
        })
    }

    /// minimum_points(n): a config error (key98 on the Creality profiles) with fewer points.
    pub fn minimum_points(&self, p: &Printer, n: usize) -> PResult<()> {
        need_points(p, self.probe_points.len(), n, &self.name)
    }

    pub fn use_xy_offsets(&mut self, use_offsets: bool) {
        self.use_offsets = use_offsets;
    }

    #[allow(dead_code)] // for modules that move the probe themselves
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

    /// _raise_tool(is_first) (creality-k1 with prtouch: no lift)
    fn pph_raise_tool(&mut self, h: PointsAccess, is_first: bool) -> PResult<()> {
        let (speed, hmz, prtouch) = {
            let x = h(self);
            // Use full speed to first probe position
            let speed = if is_first { x.speed } else { x.lift_speed };
            (speed, x.horizontal_move_z, x.prtouch_travel)
        };
        if prtouch {
            return Ok(());
        }
        self.manual_move([None, None, Some(hmz)], speed)
    }

    /// _invoke_callback(results): true when done.
    fn pph_invoke_callback(&mut self, h: PointsAccess, results: Vec<ProbeResult>) -> PResult<bool> {
        // Flush lookahead queue
        self.get_last_move_time();
        // Invoke callback
        let finalize = h(self).finalize_callback;
        Ok(!finalize(self, results)?)
    }

    /// _move_next(probe_num): to the next XY probe point (creality-k1 with prtouch: prtouch's
    /// run_to_next).
    fn pph_move_next(&mut self, h: PointsAccess, probe_num: usize) -> PResult<()> {
        let (mut nextpos, use_offsets, offsets, speed, prtouch) = {
            let x = h(self);
            let n = *x
                .probe_points
                .get(probe_num)
                .ok_or_else(|| "list index out of range".to_string())?;
            (n, x.use_offsets, x.probe_offsets, x.speed, x.prtouch_travel)
        };
        if use_offsets {
            nextpos[0] -= offsets[0];
            nextpos[1] -= offsets[1];
        }
        if prtouch {
            // probe.mcu_probe.run_to_next(nextpos)
            return self.prtouch_run_to_next(nextpos);
        }
        self.manual_move([Some(nextpos[0]), Some(nextpos[1]), None], speed)
    }

    /// start_probe(gcmd)
    pub fn pph_start_probe(&mut self, h: PointsAccess, g: &GCmd) -> PResult<()> {
        self.verify_no_manual_probe()?;
        // Lookup objects
        let method = g.get(self, "METHOD", Some("automatic"))?.to_lowercase();
        let def_move_z = h(self).default_horizontal_move_z;
        // HORIZONTAL_MOVE_Z: mainline's (not in Klipper v0.11)
        let hmz = if self.profile.creality {
            def_move_z
        } else {
            g.get_float(self, "HORIZONTAL_MOVE_Z", Some(def_move_z))?
        };
        h(self).horizontal_move_z = hmz;
        // Klipper v0.11 probes by hand for any METHOD but automatic; mainline for METHOD=manual
        let manual = if self.profile.creality {
            method != "automatic"
        } else {
            method == "manual"
        };
        if self.probe.is_none() || manual {
            // Manual probe
            let x = h(self);
            x.lift_speed = x.speed;
            x.probe_offsets = [0.; 3];
            x.manual_results.clear();
            return self.pph_manual_probe_start(h);
        }
        // Perform automatic probing
        let lift_speed = self.probe_get_params(Some(g))?.lift_speed;
        let offsets = self.probe_get_offsets();
        {
            let x = h(self);
            x.lift_speed = lift_speed;
            x.probe_offsets = offsets;
        }
        if hmz < offsets[2] {
            return Err(self.cx_raw(
                r#"{"code": "key15", "msg": "horizontal_move_z can't be less than probe's z_offset"}"#.into(),
                "horizontal_move_z can't be less than probe's z_offset".into(),
            ));
        }
        self.probe_start_session()?;
        let mut probe_num = 0;
        loop {
            self.pph_raise_tool(h, probe_num == 0)?;
            if probe_num >= h(self).probe_points.len() {
                let results = self.probe_pull_results();
                let done = self.pph_invoke_callback(h, results)?;
                if done {
                    break;
                }
                // Caller wants a "retry" - restart probing
                probe_num = 0;
            }
            self.pph_move_next(h, probe_num)?;
            self.probe_session_run(g, None)?;
            probe_num += 1;
        }
        self.probe_end_session()
    }

    /// _manual_probe_start()
    pub fn pph_manual_probe_start(&mut self, h: PointsAccess) -> PResult<()> {
        let first = h(self).manual_results.is_empty();
        self.pph_raise_tool(h, first)?;
        if h(self).manual_results.len() >= h(self).probe_points.len() {
            let results = h(self).manual_results.clone();
            let done = self.pph_invoke_callback(h, results)?;
            if done {
                return Ok(());
            }
            // Caller wants a "retry" - clear results and restart probing
            h(self).manual_results.clear();
        }
        let n = h(self).manual_results.len();
        self.pph_move_next(h, n)?;
        let g = GCmd {
            command: String::new(),
            commandline: String::new(),
            params: Vec::new(),
            arg: 0,
        };
        self.manual_probe_start(&g, Finalize::Points(h))
    }

    /// _manual_probe_finalize(mpresult)
    pub fn pph_manual_probe_finalize(&mut self, h: PointsAccess, mpresult: Option<ProbeResult>) -> PResult<()> {
        let Some(mp) = mpresult else { return Ok(()) };
        h(self).manual_results.push(mp);
        self.pph_manual_probe_start(h)
    }
}
