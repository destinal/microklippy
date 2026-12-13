// [phase_correction]: step-timing phase correction of the X/Y motors.
//
// A stepper motor does not follow the commanded microstep angle exactly: the
// rotor runs a little ahead or behind, repeating every electrical cycle (four
// full steps). The error shakes the toolhead at whole multiples of that
// cycle's frequency. This module measures it with the accelerometer, one motor
// at a time at constant speeds, and cancels it by shifting when each STEP pulse
// lands (mkl-motion's phase.rs); the drivers keep their own sine tables.
//
// A port of klipper-phase-correction by tetsu97
// (https://github.com/tetsu97/klipper-phase-correction, v0.16.0, GPLv3): its
// correction model and profile format (profile.json, tables per motor,
// direction and harmonic over speed, magnitudes in rad of electrical angle), its
// electrical angle reference (the driver's MSCNT through Klipper's TMC phase
// tracking), its fades, its compression tolerance (2 us) and its calibration by
// influence coefficients (a base run and three probes per speed and direction,
// a least-squares fit of each harmonic, refined while it measurably helps). The
// plugin follows Prusa's phase stepping (Prusa-Firmware-Buddy, GPLv3).
// Klipper's TMC phase tracking (tmc.py, _handle_sync_mcu_pos) is Kevin
// O'Connor's (GPLv3).
//
// Left out of this port: motor groups (AWD), IDEX, joint and split calibration,
// merging speeds into a calibration, the link guard, the MSLUT calibration, the
// trim, the reports' graphs and the web panel.

use crate::gcode::GCmd;
use crate::klog;
use crate::msgs::ToMotion;
use crate::printer::{PResult, Printer};
use mkl_motion::phase::{PhaseFilter, Table};
use mkl_motion::trapq::mm64_to_pos;
use mkl_time::{ms, HOST_HZ};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// Electrical-frequency defaults (Hz), converted with each motor's electrical period: no shift
/// below F_MIN, full from F_FULL, the direction tables blended over +-F_BAND (the plugin's).
const F_MIN: f64 = 0.625;
const F_FULL: f64 = 3.0;
const F_BAND: f64 = 3.0;
/// The largest correction per harmonic (rad); others CAP_OTHER (the plugin's models.CAP).
fn cap(h: u8) -> f64 {
    match h {
        1 | 2 | 4 => 0.06,
        3 => 0.03,
        5 | 6 => 0.02,
        8 => 0.015,
        _ => 0.02,
    }
}
/// sum of the magnitudes (rad): 25 um at a 0.8 mm period (MAX_TOTAL_MAG)
const MAX_TOTAL_MAG: f64 = 0.195;
/// Probe size (rad), the SNR a harmonic needs to be corrected, the noise orders.
const PROBE_MAG: f64 = 0.010;
const SNR_MIN: f64 = 3.0;
const NOISE_ORDERS: [f64; 5] = [1.5, 2.5, 3.5, 5.5, 7.5];
/// Refine while the residual is above both (um, share of the uncorrected), at most REFINE_MAX.
const REFINE_MIN_UM: f64 = 0.05;
const REFINE_MIN_FRAC: f64 = 0.03;
const REFINE_MAX: usize = 2;
/// Cruise wanted (s) and its limits; the accelerometer band (Hz).
const CRUISE_S: f64 = 1.0;
const MIN_PERIODS: f64 = 30.0;
const CRUISE_MAX_MM: f64 = 300.0;
const FMAX: f64 = 1200.0;
/// The verification's "all vibration" band (the plugin's BAND_HZ) and its spectra's log bins (SPEC_EDGES:
/// 101 edges from 15 to 1500 Hz); the Hann window's noise bandwidth in bins.
const BAND_LO: f64 = 20.0;
const FMAX_BAND: f64 = 1400.0;
const SPEC_LO: f64 = 15.0;
const SPEC_HI: f64 = 1500.0;
const HANN_ENBW: f64 = 1.5;
/// The default speeds: electrical 12.5..350 Hz, 14 points (10..280 mm/s at a 0.8 mm period).
const DEFAULT_SPEEDS_HZ: [f64; 14] = [
    12.5, 18.125, 25., 37.5, 50., 65., 80., 100., 125., 150., 187.5, 225., 275., 350.,
];
/// 12.5 to 350 Hz evenly on a log axis (the plugin's VER_FE: 12.5 * 28^(i/9), rounded to 0.01)
const VERIFY_SPEEDS_HZ: [f64; 10] = [12.5, 18.1, 26.21, 37.96, 54.97, 79.6, 115.26, 166.91, 241.7, 350.];

/// A complex number (the lock-in's response, a correction as magnitude and phase).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct C {
    pub re: f64,
    pub im: f64,
}

impl C {
    pub fn new(re: f64, im: f64) -> C {
        C { re, im }
    }
    pub fn polar(mag: f64, pha: f64) -> C {
        C::new(mag * pha.cos(), mag * pha.sin())
    }
    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
    pub fn arg(self) -> f64 {
        self.im.atan2(self.re)
    }
    fn conj(self) -> C {
        C::new(self.re, -self.im)
    }
    fn add(self, o: C) -> C {
        C::new(self.re + o.re, self.im + o.im)
    }
    fn sub(self, o: C) -> C {
        C::new(self.re - o.re, self.im - o.im)
    }
    fn mul(self, o: C) -> C {
        C::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
    fn scale(self, k: f64) -> C {
        C::new(self.re * k, self.im * k)
    }
    fn div(self, o: C) -> C {
        let d = o.re * o.re + o.im * o.im;
        if d == 0.0 {
            return C::default();
        }
        self.mul(o.conj()).scale(1.0 / d)
    }
}

/// A motor's tables: [dir][harmonic] -> (motor mm/s, magnitude rad, phase rad), speeds ascending.
pub type Tables = [BTreeMap<u8, Vec<(f64, f64, f64)>>; 2];

pub struct PcStepper {
    pub name: String,
    /// index in Printer::steppers, and its TMC driver
    pub st: usize,
    pub drv: usize,
    /// Klipper's mcu_phase_offset (whole microsteps) and the sub-microstep remainder (MSCNT counts)
    pub moff: Option<i64>,
    pub fine: f64,
    /// the motor's direction on the toolhead's XY (unit vector) when it turns alone
    pub dir_xy: [f64; 2],
}

pub struct PhaseCorrection {
    pub steppers: Vec<PcStepper>,
    pub harmonics: Vec<u8>,
    pub profile_path: String,
    pub auto_enable: bool,
    pub compression_error: f64,
    pub enabled: bool,
    pub tables: BTreeMap<String, Tables>,
    pub accel_chip: Option<String>,
    pub center: Option<[f64; 2]>,
    pub z_height: Option<f64>,
    pub margin: f64,
    pub calibration_accel: f64,
    pub travel_speed: f64,
    pub max_speed: f64,
    pub results_dir: String,
    /// the last measurement's lines (for STATUS and the reports)
    pub last_report: Option<Value>,
    /// auto_enable has been done (at the end of the first homing)
    pub auto_done: bool,
    // ---- for the status object the panels read (the plugin's printer.phase_correction)
    /// the motor being calibrated
    pub calibrating: Option<String>,
    /// while a measurement runs: mode, stepper, index, total, speed, dir, elapsed, eta, speeds
    pub progress: Option<Value>,
    /// the last measurements (at most 96, newest last)
    pub recent: Vec<Value>,
    /// the newest report's file name, and the last measurement's outcome
    pub last_report_name: Option<String>,
    pub last_run: Option<Value>,
    /// a stop asked for over the API (phase_correction/stop): the measurement ends before its next point
    pub stop: bool,
    /// when the measurement started (host seconds)
    pub started: f64,
}

fn wrap(x: f64) -> f64 {
    (x + 512.0).rem_euclid(1024.0) - 512.0
}

/// The phases of a table made continuous: each step to the next point the short way round
/// (the plugin's profiles.continuous()).
fn continuous(pts: &mut [(f64, f64, f64)]) {
    for i in 1..pts.len() {
        let prev = pts[i - 1].2;
        let mut p = pts[i].2;
        while p - prev > PI {
            p -= TAU;
        }
        while p - prev < -PI {
            p += TAU;
        }
        pts[i].2 = p;
    }
}

impl Printer {
    fn pc(&self) -> PResult<&PhaseCorrection> {
        self.pc
            .as_deref()
            .ok_or_else(|| "phase_correction: not configured".to_string())
    }

    fn pc_mut(&mut self) -> PResult<&mut PhaseCorrection> {
        self.pc
            .as_deref_mut()
            .ok_or_else(|| "phase_correction: not configured".to_string())
    }

    /// [phase_correction]
    pub fn load_phase_correction(&mut self, sec: &str) -> PResult<()> {
        let names: Vec<String> = self
            .cfg
            .get(sec, "steppers")
            .unwrap_or("stepper_x, stepper_y")
            .split(',')
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        let harmonics: Vec<u8> = self
            .cfg
            .get(sec, "harmonics")
            .unwrap_or("1, 2, 4")
            .split(',')
            .map(|s| {
                s.trim()
                    .parse::<u8>()
                    .map_err(|_| format!("phase_correction: harmonics: '{s}' is not a number"))
            })
            .collect::<PResult<_>>()?;
        if harmonics.is_empty() || harmonics.len() > mkl_motion::phase::MAXH || harmonics.iter().any(|&h| h == 0 || h > 16) {
            return Err("phase_correction: harmonics: 1 to 8 values, each 1..16".into());
        }
        let cfgdir = std::path::Path::new(&self.kx.args.config_file)
            .parent()
            .map(|p| p.to_string_lossy().to_string())
            .unwrap_or_default();
        let results_dir = self
            .cfg
            .get(sec, "results_dir")
            .map(str::to_string)
            .unwrap_or_else(|| format!("{cfgdir}/phase_correction"));
        let profile_path = self
            .cfg
            .get(sec, "profile")
            .map(str::to_string)
            .unwrap_or_else(|| format!("{results_dir}/profile.json"));
        let pair = |v: Option<&str>| -> PResult<Option<[f64; 2]>> {
            let Some(v) = v else { return Ok(None) };
            let n: Vec<f64> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            if n.len() != 2 {
                return Err(format!("phase_correction: '{v}' is not X, Y"));
            }
            Ok(Some([n[0], n[1]]))
        };
        let pc = PhaseCorrection {
            steppers: Vec::new(),
            harmonics,
            profile_path,
            auto_enable: self.cfg.get_bool(sec, "auto_enable", Some(true))?.unwrap_or(true),
            compression_error: self.cfg.get_f64(sec, "compression_error", Some(0.000002))?,
            enabled: false,
            tables: BTreeMap::new(),
            accel_chip: self.cfg.get(sec, "accel_chip").map(str::to_string),
            center: pair(self.cfg.get(sec, "calibration_center"))?,
            z_height: self.cfg.get(sec, "calibration_z_height").and_then(|v| v.trim().parse().ok()),
            margin: self.cfg.get_f64(sec, "calibration_margin", Some(10.))?,
            calibration_accel: self.cfg.get_f64(sec, "calibration_accel", Some(4000.))?,
            travel_speed: self.cfg.get_f64(sec, "calibration_travel_speed", Some(150.))?,
            max_speed: self.cfg.get_f64(sec, "calibration_max_speed", Some(250.))?,
            results_dir,
            last_report: None,
            auto_done: false,
            calibrating: None,
            progress: None,
            recent: Vec::new(),
            last_report_name: None,
            last_run: None,
            stop: false,
            started: 0.0,
        };
        self.pc = Some(Box::new(pc));
        self.pc_pending_names = names;
        for (cmd, f, help) in [
            (
                "PHASE_CORRECTION_STATUS",
                cmd_status as crate::gcode::Handler,
                "Phase correction: state and tables",
            ),
            (
                "PHASE_CORRECTION_ENABLE",
                cmd_enable,
                "Phase correction on (motors with a calibration)",
            ),
            ("PHASE_CORRECTION_DISABLE", cmd_disable, "Phase correction off"),
            ("PHASE_CORRECTION_LOAD", cmd_load, "Load a calibration profile (PROFILE=path)"),
            (
                "PHASE_CORRECTION_CALIBRATE",
                cmd_calibrate,
                "Measure the motors' error and save a profile",
            ),
            (
                "PHASE_CORRECTION_VERIFY",
                cmd_verify,
                "Correction OFF/ON comparison with the accelerometer",
            ),
        ] {
            self.register_command(cmd, f, false, Some(help))?;
        }
        Ok(())
    }

    /// After the steppers and the TMC drivers exist (klippy:connect): each motor's driver and
    /// direction, and the saved profile.
    pub fn phase_correction_connect(&mut self) -> PResult<()> {
        let Some(_) = self.pc.as_ref() else { return Ok(()) };
        let names = std::mem::take(&mut self.pc_pending_names);
        let mut out = Vec::new();
        for n in names {
            let st = self
                .steppers
                .iter()
                .position(|s| s.name == n)
                .ok_or_else(|| format!("phase_correction: unknown stepper '{n}'"))?;
            let drv = self
                .tmc_for_stepper(&n)
                .ok_or_else(|| format!("phase_correction: {n} has no TMC driver with register access"))?;
            let dir_xy = match self.steppers[st].kin {
                mkl_motion::itersolve::Kin::CoreXyPlus => [0.5f64.sqrt(), 0.5f64.sqrt()],
                mkl_motion::itersolve::Kin::CoreXyMinus => [0.5f64.sqrt(), -(0.5f64.sqrt())],
                mkl_motion::itersolve::Kin::Axis(0) => [1.0, 0.0],
                mkl_motion::itersolve::Kin::Axis(1) => [0.0, 1.0],
                _ => return Err(format!("phase_correction: {n} does not move the toolhead in X/Y")),
            };
            out.push(PcStepper {
                name: n,
                st,
                drv,
                moff: None,
                fine: 0.0,
                dir_xy,
            });
        }
        let path = {
            let pc = self.pc_mut()?;
            pc.steppers = out;
            pc.profile_path.clone()
        };
        if std::path::Path::new(&path).exists() {
            match self.pc_load_profile(&path) {
                Ok(n) => klog!("phase_correction: profile {path}: {n} motor(s)"),
                Err(e) => self.respond_info(&format!("phase_correction: {e}"), true),
            }
        } else {
            klog!("phase_correction: not calibrated yet ({path})");
        }
        Ok(())
    }

    /// A motor's electrical period (mm): (256 >> MRES) * 4 microsteps.
    fn pc_phases(&self, i: usize) -> i64 {
        let pc = self.pc.as_ref().unwrap();
        let mres = self.tmc.drivers[pc.steppers[i].drv].fields.get_field("mres", None);
        (256 >> mres) * 4
    }

    fn pc_step_dist(&self, i: usize) -> f64 {
        let pc = self.pc.as_ref().unwrap();
        let s = &self.steppers[pc.steppers[i].st];
        s.rotation_distance / s.steps_per_rotation as f64
    }

    fn pc_period(&self, i: usize) -> f64 {
        self.pc_phases(i) as f64 * self.pc_step_dist(i)
    }

    /// +1 when the stepper's direction pin is inverted (the plugin's dir_sign()).
    fn pc_dir_sign(&self, i: usize) -> f64 {
        let pc = self.pc.as_ref().unwrap();
        if self.steppers[pc.steppers[i].st].invert_dir {
            1.0
        } else {
            -1.0
        }
    }

    /// The motor's electrical angle reference at a standstill: Klipper's phase offset
    /// (tmc._handle_sync_mcu_pos) and the plugin's sub-microstep remainder (measure_fine).
    fn pc_reference(&mut self, i: usize) -> PResult<()> {
        self.wait_moves();
        let (drv, st) = {
            let s = &self.pc()?.steppers[i];
            (s.drv, s.st)
        };
        let mscnt = self.tmc_reg_read(drv, "MSCNT")? as i64 & 0x3ff;
        let motion = self.steppers[st].motion;
        let mcu_pos = self.sync(Some((motion, 0))).mcu_pos;
        let phases = self.pc_phases(i);
        let driver_phase = if self.steppers[st].invert_dir { mscnt } else { 1023 - mscnt };
        let phase = ((driver_phase as f64 / 1024.0 * phases as f64 + 0.5) as i64).rem_euclid(phases);
        let moff = (phase - mcu_pos).rem_euclid(phases);
        let sign = self.pc_dir_sign(i);
        // the predicted MSCNT from the whole-microstep tracking; what is left is the remainder
        let pred =
            (sign * moff as f64 / phases as f64 * 1024.0 + sign * 1024.0 * mcu_pos as f64 / phases as f64).rem_euclid(1024.0);
        let fine = wrap(mscnt as f64 - pred);
        let q = 1024.0 / phases as f64;
        let name = self.pc()?.steppers[i].name.clone();
        if fine.abs() > q / 2.0 + 0.5 {
            return Err(format!(
                "phase_correction: {name}: MSCNT {mscnt} differs from the tracked phase by {fine:.1} counts"
            ));
        }
        let s = &mut self.pc_mut()?.steppers[i];
        if s.moff.is_some_and(|m| m != moff) {
            klog!("phase_correction: {name} phase change (was {:?} now {moff})", s.moff);
        }
        s.moff = Some(moff);
        s.fine = fine;
        klog!(
            "phase_correction: {name} MSCNT {mscnt} at board position {mcu_pos}: phase offset {moff}, remainder {fine:.1} counts"
        );
        Ok(())
    }

    /// The angle (rad) at board position `mcu_pos` (the plugin's angle_at_mcu()).
    fn pc_angle_at_mcu(&self, i: usize, mcu_pos: f64) -> Option<f64> {
        let s = &self.pc.as_ref()?.steppers[i];
        let phases = self.pc_phases(i) as f64;
        let sign = self.pc_dir_sign(i);
        let angle0 = TAU * (sign * s.moff? as f64 / phases + s.fine / 1024.0);
        Some(angle0 + sign * TAU * mcu_pos / phases)
    }

    /// The filter for motor `i` with these tables (None: no reference yet).
    fn pc_filter(&self, i: usize, tables: &Tables) -> Option<PhaseFilter> {
        let pc = self.pc.as_ref()?;
        let s = &pc.steppers[i];
        let phases = self.pc_phases(i) as f64;
        let sign = self.pc_dir_sign(i);
        let angle0 = TAU * (sign * s.moff? as f64 / phases + s.fine / 1024.0);
        let per = self.pc_period(i);
        let k_abs = TAU / per;
        let mut out: [Vec<Table>; 2] = [Vec::new(), Vec::new()];
        let mut vtop = 0.0f64;
        for (d, t) in tables.iter().enumerate() {
            for &h in &pc.harmonics {
                let pts = t.get(&h).cloned().unwrap_or_default();
                vtop = pts.iter().map(|p| p.0).fold(vtop, f64::max);
                out[d].push(Table {
                    points: pts
                        .iter()
                        .map(|&(v, m, p)| (v as f32, (m / k_abs) as f32, p as f32))
                        .collect(),
                });
            }
        }
        Some(PhaseFilter {
            harmonics: pc.harmonics.clone(),
            tables: out,
            origin: 0,
            angle0: angle0.rem_euclid(TAU) as f32,
            k: (sign * k_abs) as f32,
            period: mm64_to_pos(per),
            vmin: (F_MIN * per) as f32,
            vfull: (F_FULL * per) as f32,
            vfade0: (1.05 * vtop) as f32,
            vfade1: (1.25 * vtop) as f32,
            vband: (F_BAND * per) as f32,
            mute: false,
        })
    }

    /// Puts a filter on motor `i` (None: off), with the compression tolerance that goes with it.
    fn pc_apply(&mut self, i: usize, f: Option<PhaseFilter>) {
        let st = self.pc.as_ref().unwrap().steppers[i].st;
        let mcu = self.steppers[st].mcu;
        let err = if f.is_some() {
            self.pc.as_ref().unwrap().compression_error
        } else {
            self.mcus[mcu].max_stepper_error
        };
        let ticks = self.mcus[mcu].seconds_to_clock(err).max(0) as u32;
        let motion = self.steppers[st].motion;
        self.motion(ToMotion::SetPhase {
            stepper: motion,
            filter: f.map(Box::new),
            max_error_ticks: ticks,
        });
    }

    /// Correction on for every motor with tables (at a standstill).
    pub fn pc_enable(&mut self) -> PResult<usize> {
        self.wait_moves();
        let n = self.pc()?.steppers.len();
        let mut on = 0;
        for i in 0..n {
            let name = self.pc()?.steppers[i].name.clone();
            let Some(t) = self.pc()?.tables.get(&name).cloned() else {
                continue;
            };
            self.pc_reference(i)?;
            let f = self.pc_filter(i, &t);
            if f.is_some() {
                on += 1;
            }
            self.pc_apply(i, f);
        }
        self.pc_mut()?.enabled = on > 0;
        Ok(on)
    }

    pub fn pc_disable(&mut self) -> PResult<()> {
        self.wait_moves();
        for i in 0..self.pc()?.steppers.len() {
            self.pc_apply(i, None);
        }
        self.pc_mut()?.enabled = false;
        Ok(())
    }

    /// Homing: no shift during the homing moves (the plugin mutes them); at the end the
    /// correction comes on if it is to (auto_enable).
    pub fn pc_homing(&mut self, begin: bool) {
        let Some(pc) = self.pc.as_ref() else { return };
        let (enabled, auto) = (pc.enabled, pc.auto_enable && !pc.tables.is_empty());
        if begin {
            if enabled {
                self.motion(ToMotion::PhaseMute { mute: true });
            }
            return;
        }
        if enabled {
            self.wait_moves();
            self.motion(ToMotion::PhaseMute { mute: false });
        } else if auto && !self.pc.as_ref().unwrap().auto_done {
            self.pc.as_mut().unwrap().auto_done = true;
            match self.pc_enable() {
                Ok(n) => self.respond_info(&format!("phase_correction: on for {n} motor(s)"), true),
                Err(e) => self.respond_info(&format!("phase_correction: not enabled: {e}"), true),
            }
        }
    }

    /// Reads the plugin's profile.json (format 2): {"harmonics", "steppers": {name: {"tables":
    /// {"pos"|"neg": {"h": [[speed, mag_rad, phase_rad], ...]}}}}}.
    pub fn pc_load_profile(&mut self, path: &str) -> PResult<usize> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        let v: Value = serde_json::from_str(&text).map_err(|e| format!("{path}: {e}"))?;
        let harmonics = self.pc()?.harmonics.clone();
        let names: Vec<String> = self.pc()?.steppers.iter().map(|s| s.name.clone()).collect();
        let mut out = BTreeMap::new();
        for n in &names {
            let Some(e) = v["steppers"].get(n) else { continue };
            let mut t: Tables = [BTreeMap::new(), BTreeMap::new()];
            for (d, key) in [(1usize, "pos"), (0usize, "neg")] {
                for &h in &harmonics {
                    let Some(pts) = e["tables"][key][h.to_string()].as_array() else {
                        continue;
                    };
                    let mut list = Vec::new();
                    for p in pts {
                        let a: Vec<f64> = p
                            .as_array()
                            .map(|x| x.iter().filter_map(Value::as_f64).collect())
                            .unwrap_or_default();
                        if a.len() != 3 || !a.iter().all(|x| x.is_finite()) || a[0] < 0.0 || a[1] < 0.0 {
                            return Err(format!("{path}: {n} {key} H{h}: bad point {p}"));
                        }
                        if list.last().is_some_and(|l: &(f64, f64, f64)| a[0] <= l.0) {
                            return Err(format!("{path}: {n} {key} H{h}: speeds must ascend"));
                        }
                        list.push((a[0], a[1], a[2]));
                    }
                    if list.len() > mkl_motion::phase::NSPD {
                        return Err(format!(
                            "{path}: {n} {key} H{h}: more than {} speed points",
                            mkl_motion::phase::NSPD
                        ));
                    }
                    continuous(&mut list);
                    t[d].insert(h, list);
                }
            }
            // the plugin's bounds: the shift stays within 25 um and the shifted angle monotonic
            for td in &t {
                let speeds: std::collections::BTreeSet<u64> = td.values().flatten().map(|p| (p.0 * 1000.0) as u64).collect();
                for s in speeds {
                    let at = |pts: &Vec<(f64, f64, f64)>| pts.iter().find(|p| (p.0 * 1000.0) as u64 == s).map_or(0.0, |p| p.1);
                    let total: f64 = td.values().map(at).sum();
                    let mono: f64 = td.iter().map(|(h, pts)| *h as f64 * at(pts)).sum();
                    if total > MAX_TOTAL_MAG + 1e-9 || mono >= 0.9 {
                        return Err(format!(
                            "{path}: {n}: the correction at {} mm/s is too large",
                            s as f64 / 1000.0
                        ));
                    }
                }
            }
            out.insert(n.clone(), t);
        }
        let count = out.len();
        self.pc_mut()?.tables = out;
        Ok(count)
    }

    fn pc_save_profile(&mut self, path: &str, source: &str) -> PResult<()> {
        let pc = self.pc()?;
        let mut st = serde_json::Map::new();
        for (n, t) in &pc.tables {
            let mut tables = serde_json::Map::new();
            for (d, key) in [(1usize, "pos"), (0usize, "neg")] {
                let mut hs = serde_json::Map::new();
                for (h, pts) in &t[d] {
                    hs.insert(
                        h.to_string(),
                        json!(pts.iter().map(|p| json!([p.0, p.1, p.2])).collect::<Vec<_>>()),
                    );
                }
                tables.insert(key.into(), Value::Object(hs));
            }
            st.insert(n.clone(), json!({"tables": tables, "calibrated": source, "model": "table"}));
        }
        let v = json!({"version": 2, "harmonics": pc.harmonics, "steppers": st, "written_by": "microklippy phase_correction"});
        if let Some(dir) = std::path::Path::new(path).parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        if std::path::Path::new(path).exists() {
            let _ = std::fs::copy(path, format!("{}.prev.json", path.trim_end_matches(".json")));
        }
        std::fs::write(path, serde_json::to_string_pretty(&v).unwrap()).map_err(|e| format!("{path}: {e}"))
    }

    // ---- the measurements

    fn pc_accel_chip(&self) -> PResult<usize> {
        let pc = self.pc()?;
        let name = match &pc.accel_chip {
            Some(n) => n.clone(),
            None => self
                .accel
                .tester
                .as_ref()
                .and_then(|t| t.accel_chip_names.first().map(|x| x.1.clone()))
                .ok_or("phase_correction: no accelerometer (accel_chip or [resonance_tester])")?,
        };
        self.accel_chip(&name)
            .ok_or_else(|| format!("phase_correction: unknown accelerometer '{name}'"))
    }

    fn pc_center(&self) -> [f64; 3] {
        let pc = self.pc.as_ref().unwrap();
        let p = self.accel.tester.as_ref().and_then(|t| t.probe_points.first().copied());
        let c = pc.center.or(p.map(|p| [p[0], p[1]])).unwrap_or_else(|| {
            let r = &self.rails;
            [
                (r[0].position_min + r[0].position_max) / 2.0,
                (r[1].position_min + r[1].position_max) / 2.0,
            ]
        });
        [c[0], c[1], pc.z_height.or(p.map(|p| p[2])).unwrap_or(20.0)]
    }

    /// One stroke of motor `i` at motor speed `v` (mm/s), forwards (`fwd`) or back, with the
    /// correction `corr` (per harmonic, complex rad) for that direction; the accelerometer read
    /// along the motor's direction; the lock-in at each harmonic and at the noise orders.
    /// Returns (per harmonic: complex displacement um, per harmonic: noise um).
    fn pc_stroke(
        &mut self,
        i: usize,
        v: f64,
        fwd: bool,
        corr: &BTreeMap<u8, C>,
        chip: usize,
        half: f64,
    ) -> PResult<(BTreeMap<u8, C>, BTreeMap<u8, f64>)> {
        let harmonics = self.pc()?.harmonics.clone();
        let accel = self.pc()?.calibration_accel;
        let dir_xy = self.pc()?.steppers[i].dir_xy;
        let name = self.pc()?.steppers[i].name.clone();
        // the correction for this stroke: constant over speed, the same both ways
        let mut t: Tables = [BTreeMap::new(), BTreeMap::new()];
        for &h in &harmonics {
            let c = corr.get(&h).copied().unwrap_or_default();
            for td in t.iter_mut() {
                td.insert(h, vec![(1.0, c.abs(), c.arg())]);
            }
        }
        self.wait_moves();
        let any = corr.values().any(|c| c.abs() > 0.0);
        let f = if any { self.pc_filter(i, &t) } else { None };
        if any && f.is_none() {
            return Err(format!("phase_correction: {name} has no angle reference"));
        }
        // (no fade-out: the table's single point holds at every speed)
        let f = f.map(|mut f| {
            f.vfade0 = 0.0;
            f.vfade1 = 0.0;
            f
        });
        self.pc_apply(i, f);
        let c = self.pc_center();
        let sgn = if fwd { 1.0 } else { -1.0 };
        // the motor travels 2*half along its direction: the head along dir_xy by that / |coeffs|
        let scale = if dir_xy[0] != 0.0 && dir_xy[1] != 0.0 {
            0.5f64.sqrt()
        } else {
            1.0
        };
        let head_half = half * scale;
        let start = [c[0] - sgn * dir_xy[0] * head_half, c[1] - sgn * dir_xy[1] * head_half];
        let end = [c[0] + sgn * dir_xy[0] * head_half, c[1] + sgn * dir_xy[1] * head_half];
        let travel = self.pc()?.travel_speed;
        self.manual_move([Some(start[0]), Some(start[1]), None], travel)?;
        self.wait_moves();
        self.dwell(ms(100));
        let mut q = self.accel_start_client(chip)?;
        self.dwell(ms(100));
        let t0 = self.get_last_move_time();
        let head_v = v * scale;
        // the stroke at the calibration's motor acceleration (no more than the printer's), no cruise
        // ratio: a plain trapezoid whose cruise is known
        let head_a = accel * scale;
        let lim = (
            self.th.max_velocity,
            self.th.max_accel,
            self.th.square_corner_velocity,
            self.th.min_cruise_ratio,
        );
        self.set_velocity_limit(lim.0, head_a, lim.2, 0.0);
        let mut p = self.th.commanded_pos;
        p[0] = mm64_to_pos(end[0]);
        p[1] = mm64_to_pos(end[1]);
        let r = self.move_to(p, head_v);
        let t1 = self.get_last_move_time();
        self.set_velocity_limit(lim.0, lim.1, lim.2, lim.3);
        r?;
        self.dwell(ms(50));
        self.accel_finish(&mut q);
        let samples = self.accel_get_samples(&q);
        self.accel_release(&q);
        // the cruise: after the ramp, with a tenth of it trimmed at both ends
        let (t0s, t1s) = (t0 as f64 / HOST_HZ as f64, t1 as f64 / HOST_HZ as f64);
        let ramp = head_v / head_a;
        let (cs, ce) = (t0s + ramp, t1s - ramp);
        let trim = 0.1 * (ce - cs);
        let (ws, we) = (cs + trim, ce - trim);
        // the commanded motor position (mm) over the cruise, from the commanded head path
        let st = self.pc()?.steppers[i].st;
        let motion = self.steppers[st].motion;
        let state = self.sync(Some((motion, 0)));
        let step = self.pc_step_dist(i);
        let kin = self.steppers[st].kin;
        let motor_of = |x: f64, y: f64| -> f64 {
            match kin {
                mkl_motion::itersolve::Kin::CoreXyPlus => x + y,
                mkl_motion::itersolve::Kin::CoreXyMinus => x - y,
                mkl_motion::itersolve::Kin::Axis(0) => x,
                _ => y,
            }
        };
        let m_start = motor_of(start[0], start[1]);
        let m_dir = if motor_of(end[0], end[1]) > m_start { 1.0 } else { -1.0 };
        let origin_mm = state.origin as f64 * 1e-9;
        // (the motor's acceleration: the head's over the scale)
        let ma = head_a / scale;
        let ramp_d = 0.5 * v * v / ma;
        let mut sel: Vec<(f64, f64)> = Vec::new(); // (angle, acceleration along the motor)
        for s in &samples {
            if s[0] < ws || s[0] > we {
                continue;
            }
            let motor = m_start + m_dir * (ramp_d + v * (s[0] - cs));
            let mcu = (motor - origin_mm) / step;
            let Some(angle) = self.pc_angle_at_mcu(i, mcu) else {
                return Err(format!("phase_correction: {name} has no angle reference"));
            };
            sel.push((angle, s[1] * dir_xy[0] + s[2] * dir_xy[1]));
        }
        if sel.len() < 100 {
            return Err(format!(
                "phase_correction: {name} {v} mm/s: only {} accelerometer samples in the cruise",
                sel.len()
            ));
        }
        // a linear detrend, then the lock-ins
        let n = sel.len() as f64;
        let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
        for (k, (_, a)) in sel.iter().enumerate() {
            let x = k as f64;
            sx += x;
            sy += a;
            sxx += x * x;
            sxy += x * a;
        }
        let slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        let icpt = (sy - slope * sx) / n;
        let per = self.pc_period(i);
        let fe = v / per;
        let lock = |order: f64| -> C {
            let mut z = C::default();
            for (k, (ang, a)) in sel.iter().enumerate() {
                let r = a - (icpt + slope * k as f64);
                z = z.add(C::polar(r, -order * ang));
            }
            z.scale(2.0 / n)
        };
        let disp = |z: C, order: f64| -> C {
            let w = TAU * order * fe;
            // mm/s^2 -> um of displacement (a = -w^2 x: the sign is the fit's business)
            z.scale(1000.0 / (w * w))
        };
        // the displacement spectrum of the cruise (the plugin's disp_spectrum: a Hann window, line
        // amplitudes in um), for the verification's "all vibration" and its saved spectra
        {
            let fs = sel.len() as f64 / (we - ws).max(1e-9);
            let n_s = sel.len();
            let mean = sel.iter().map(|x| x.1).sum::<f64>() / n_s as f64;
            let w: Vec<f64> = (0..n_s)
                .map(|k| 0.5 - 0.5 * (TAU * k as f64 / (n_s - 1).max(1) as f64).cos())
                .collect();
            let norm = w.iter().sum::<f64>() / 2.0;
            let x: Vec<f64> = sel.iter().zip(&w).map(|(a, wk)| (a.1 - mean) * wk).collect();
            let hi = (fs * 0.375).min(FMAX_BAND);
            let mut spec = Vec::new();
            let mut k = (SPEC_LO * n_s as f64 / fs).ceil() as usize;
            loop {
                let f = k as f64 * fs / n_s as f64;
                if f > hi || k > n_s / 2 {
                    break;
                }
                // one DFT bin by a rotating phasor (numpy's rfft bin k)
                let (c, sn) = ((TAU * k as f64 / n_s as f64).cos(), -(TAU * k as f64 / n_s as f64).sin());
                let (mut pr, mut pi) = (1.0f64, 0.0f64);
                let (mut re, mut im) = (0.0, 0.0);
                for xv in &x {
                    re += xv * pr;
                    im += xv * pi;
                    let t = pr * c - pi * sn;
                    pi = pr * sn + pi * c;
                    pr = t;
                }
                let amp = re.hypot(im) / norm;
                spec.push((f, amp / (TAU * f).powi(2) * 1000.0));
                k += 1;
            }
            self.pc_last_spec = spec;
        }
        let mut out = BTreeMap::new();
        let mut noise = BTreeMap::new();
        let floor: Vec<f64> = NOISE_ORDERS.iter().map(|&o| disp(lock(o), o).abs()).collect();
        let floor = floor.iter().sum::<f64>() / floor.len() as f64;
        for &h in &harmonics {
            let fh = h as f64 * fe;
            if fh > FMAX {
                continue;
            }
            out.insert(h, disp(lock(h as f64), h as f64));
            noise.insert(h, floor);
        }
        Ok((out, noise))
    }

    /// The motor travel of a stroke at `v`: a cruise of about CRUISE_S (at least MIN_PERIODS
    /// electrical periods), plus the ramps, within the bed (half of it returned).
    fn pc_half_travel(&self, i: usize, v: f64) -> PResult<f64> {
        let pc = self.pc()?;
        let per = self.pc_period(i);
        let cruise = (v * CRUISE_S).max(MIN_PERIODS * per).min(CRUISE_MAX_MM);
        let ramp = v * v / pc.calibration_accel;
        let want = cruise + ramp;
        // room on the bed along the motor's direction from the centre
        let c = self.pc_center();
        let d = pc.steppers[i].dir_xy;
        let scale = if d[0] != 0.0 && d[1] != 0.0 { 0.5f64.sqrt() } else { 1.0 };
        let mut room = f64::MAX;
        for a in 0..2 {
            if d[a] == 0.0 {
                continue;
            }
            let r = &self.rails[a];
            let lo = c[a] - (r.position_min + pc.margin);
            let hi = (r.position_max - pc.margin) - c[a];
            room = room.min(lo.min(hi) / d[a].abs());
        }
        // head room (mm along dir_xy) -> motor travel
        let max_motor = room / scale;
        Ok((want / 2.0).min(max_motor))
    }

    fn pc_speeds(&self, i: usize, hz: &[f64], given: Option<&str>) -> PResult<Vec<f64>> {
        let per = self.pc_period(i);
        let pc = self.pc()?;
        let mut v: Vec<f64> = match given {
            Some(s) => s
                .split(',')
                .map(|x| x.trim().parse::<f64>().map_err(|_| format!("bad speed '{x}'")))
                .collect::<PResult<_>>()?,
            None => hz.iter().map(|f| (f * per * 10.0).round() / 10.0).collect(),
        };
        let d = pc.steppers[i].dir_xy;
        let scale = if d[0] != 0.0 && d[1] != 0.0 { 0.5f64.sqrt() } else { 1.0 };
        let top = pc.max_speed.min(self.th.max_velocity);
        v.retain(|&s| s > 0.0 && s * scale <= top + 1e-9);
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v.dedup();
        Ok(v)
    }
}

/// The probe of run k (1..3) for harmonic slot j: neighbouring harmonics turn the other way.
fn probe(k: usize, slot: usize, mag: f64) -> C {
    let s = if slot.is_multiple_of(2) { 1.0 } else { -1.0 };
    C::polar(mag, s * TAU * k as f64 / 3.0)
}

/// a = d + G p, least squares over the runs: (d, G, rms of the fit).
fn fit(p: &[C], a: &[C]) -> (C, C, f64) {
    let n = p.len() as f64;
    let pm = p.iter().fold(C::default(), |s, x| s.add(*x)).scale(1.0 / n);
    let am = a.iter().fold(C::default(), |s, x| s.add(*x)).scale(1.0 / n);
    let mut num = C::default();
    let mut den = 0.0;
    for (pi, ai) in p.iter().zip(a) {
        let dp = pi.sub(pm);
        num = num.add(dp.conj().mul(ai.sub(am)));
        den += dp.abs().powi(2);
    }
    let g = num.scale(1.0 / den);
    let d = am.sub(g.mul(pm));
    let rms = (p
        .iter()
        .zip(a)
        .map(|(pi, ai)| ai.sub(d.add(g.mul(*pi))).abs().powi(2))
        .sum::<f64>()
        / n)
        .sqrt();
    (d, g, rms)
}

fn cmd_status(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    // MSCNT=1: each motor's driver counter against the angle the correction would use here (standstill)
    if g.get_int(p, "MSCNT", Some(0))? != 0 {
        p.wait_moves();
        for i in 0..p.pc()?.steppers.len() {
            let (drv, st, name) = {
                let s = &p.pc()?.steppers[i];
                (s.drv, s.st, s.name.clone())
            };
            let mscnt = p.tmc_reg_read(drv, "MSCNT")? & 0x3ff;
            let state = p.sync(Some((p.steppers[st].motion, 0)));
            let step = p.pc_step_dist(i);
            // the position the filter sees: commanded, from its origin, in steps
            let pos_steps = (state.commanded_pos - state.origin) as f64 * 1e-9 / step;
            let line = match p.pc_angle_at_mcu(i, pos_steps) {
                Some(a) => {
                    let pred = (a / TAU * 1024.0).rem_euclid(1024.0);
                    format!(
                        "{name}: MSCNT {mscnt}, predicted {pred:.1} (error {:.1} counts); board position {}, commanded {:.4} steps from the origin",
                        wrap(mscnt as f64 - pred),
                        state.mcu_pos,
                        pos_steps
                    )
                }
                None => format!("{name}: MSCNT {mscnt}, no reference"),
            };
            p.respond_info(&line, true);
        }
    }
    let pc = p.pc()?;
    let mut lines = vec![format!(
        "phase correction (microklippy): {}, profile {} ({} motor(s)), harmonics {:?}, step compression {:.1} us when on",
        if pc.enabled { "enabled" } else { "disabled" },
        pc.profile_path,
        pc.tables.len(),
        pc.harmonics,
        pc.compression_error * 1e6
    )];
    for (i, s) in pc.steppers.iter().enumerate() {
        let t = pc.tables.get(&s.name);
        lines.push(format!(
            "{}: {}, period {:.3} mm, reference {}",
            s.name,
            if t.is_some() { "calibrated" } else { "not calibrated" },
            p.pc_period(i),
            match s.moff {
                Some(m) => format!("phase offset {m}, remainder {:.1} counts", s.fine),
                None => "not taken yet (home the printer)".into(),
            }
        ));
        if let Some(t) = t {
            for (d, key) in [(1usize, "+"), (0usize, "-")] {
                for (h, pts) in &t[d] {
                    let txt: Vec<String> = pts
                        .iter()
                        .map(|q| format!("{:.0}:{:.1}mrad@{:.0}deg", q.0, q.1 * 1e3, q.2.to_degrees()))
                        .collect();
                    lines.push(format!("  {key} H{h}: {}", txt.join(" ")));
                }
            }
        }
    }
    for l in lines {
        p.respond_info(&l, true);
    }
    Ok(())
}

fn cmd_enable(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let n = p.pc_enable()?;
    p.respond_info(&format!("phase_correction: on for {n} motor(s)"), true);
    Ok(())
}

fn cmd_disable(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pc_disable()?;
    p.respond_info("phase_correction: off", true);
    Ok(())
}

fn cmd_load(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let def = p.pc()?.profile_path.clone();
    let path = g.get(p, "PROFILE", Some(&def))?;
    let was = p.pc()?.enabled;
    if was {
        p.pc_disable()?;
    }
    let n = p.pc_load_profile(&path)?;
    p.respond_info(&format!("phase_correction: {path}: {n} motor(s)"), true);
    if was {
        p.pc_enable()?;
    }
    Ok(())
}

/// One run of a calibration point: (probe, response, magnitudes) per harmonic.
type Run = (BTreeMap<u8, C>, BTreeMap<u8, C>, BTreeMap<u8, f64>);

/// One point of the calibration: a speed and a direction of a motor, measured with the
/// influence coefficients. Returns per harmonic (kept correction, before um, after um, note).
struct Point {
    #[allow(dead_code)] // kept with the point, as the plugin keeps it
    speed: f64,
    fwd: bool,
    before: BTreeMap<u8, f64>,
    after: BTreeMap<u8, f64>,
    corr: BTreeMap<u8, C>,
    notes: Vec<String>,
}

fn cmd_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let chip = p.pc_accel_chip()?;
    let only = g.get(p, "STEPPER", Some(""))?;
    let speeds_arg = g.get(p, "SPEEDS", Some(""))?;
    let harmonics = p.pc()?.harmonics.clone();
    let n = p.pc()?.steppers.len();
    // homed, at the calibration height, at the centre
    let c = p.pc_center();
    let travel = p.pc()?.travel_speed;
    p.manual_move([None, None, Some(c[2])], 10.0)?;
    p.manual_move([Some(c[0]), Some(c[1]), None], travel)?;
    let was_enabled = p.pc()?.enabled;
    let lim = (
        p.th.max_velocity,
        p.th.max_accel,
        p.th.square_corner_velocity,
        p.th.min_cruise_ratio,
    );
    let accel = p.pc()?.calibration_accel;
    p.set_velocity_limit(lim.0, lim.1.max(accel).max(5000.0), lim.2, 0.0);
    let mut report = Vec::new();
    let mut per_stepper: BTreeMap<String, Value> = BTreeMap::new();
    let mut new_tables: BTreeMap<String, Tables> = BTreeMap::new();
    p.pc_run_begin("calibration", &only);
    let r = (|| -> PResult<()> {
        for i in 0..n {
            let name = p.pc()?.steppers[i].name.clone();
            if !only.is_empty() && only != name {
                continue;
            }
            p.pc_mut()?.calibrating = Some(name.clone());
            p.pc_reference(i)?;
            let speeds = p.pc_speeds(i, &DEFAULT_SPEEDS_HZ, (!speeds_arg.is_empty()).then_some(speeds_arg.as_str()))?;
            p.respond_info(
                &format!(
                    "phase correction calibration (microklippy): {name} {:?} mm/s, harmonics {:?}",
                    speeds, harmonics
                ),
                true,
            );
            let mut t: Tables = [BTreeMap::new(), BTreeMap::new()];
            let total = speeds.len() * 2;
            let mut done = 0;
            for &v in &speeds {
                p.pc_check_stop()?;
                p.pc_progress("calibration", &name, done, total, v, true, &speeds);
                let half = p.pc_half_travel(i, v)?;
                let mut pts = [None, None];
                // ping-pong: forwards and back in turn, each run of the point both ways
                let mut runs: [Vec<Run>; 2] = [Vec::new(), Vec::new()];
                for k in 0..4 {
                    for fwd in [true, false] {
                        let corr: BTreeMap<u8, C> = harmonics
                            .iter()
                            .enumerate()
                            .map(|(j, &h)| (h, if k == 0 { C::default() } else { probe(k, j, PROBE_MAG) }))
                            .collect();
                        let (a, noise) = p.pc_stroke(i, v, fwd, &corr, chip, half)?;
                        runs[fwd as usize].push((corr, a, noise));
                    }
                }
                for fwd in [true, false] {
                    let rs = &runs[fwd as usize];
                    let mut pt = Point {
                        speed: v,
                        fwd,
                        before: BTreeMap::new(),
                        after: BTreeMap::new(),
                        corr: BTreeMap::new(),
                        notes: Vec::new(),
                    };
                    for &h in &harmonics {
                        if !rs[0].1.contains_key(&h) {
                            continue; // above the accelerometer's band
                        }
                        let ps: Vec<C> = rs.iter().map(|r| r.0[&h]).collect();
                        let as_: Vec<C> = rs.iter().map(|r| r.1[&h]).collect();
                        let noise = rs[0].2[&h];
                        let (d, gain, rms) = fit(&ps, &as_);
                        pt.before.insert(h, rs[0].1[&h].abs());
                        if d.abs() < SNR_MIN * noise {
                            pt.notes.push(format!("H{h} weak ({:.2} um, noise {:.2})", d.abs(), noise));
                            continue;
                        }
                        if rms > 0.5 * d.abs() || gain.abs() * PROBE_MAG < 2.0 * noise {
                            pt.notes.push(format!("H{h} inconsistent probes"));
                            continue;
                        }
                        let mut c1 = C::default().sub(d.div(gain));
                        if c1.abs() > cap(h) {
                            pt.notes
                                .push(format!("H{h} correction {:.0} mrad over the cap", c1.abs() * 1e3));
                            c1 = C::polar(cap(h), c1.arg());
                        }
                        pt.corr.insert(h, c1);
                        let _ = gain;
                    }
                    pts[fwd as usize] = Some((pt, rs.iter().map(|r| r.0.clone()).collect::<Vec<_>>()));
                }
                // measure the corrections, refine while it helps (both directions together)
                let mut best: [BTreeMap<u8, (C, f64)>; 2] = [BTreeMap::new(), BTreeMap::new()];
                let mut cur: [BTreeMap<u8, C>; 2] = [BTreeMap::new(), BTreeMap::new()];
                for fwd in [true, false] {
                    let (pt, _) = pts[fwd as usize].as_ref().unwrap();
                    for &h in &harmonics {
                        if let Some(b) = pt.before.get(&h) {
                            best[fwd as usize].insert(h, (C::default(), *b));
                        }
                    }
                    cur[fwd as usize] = pt.corr.clone();
                }
                for _step in 0..=REFINE_MAX {
                    if cur.iter().all(|c| c.is_empty()) {
                        break;
                    }
                    let mut more = false;
                    for fwd in [true, false] {
                        let corr: BTreeMap<u8, C> = harmonics
                            .iter()
                            .map(|&h| (h, best[fwd as usize].get(&h).map(|b| b.0).unwrap_or_default()))
                            .collect();
                        let corr: BTreeMap<u8, C> = corr
                            .into_iter()
                            .map(|(h, b)| (h, cur[fwd as usize].get(&h).copied().unwrap_or(b)))
                            .collect();
                        let (a, _) = p.pc_stroke(i, v, fwd, &corr, chip, half)?;
                        let (pt, _) = pts[fwd as usize].as_ref().unwrap();
                        let mut next = BTreeMap::new();
                        for (&h, &c) in &cur[fwd as usize] {
                            let Some(r) = a.get(&h) else { continue };
                            let res = r.abs();
                            let b = best[fwd as usize].get(&h).map(|b| b.1).unwrap_or(f64::MAX);
                            if res < b {
                                best[fwd as usize].insert(h, (c, res));
                            }
                            let d0 = pt.before.get(&h).copied().unwrap_or(0.0);
                            if res > REFINE_MIN_UM && res > REFINE_MIN_FRAC * d0 {
                                // c_next = c - r / G, G from the probes
                                let rs = &runs[fwd as usize];
                                let (_, gain, _) = fit(
                                    &rs.iter().map(|q| q.0[&h]).collect::<Vec<_>>(),
                                    &rs.iter().map(|q| q.1[&h]).collect::<Vec<_>>(),
                                );
                                let mut cn = c.sub(r.div(gain));
                                if cn.abs() > cap(h) {
                                    cn = C::polar(cap(h), cn.arg());
                                }
                                next.insert(h, cn);
                                more = true;
                            }
                        }
                        cur[fwd as usize] = next;
                    }
                    if !more {
                        break;
                    }
                }
                for fwd in [true, false] {
                    let (mut pt, _) = pts[fwd as usize].take().unwrap();
                    for (&h, &(c, res)) in &best[fwd as usize] {
                        pt.after.insert(h, res);
                        pt.corr.insert(h, c);
                        if c.abs() > 0.0 {
                            t[fwd as usize].entry(h).or_default().push((v, c.abs(), c.arg()));
                        }
                    }
                    done += 1;
                    let txt: Vec<String> = harmonics
                        .iter()
                        .filter_map(|h| Some(format!("H{h} {:.2}->{:.2}", pt.before.get(h)?, pt.after.get(h)?)))
                        .collect();
                    p.respond_info(
                        &format!(
                            "{name} [{done}/{total}] {v} mm/s {}: {} um{}",
                            if fwd { "+" } else { "-" },
                            txt.join(", "),
                            if pt.notes.is_empty() {
                                String::new()
                            } else {
                                format!(" ({})", pt.notes.join("; "))
                            }
                        ),
                        true,
                    );
                    let dir = if pt.fwd { 1 } else { -1 };
                    p.pc_recent(json!({"m": "cal", "s": name, "v": v, "d": dir,
                        "h": pt.before.iter().map(|(h, b)| {
                            let a = pt.after.get(h).copied().unwrap_or(*b);
                            let ok = pt.corr.get(h).is_some_and(|c| c.abs() > 0.0);
                            (h.to_string(), json!([(b * 1000.0).round() / 1000.0, (a * 1000.0).round() / 1000.0, ok]))
                        }).collect::<serde_json::Map<_, _>>()}));
                    for (h, b) in &pt.before {
                        let c = pt.corr.get(h).copied().unwrap_or_default();
                        report.push(json!({"stepper": name, "speed": v, "dir": dir, "h": h, "c": [c.re, c.im],
                            "ok": c.abs() > 0.0, "disp_um": b, "resid_um": pt.after.get(h),
                            "why": pt.notes.iter().find(|x| x.starts_with(&format!("H{h} "))) }));
                    }
                }
            }
            for td in t.iter_mut() {
                for pts in td.values_mut() {
                    continuous(pts);
                }
            }
            let mut tj = serde_json::Map::new();
            let mut notes = serde_json::Map::new();
            for (d, key) in [(1usize, "pos"), (0usize, "neg")] {
                for (h, pts) in &t[d] {
                    tj.insert(
                        format!("{h}-{key}"),
                        json!(pts.iter().map(|q| json!([q.0, q.1, q.2])).collect::<Vec<_>>()),
                    );
                    notes.insert(format!("{h}-{key}"), json!(format!("table, {} speeds", pts.len())));
                }
            }
            let rep_s: Vec<Value> = report.iter().filter(|r| r["stepper"] == json!(name)).cloned().collect();
            per_stepper.insert(
                name.clone(),
                json!({
                "members": [name], "harmonics": harmonics, "motor_harmonics": harmonics, "speeds": speeds,
                "period_mm": p.pc_period(i), "accel_chip": p.accel.chips[chip].name, "accel": p.pc()?.calibration_accel,
                "report": rep_s, "tables": tj, "notes": notes}),
            );
            new_tables.insert(name, t);
        }
        Ok(())
    })();
    // the motors back as they were, the limits too
    for i in 0..n {
        p.pc_apply(i, None);
    }
    p.set_velocity_limit(lim.0, lim.1, lim.2, lim.3);
    p.pc_mut()?.enabled = false;
    p.pc_run_end("calibration", &only, &r);
    if r.is_err() {
        // the profile as it was, and the correction with it
        let _ = p.pc_enable();
    }
    r?;
    let stamp = session_stamp();
    let dir = p.pc()?.results_dir.clone();
    let _ = std::fs::create_dir_all(&dir);
    let rep = json!({"schema": 3, "type": "calibration", "session": stamp, "harmonics": harmonics,
                     "model": "table", "steppers": per_stepper, "meta": p.pc_meta()});
    let fname = format!("calibration-{stamp}.json");
    let _ = std::fs::write(format!("{dir}/{fname}"), serde_json::to_string_pretty(&rep).unwrap());
    p.pc_mut()?.last_report_name = Some(fname.clone());
    if let Some(r) = p.pc_mut()?.last_run.as_mut() {
        r["report"] = json!(fname);
    }
    for (k, t) in new_tables {
        p.pc_mut()?.tables.insert(k, t);
    }
    let path = p.pc()?.profile_path.clone();
    p.pc_save_profile(&path, &stamp)?;
    p.pc()?;
    p.respond_info(
        &format!("phase_correction: calibration saved to {path} (report calibration-{stamp}.json)"),
        true,
    );
    let _ = was_enabled;
    let n_on = p.pc_enable()?;
    p.respond_info(&format!("phase_correction: on for {n_on} motor(s)"), true);
    Ok(())
}

fn cmd_verify(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let chip = p.pc_accel_chip()?;
    let only = g.get(p, "STEPPER", Some(""))?;
    let speeds_arg = g.get(p, "SPEEDS", Some(""))?;
    let repeats = g.get_int(p, "REPEATS", Some(3))?.clamp(2, 10) as usize;
    let harmonics = p.pc()?.harmonics.clone();
    let n = p.pc()?.steppers.len();
    if p.pc()?.tables.is_empty() {
        return Err("phase_correction: not calibrated".into());
    }
    let c = p.pc_center();
    let travel = p.pc()?.travel_speed;
    p.manual_move([None, None, Some(c[2])], 10.0)?;
    p.manual_move([Some(c[0]), Some(c[1]), None], travel)?;
    let lim = (
        p.th.max_velocity,
        p.th.max_accel,
        p.th.square_corner_velocity,
        p.th.min_cruise_ratio,
    );
    let accel = p.pc()?.calibration_accel;
    p.set_velocity_limit(lim.0, lim.1.max(accel).max(5000.0), lim.2, 0.0);
    let mut rows = Vec::new();
    let mut strokes: Vec<Value> = Vec::new();
    let mut by_arm: BTreeMap<String, Vec<Value>> = BTreeMap::new();
    // spectra: (stepper, speed, arm) -> per log bin (sum of mean squares, count)
    let edges = spec_edges();
    let mut spec: BTreeMap<(String, u64, bool), Vec<(f64, usize)>> = BTreeMap::new();
    let mut speeds_of: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    let mut sums = [0.0f64; 2];
    p.pc_run_begin("verification", &only);
    let r = (|| -> PResult<()> {
        for i in 0..n {
            let name = p.pc()?.steppers[i].name.clone();
            if !only.is_empty() && only != name {
                continue;
            }
            let Some(tables) = p.pc()?.tables.get(&name).cloned() else {
                continue;
            };
            p.pc_reference(i)?;
            let speeds = p.pc_speeds(i, &VERIFY_SPEEDS_HZ, (!speeds_arg.is_empty()).then_some(speeds_arg.as_str()))?;
            let total = speeds.len() * repeats * 4;
            let mut point = 0usize;
            for &v in speeds.iter() {
                p.pc_check_stop()?;
                let half = p.pc_half_travel(i, v)?;
                // per arm (off, on): the RSS over the harmonics, both directions, all repeats
                let mut acc = [BTreeMap::<u8, Vec<f64>>::new(), BTreeMap::new()];
                for rep in 0..repeats {
                    // OFF ON, ON OFF, ... in turn
                    let order = if rep % 2 == 0 { [false, true] } else { [true, false] };
                    for on in order {
                        for fwd in [true, false] {
                            p.pc_check_stop()?;
                            p.pc_progress_x(
                                "verification",
                                &name,
                                point,
                                total,
                                v,
                                fwd,
                                &speeds,
                                json!({"on": on, "arm": if on { "on" } else { "off" }, "repeat": rep + 1, "repeats": repeats}),
                            );
                            point += 1;
                            // the calibrated tables at this speed, for this direction
                            let corr: BTreeMap<u8, C> = harmonics
                                .iter()
                                .map(|&h| {
                                    if !on {
                                        return (h, C::default());
                                    }
                                    let pts = tables[fwd as usize].get(&h).cloned().unwrap_or_default();
                                    // (interpolated as the filter does: polar, end values held)
                                    let (m, ph) = interp(&pts, v);
                                    (h, C::polar(m, ph))
                                })
                                .collect();
                            let (a, noise) = p.pc_stroke(i, v, fwd, &corr, chip, half)?;
                            let disp_harm = a.values().map(|z| z.abs().powi(2)).sum::<f64>().sqrt();
                            let sp = std::mem::take(&mut p.pc_last_spec);
                            let band_hi = sp.last().map(|q| q.0).unwrap_or(FMAX_BAND);
                            let disp_band =
                                (sp.iter().filter(|q| q.0 >= BAND_LO).map(|q| q.1 * q.1).sum::<f64>() / 2.0 / HANN_ENBW).sqrt();
                            let acc_s = spec
                                .entry((name.clone(), (v * 1000.0) as u64, on))
                                .or_insert_with(|| vec![(0.0, 0); edges.len() - 1]);
                            for (b, w) in edges.windows(2).enumerate() {
                                let sel: Vec<f64> = sp.iter().filter(|q| q.0 >= w[0] && q.0 < w[1]).map(|q| q.1 * q.1).collect();
                                if !sel.is_empty() {
                                    acc_s[b].0 += sel.iter().sum::<f64>() / sel.len() as f64;
                                    acc_s[b].1 += 1;
                                }
                            }
                            strokes.push(json!({"stepper": name, "rep": rep, "speed": v, "dir": if fwd { 1 } else { -1 },
                                "arm": if on { "on" } else { "off" },
                                "disp_h": a.iter().map(|(h, z)| (h.to_string(), json!(z.abs()))).collect::<serde_json::Map<_, _>>(),
                                "noise_h": noise.iter().map(|(h, x)| (h.to_string(), json!(x))).collect::<serde_json::Map<_, _>>(),
                                "z_h": a.iter().map(|(h, z)| (h.to_string(), json!([z.re, z.im]))).collect::<serde_json::Map<_, _>>(),
                                "disp_harm": disp_harm, "disp_band": disp_band, "band_hz": [BAND_LO, (band_hi * 10.0).round() / 10.0],
                                "out_of_band": harmonics.iter().filter(|h| !a.contains_key(h)).collect::<Vec<_>>()}));
                            p.pc_recent(json!({"m": "ver", "s": name, "v": v, "d": if fwd { 1 } else { -1 },
                                "on": on, "arm": if on { "on" } else { "off" }, "r": rep,
                                "harm": (disp_harm * 1000.0).round() / 1000.0, "band": (disp_band * 1000.0).round() / 1000.0}));
                            for (h, z) in a {
                                acc[on as usize].entry(h).or_default().push(z.abs());
                            }
                        }
                    }
                }
                let rss = |m: &BTreeMap<u8, Vec<f64>>| -> f64 {
                    m.values()
                        .map(|v| {
                            let mean = v.iter().sum::<f64>() / v.len() as f64;
                            mean * mean
                        })
                        .sum::<f64>()
                        .sqrt()
                };
                let (off, on) = (rss(&acc[0]), rss(&acc[1]));
                sums[0] += off * off;
                sums[1] += on * on;
                let per_h: Vec<String> = harmonics
                    .iter()
                    .filter_map(|h| {
                        let m = |a: &BTreeMap<u8, Vec<f64>>| a.get(h).map(|v| v.iter().sum::<f64>() / v.len() as f64);
                        Some(format!("H{h} {:.2}->{:.2}", m(&acc[0])?, m(&acc[1])?))
                    })
                    .collect();
                p.respond_info(
                    &format!(
                        "{name} {v} mm/s: motor harmonics {off:.2} -> {on:.2} um ({:+.0} %), {}",
                        if off > 0.0 { 100.0 * (on - off) / off } else { 0.0 },
                        per_h.join(", ")
                    ),
                    true,
                );
                speeds_of.entry(name.clone()).or_default().push(v);
                by_arm.entry(name.clone()).or_default();
                rows.push(json!({"stepper": name, "speed": v, "off_um": off, "on_um": on,
                    "per_harmonic": harmonics.iter().filter_map(|h| {
                        let m = |a: &BTreeMap<u8, Vec<f64>>| a.get(h).map(|v| v.iter().sum::<f64>() / v.len() as f64);
                        Some((h.to_string(), json!([m(&acc[0])?, m(&acc[1])?])))
                    }).collect::<serde_json::Map<_, _>>()}));
            }
        }
        Ok(())
    })();
    p.set_velocity_limit(lim.0, lim.1, lim.2, lim.3);
    p.pc_run_end("verification", &only, &r);
    // the correction as it was (on when calibrated: the verification ends with it on)
    let _ = p.pc_enable();
    r?;
    let (off, on) = (sums[0].sqrt(), sums[1].sqrt());
    let change = if off > 0.0 { 100.0 * (on - off) / off } else { 0.0 };
    p.respond_info(
        &format!("phase correction verified: motor harmonics, all speeds (RSS): {off:.2} -> {on:.2} um ({change:+.0} %)"),
        true,
    );
    let stamp = session_stamp();
    let dir = p.pc()?.results_dir.clone();
    let _ = std::fs::create_dir_all(&dir);
    // the plugin's verification report (schema 3): a row per stroke, the per-speed figures per arm
    let on_arm: serde_json::Map<String, Value> = by_arm
        .keys()
        .map(|n| {
            let sp = speeds_of.get(n).cloned().unwrap_or_default();
            (
                n.clone(),
                json!({"disp_harm": compare(&strokes, n, &sp, "disp_harm"), "disp_band": compare(&strokes, n, &sp, "disp_band")}),
            )
        })
        .collect();
    let mut spectra = serde_json::Map::new();
    for (n, sp) in &speeds_of {
        let per_arm = |on: bool| -> Value {
            json!(sp
                .iter()
                .map(|v| {
                    spec.get(&(n.clone(), (v * 1000.0) as u64, on))
                        .map(|b| {
                            b.iter()
                                .map(|(x, c)| {
                                    if *c > 0 {
                                        json!(((x / *c as f64).sqrt() * 1e5).round() / 1e5)
                                    } else {
                                        Value::Null
                                    }
                                })
                                .collect::<Vec<_>>()
                        })
                        .unwrap_or_default()
                })
                .collect::<Vec<_>>())
        };
        let i = p.pc()?.steppers.iter().position(|s| &s.name == n).unwrap_or(0);
        spectra.insert(n.clone(), json!({"edges": edges.iter().map(|e| (e * 100.0).round() / 100.0).collect::<Vec<_>>(),
            "speeds": sp, "period_mm": p.pc_period(i), "harmonics": harmonics, "arms": {"off": per_arm(false), "on": per_arm(true)}}));
    }
    let tid: serde_json::Map<String, Value> = p.pc()?.tables.iter().map(|(n, t)| (n.clone(), json!(tables_id(t)))).collect();
    let rep = json!({"schema": 3, "type": "verify", "session": stamp, "rows": strokes, "summary": rows, "spectra": spectra,
                     "sweep": null, "worse": null, "unreadable": null, "disturbed": null, "moves": null,
                     "repeats": repeats, "arms": ["off", "on"], "reference": "off", "by_arm": {"on": on_arm},
                     "motor_harmonics": p.pc()?.steppers.iter().map(|s| (s.name.clone(), json!(harmonics))).collect::<serde_json::Map<_, _>>(),
                     "groups": {}, "where": {}, "link": {}, "tables_id": tid, "meta": p.pc_meta(),
                     "off_um": off, "on_um": on, "change_pct": change});
    let fname = format!("verify-{stamp}.json");
    let _ = std::fs::write(format!("{dir}/{fname}"), serde_json::to_string_pretty(&rep).unwrap());
    p.pc_mut()?.last_report_name = Some(fname.clone());
    p.pc_mut()?.last_report = Some(rep);
    // the run's outcome names its report (the report is written after the run ended)
    if let Some(r) = p.pc_mut()?.last_run.as_mut() {
        r["report"] = json!(fname);
    }
    Ok(())
}

/// "YYYY-MM-DD HH:MM:SS" (UTC) of a Unix time.
fn chrono_like(t: f64) -> String {
    let secs = t as i64;
    let (days, rem) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    // civil from days (Howard Hinnant's algorithm)
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}", rem / 3600, rem / 60 % 60, rem % 60)
}

/// A report's session name, as the plugin writes it: YYYYMMDD-HHMMSS.
fn session_stamp() -> String {
    chrono_like(wall()).replace(['-', ':'], "").replace(' ', "-")
}

/// The host's wall clock (s), for the reports and the progress.
fn wall() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// SHA-1 of a byte string (for the plugin's tables_id).
fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0];
    let mut msg = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bits.to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([chunk[4 * i], chunk[4 * i + 1], chunk[4 * i + 2], chunk[4 * i + 3]]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let (mut a, mut b, mut c, mut d, mut e) = (h[0], h[1], h[2], h[3], h[4]);
        for (i, wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | (!b & d), 0x5A827999),
                20..=39 => (b ^ c ^ d, 0x6ED9EBA1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1BBCDC),
                _ => (b ^ c ^ d, 0xCA62C1D6),
            };
            let t = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(*wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = t;
        }
        for (x, y) in h.iter_mut().zip([a, b, c, d, e]) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 20];
    for (i, x) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&x.to_be_bytes());
    }
    out
}

/// A float as Python's json.dumps writes float("%.9g" % x): nine significant digits, then the shortest
/// repr ("10.0", "0.02636", "1e-05").
fn py_float(x: f64) -> String {
    let r: f64 = format!("{x:.8e}").parse().unwrap_or(x);
    if r == 0.0 {
        return if r.is_sign_negative() { "-0.0".into() } else { "0.0".into() };
    }
    let e = r.abs().log10().floor() as i32;
    if !(-4..16).contains(&e) {
        // Python's repr: mantissa e[+-]XX, two exponent digits at least
        let t = format!("{r:e}");
        let (m, ex) = t.split_once('e').unwrap_or((&t, "0"));
        let n: i32 = ex.parse().unwrap_or(0);
        return format!("{m}e{}{:02}", if n < 0 { '-' } else { '+' }, n.abs());
    }
    format!("{r:?}")
}

/// The plugin's tables_id (profiles.tables_id): the first ten hex digits of the SHA-1 of the canonical
/// JSON of [[dir, h, [[speed, mag, phase], ...]] for dir 0, 1 and each harmonic in order], so that a report
/// of either host names the same tables the same way.
fn tables_id(t: &Tables) -> String {
    let mut harmonics: Vec<u8> = t.iter().flat_map(|m| m.keys().copied()).collect();
    harmonics.sort();
    harmonics.dedup();
    let mut parts = Vec::new();
    for (d, td) in t.iter().enumerate() {
        for h in &harmonics {
            let pts: Vec<String> = td
                .get(h)
                .map(|v| {
                    v.iter()
                        .map(|q| format!("[{},{},{}]", py_float(q.0), py_float(q.1), py_float(q.2)))
                        .collect()
                })
                .unwrap_or_default();
            parts.push(format!("[{d},{h},[{}]]", pts.join(",")));
        }
    }
    let canon = format!("[{}]", parts.join(","));
    sha1(canon.as_bytes())[..5].iter().map(|b| format!("{b:02x}")).collect()
}

impl Printer {
    /// printer.phase_correction: the plugin's status object, the fields its panels read (docs/status.md).
    pub fn pc_status(&mut self) -> Option<mkl_jinja::Value> {
        let pc = self.pc.as_ref()?;
        let names: Vec<String> = pc.steppers.iter().map(|s| s.name.clone()).collect();
        let obj = |f: &dyn Fn(&str) -> Value| -> Value { Value::Object(names.iter().map(|n| (n.clone(), f(n))).collect()) };
        let chip = self.pc_accel_chip().ok().map(|c| self.accel.chips[c].name.clone());
        let cfgdir = std::path::Path::new(&self.kx.args.config_file)
            .parent()
            .map(|p| p.to_path_buf())
            .unwrap_or_default();
        let results_path = std::path::Path::new(&pc.results_dir)
            .strip_prefix(&cfgdir)
            .ok()
            .map(|p| p.to_string_lossy().to_string());
        let saved = std::fs::metadata(&pc.profile_path)
            .and_then(|m| m.modified())
            .ok()
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| chrono_like(d.as_secs_f64()));
        let prev = format!("{}.prev.json", pc.profile_path.trim_end_matches(".json"));
        let previous = std::fs::metadata(&prev)
            .and_then(|m| m.modified())
            .ok()
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| chrono_like(d.as_secs_f64()));
        // the default speeds per motor, as the panels prefill their dialogs
        let mut defaults = serde_json::Map::new();
        for (i, s) in pc.steppers.iter().enumerate() {
            let per = self.pc_period(i);
            let sp = |hz: &[f64]| hz.iter().map(|f| (f * per * 10.0).round() / 10.0).collect::<Vec<_>>();
            let un = if matches!(
                self.steppers[s.st].kin,
                mkl_motion::itersolve::Kin::CoreXyPlus | mkl_motion::itersolve::Kin::CoreXyMinus
            ) {
                // (the plugin's figure)
                #[allow(clippy::approx_constant)]
                0.7071
            } else {
                1.0
            };
            defaults.insert(
                s.name.clone(),
                json!({"calibration": sp(&DEFAULT_SPEEDS_HZ), "verify": sp(&VERIFY_SPEEDS_HZ), "period_mm": per, "un": un}),
            );
        }
        let top = self.th.max_velocity;
        let _per = if pc.steppers.is_empty() { 0.8 } else { self.pc_period(0) };
        let v = json!({
            "version": "0.16.0 (microklippy port)",
            "enabled": pc.enabled,
            "active": obj(&|n| json!(pc.enabled && pc.tables.contains_key(n) && pc.steppers.iter().any(|s| s.name == n && s.moff.is_some()))),
            "steppers": names,
            "harmonics": pc.harmonics,
            "motor_harmonics": obj(&|_| json!(pc.harmonics)),
            "groups": {}, "trim": {}, "group_notes": [],
            "calibrating": pc.calibrating,
            "profile": pc.profile_path,
            "profile_ok": true, "profile_problems": {}, "profile_notes": {}, "profile_error": null, "forced": false,
            "models": obj(&|n| if pc.tables.contains_key(n) { json!("table") } else { Value::Null }),
            "capabilities": obj(&|_| json!({"shift_timing": true, "phase_ref": true, "lut_static": false, "quadrature_trim": false, "direct": false})),
            "stuck": {}, "reversed": [],
            "saved": saved,
            "broken": null,
            "link": {},
            "progress": pc.progress,
            "recent": pc.recent,
            "live": null,
            "last_report": pc.last_report_name,
            "last_run": pc.last_run,
            "tables_id": obj(&|n| pc.tables.get(n).map(|t| json!(tables_id(t))).unwrap_or(Value::Null)),
            "tables_id_profile": {},
            "previous": previous,
            "checks": {"numpy": true, "accelerometer": chip.is_some(), "auto_enable": pc.auto_enable,
                       "accel": obj(&|_| json!({"chip": chip, "source": if pc.accel_chip.is_some() { "accel_chip" } else { "[resonance_tester]" }, "found": chip.is_some()}))},
            "plots": {"matplotlib": false, "why": "microklippy draws no PNG graphs (the panel draws the reports)", "drawing": [], "error": null},
            "sources": obj(&|_| Value::Null),
            "calibrate": obj(&|n| json!({"tables": if pc.tables.contains_key(n) { "single" } else { "none" }, "merge": "not in microklippy"})),
            "speeds": {"calibration": null, "verify": null, "max_speed": pc.max_speed.min(top), "max_points": 31, "merge": false,
                       "kinematics": if self.corexy { "corexy" } else { "cartesian" },
                       "sec_per_speed": {"calibration": 30.0, "split": 65.0, "verify": 25.2}, "defaults": defaults},
            "settings": self.pc_settings_json(),
            "results_root": if results_path.is_some() { json!("config") } else { Value::Null },
            "results_path": results_path,
        });
        Some(crate::api::from_serde(&v))
    }

    /// The measurement settings for the panel's Settings tab (microklippy takes them from printer.cfg only).
    fn pc_settings_json(&self) -> Value {
        let pc = self.pc.as_ref().unwrap();
        let chip = self.pc_accel_chip().ok().map(|c| self.accel.chips[c].name.clone());
        let c = self.pc_center();
        let _ = (&chip, c);
        let values = json!({"calibration_speeds": null, "verify_speeds": null,
                            "calibration_center": pc.center, "calibration_z_height": pc.z_height,
                            "calibration_max_speed": pc.max_speed, "calibration_accel": pc.calibration_accel,
                            "calibration_travel_speed": pc.travel_speed, "calibration_margin": pc.margin,
                            "calibration_model": "table", "accel_chip": pc.accel_chip, "motor_accel_chips": {},
                            "keep_raw": false, "live_speed": 40.0, "live_strokes": 24, "vibration_test": "auto",
                            "plot_theme": "light"});
        let sources: serde_json::Map<String, Value> = values
            .as_object()
            .unwrap()
            .keys()
            .map(|k| (k.clone(), json!("printer.cfg")))
            .collect();
        json!({"values": values, "sources": sources, "config": values, "file": format!("{}/settings.json", pc.results_dir),
               "problem": "microklippy takes the settings from printer.cfg; the panel cannot change them",
               "accel_chips": self.accel.chips.iter().map(|c| c.name.clone()).collect::<Vec<_>>()})
    }

    /// The plugin's API endpoints (Moonraker: POST /printer/phase_correction/...). None: not one of them.
    pub fn pc_endpoint(&mut self, method: &str, _params: &mkl_jinja::Value) -> Option<PResult<mkl_jinja::Value>> {
        self.pc.as_ref()?;
        let r = match method {
            // the G-code queue is busy while a measurement runs: its stop comes this way
            "phase_correction/stop" | "phase_correction/live_stop" => {
                let pc = self.pc.as_mut().unwrap();
                let running = pc.progress.is_some();
                pc.stop = running;
                json!({"stopping": running})
            }
            "phase_correction/settings" => json!({"changed": [], "settings": self.pc_settings_json()}),
            // the Vibration test dialog: Shake&Tune and Wobblescope are not in microklippy
            "phase_correction/vibration_test" => json!({
                "setting": "auto",
                "tools": {"shaketune": {"ok": false, "why": "Shake&Tune runs inside Klipper's Python; microklippy does not have it"},
                          "wobblescope": {"ok": false, "why": "not in microklippy", "version": null}},
                "auto": null, "run_s": {}}),
            _ => return None,
        };
        Some(Ok(crate::api::from_serde(&r)))
    }

    pub fn pc_endpoint_names(&self) -> Vec<String> {
        if self.pc.is_none() {
            return Vec::new();
        }
        [
            "phase_correction/stop",
            "phase_correction/live_stop",
            "phase_correction/settings",
            "phase_correction/vibration_test",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect()
    }

    /// A measurement's progress, for the panels.
    #[allow(clippy::too_many_arguments)]
    fn pc_progress(&mut self, mode: &str, stepper: &str, index: usize, total: usize, speed: f64, fwd: bool, speeds: &[f64]) {
        self.pc_progress_x(mode, stepper, index, total, speed, fwd, speeds, json!({}));
    }

    #[allow(clippy::too_many_arguments)]
    fn pc_progress_x(
        &mut self,
        mode: &str,
        stepper: &str,
        index: usize,
        total: usize,
        speed: f64,
        fwd: bool,
        speeds: &[f64],
        extra: Value,
    ) {
        let pc = self.pc.as_mut().unwrap();
        let elapsed = wall() - pc.started;
        let eta = if index > 0 {
            Some(elapsed / index as f64 * (total - index) as f64)
        } else {
            None
        };
        pc.progress = Some(
            json!({"mode": mode, "stepper": stepper, "index": index + 1, "total": total, "speed": speed,
                                  "dir": if fwd { 1 } else { -1 }, "elapsed": (elapsed * 10.0).round() / 10.0,
                                  "eta": eta.map(|e| (e * 10.0).round() / 10.0), "speeds": speeds}),
        );
        if let (Some(Value::Object(m)), Value::Object(x)) = (pc.progress.as_mut(), extra) {
            m.extend(x);
        }
    }

    fn pc_recent(&mut self, entry: Value) {
        let pc = self.pc.as_mut().unwrap();
        pc.recent.push(entry);
        let n = pc.recent.len();
        if n > 96 {
            pc.recent.drain(..n - 96);
        }
    }

    /// The measurement's start and end for the status (calibrating, progress, last_run, stop).
    fn pc_run_begin(&mut self, mode: &str, stepper: &str) {
        let pc = self.pc.as_mut().unwrap();
        pc.started = wall();
        pc.stop = false;
        pc.recent.clear();
        pc.progress = Some(json!({"mode": mode, "stepper": stepper, "index": 0, "total": 0, "elapsed": 0.0}));
    }

    fn pc_run_end(&mut self, mode: &str, stepper: &str, r: &PResult<()>) {
        let pc = self.pc.as_mut().unwrap();
        pc.calibrating = None;
        pc.progress = None;
        pc.stop = false;
        let stopped = r.as_ref().err().is_some_and(|e| e.contains("stopped on request"));
        pc.last_run = Some(json!({"mode": mode, "started": chrono_like(pc.started),
                                  "stepper": if stepper.is_empty() { Value::Null } else { json!(stepper) },
                                  "finished": chrono_like(wall()), "ok": r.is_ok(), "error": r.as_ref().err(),
                                  "stopped": stopped, "report": pc.last_report_name, "warnings": []}));
    }

    /// The reports' meta: when, what made them, the motors.
    fn pc_meta(&self) -> Value {
        let pc = self.pc.as_ref().unwrap();
        let mut st = serde_json::Map::new();
        for (i, s) in pc.steppers.iter().enumerate() {
            st.insert(
                s.name.clone(),
                json!({"step_dist": self.pc_step_dist(i), "dir_inverted": self.steppers[s.st].invert_dir,
                "phases": self.pc_phases(i), "driver": "tmc2209", "period_mm": self.pc_period(i)}),
            );
        }
        let t = chrono_like(wall());
        json!({"time": t, "plugin": "0.16.0 (microklippy port)", "software": format!("microklippy {}", env!("CARGO_PKG_VERSION")),
               "firmware": "Klipper", "kinematics": if self.corexy { "corexy" } else { "cartesian" },
               "harmonics": pc.harmonics, "steppers": st})
    }

    fn pc_check_stop(&self) -> PResult<()> {
        let Some(pc) = self.pc.as_ref().filter(|pc| pc.stop) else {
            return Ok(());
        };
        // (the plugin's words, which the panels show)
        let pr = pc.progress.clone().unwrap_or(Value::Null);
        let mode = pr["mode"].as_str().unwrap_or("measurement").to_string();
        let done = pr["index"].as_u64().unwrap_or(1).saturating_sub(1);
        let total = pr["total"].as_u64().unwrap_or(0);
        let tail = match mode.as_str() {
            "calibration" => " - the previous calibration is kept",
            "verification" => " - no report; the correction state is restored",
            _ => "",
        };
        Err(format!(
            "phase correction {mode} stopped on request after {done} of {total} points{tail}"
        ))
    }
}

// ---- the plugin's verification statistics (metrics.py and verify.compare())

const T95: [f64; 20] = [
    12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110,
    2.101, 2.093, 2.086,
];

/// ln(on/off) per block -> (change, [lo, hi]): the geometric mean change with a 95 % t interval.
fn log_ratio_ci(lr: &[f64]) -> (Value, Value) {
    let n = lr.len();
    if n == 0 {
        return (Value::Null, json!([null, null]));
    }
    let mean = lr.iter().sum::<f64>() / n as f64;
    if n < 2 {
        return (json!(mean.exp() - 1.0), json!([null, null]));
    }
    let sd = (lr.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / (n - 1) as f64).sqrt();
    let df = n - 1;
    let t = if df <= T95.len() {
        T95[df - 1]
    } else {
        1.96 + 2.4 / df as f64
    };
    let half = t * sd / (n as f64).sqrt();
    (
        json!(mean.exp() - 1.0),
        json!([(mean - half).exp() - 1.0, (mean + half).exp() - 1.0]),
    )
}

/// The mean of y over ln(speed) (trapezoids).
fn log_avg(pts: &[(f64, f64)]) -> Option<f64> {
    let mut p: Vec<(f64, f64)> = pts.iter().copied().filter(|q| q.0 > 0.0).collect();
    p.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    if p.is_empty() {
        return None;
    }
    if p.len() == 1 || p[p.len() - 1].0 == p[0].0 {
        return Some(p.iter().map(|q| q.1).sum::<f64>() / p.len() as f64);
    }
    let a: f64 = p.windows(2).map(|w| (w[0].1 + w[1].1) / 2.0 * (w[1].0 / w[0].0).ln()).sum();
    Some(a / (p[p.len() - 1].0 / p[0].0).ln())
}

/// verify.compare(): per speed the paired change of the arm against "off" (a block = a repeat, its two
/// directions' log ratios averaged), the overall change, the weakest and best speed, the total.
fn compare(rows: &[Value], name: &str, speeds: &[f64], metric: &str) -> Value {
    // (rep, speed) -> [(off, on)] for the same repeat, speed and direction
    let mut val: BTreeMap<(i64, u64, i64, bool), f64> = BTreeMap::new();
    for r in rows.iter().filter(|r| r["stepper"] == json!(name)) {
        let Some(x) = r[metric].as_f64() else { continue };
        let key = (
            r["rep"].as_i64().unwrap_or(0),
            (r["speed"].as_f64().unwrap_or(0.0) * 1000.0) as u64,
            r["dir"].as_i64().unwrap_or(0),
            r["arm"] == json!("on"),
        );
        val.insert(key, x);
    }
    let mut pairs: BTreeMap<(i64, u64), Vec<(f64, f64)>> = BTreeMap::new();
    for (&(k, v, d, on), &x) in &val {
        if on {
            continue;
        }
        if let Some(&y) = val.get(&(k, v, d, true)) {
            if x > 0.0 && y > 0.0 {
                pairs.entry((k, v)).or_default().push((x, y));
            }
        }
    }
    let mut cells = Vec::new();
    let mut allr = Vec::new();
    for &v in speeds {
        let vk = (v * 1000.0) as u64;
        let mut lr = Vec::new();
        let (mut offs, mut ons) = (Vec::new(), Vec::new());
        for ((_, sv), p) in &pairs {
            if *sv != vk {
                continue;
            }
            lr.push(p.iter().map(|(x, y)| (y / x).ln()).sum::<f64>() / p.len() as f64);
            offs.extend(p.iter().map(|q| q.0));
            ons.extend(p.iter().map(|q| q.1));
        }
        allr.extend(lr.iter().copied());
        let mean = |v: &Vec<f64>| {
            if v.is_empty() {
                Value::Null
            } else {
                json!(v.iter().sum::<f64>() / v.len() as f64)
            }
        };
        let (change, ci) = log_ratio_ci(&lr);
        cells.push(
            json!({"speed": v, "pairs": offs.len(), "blocks": lr.len(), "off_um": mean(&offs), "on_um": mean(&ons),
                          "change": change, "ci": ci}),
        );
    }
    let overall = if allr.is_empty() {
        Value::Null
    } else {
        json!((allr.iter().sum::<f64>() / allr.len() as f64).exp() - 1.0)
    };
    let mut out = json!({"cells": cells, "overall": overall});
    // metrics.summarize(): the weakest and the best speed
    let valid: Vec<&Value> = cells
        .iter()
        .filter(|c| c["change"].is_f64() && c["off_um"].is_f64() && c["on_um"].is_f64())
        .collect();
    if !valid.is_empty() {
        let pick = |c: &Value| json!({"speed": c["speed"], "change": c["change"], "off_um": c["off_um"], "on_um": c["on_um"]});
        let ch = |c: &&Value| c["change"].as_f64().unwrap_or(0.0);
        let worst = valid
            .iter()
            .copied()
            .max_by(|a, b| ch(a).partial_cmp(&ch(b)).unwrap())
            .unwrap();
        let best = valid
            .iter()
            .copied()
            .min_by(|a, b| ch(a).partial_cmp(&ch(b)).unwrap())
            .unwrap();
        out["worst"] = pick(worst);
        out["best"] = pick(best);
    }
    // total: per repeat block the log-speed averages, then their log ratio's mean and interval
    let reps: std::collections::BTreeSet<i64> = pairs.keys().map(|k| k.0).collect();
    let (mut lr, mut offs, mut ons) = (Vec::new(), Vec::new(), Vec::new());
    for k in reps {
        let sp: Vec<(f64, &Vec<(f64, f64)>)> = speeds
            .iter()
            .filter_map(|&v| pairs.get(&(k, (v * 1000.0) as u64)).map(|p| (v, p)))
            .collect();
        let off = log_avg(
            &sp.iter()
                .map(|(v, p)| (*v, p.iter().map(|q| q.0).sum::<f64>() / p.len() as f64))
                .collect::<Vec<_>>(),
        );
        let on = log_avg(
            &sp.iter()
                .map(|(v, p)| (*v, p.iter().map(|q| q.1).sum::<f64>() / p.len() as f64))
                .collect::<Vec<_>>(),
        );
        if let (Some(a), Some(b)) = (off, on) {
            if a > 0.0 && b > 0.0 {
                lr.push((b / a).ln());
                offs.push(a);
                ons.push(b);
            }
        }
    }
    let (change, ci) = log_ratio_ci(&lr);
    let m = |v: &Vec<f64>| {
        if v.is_empty() {
            Value::Null
        } else {
            json!(v.iter().sum::<f64>() / v.len() as f64)
        }
    };
    out["total"] = json!({"change": change, "ci": ci, "off_um": m(&offs), "on_um": m(&ons)});
    out
}

/// The log bins of the saved spectra (numpy.geomspace(15, 1500, 101)).
fn spec_edges() -> Vec<f64> {
    (0..101)
        .map(|i| SPEC_LO * (SPEC_HI / SPEC_LO).powf(i as f64 / 100.0))
        .collect()
}

/// A table at speed `v`: polar interpolation, end values held (as the filter does).
fn interp(pts: &[(f64, f64, f64)], v: f64) -> (f64, f64) {
    let n = pts.len();
    if n == 0 {
        return (0.0, 0.0);
    }
    if n == 1 || v <= pts[0].0 {
        return (pts[0].1, pts[0].2);
    }
    if v >= pts[n - 1].0 {
        return (pts[n - 1].1, pts[n - 1].2);
    }
    let j = pts.iter().position(|p| p.0 >= v).unwrap_or(n - 1).max(1);
    let u = (v - pts[j - 1].0) / (pts[j].0 - pts[j - 1].0);
    (
        pts[j - 1].1 + u * (pts[j].1 - pts[j - 1].1),
        pts[j - 1].2 + u * (pts[j].2 - pts[j - 1].2),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_fit_finds_a_linear_response() {
        let (d, g) = (C::new(0.8, -0.3), C::new(-40.0, 25.0));
        let p: Vec<C> = (0..4)
            .map(|k| if k == 0 { C::default() } else { probe(k, 0, PROBE_MAG) })
            .collect();
        let a: Vec<C> = p.iter().map(|x| d.add(g.mul(*x))).collect();
        let (d2, g2, rms) = fit(&p, &a);
        assert!(d2.sub(d).abs() < 1e-9 && g2.sub(g).abs() < 1e-9 && rms < 1e-9);
        // the correction cancels the response
        let c = C::default().sub(d2.div(g2));
        assert!(d.add(g.mul(c)).abs() < 1e-9);
    }

    #[test]
    fn sha1_and_the_plugins_float_form() {
        let h: String = sha1(b"abc").iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(h, "a9993e364706816aba3e25717850c26c9cd0d89d");
        assert_eq!(py_float(10.0), "10.0");
        assert_eq!(py_float(0.02636), "0.02636");
        assert_eq!(py_float(-2.3537), "-2.3537");
        assert_eq!(py_float(0.00001), "1e-05");
    }

    #[test]
    fn phases_are_made_continuous() {
        let mut t = vec![(10.0, 0.01, 3.0), (20.0, 0.01, -3.0), (30.0, 0.01, 2.9)];
        continuous(&mut t);
        assert!((t[1].2 - (-3.0 + TAU)).abs() < 1e-12 && (t[2].2 - 2.9).abs() < 1e-12);
    }

    #[test]
    fn interpolation_holds_the_ends() {
        let t = vec![(10.0, 0.01, 0.0), (20.0, 0.03, 1.0)];
        assert_eq!(interp(&t, 5.0), (0.01, 0.0));
        assert_eq!(interp(&t, 25.0), (0.03, 1.0));
        let (m, p) = interp(&t, 15.0);
        assert!((m - 0.02).abs() < 1e-12 && (p - 0.5).abs() < 1e-12);
    }
}
