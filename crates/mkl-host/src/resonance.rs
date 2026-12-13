// Resonance tests and input shaper calibration: TEST_RESONANCES,
// SHAPER_CALIBRATE and MEASURE_AXES_NOISE; the input shaper switched off
// while the head is shaken and back on after; UPDATE_INPUT_SHAPER, and the
// input shaper created after a calibration on a printer that had none.
//
// Follows Klipper's klippy/extras/resonance_tester.py, shaper_calibrate.py
// (Copyright (C) 2020 Dmitry Butyugin <dmbutyugin@google.com>) and
// input_shaper.py (Copyright (C) 2019-2020 Kevin O'Connor
// <kevin@koconnor.net>, Dmitry Butyugin), GPLv3, as Creality ship them in the
// K1 firmware 1.3.3.46: SHAPER_CALIBRATE AXIS=y also sets X, the result is
// saved with CXSAVE_CONFIG and put to use at once, and with `low_mem` (the
// default) the samples go through shared memory to the firmware's own PSD
// program, /usr/bin/calc_psd, as stock does. Where that program is missing
// (a desktop, another printer) the PSD is computed here (shaper_calibrate.rs).
// On the mainline profile, the Y-to-X copy, CXSAVE_CONFIG, UPDATE_INPUT_SHAPER and
// using the result at once are off; the fit itself is still v0.11's (not yet
// rebased onto v0.14's shaper_calibrate.py).

use crate::adxl345::QueryHelper;
use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use crate::shaper_calibrate::{self as sc, CalibrationData, CalibrationResult};
use mkl_motion::trapq::mm64_to_pos;
use mkl_time::{ms, HOST_HZ};

const CALC_PSD: &str = "/usr/bin/calc_psd";
const SHM_DIR: &str = "/dev/shm";

pub struct ResonanceTester {
    pub move_speed: f64,
    pub min_freq: f64,
    pub max_freq: f64,
    pub accel_per_hz: f64,
    pub hz_per_sec: f64,
    pub probe_points: Vec<[f64; 3]>,
    pub low_mem: bool,
    /// (chip axis, chip name)
    pub accel_chip_names: Vec<(String, String)>,
    pub max_smoothing: Option<f64>,
    // prepare_test()'s
    freq_start: f64,
    freq_end: f64,
}

#[derive(Clone)]
struct TestAxis {
    name: String,
    vib_dir: (f64, f64),
}

impl TestAxis {
    fn axis(a: &str) -> Self {
        TestAxis {
            name: a.to_string(),
            vib_dir: if a == "x" { (1., 0.) } else { (0., 1.) },
        }
    }
    fn dir(x: f64, y: f64) -> Self {
        let s = (x * x + y * y).sqrt();
        // the name keeps the direction as given
        TestAxis {
            name: format!("axis={x:.3},{y:.3}"),
            vib_dir: (x / s, y / s),
        }
    }
    fn matches(&self, chip_axis: &str) -> bool {
        (self.vib_dir.0 != 0. && chip_axis.contains('x')) || (self.vib_dir.1 != 0. && chip_axis.contains('y'))
    }
    fn point(&self, l: f64) -> (f64, f64) {
        (self.vib_dir.0 * l, self.vib_dir.1 * l)
    }
}

pub fn time_stamp() -> String {
    crate::prtouch::local_stamp()
}

/// name_suffix.replace('-', '').replace('_', '').isalnum()
pub fn is_valid_name_suffix(s: &str) -> bool {
    let t = s.replace(['-', '_'], "");
    !t.is_empty() && t.chars().all(|c| c.is_alphanumeric())
}

fn get_filename(base: &str, suffix: &str, axis: Option<&TestAxis>, point: Option<[f64; 3]>, chip: Option<&str>) -> String {
    let mut name = base.to_string();
    if let Some(a) = axis {
        name.push('_');
        name.push_str(&a.name);
    }
    if let Some(c) = chip {
        name.push('_');
        name.push_str(&c.replace(' ', "_"));
    }
    if let Some(p) = point {
        name.push_str(&format!("_{:.3}_{:.3}_{:.3}", p[0], p[1], p[2]));
    }
    name.push('_');
    name.push_str(suffix);
    format!("/tmp/{name}.csv")
}

fn parse_axis(p: &Printer, raw: &str) -> PResult<TestAxis> {
    let raw = raw.to_lowercase();
    if raw == "x" || raw == "y" {
        return Ok(TestAxis::axis(&raw));
    }
    let dirs: Vec<&str> = raw.split(',').collect();
    if dirs.len() != 2 {
        return Err(p.cx("key304", &format!("Invalid format of axiss '{raw}'"), &[&raw], None));
    }
    match (dirs[0].trim().parse::<f64>(), dirs[1].trim().parse::<f64>()) {
        (Ok(x), Ok(y)) => Ok(TestAxis::dir(x, y)),
        _ => Err(p.cx("key305", &format!("Unable to parse axis direction '{raw}'"), &[&raw], None)),
    }
}

impl Printer {
    /// [resonance_tester]
    pub fn load_resonance_tester(&mut self, sec: &str) -> PResult<()> {
        let c = &self.cfg;
        let move_speed = c.get_f64(sec, "move_speed", Some(50.))?;
        let min_freq = c.get_f64(sec, "min_freq", Some(5.))?;
        let max_freq = c.get_f64(sec, "max_freq", Some(10000. / 75.))?;
        let accel_per_hz = c.get_f64(sec, "accel_per_hz", Some(75.))?;
        let hz_per_sec = c.get_f64(sec, "hz_per_sec", Some(1.))?;
        if move_speed <= 0. {
            return Err(format!("Option 'move_speed' in section '{sec}' must be above 0.0"));
        }
        if min_freq < 1. {
            return Err(format!("Option 'min_freq' in section '{sec}' must have minimum of 1.0"));
        }
        if max_freq < min_freq || max_freq > 200. {
            return Err(format!(
                "Option 'max_freq' in section '{sec}' must be between min_freq and 200.0"
            ));
        }
        if accel_per_hz <= 0. {
            return Err(format!("Option 'accel_per_hz' in section '{sec}' must be above 0.0"));
        }
        if !(0.1..=2.).contains(&hz_per_sec) {
            return Err(format!("Option 'hz_per_sec' in section '{sec}' must be between 0.1 and 2.0"));
        }
        // getlists(seps=(',', '\n'), parser=float, count=3)
        let raw = c.get_str(sec, "probe_points")?;
        let mut probe_points = Vec::new();
        for line in raw.split('\n').map(str::trim).filter(|l| !l.is_empty()) {
            let v: Vec<f64> = line
                .split(',')
                .map(|x| x.trim().parse::<f64>())
                .collect::<Result<_, _>>()
                .map_err(|_| format!("Unable to parse option 'probe_points' in section '{sec}'"))?;
            if v.len() != 3 {
                return Err(format!("Option 'probe_points' in section '{sec}' must have 3 elements"));
            }
            probe_points.push([v[0], v[1], v[2]]);
        }
        let low_mem = c.get_bool(sec, "low_mem", Some(true))?.unwrap_or(true);
        let accel_chip_names = match c.get(sec, "accel_chip_x").map(|s| s.trim().to_string()) {
            None => vec![("xy".to_string(), c.get_str(sec, "accel_chip")?.trim().to_string())],
            Some(x) => {
                let y = c.get_str(sec, "accel_chip_y")?.trim().to_string();
                if x == y {
                    vec![("xy".to_string(), x)]
                } else {
                    vec![("x".to_string(), x), ("y".to_string(), y)]
                }
            }
        };
        let max_smoothing = c.get_opt_f64(sec, "max_smoothing")?;
        if max_smoothing.is_some_and(|m| m < 0.05) {
            return Err(format!("Option 'max_smoothing' in section '{sec}' must have minimum of 0.05"));
        }
        self.accel.tester = Some(ResonanceTester {
            move_speed,
            min_freq,
            max_freq,
            accel_per_hz,
            hz_per_sec,
            probe_points,
            low_mem,
            accel_chip_names,
            max_smoothing,
            freq_start: min_freq,
            freq_end: max_freq,
        });
        self.register_command(
            "MEASURE_AXES_NOISE",
            cmd_measure_axes_noise,
            false,
            Some("Measures noise of all enabled accelerometer chips"),
        )?;
        self.register_command(
            "TEST_RESONANCES",
            cmd_test_resonances,
            false,
            Some("Runs the resonance test for a specifed axis"),
        )?;
        self.register_command(
            "SHAPER_CALIBRATE",
            cmd_shaper_calibrate,
            false,
            Some("Simular to TEST_RESONANCES but suggest input shaper config"),
        )?;
        Ok(())
    }

    /// klippy:connect: the chips the tester uses, by name.
    fn tester_chips(&self) -> PResult<Vec<(String, usize)>> {
        let t = self.accel.tester.as_ref().ok_or("no resonance_tester")?;
        let mut v = Vec::new();
        for (axis, name) in &t.accel_chip_names {
            let i = self
                .accel_chip(name)
                .ok_or_else(|| format!("Unknown config object '{name}'"))?;
            v.push((axis.clone(), i));
        }
        Ok(v)
    }

    // ---- the input shaper's switches (input_shaper.py)

    /// [input_shaper]'s commands beyond SET_INPUT_SHAPER (registered with the core's).
    /// Creality's: on the Creality profiles only.
    pub fn register_input_shaper_extras(&mut self) -> PResult<()> {
        if !self.profile.creality {
            return Ok(());
        }
        self.register_command(
            "UPDATE_INPUT_SHAPER",
            |p, _| {
                p.update_input_shaping();
                Ok(())
            },
            false,
            Some("cmd_UPDATE_INPUT_SHAPER parameters for input shaper"),
        )
    }

    /// disable_shaping(): no shaping until enable_shaping(); the parameters are kept.
    pub fn disable_shaping(&mut self) {
        let Some(sh) = self.shapers.clone() else { return };
        if !sh.iter().any(|a| a.freq != 0.) {
            return;
        }
        self.accel.shaping_disabled = true;
        self.flush_step_generation();
        for axis in 0..2 {
            self.motion(crate::msgs::ToMotion::SetShaper {
                axis,
                pulses: mkl_motion::itersolve::Pulses::default(),
            });
        }
    }

    pub fn enable_shaping(&mut self) {
        if !self.accel.shaping_disabled {
            return;
        }
        self.accel.shaping_disabled = false;
        self.update_input_shaping();
    }

    /// Creality's SHAPER_CALIBRATE end on a printer without [input_shaper]: the section is
    /// read again from printer.cfg (now with the saved block), the shaper made and put to use.
    fn reload_input_shaper(&mut self) -> PResult<()> {
        let cfgname = self.kx.args.config_file.clone();
        let text = std::fs::read_to_string(&cfgname).map_err(|e| format!("Unable to open config file {cfgname}: {e}"))?;
        let dir = std::path::Path::new(&cfgname)
            .parent()
            .map(|p| p.to_path_buf())
            .unwrap_or_default();
        let cfg = mkl_config::Config::parse(&text, &mut |f| {
            std::fs::read_to_string(dir.join(f)).map_err(|e| format!("Include file '{f}' does not exist ({e})"))
        })?;
        if !cfg.has_section("input_shaper") {
            return Ok(());
        }
        let kind = cfg.get("input_shaper", "shaper_type").unwrap_or("mzv").to_string();
        let mut axes = Vec::new();
        for a in ["x", "y"] {
            let kind = cfg
                .get("input_shaper", &format!("shaper_type_{a}"))
                .unwrap_or(&kind)
                .to_string();
            if sc::shaper_pulses(&kind, 50., 0.1).is_none() {
                return Err(self.cx("key24", &format!("Unsupported shaper type: {kind}"), &[&kind], None));
            }
            axes.push(crate::printer::ShaperAxis {
                kind,
                freq: cfg.get_f64("input_shaper", &format!("shaper_freq_{a}"), Some(0.))?,
                damping_ratio: cfg.get_f64("input_shaper", &format!("damping_ratio_{a}"), Some(sc::DEFAULT_DAMPING_RATIO))?,
            });
        }
        self.shapers = Some([axes[0].clone(), axes[1].clone()]);
        if !self.gcode.cmds.contains_key("SET_INPUT_SHAPER") {
            self.register_command(
                "SET_INPUT_SHAPER",
                crate::gcode::cmd_set_input_shaper,
                false,
                Some("Set cartesian parameters for input shaper"),
            )?;
        }
        if !self.gcode.cmds.contains_key("UPDATE_INPUT_SHAPER") {
            self.register_input_shaper_extras()?;
        }
        Ok(())
    }

    // ---- the test

    fn prepare_test(&mut self, g: &GCmd) -> PResult<()> {
        let (min_freq, max_freq, hz) = {
            let t = self.accel.tester.as_ref().ok_or("no resonance_tester")?;
            (t.min_freq, t.max_freq, t.hz_per_sec)
        };
        let fs = g.get_float_lim(self, "FREQ_START", Some(min_freq), Some(1.), None, None, None)?;
        let fe = g.get_float_lim(self, "FREQ_END", Some(max_freq), Some(fs), Some(200.), None, None)?;
        let hz = g.get_float_lim(self, "HZ_PER_SEC", Some(hz), None, Some(2.), Some(0.), None)?;
        let t = self.accel.tester.as_mut().ok_or("no resonance_tester")?;
        t.freq_start = fs;
        t.freq_end = fe;
        t.hz_per_sec = hz;
        Ok(())
    }

    /// VibrationPulseTest.run_test(): the head shaken along the axis, the frequency rising.
    fn vibration_run_test(&mut self, axis: &TestAxis, g: &GCmd) -> PResult<()> {
        let pos = self.th.commanded_pos;
        let (x0, y0) = (crate::toolhead::pos_mm(pos[0]), crate::toolhead::pos_mm(pos[1]));
        let (freq_start, freq_end, accel_per_hz, hz_per_sec) = {
            let t = self.accel.tester.as_ref().ok_or("no resonance_tester")?;
            (t.freq_start, t.freq_end, t.accel_per_hz, t.hz_per_sec)
        };
        let mut sign = 1.;
        let mut freq = freq_start;
        let old_max_accel = self.th.max_accel;
        let old_a2d = self.th.max_accel_to_decel;
        let old_mcr = self.th.min_cruise_ratio;
        let max_accel = freq_end * accel_per_hz;
        // Klipper v0.11's ACCEL_TO_DECEL; the mainline profile's SET_VELOCITY_LIMIT (v0.14) takes
        // the same as MINIMUM_CRUISE_RATIO=0
        self.run_script(&if self.profile.creality {
            format!("SET_VELOCITY_LIMIT ACCEL={max_accel:.3} ACCEL_TO_DECEL={max_accel:.3}")
        } else {
            format!("SET_VELOCITY_LIMIT ACCEL={max_accel:.3} MINIMUM_CRUISE_RATIO=0")
        })?;
        let shaping_off = self.shapers.is_some() && g.get_int(self, "INPUT_SHAPING", Some(0))? == 0;
        if shaping_off {
            self.disable_shaping();
            self.respond_info("Disabled [input_shaper] for resonance testing", true);
        }
        self.respond_info(&format!("Testing frequency {freq:.0} Hz"), true);
        let r = (|| -> PResult<()> {
            while freq <= freq_end + 0.000001 {
                let t_seg = 0.25 / freq;
                let accel = accel_per_hz * freq;
                let max_v = accel * t_seg;
                // toolhead.cmd_M204(S=accel), not the macro
                let mcr = if self.profile.creality {
                    1. - (self.th.max_accel_to_decel / accel).min(1.)
                } else {
                    self.th.min_cruise_ratio
                };
                self.set_velocity_limit(self.th.max_velocity, accel, self.th.square_corner_velocity, mcr);
                let l = 0.5 * accel * t_seg * t_seg;
                let (dx, dy) = axis.point(l);
                let nx = x0 + sign * dx;
                let ny = y0 + sign * dy;
                let mut p = self.th.commanded_pos;
                p[0] = mm64_to_pos(nx);
                p[1] = mm64_to_pos(ny);
                self.move_to(p, max_v)?;
                p[0] = mm64_to_pos(x0);
                p[1] = mm64_to_pos(y0);
                self.move_to(p, max_v)?;
                sign = -sign;
                let old_freq = freq;
                freq += 2. * t_seg * hz_per_sec;
                if freq.floor() > old_freq.floor() {
                    self.respond_info(&format!("Testing frequency {freq:.0} Hz"), true);
                }
            }
            Ok(())
        })();
        self.run_script(&if self.profile.creality {
            format!("SET_VELOCITY_LIMIT ACCEL={old_max_accel:.3} ACCEL_TO_DECEL={old_a2d:.3}")
        } else {
            format!("SET_VELOCITY_LIMIT ACCEL={old_max_accel:.3} MINIMUM_CRUISE_RATIO={old_mcr:.3}")
        })?;
        if shaping_off {
            self.enable_shaping();
            self.respond_info("Re-enabled [input_shaper]", true);
        }
        r
    }

    /// ResonanceTester._run_test(): per point and axis, shake and collect; with `calc` the
    /// frequency response of each axis.
    #[allow(clippy::too_many_arguments)]
    fn resonance_run_test(
        &mut self,
        g: &GCmd,
        axes: &[TestAxis],
        calc: bool,
        raw_name_suffix: Option<&str>,
        accel_chips: Option<&[usize]>,
        test_point: Option<[f64; 3]>,
    ) -> PResult<Vec<Option<CalibrationData>>> {
        let mut out: Vec<Option<CalibrationData>> = vec![None; axes.len()];
        self.prepare_test(g)?;
        let points = match test_point {
            Some(p) => vec![p],
            None => self.accel.tester.as_ref().map(|t| t.probe_points.clone()).unwrap_or_default(),
        };
        let (move_speed, low_mem) = {
            let t = self.accel.tester.as_ref().ok_or("no resonance_tester")?;
            (t.move_speed, t.low_mem)
        };
        let chips = self.tester_chips()?;
        for point in &points {
            self.manual_move([Some(point[0]), Some(point[1]), Some(point[2])], move_speed)?;
            if points.len() > 1 || test_point.is_some() {
                self.respond_info(
                    &format!("Probing point ({:.3}, {:.3}, {:.3})", point[0], point[1], point[2]),
                    true,
                );
            }
            for (ai, axis) in axes.iter().enumerate() {
                self.wait_moves();
                self.dwell(ms(500));
                if axes.len() > 1 {
                    self.respond_info(&format!("Testing axis {}", axis.name), true);
                }
                let mut raw: Vec<QueryHelper> = Vec::new();
                match accel_chips {
                    None => {
                        for (chip_axis, c) in &chips {
                            if axis.matches(chip_axis) {
                                raw.push(self.accel_start_client(*c)?);
                            }
                        }
                    }
                    Some(list) => {
                        for &c in list {
                            raw.push(self.accel_start_client(c)?);
                        }
                    }
                }
                let r = self.vibration_run_test(axis, g).and_then(|_| {
                    self.collect_axis(
                        g,
                        axis,
                        ai,
                        point,
                        &points,
                        &mut raw,
                        calc,
                        raw_name_suffix,
                        accel_chips,
                        low_mem,
                        &mut out,
                    )
                });
                for h in &raw {
                    self.accel_release(h);
                }
                r?;
            }
        }
        Ok(out)
    }

    /// The end of one axis's shaking: the clients finished, raw files written, and with `calc`
    /// the frequency response added to the axis's data.
    #[allow(clippy::too_many_arguments)]
    fn collect_axis(
        &mut self,
        _g: &GCmd,
        axis: &TestAxis,
        ai: usize,
        point: &[f64; 3],
        points: &[[f64; 3]],
        raw: &mut [QueryHelper],
        calc: bool,
        raw_name_suffix: Option<&str>,
        accel_chips: Option<&[usize]>,
        low_mem: bool,
        out: &mut [Option<CalibrationData>],
    ) -> PResult<()> {
        {
            for h in raw.iter_mut() {
                self.accel_finish(h);
                if let Some(suffix) = raw_name_suffix {
                    let pt = if points.len() > 1 { Some(*point) } else { None };
                    let chip = if accel_chips.is_some() {
                        Some(h.chip_name.as_str())
                    } else {
                        None
                    };
                    let name = get_filename("raw_data", suffix, Some(axis), pt, chip);
                    self.accel_write_to_file(h, &name);
                    self.respond_info(&format!("Writing raw accelerometer data to {name} file"), true);
                }
            }
            if !calc {
                return Ok(());
            }
            for h in raw.iter() {
                if !self.accel_has_valid_samples(h) {
                    let n = h.chip_name.clone();
                    return Err(self.cx("key56", &format!("accelerometer '{n}' measured no data"), &[&n], None));
                }
                let new_data = if low_mem {
                    self.lowmem_process_accelerometer_data(h)?
                } else {
                    self.process_accelerometer_data(h)?
                };
                self.accel_release(h);
                match &mut out[ai] {
                    None => out[ai] = Some(new_data),
                    Some(d) => d.add_data(&new_data),
                }
            }
        }
        Ok(())
    }

    /// Waits for a background calculation, as the reactor runs on ("Wait for
    /// calculations.." every 5 s).
    fn wait_background<T: Send + 'static>(&mut self, rx: std::sync::mpsc::Receiver<T>, log: bool) -> PResult<T> {
        let mut last_report = crate::clock::now();
        loop {
            match rx.try_recv() {
                Ok(v) => return Ok(v),
                Err(std::sync::mpsc::TryRecvError::Disconnected) => return Err("calculation thread died".into()),
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
            let t = crate::clock::now();
            if t > last_report + 5 * HOST_HZ {
                last_report = t;
                self.respond_info("Wait for calculations..", log);
            }
            self.pause(ms(100));
        }
    }

    /// process_accelerometer_data(): the PSD computed off the planning thread.
    fn process_accelerometer_data(&mut self, h: &QueryHelper) -> PResult<CalibrationData> {
        let samples = self.accel_get_samples(h);
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            lower_priority();
            let _ = tx.send(sc::calc_freq_response(&samples));
        });
        match self.wait_background(rx, false)? {
            Some(d) => Ok(d),
            None => Err(self.cx(
                "key313",
                "Internal error processing accelerometer data <AccelQueryHelper>",
                &["<AccelQueryHelper>"],
                None,
            )),
        }
    }

    /// lowmem_process_accelerometer_data(): the samples into shared memory, the firmware's PSD
    /// program run (niced by 10), its four result arrays read back.
    fn lowmem_process_accelerometer_data(&mut self, h: &QueryHelper) -> PResult<CalibrationData> {
        if !std::path::Path::new(CALC_PSD).exists() {
            return self.process_accelerometer_data(h);
        }
        // get_samples_to_shared_mem(): an int32 byte count, then (time, x, y, z) as doubles
        let total: usize = match self.accel.clients.get(h.client) {
            Some(Some(c)) => c.msgs.iter().map(|m| m.len()).sum(),
            _ => 0,
        };
        let samples = self.accel_get_samples(h);
        let shm_size = 8 * 4 * total;
        let mut buf = vec![0u8; shm_size.max(4 + 32 * samples.len())];
        let mut count = 4usize;
        for s in &samples {
            for v in s {
                buf[count..count + 8].copy_from_slice(&v.to_le_bytes());
                count += 8;
            }
        }
        buf[0..4].copy_from_slice(&(count as i32).to_le_bytes());
        let path = format!("{SHM_DIR}/psm_samples");
        let w = {
            use std::io::Write;
            use std::os::unix::fs::OpenOptionsExt;
            std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .create(true)
                .truncate(true)
                .mode(0o600)
                .open(&path)
                .and_then(|mut f| f.write_all(&buf))
        };
        if let Err(e) = w {
            return Err(self.cx(
                "key312",
                &format!("Error in remote calculation: {e}"),
                &[&e.to_string()],
                None,
            ));
        }
        self.respond_info(&format!("shm_size: {shm_size}, double bytes count: {count}"), true);
        drop(buf);
        let child = {
            use std::os::unix::process::CommandExt;
            let mut c = std::process::Command::new(CALC_PSD);
            c.stdout(std::process::Stdio::piped()).stdin(std::process::Stdio::null());
            // SAFETY: nice() is async-signal-safe
            unsafe {
                c.pre_exec(|| {
                    libc::nice(10);
                    Ok(())
                });
            }
            c.spawn()
        };
        let ret: i32 = match child {
            Err(_) => -1,
            Ok(child) => {
                let (tx, rx) = std::sync::mpsc::channel();
                std::thread::spawn(move || {
                    let r = child.wait_with_output().map(|o| o.status.code().unwrap_or(-1)).unwrap_or(-1);
                    let _ = tx.send(r);
                });
                self.wait_background(rx, true)?
            }
        };
        if ret != 0 {
            let _ = std::fs::remove_file(&path);
            return Err(self.cx(
                "key312",
                &format!("Error in remote calculation: {ret}"),
                &[&ret.to_string()],
                None,
            ));
        }
        self.respond_info(&format!("calc_freq_response return ({ret})"), true);
        let mut arrays = Vec::new();
        for name in ["psm_freq", "psm_px", "psm_py", "psm_pz"] {
            let p = format!("{SHM_DIR}/{name}");
            match std::fs::read(&p) {
                Ok(b) => {
                    let _ = std::fs::remove_file(&p);
                    arrays.push(
                        b.chunks_exact(8)
                            .map(|c| f64::from_le_bytes(c.try_into().unwrap()))
                            .collect::<Vec<f64>>(),
                    );
                }
                Err(_) => {
                    self.respond_info(&format!("open shared memory {name} fail!"), true);
                    return Err(self.cx(
                        "key313",
                        "Internal error processing accelerometer data <AccelQueryHelper>",
                        &["<AccelQueryHelper>"],
                        None,
                    ));
                }
            }
        }
        // calc_psd removes its input; make sure the next run starts clean
        let _ = std::fs::remove_file(&path);
        let pz = arrays.pop().unwrap_or_default();
        let py = arrays.pop().unwrap_or_default();
        let px = arrays.pop().unwrap_or_default();
        let fx = arrays.pop().unwrap_or_default();
        Ok(CalibrationData::new(fx, px, py, pz))
    }

    /// find_best_shaper(): each shaper the AUTOTUNE_SHAPERS macro names fitted in the
    /// background, reported, and the best chosen.
    fn find_best_shaper(
        &mut self,
        data: &CalibrationData,
        max_smoothing: Option<f64>,
    ) -> PResult<(CalibrationResult, Vec<CalibrationResult>)> {
        let autotune = self.autotune_shapers();
        let mut all: Vec<CalibrationResult> = Vec::new();
        for (name, min_freq) in sc::INPUT_SHAPERS {
            if !autotune.iter().any(|a| a == name) {
                continue;
            }
            let d = data.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                lower_priority();
                let _ = tx.send(sc::fit_shaper(name, min_freq, &d, max_smoothing));
            });
            let s = self.wait_background(rx, false)?;
            self.respond_info(
                &format!(
                    "Fitted shaper '{}' frequency = {:.1} Hz (vibrations = {:.1}%, smoothing ~= {:.3})",
                    s.name,
                    s.freq,
                    s.vibrs * 100.,
                    s.smoothing
                ),
                true,
            );
            self.respond_info(
                &format!(
                    "To avoid too much smoothing with '{}', suggested max_accel <= {:.0} mm/sec^2",
                    s.name,
                    py_round(s.max_accel / 100.) * 100.
                ),
                true,
            );
            all.push(s);
        }
        let b = sc::choose_best(&all).ok_or("no shaper to fit (AUTOTUNE_SHAPERS lists none)")?;
        Ok((all[b].clone(), all))
    }

    /// Creality: the shapers to try, from gcode_macro AUTOTUNE_SHAPERS's variable_autotune_shapers.
    fn autotune_shapers(&self) -> Vec<String> {
        match self.cfg.get("gcode_macro AUTOTUNE_SHAPERS", "variable_autotune_shapers") {
            Some(v) => v
                .split(',')
                .map(|x| x.trim().replace('\'', ""))
                .filter(|x| !x.is_empty())
                .collect(),
            None => sc::AUTOTUNE_SHAPERS.iter().map(|s| s.to_string()).collect(),
        }
    }

    fn save_shaper_params(&mut self, axis: &str, name: &str, freq: f64) {
        if axis == "xy" {
            self.save_shaper_params("x", name, freq);
            self.save_shaper_params("y", name, freq);
            return;
        }
        self.configfile_set("input_shaper", &format!("shaper_type_{axis}"), name);
        self.configfile_set("input_shaper", &format!("shaper_freq_{axis}"), &format!("{freq:.1}"));
    }

    fn save_calibration_data(&mut self, output: &str, data: &CalibrationData, shapers: &[CalibrationResult]) -> PResult<()> {
        let csv = sc::calibration_csv(data, shapers);
        std::fs::write(output, csv).map_err(|e| {
            let es = e.to_string();
            self.cx(
                "key314",
                &format!("Error writing to file '{output}': {es}"),
                &[output, &es],
                None,
            )
        })
    }
}

/// Python 3's round(): to the nearest integer, halves to even.
fn py_round(x: f64) -> f64 {
    let r = x.round();
    if (x - x.trunc()).abs() == 0.5 {
        2. * (x / 2.).round()
    } else {
        r
    }
}

/// The calculation threads run niced, as stock's calculation processes (os.nice(10)).
fn lower_priority() {
    // SAFETY: setpriority on the calling thread only (Linux: a thread id is a process id)
    unsafe {
        let tid = libc::syscall(libc::SYS_gettid) as libc::id_t;
        let cur = libc::getpriority(libc::PRIO_PROCESS, tid);
        libc::setpriority(libc::PRIO_PROCESS, tid, (cur + 10).min(19));
    }
}

fn cmd_test_resonances(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let raw_axis = g.get(p, "AXIS", None)?;
    let axis = parse_axis(p, &raw_axis)?;
    let chips_arg = g.get_raw("CHIPS").map(|s| s.to_string());
    let point_arg = g.get_raw("POINT").map(|s| s.to_string());
    let test_point = match point_arg.filter(|s| !s.is_empty()) {
        None => None,
        Some(s) => {
            let c: Vec<&str> = s.split(',').collect();
            if c.len() != 3 {
                return Err("Invalid POINT parameter, must be 'x,y,z'".into());
            }
            let v: Result<Vec<f64>, _> = c.iter().map(|x| x.trim().parse::<f64>()).collect();
            match v {
                Ok(v) => Some([v[0], v[1], v[2]]),
                Err(_) => {
                    return Err(
                        "Invalid POINT parameter, must be 'x,y,z' where x, y and z are valid floating point numbers".into(),
                    );
                }
            }
        }
    };
    let parsed_chips = match chips_arg.filter(|s| !s.is_empty()) {
        None => None,
        Some(s) => {
            let mut v = Vec::new();
            for n in s.split(',') {
                let lookup = if n.contains("adxl345") {
                    n.trim().to_string()
                } else {
                    format!("adxl345 {}", n.trim())
                };
                let i = p
                    .accel_chip(&lookup)
                    .ok_or_else(|| format!("Unknown config object '{lookup}'"))?;
                v.push(i);
            }
            Some(v)
        }
    };
    let outputs: Vec<String> = g
        .get(p, "OUTPUT", Some("resonances"))?
        .to_lowercase()
        .split(',')
        .map(|s| s.to_string())
        .collect();
    for o in &outputs {
        if o != "resonances" && o != "raw_data" {
            return Err(p.cx(
                "key306",
                &format!("Unsupported output '{o}', only 'resonances' and 'raw_data' are supported"),
                &[o],
                None,
            ));
        }
    }
    let stamp = time_stamp();
    let suffix = g.get(p, "NAME", Some(&stamp))?;
    if !is_valid_name_suffix(&suffix) {
        return Err(p.cx("key55", "Invalid NAME parameter", &[], None));
    }
    let csv_output = outputs.iter().any(|o| o == "resonances");
    let raw_output = outputs.iter().any(|o| o == "raw_data");
    let data = p.resonance_run_test(
        g,
        std::slice::from_ref(&axis),
        csv_output,
        if raw_output { Some(suffix.as_str()) } else { None },
        parsed_chips.as_deref(),
        test_point,
    )?;
    if csv_output {
        if let Some(Some(d)) = data.into_iter().next() {
            let name = get_filename("resonances", &suffix, Some(&axis), test_point, None);
            p.save_calibration_data(&name, &d, &[])?;
            p.respond_info(&format!("Resonances data written to {name} file"), true);
        }
    }
    Ok(())
}

fn cmd_shaper_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let axis = g.get_raw("AXIS").map(|s| s.to_string());
    let mut copy_y_to_x = false;
    let axes = match axis.as_deref() {
        None | Some("") => vec![TestAxis::axis("x"), TestAxis::axis("y")],
        Some(a) if !"xy".contains(&a.to_lowercase()) => return Err(format!("Unsupported axis '{a}'")),
        Some(a) => {
            let a = a.to_lowercase();
            // the K1 line's resonance_tester copies a Y result to X; the Nebula line's does not
            if a == "y" && p.profile.creality && !p.profile.nebula {
                copy_y_to_x = true;
            }
            vec![TestAxis::axis(&a)]
        }
    };
    let default_ms = p.accel.tester.as_ref().and_then(|t| t.max_smoothing);
    let max_smoothing = match g.get_opt_float(p, "MAX_SMOOTHING")? {
        Some(v) if v < 0.05 => {
            return Err(format!(
                "Error on '{}': MAX_SMOOTHING must have minimum of 0.05",
                g.commandline
            ));
        }
        Some(v) => Some(v),
        None => default_ms,
    };
    let stamp = time_stamp();
    let suffix = g.get(p, "NAME", Some(&stamp))?;
    if !is_valid_name_suffix(&suffix) {
        return Err("Invalid NAME parameter".into());
    }
    let data = p.resonance_run_test(g, &axes, true, None, None, None)?;
    for (axis, d) in axes.iter().zip(data) {
        let Some(mut d) = d else { continue };
        p.respond_info(
            &format!("Calculating the best input shaper parameters for {} axis", axis.name),
            true,
        );
        d.normalize_to_frequencies();
        let (best, all) = p.find_best_shaper(&d, max_smoothing)?;
        p.respond_info(
            &format!(
                "Recommended shaper_type_{} = {}, shaper_freq_{} = {:.1} Hz",
                axis.name, best.name, axis.name, best.freq
            ),
            true,
        );
        p.save_shaper_params(&axis.name, &best.name, best.freq);
        let csv_name = get_filename("calibration_data", &suffix, Some(axis), None, None);
        p.save_calibration_data(&csv_name, &d, &all)?;
        if copy_y_to_x {
            p.save_shaper_params("x", &best.name, best.freq);
            let csv_x = get_filename("calibration_data", &suffix, Some(&TestAxis::axis("x")), None, None);
            p.save_calibration_data(&csv_x, &d, &all)?;
            p.respond_info(
                &format!(
                    "copy_TestAxis_y_to_x Recommended shaper_type_x = {}, shaper_freq_x = {:.1} Hz",
                    best.name, best.freq
                ),
                true,
            );
            p.respond_info(
                &format!("copy_TestAxis_y_to_x Shaper calibration data written to {csv_x} file"),
                true,
            );
        }
        p.respond_info(&format!("Shaper calibration data written to {csv_name} file"), true);
    }
    // Creality's: the result saved at once and put to use (mainline leaves both to SAVE_CONFIG)
    if p.profile.creality {
        p.run_script("CXSAVE_CONFIG")?;
        let _ = std::process::Command::new("sync").status();
        if p.shapers.is_none() {
            p.reload_input_shaper()?;
            p.run_script("UPDATE_INPUT_SHAPER")?;
            p.enable_shaping();
        }
    }
    p.respond_info(
        "The SAVE_CONFIG command will update the printer config file\nwith these parameters and restart the printer.",
        true,
    );
    Ok(())
}

fn cmd_measure_axes_noise(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let meas_time = g.get_float(p, "MEAS_TIME", Some(2.))?;
    let chips = p.tester_chips()?;
    let mut raw = Vec::new();
    for (axis, c) in &chips {
        raw.push((axis.clone(), p.accel_start_client(*c)?));
    }
    p.dwell(mkl_time::secs(meas_time));
    for (_, h) in raw.iter_mut() {
        p.accel_finish(h);
    }
    let r = (|| -> PResult<()> {
        for (axis, h) in &raw {
            if !p.accel_has_valid_samples(h) {
                return Err(format!("{axis}-axis accelerometer measured no data"));
            }
            let d = p.process_accelerometer_data(h)?;
            let (vx, vy, vz) = (sc::np_mean(&d.psd_x), sc::np_mean(&d.psd_y), sc::np_mean(&d.psd_z));
            p.respond_info(
                &format!("Axes noise for {axis}-axis accelerometer: {vx:.6} (x), {vy:.6} (y), {vz:.6} (z)"),
                true,
            );
        }
        Ok(())
    })();
    for (_, h) in &raw {
        p.accel_release(h);
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn file_names_as_stock() {
        let y = TestAxis::axis("y");
        assert_eq!(
            get_filename("calibration_data", "20261211_120000", Some(&y), None, None),
            "/tmp/calibration_data_y_20261211_120000.csv"
        );
        assert_eq!(
            get_filename(
                "raw_data",
                "a",
                Some(&TestAxis::dir(1., 1.)),
                Some([110., 110., 10.]),
                Some("adxl345 head")
            ),
            "/tmp/raw_data_axis=1.000,1.000_adxl345_head_110.000_110.000_10.000_a.csv"
        );
        assert!(is_valid_name_suffix("20261211_120000"));
        assert!(!is_valid_name_suffix("a b"));
        assert!(!is_valid_name_suffix("__"));
    }

    #[test]
    fn rounding_as_python() {
        assert_eq!(py_round(34.5), 34.);
        assert_eq!(py_round(35.5), 36.);
        assert_eq!(py_round(34.4), 34.);
    }

    #[test]
    fn axis_matching() {
        assert!(TestAxis::axis("y").matches("xy"));
        assert!(!TestAxis::axis("y").matches("x"));
        assert!(TestAxis::dir(1., 0.).matches("x"));
    }
}
