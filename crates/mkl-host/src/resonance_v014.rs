// Resonance tests on the mainline profile: TEST_RESONANCES, SHAPER_CALIBRATE
// and MEASURE_AXES_NOISE as Klipper v0.14 has them.
//
// A port of Klipper v0.14's klippy/extras/resonance_tester.py (Copyright (C)
// 2020-2025 Dmitry Butyugin <dmbutyugin@google.com>), GPLv3: the test is a
// list of (time, acceleration, frequency) points, the vibration pulses with a
// slow sweeping motion on top (SweepingVibrationsTestGenerator), run as
// constant-acceleration moves with the toolhead's acceleration set for each
// and the junction speed limited between them; any direction, Z included;
// the fit is v0.14's (shaper_calibrate.rs, v014) with each probe point and
// chip as its own data set, and its result is put to use at once. The
// Creality profiles keep resonance.rs (Klipper v0.11 with Creality's changes).
//
// This file is part of microklippy and may be distributed under the terms of
// the GNU GPLv3 license.

use crate::adxl345::QueryHelper;
use crate::bed_mesh::cfg_float;
use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use crate::shaper_calibrate::{self as sc, v014, CalibrationResult};
use mkl_motion::trapq::mm64_to_pos;
use mkl_time::{ms, secs};

/// ResonanceTester's settings (v0.14's options and defaults).
pub struct Tester {
    pub move_speed: f64,
    pub min_freq: f64,
    pub max_freq: f64,
    pub max_freq_z: f64,
    pub accel_per_hz: f64,
    pub accel_per_hz_z: f64,
    pub hz_per_sec: f64,
    pub sweeping_accel: f64,
    pub sweeping_accel_z: f64,
    pub sweeping_period: f64,
    /// (chip axes, chip name): the chips grouped by name, their axes joined in order
    pub accel_chip_names: Vec<(String, String)>,
    pub max_smoothing: Option<f64>,
    pub probe_points: Vec<[f64; 3]>,
}

/// prepare_test()'s values for one test.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TestParams {
    pub freq_start: f64,
    pub freq_end: f64,
    pub accel_per_hz: f64,
    pub hz_per_sec: f64,
    pub sweeping_accel: f64,
    pub sweeping_period: f64,
}

/// TestAxis: a named axis or a direction.
#[derive(Clone, Debug)]
pub struct TestAxis {
    pub name: String,
    pub dir: [f64; 3],
}

impl TestAxis {
    pub fn axis(a: &str) -> Self {
        let dir = match a {
            "x" => [1., 0., 0.],
            "y" => [0., 1., 0.],
            _ => [0., 0., 1.],
        };
        TestAxis {
            name: a.to_string(),
            dir,
        }
    }

    pub fn vib_dir(v: [f64; 3]) -> Self {
        let s = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        TestAxis {
            name: format!("axis={:.3},{:.3},{:.3}", v[0], v[1], v[2]),
            dir: [v[0] / s, v[1] / s, v[2] / s],
        }
    }

    fn matches(&self, chip_axis: &str) -> bool {
        (self.dir[0] != 0. && chip_axis.contains('x'))
            || (self.dir[1] != 0. && chip_axis.contains('y'))
            || (self.dir[2] != 0. && chip_axis.contains('z'))
    }

    fn point(&self, l: f64) -> [f64; 3] {
        [self.dir[0] * l, self.dir[1] * l, self.dir[2] * l]
    }
}

/// _parse_axis()
fn parse_axis(raw: &str) -> PResult<TestAxis> {
    let raw = raw.to_lowercase();
    if ["x", "y", "z"].contains(&raw.as_str()) {
        return Ok(TestAxis::axis(&raw));
    }
    let dirs: Vec<&str> = raw.split(',').collect();
    if dirs.len() != 2 && dirs.len() != 3 {
        return Err(format!("Invalid format of axis '{raw}'"));
    }
    let f = |s: &str| s.trim().parse::<f64>();
    match (f(dirs[0]), f(dirs[1]), dirs.get(2).map(|d| f(d)).unwrap_or(Ok(0.))) {
        (Ok(x), Ok(y), Ok(z)) => Ok(TestAxis::vib_dir([x, y, z])),
        _ => Err(format!("Unable to parse axis direction '{raw}'")),
    }
}

/// VibrationPulseTestGenerator.gen_test(): (time, acceleration, frequency) at each half period's
/// end, the sign turning each period.
pub fn gen_pulses(p: &TestParams) -> Vec<(f64, f64, f64)> {
    let mut freq = p.freq_start;
    let mut res = Vec::new();
    let mut sign = 1.;
    let mut time = 0.;
    while freq <= p.freq_end + 0.000001 {
        let t_seg = 0.25 / freq;
        let accel = p.accel_per_hz * freq;
        time += t_seg;
        res.push((time, sign * accel, freq));
        time += t_seg;
        res.push((time, -sign * accel, freq));
        freq += 2. * t_seg * p.hz_per_sec;
        sign = -sign;
    }
    res
}

/// SweepingVibrationsTestGenerator.gen_test(): the pulses with a slow back-and-forth on top.
pub fn gen_test(p: &TestParams) -> Vec<(f64, f64, f64)> {
    let test_seq = gen_pulses(p);
    let mut accel_fraction = 2f64.sqrt() * 0.125;
    let (mut t_rem, sweeping_accel) = if p.sweeping_period != 0. {
        (p.sweeping_period * accel_fraction, p.sweeping_accel)
    } else {
        (f64::INFINITY, 0.)
    };
    let mut res = Vec::new();
    let mut last_t = 0.;
    let mut sig = 1.;
    accel_fraction += 0.25;
    for (next_t, accel, freq) in test_seq {
        let mut t_seg = next_t - last_t;
        while t_rem <= t_seg {
            last_t += t_rem;
            res.push((last_t, accel + sweeping_accel * sig, freq));
            t_seg -= t_rem;
            t_rem = p.sweeping_period * accel_fraction;
            accel_fraction = 0.5;
            sig = -sig;
        }
        t_rem -= t_seg;
        res.push((next_t, accel + sweeping_accel * sig, freq));
        last_t = next_t;
    }
    res
}

/// get_filename()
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

impl Printer {
    /// [resonance_tester], v0.14's options.
    pub fn load_resonance_tester_v014(&mut self, sec: &str) -> PResult<()> {
        let c = &self.cfg;
        let f = |k: &str, d: f64, min: Option<f64>, max: Option<f64>, above: Option<f64>| {
            cfg_float(c, sec, k, Some(d), min, max, above)
        };
        let move_speed = f("move_speed", 50., None, None, Some(0.))?;
        let min_freq = f("min_freq", 5., Some(1.), None, None)?;
        let max_freq = f("max_freq", 135., Some(min_freq), Some(300.), None)?;
        let max_freq_z = f("max_freq_z", 100., Some(min_freq), Some(300.), None)?;
        let accel_per_hz = f("accel_per_hz", 60., None, None, Some(0.))?;
        let accel_per_hz_z = f("accel_per_hz_z", 15., None, None, Some(0.))?;
        let hz_per_sec = f("hz_per_sec", 1., Some(0.1), Some(2.), None)?;
        let sweeping_accel = f("sweeping_accel", 400., None, None, Some(0.))?;
        let sweeping_accel_z = f("sweeping_accel_z", 50., None, None, Some(0.))?;
        let sweeping_period = f("sweeping_period", 1.2, Some(0.), None, None)?;
        let get = |k: &str| c.get(sec, k).map(|s| s.trim().to_string());
        let names: Vec<(&str, String)> = match get("accel_chip_x").filter(|s| !s.is_empty()) {
            None => vec![
                ("xy", c.get_str(sec, "accel_chip")?.trim().to_string()),
                ("z", get("accel_chip_z").unwrap_or_default()),
            ],
            Some(x) => vec![
                ("x", x),
                ("y", c.get_str(sec, "accel_chip_y")?.trim().to_string()),
                ("z", get("accel_chip_z").unwrap_or_default()),
            ],
        };
        // grouped by chip name (sorted, as itertools.groupby over the sorted list), the axes
        // of each joined in sorted order
        let mut sorted = names.clone();
        sorted.sort_by(|a, b| a.1.cmp(&b.1));
        let mut accel_chip_names: Vec<(String, String)> = Vec::new();
        for (axis, chip) in sorted {
            match accel_chip_names.last_mut() {
                Some((axes, last)) if *last == chip => axes.push_str(axis),
                _ => accel_chip_names.push((axis.to_string(), chip)),
            }
        }
        for (axes, _) in accel_chip_names.iter_mut() {
            let mut v: Vec<char> = axes.chars().collect();
            v.sort();
            *axes = v.into_iter().collect();
        }
        let max_smoothing = match c.get_opt_f64(sec, "max_smoothing")? {
            Some(m) if m < 0.05 => {
                return Err(format!("Option 'max_smoothing' in section '{sec}' must have minimum of 0.05"));
            }
            m => m,
        };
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
        self.accel.tester14 = Some(Tester {
            move_speed,
            min_freq,
            max_freq,
            max_freq_z,
            accel_per_hz,
            accel_per_hz_z,
            hz_per_sec,
            sweeping_accel,
            sweeping_accel_z,
            sweeping_period,
            accel_chip_names,
            max_smoothing,
            probe_points,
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
            Some("Runs the resonance test for a specified axis"),
        )?;
        self.register_command(
            "SHAPER_CALIBRATE",
            cmd_shaper_calibrate,
            false,
            Some("Similar to TEST_RESONANCES but suggest input shaper config"),
        )?;
        Ok(())
    }

    fn tester14(&self) -> PResult<&Tester> {
        self.accel.tester14.as_ref().ok_or_else(|| "no resonance_tester".into())
    }

    /// The tester's chips (connect()): (chip axes, chip index).
    fn tester14_chips(&self) -> PResult<Vec<(String, usize)>> {
        let mut v = Vec::new();
        for (axes, name) in &self.tester14()?.accel_chip_names {
            if name.is_empty() {
                continue;
            }
            let i = self
                .accel_chip(name)
                .ok_or_else(|| format!("Unknown config object '{name}'"))?;
            v.push((axes.clone(), i));
        }
        Ok(v)
    }

    /// prepare_test()
    fn prepare_test14(&self, g: &GCmd, is_z: bool) -> PResult<TestParams> {
        let t = self.tester14()?;
        let freq_start = g.get_float_lim(self, "FREQ_START", Some(t.min_freq), Some(1.), None, None, None)?;
        let fe = if is_z { t.max_freq_z } else { t.max_freq };
        let freq_end = g.get_float_lim(self, "FREQ_END", Some(fe), Some(freq_start), Some(300.), None, None)?;
        let aph = if is_z { t.accel_per_hz_z } else { t.accel_per_hz };
        let accel_per_hz = g.get_float_lim(self, "ACCEL_PER_HZ", Some(aph), None, None, Some(0.), None)?;
        let hz_per_sec = g.get_float_lim(self, "HZ_PER_SEC", Some(t.hz_per_sec), None, Some(2.), Some(0.), None)?;
        let sa = if is_z { t.sweeping_accel_z } else { t.sweeping_accel };
        let sweeping_accel = g.get_float_lim(self, "SWEEPING_ACCEL", Some(sa), None, None, Some(0.), None)?;
        let sweeping_period = g.get_float_lim(self, "SWEEPING_PERIOD", Some(t.sweeping_period), Some(0.), None, None, None)?;
        Ok(TestParams {
            freq_start,
            freq_end,
            accel_per_hz,
            hz_per_sec,
            sweeping_accel,
            sweeping_period,
        })
    }

    /// lookup_z_limits(): the configured Z limits, or the general ones.
    fn z_limits(&self) -> (f64, f64) {
        let g = |k: &str, d: &str| {
            self.cfg
                .get("printer", k)
                .or_else(|| self.cfg.get("printer", d))
                .and_then(|v| v.trim().parse::<f64>().ok())
                .unwrap_or(0.)
        };
        (g("max_z_velocity", "max_velocity"), g("max_z_accel", "max_accel"))
    }

    /// ResonanceTestExecutor.run_test(): the test's points as moves along the axis.
    fn run_test14(&mut self, test_seq: &[(f64, f64, f64)], axis: &TestAxis, g: &GCmd) -> PResult<()> {
        use crate::toolhead::pos_mm;
        let tpos = self.th.commanded_pos;
        let (mut x, mut y, mut z) = (pos_mm(tpos[0]), pos_mm(tpos[1]), pos_mm(tpos[2]));
        let old_max_velocity = self.th.max_velocity;
        let old_max_accel = self.th.max_accel;
        let old_mcr = self.th.min_cruise_ratio;
        let max_accel = test_seq.iter().map(|s| s.1.abs()).fold(f64::NEG_INFINITY, f64::max);
        let mut max_velocity: f64 = 0.;
        let (mut last_v, mut last_t) = (0., 0.);
        for &(next_t, accel, _) in test_seq {
            let v = last_v + accel * (next_t - last_t);
            max_velocity = max_velocity.max(v.abs());
            (last_t, last_v) = (next_t, v);
        }
        if axis.dir[2] != 0. {
            let (max_z_velocity, max_z_accel) = self.z_limits();
            let mut msg = String::new();
            if max_velocity > max_z_velocity {
                msg = format!(
                    "Insufficient maximum Z velocity for these test parameters, increase at least to {:.0} mm/s for the resonance test.",
                    max_velocity + 0.5
                );
            }
            if max_accel > max_z_accel {
                if !msg.is_empty() {
                    msg.push('\n');
                }
                msg.push_str(&format!(
                    "Insufficient maximum Z acceleration for these test parameters, increase at least to {:.0} mm/s^2 for the resonance test.",
                    max_accel + 0.5
                ));
            }
            if !msg.is_empty() {
                return Err(msg);
            }
        }
        self.run_script(&format!(
            "SET_VELOCITY_LIMIT VELOCITY={:.0} ACCEL={:.0} MINIMUM_CRUISE_RATIO=0",
            max_velocity + 0.5,
            max_accel + 0.5
        ))?;
        let shaping_off = self.shapers.is_some() && g.get_int(self, "INPUT_SHAPING", Some(0))? == 0;
        if shaping_off {
            self.disable_shaping();
            self.respond_info("Disabled [input_shaper] for resonance testing", true);
        }
        let e = tpos[3];
        let to = |p: [f64; 3]| [mm64_to_pos(p[0]), mm64_to_pos(p[1]), mm64_to_pos(p[2]), e];
        let (mut last_v, mut last_t, mut last_freq) = (0f64, 0f64, 0f64);
        for &(next_t, accel, freq) in test_seq {
            let t_seg = next_t - last_t;
            let abs_last_v = last_v.abs();
            let last_v2 = last_v * last_v;
            let (v, abs_v, half_inv_accel, d);
            if accel.abs() < 0.000001 {
                v = last_v;
                abs_v = abs_last_v;
                if abs_v < 0.000001 {
                    self.dwell(secs(t_seg));
                    (last_t, last_freq) = (next_t, freq);
                    continue;
                }
                half_inv_accel = 0.;
                d = v * t_seg;
            } else {
                // toolhead.set_max_velocities(None, abs(accel), None, None)
                self.set_velocity_limit(
                    self.th.max_velocity,
                    accel.abs(),
                    self.th.square_corner_velocity,
                    self.th.min_cruise_ratio,
                );
                let mut vv = last_v + accel * t_seg;
                let mut av = vv.abs();
                if av < 0.000001 {
                    vv = 0.;
                    av = 0.;
                }
                v = vv;
                abs_v = av;
                half_inv_accel = 0.5 / accel;
                d = (v * v - last_v2) * half_inv_accel;
            }
            let dp = axis.point(d);
            let (nx, ny, nz) = (x + dp[0], y + dp[1], z + dp[2]);
            self.th.lookahead.limit_next_junction_speed(abs_last_v as f32);
            if v * last_v < 0. {
                // to a complete stop first, then the other way
                let d_decel = -last_v2 * half_inv_accel;
                let dd = axis.point(d_decel);
                self.move_to(to([x + dd[0], y + dd[1], z + dd[2]]), abs_last_v)?;
                self.move_to(to([nx, ny, nz]), abs_v)?;
            } else {
                self.move_to(to([nx, ny, nz]), abs_v.max(abs_last_v))?;
            }
            if freq.floor() > last_freq.floor() {
                self.respond_info(&format!("Testing frequency {freq:.0} Hz"), true);
                self.pause(ms(10));
            }
            (x, y, z) = (nx, ny, nz);
            last_t = next_t;
            last_v = v;
            last_freq = freq;
        }
        if last_v != 0. {
            // to a stop, on in the direction of motion
            let d_decel = 0.5 * last_v * last_v.abs() / old_max_accel;
            let dd = axis.point(d_decel);
            self.set_velocity_limit(
                self.th.max_velocity,
                old_max_accel,
                self.th.square_corner_velocity,
                self.th.min_cruise_ratio,
            );
            self.move_to(to([x + dd[0], y + dd[1], z + dd[2]]), last_v.abs())?;
        }
        self.run_script(&format!(
            "SET_VELOCITY_LIMIT VELOCITY={old_max_velocity:.3} ACCEL={old_max_accel:.3} MINIMUM_CRUISE_RATIO={old_mcr:.3}"
        ))?;
        if shaping_off {
            self.enable_shaping();
            self.respond_info("Re-enabled [input_shaper]", true);
        }
        Ok(())
    }

    /// _run_test(): per point and axis, the test with the chips recording; with `calc` each
    /// chip's frequency response, a data set of the axis's data.
    #[allow(clippy::too_many_arguments)]
    fn run_tests14(
        &mut self,
        g: &GCmd,
        axes: &[TestAxis],
        calc: bool,
        name_suffix: &str,
        raw_name_suffix: Option<&str>,
        accel_chips: Option<&[usize]>,
        test_point: Option<[f64; 3]>,
    ) -> PResult<(Vec<Option<v014::Data>>, TestParams)> {
        let has_z: Vec<bool> = axes.iter().map(|a| a.dir[2] != 0.).collect();
        if has_z.iter().all(|&z| z) != has_z.iter().any(|&z| z) {
            return Err("Cannot test Z axis together with other axes".into());
        }
        let params = self.prepare_test14(g, has_z.iter().all(|&z| z))?;
        let points = match test_point {
            Some(p) => vec![p],
            None => self.tester14()?.probe_points.clone(),
        };
        let move_speed = self.tester14()?.move_speed;
        let chips = self.tester14_chips()?;
        let mut out: Vec<Option<v014::Data>> = vec![None; axes.len()];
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
                if raw.is_empty() {
                    return Err(format!(
                        "No accelerometers specified that can measure resonances over axis '{}'",
                        axis.name
                    ));
                }
                let test_seq = gen_test(&params);
                let r = self.run_test14(&test_seq, axis, g).and_then(|_| {
                    let pt = if points.len() > 1 { Some(*point) } else { None };
                    let named = accel_chips.is_some() || raw.len() > 1;
                    for h in raw.iter_mut() {
                        self.accel_finish(h);
                        if let Some(suffix) = raw_name_suffix {
                            let chip = named.then_some(h.chip_name.as_str());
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
                            return Err(format!("accelerometer '{}' measured no data", h.chip_name));
                        }
                        let chip = named.then_some(h.chip_name.as_str());
                        let name = get_filename("resonances", name_suffix, Some(axis), pt, chip);
                        let d = self.process_accelerometer_data_v014(h)?;
                        let new_data = v014::Data::new(&name, d);
                        match &mut out[ai] {
                            None => out[ai] = Some(new_data),
                            Some(cd) => cd.add_data(new_data),
                        }
                    }
                    Ok(())
                });
                for h in &raw {
                    self.accel_release(h);
                }
                r?;
            }
        }
        Ok((out, params))
    }

    /// find_best_shaper(): each shaper fitted in the background, reported, the best chosen.
    fn find_best_shaper14(
        &mut self,
        data: &v014::Data,
        max_smoothing: Option<f64>,
        scv: f64,
        max_freq: f64,
    ) -> PResult<(CalibrationResult, Vec<CalibrationResult>)> {
        let mut best: Option<CalibrationResult> = None;
        let mut all = Vec::new();
        for name in v014::AUTOTUNE_SHAPERS {
            let d = data.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                crate::resonance::lower_priority();
                let _ = tx.send(v014::fit_shaper(name, &d, scv, max_smoothing, None, Some(max_freq)));
            });
            let fit = self.wait_background(rx, false)?;
            if fit.is_empty() {
                continue;
            }
            let (b, shaper) = v014::take_fit(best, fit, None);
            best = Some(b);
            for l in v014::fitted_lines(&shaper) {
                self.respond_info(&l, true);
            }
            all.push(shaper);
        }
        let best = best.ok_or("no shaper to fit")?;
        Ok((v014::final_choice(best, &all), all))
    }

    fn save_calibration_data14(
        &mut self,
        output: &str,
        data: &v014::Data,
        shapers: &[CalibrationResult],
        max_freq: f64,
    ) -> PResult<()> {
        let csv = v014::calibration_csv(data, shapers, Some(max_freq));
        std::fs::write(output, csv).map_err(|e| format!("Error writing to file '{output}': {e}"))
    }

    /// apply_params(): SET_INPUT_SHAPER with the axis's new type and frequency.
    fn apply_shaper_params14(&mut self, axis: &str, name: &str, freq: f64) -> PResult<()> {
        if axis == "xy" {
            self.apply_shaper_params14("x", name, freq)?;
            return self.apply_shaper_params14("y", name, freq);
        }
        let a = axis.to_uppercase();
        let mut g = GCmd {
            command: "SET_INPUT_SHAPER".into(),
            commandline: "SET_INPUT_SHAPER".into(),
            params: vec![
                (format!("SHAPER_TYPE_{a}"), name.to_string()),
                (format!("SHAPER_FREQ_{a}"), format!("{freq}")),
            ],
            arg: 0,
        };
        crate::gcode::cmd_set_input_shaper(self, &mut g)
    }

    /// save_params()
    fn save_shaper_params14(&mut self, axis: &str, name: &str, freq: f64) {
        if axis == "xy" {
            self.save_shaper_params14("x", name, freq);
            self.save_shaper_params14("y", name, freq);
            return;
        }
        self.configfile_set("input_shaper", &format!("shaper_type_{axis}"), name);
        self.configfile_set("input_shaper", &format!("shaper_freq_{axis}"), &format!("{freq:.1}"));
    }
}

/// _parse_chips()
fn parse_chips(p: &Printer, s: &str) -> PResult<Vec<usize>> {
    let mut v = Vec::new();
    for n in s.split(',') {
        let i = p
            .accel_chip(n.trim())
            .ok_or_else(|| format!("Name '{n}' is not valid for CHIPS parameter"))?;
        v.push(i);
    }
    Ok(v)
}

fn cmd_test_resonances(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let raw_axis = g.get(p, "AXIS", None)?;
    let axis = parse_axis(&raw_axis)?;
    let chips_str = g.get_raw("CHIPS").map(str::to_string);
    let test_point = match g.get_raw("POINT").filter(|s| !s.is_empty()) {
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
                    )
                }
            }
        }
    };
    let accel_chips = match chips_str.filter(|s| !s.is_empty()) {
        Some(s) => Some(parse_chips(p, &s)?),
        None => None,
    };
    let outputs: Vec<String> = g
        .get(p, "OUTPUT", Some("resonances"))?
        .to_lowercase()
        .split(',')
        .map(str::to_string)
        .collect();
    for o in &outputs {
        if o != "resonances" && o != "raw_data" {
            return Err(format!(
                "Unsupported output '{o}', only 'resonances' and 'raw_data' are supported"
            ));
        }
    }
    let stamp = crate::resonance::time_stamp();
    let suffix = g.get(p, "NAME", Some(&stamp))?;
    if !crate::resonance::is_valid_name_suffix(&suffix) {
        return Err("Invalid NAME parameter".into());
    }
    let csv_output = outputs.iter().any(|o| o == "resonances");
    let raw_output = outputs.iter().any(|o| o == "raw_data");
    let (data, params) = p.run_tests14(
        g,
        std::slice::from_ref(&axis),
        csv_output,
        &suffix,
        raw_output.then_some(suffix.as_str()),
        accel_chips.as_deref(),
        test_point,
    )?;
    if csv_output {
        if let Some(Some(d)) = data.into_iter().next() {
            let name = get_filename("resonances", &suffix, Some(&axis), test_point, None);
            p.save_calibration_data14(&name, &d, &[], 1.5 * params.freq_end)?;
            p.respond_info(&format!("Resonances data written to {name} file"), true);
        }
    }
    Ok(())
}

fn cmd_shaper_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let axes = match g.get_raw("AXIS").filter(|s| !s.is_empty()) {
        None => vec![TestAxis::axis("x"), TestAxis::axis("y")],
        Some(a) if !["x", "y", "z"].contains(&a.to_lowercase().as_str()) => {
            return Err(format!("Unsupported axis '{a}'"));
        }
        Some(a) => vec![TestAxis::axis(&a.to_lowercase())],
    };
    let accel_chips = match g.get_raw("CHIPS").filter(|s| !s.is_empty()).map(str::to_string) {
        Some(s) => Some(parse_chips(p, &s)?),
        None => None,
    };
    let default_ms = p.tester14()?.max_smoothing;
    let max_smoothing = g.get_float_lim(
        p,
        "MAX_SMOOTHING",
        default_ms.or(Some(f64::NAN)),
        Some(0.05),
        None,
        None,
        None,
    )?;
    let max_smoothing = (!max_smoothing.is_nan()).then_some(max_smoothing);
    let stamp = crate::resonance::time_stamp();
    let suffix = g.get(p, "NAME", Some(&stamp))?;
    if !crate::resonance::is_valid_name_suffix(&suffix) {
        return Err("Invalid NAME parameter".into());
    }
    let (data, params) = p.run_tests14(g, &axes, true, &suffix, None, accel_chips.as_deref(), None)?;
    for (axis, d) in axes.iter().zip(data) {
        let Some(mut d) = d else { continue };
        p.respond_info(
            &format!("Calculating the best input shaper parameters for {} axis", axis.name),
            true,
        );
        d.normalize_to_frequencies();
        let scv = p.th.square_corner_velocity;
        let max_freq = 1.5 * params.freq_end;
        let (best, all) = p.find_best_shaper14(&d, max_smoothing, scv, max_freq)?;
        p.respond_info(
            &format!(
                "Recommended shaper_type_{} = {}, shaper_freq_{} = {:.1} Hz",
                axis.name, best.name, axis.name, best.freq
            ),
            true,
        );
        if p.shapers.is_some() {
            p.apply_shaper_params14(&axis.name, &best.name, best.freq)?;
        }
        p.save_shaper_params14(&axis.name, &best.name, best.freq);
        let csv_name = get_filename("calibration_data", &suffix, Some(axis), None, None);
        p.save_calibration_data14(&csv_name, &d, &all, max_freq)?;
        p.respond_info(&format!("Shaper calibration data written to {csv_name} file"), true);
    }
    p.respond_info(
        "The SAVE_CONFIG command will update the printer config file\nwith these parameters and restart the printer.",
        true,
    );
    Ok(())
}

fn cmd_measure_axes_noise(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let meas_time = g.get_float_lim(p, "MEAS_TIME", Some(2.), None, None, Some(0.), None)?;
    let chips = p.tester14_chips()?;
    let mut raw = Vec::new();
    for (axis, c) in &chips {
        raw.push((axis.clone(), p.accel_start_client(*c)?));
    }
    p.dwell(secs(meas_time));
    for (_, h) in raw.iter_mut() {
        p.accel_finish(h);
    }
    let r = (|| -> PResult<()> {
        for (axis, h) in &raw {
            if !p.accel_has_valid_samples(h) {
                return Err(format!("{axis}-axis accelerometer measured no data"));
            }
            let d = p.process_accelerometer_data_v014(h)?;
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
    fn the_test_sequence_as_klipper_v014() {
        // Klipper v0.14's SweepingVibrationsTestGenerator with the defaults (5 to 135 Hz, 60 mm/s^2
        // per Hz, 1 Hz/s, sweeping 400 mm/s^2 over 1.2 s): its length, first points and last
        let p = TestParams {
            freq_start: 5.,
            freq_end: 135.,
            accel_per_hz: 60.,
            hz_per_sec: 1.,
            sweeping_accel: 400.,
            sweeping_period: 1.2,
        };
        let s = gen_test(&p);
        assert_eq!(s.len(), 36615);
        let want: &[(usize, f64, f64, f64)] = &[
            (0, 0.05, 700.0, 5.0),
            (1, 0.1, 100.0, 5.0),
            (2, 0.14901960784313728, 94.0, 5.1),
            (3, 0.19803921568627453, 706.0, 5.1),
            (10, 0.481459028003664, -723.3203070816662, 5.388671784694438),
            (100, 3.5304098120121385, -110.06009074031647, 8.501001512338608),
            (1000, 17.61098793366397, -955.9955570309867, 22.599925950516443),
            (18307, 90.42000279006785, 5325.0429633436415, 95.41738272239402),
            (36614, 130.0024090338914, -8499.922317679942, 134.9987052946657),
        ];
        for &(i, t, a, f) in want {
            assert_eq!(s[i], (t, a, f), "point {i}");
        }
    }

    #[test]
    fn axes_and_chip_names() {
        assert_eq!(parse_axis("1,1").unwrap().name, "axis=1.000,1.000,0.000");
        assert_eq!(parse_axis("x,y").unwrap_err(), "Unable to parse axis direction 'x,y'");
        assert_eq!(parse_axis("1").unwrap_err(), "Invalid format of axis '1'");
        assert!(TestAxis::axis("z").matches("z") && !TestAxis::axis("z").matches("xy"));
    }
}
