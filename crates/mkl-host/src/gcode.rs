// G-code: the commands phase 1 understands, with gcode_move's absolute and
// relative positions and its speed.
//
// Follows Klipper's klippy/gcode.py and klippy/extras/gcode_move.py
// (Copyright (C) 2016-2024 Kevin O'Connor <kevin@koconnor.net>), GPLv3.

use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::{mm64_to_pos, Pos};
use mkl_time::ms;

pub struct GcodeMove {
    pub absolute_coord: bool,
    pub absolute_extrude: bool,
    pub base_position: [Pos; 4],
    pub last_position: [Pos; 4],
    pub speed: f64,
    pub speed_factor: f64,
    pub extrude_factor: f64,
    /// G17 (0), G18 (1), G19 (2)
    pub arc_plane: usize,
}

impl Default for GcodeMove {
    fn default() -> Self {
        GcodeMove {
            absolute_coord: true,
            absolute_extrude: true,
            base_position: [0; 4],
            last_position: [0; 4],
            speed: 25.,
            speed_factor: 1. / 60.,
            extrude_factor: 1.,
            arc_plane: 0,
        }
    }
}

type Parsed = (String, Vec<(char, String)>, String);

/// An extended command's parameter (NAME=VALUE), the name in any case.
fn word(rest: &str, name: &str) -> Option<String> {
    rest.split_whitespace().find_map(|w| {
        let (k, v) = w.split_once('=')?;
        k.eq_ignore_ascii_case(name).then(|| v.to_string())
    })
}

/// Splits "G1 X10 Y-2.5 F3000" into the command and its parameters.
fn parse(line: &str) -> Option<Parsed> {
    let line = line.split(';').next().unwrap_or("").trim();
    if line.is_empty() {
        return None;
    }
    let mut parts = line.split_whitespace();
    let cmd = parts.next()?.to_uppercase();
    let mut params = Vec::new();
    for p in parts.clone() {
        let mut ch = p.chars();
        if let Some(c) = ch.next() {
            params.push((c.to_ascii_uppercase(), ch.as_str().to_string()));
        }
    }
    let rest = parts.collect::<Vec<_>>().join(" ");
    Some((cmd, params, rest))
}

fn get(params: &[(char, String)], c: char) -> PResult<Option<f64>> {
    match params.iter().find(|(k, _)| *k == c) {
        Some((_, v)) => v
            .parse::<f64>()
            .map(Some)
            .map_err(|_| format!("Unable to parse '{v}' as a number")),
        None => Ok(None),
    }
}

impl Printer {
    /// gcode_move.cmd_G1(); Err("") for a speed of 0 or less.
    fn g1(&mut self, gm: &mut GcodeMove, xyz: [Option<f64>; 3], e: Option<f64>, f: Option<f64>) -> PResult<()> {
        for (i, v) in xyz.iter().enumerate() {
            if let Some(v) = v {
                let p = mm64_to_pos(*v);
                if gm.absolute_coord {
                    gm.last_position[i] = p + gm.base_position[i];
                } else {
                    gm.last_position[i] += p;
                }
            }
        }
        if let Some(v) = e {
            let p = mm64_to_pos(v * gm.extrude_factor);
            if gm.absolute_extrude && gm.absolute_coord {
                gm.last_position[3] = p + gm.base_position[3];
            } else {
                gm.last_position[3] += p;
            }
        }
        if let Some(f) = f {
            if f <= 0. {
                return Err(String::new());
            }
            gm.speed = f * gm.speed_factor;
        }
        let pos = gm.last_position;
        self.move_to(pos, gm.speed)
    }

    /// G2/G3 (Klipper's gcode_arcs.py, Copyright (C) 2019 Aleksej Vasiljkovic; its planArc() from
    /// Marlin, Copyright (C) 2011 Camiel Gubbels / Erik van der Zalm; GPLv3): the arc as
    /// straight segments of at most [gcode_arcs] resolution, each a G1.
    fn arc(&mut self, gm: &mut GcodeMove, clockwise: bool, params: &[(char, String)]) -> PResult<()> {
        if !gm.absolute_coord {
            return Err("G2/G3 does not support relative move mode".into());
        }
        if get(params, 'R')?.is_some() {
            return Err("G2/G3 does not support R moves".into());
        }
        let cur: Vec<f64> = (0..4).map(|i| pos_mm(gm.last_position[i] - gm.base_position[i])).collect();
        let target = [
            get(params, 'X')?.unwrap_or(cur[0]),
            get(params, 'Y')?.unwrap_or(cur[1]),
            get(params, 'Z')?.unwrap_or(cur[2]),
        ];
        let (names, axes) = match gm.arc_plane {
            1 => (['I', 'K'], [0, 2, 1]),
            2 => (['J', 'K'], [1, 2, 0]),
            _ => (['I', 'J'], [0, 1, 2]),
        };
        let off = [get(params, names[0])?.unwrap_or(0.), get(params, names[1])?.unwrap_or(0.)];
        if off[0] == 0. && off[1] == 0. {
            return Err("G2/G3 requires IJ, IK or JK parameters".into());
        }
        let res = self.arc_resolution.unwrap_or(1.);
        // planArc()
        let (a, b, h) = (axes[0], axes[1], axes[2]);
        let (r_p, r_q) = (-off[0], -off[1]);
        let (center_p, center_q) = (cur[a] - r_p, cur[b] - r_q);
        let (rt_a, rt_b) = (target[a] - center_p, target[b] - center_q);
        let mut angular = (r_p * rt_b - r_q * rt_a).atan2(r_p * rt_a + r_q * rt_b);
        if angular < 0. {
            angular += 2. * std::f64::consts::PI;
        }
        if clockwise {
            angular -= 2. * std::f64::consts::PI;
        }
        if angular == 0. && cur[a] == target[a] && cur[b] == target[b] {
            angular = 2. * std::f64::consts::PI;
        }
        let linear = target[h] - cur[h];
        let flat = r_p.hypot(r_q) * angular;
        let travel = if linear != 0. { flat.hypot(linear) } else { flat.abs() };
        let segments = (travel / res).floor().max(1.);
        let (theta, lin) = (angular / segments, linear / segments);
        let mut coords = Vec::new();
        for i in 1..segments as usize {
            let (sin, cos) = (i as f64 * theta).sin_cos();
            let rp = -off[0] * cos + off[1] * sin;
            let rq = -off[0] * sin - off[1] * cos;
            let mut c = [0.; 3];
            c[a] = center_p + rp;
            c[b] = center_q + rq;
            c[h] = cur[h] + i as f64 * lin;
            coords.push(c);
        }
        coords.push(target);
        let e = get(params, 'E')?;
        let f = get(params, 'F')?;
        let (mut e_base, mut e_per_move) = (0., 0.);
        if let Some(e) = e {
            if gm.absolute_extrude {
                e_base = cur[3];
            }
            e_per_move = (e - e_base) / coords.len() as f64;
        }
        for c in coords {
            let e = if e_per_move != 0. {
                let v = e_base + e_per_move;
                if gm.absolute_extrude {
                    e_base += e_per_move;
                }
                Some(v)
            } else {
                None
            };
            self.g1(gm, [Some(c[0]), Some(c[1]), Some(c[2])], e, f).map_err(|e| {
                if e.is_empty() {
                    "Invalid speed".to_string()
                } else {
                    e
                }
            })?;
        }
        Ok(())
    }

    fn reset_last_position(&mut self, gm: &mut GcodeMove) {
        gm.last_position = self.th.commanded_pos;
    }

    /// Runs one line; returns the text to answer with.
    pub fn run_gcode(&mut self, gm: &mut GcodeMove, line: &str) -> PResult<String> {
        let Some((cmd, params, rest)) = parse(line) else {
            return Ok(String::new());
        };
        if let Some(s) = &self.shutdown {
            return Err(format!("Printer is shut down: {s}"));
        }
        self.note(&format!("gcode: {}", line.trim()));
        match cmd.as_str() {
            "G28" => {
                let mut axes = Vec::new();
                for (i, c) in ['X', 'Y', 'Z'].iter().enumerate() {
                    if params.iter().any(|(k, _)| k == c) {
                        axes.push(i);
                    }
                }
                if axes.is_empty() {
                    axes = vec![0, 1, 2];
                }
                self.home(&axes)?;
                self.reset_last_position(gm);
                Ok(String::new())
            }
            "G0" | "G1" => {
                let xyz = [get(&params, 'X')?, get(&params, 'Y')?, get(&params, 'Z')?];
                self.g1(gm, xyz, get(&params, 'E')?, get(&params, 'F')?).map_err(|e| {
                    if e.is_empty() {
                        format!("Invalid speed in '{}'", line.trim())
                    } else {
                        e
                    }
                })?;
                Ok(String::new())
            }
            "G2" | "G3" if self.arc_resolution.is_some() => {
                self.arc(gm, cmd == "G2", &params)?;
                Ok(String::new())
            }
            "G17" | "G18" | "G19" if self.arc_resolution.is_some() => {
                gm.arc_plane = (cmd.as_bytes()[2] - b'7') as usize;
                Ok(String::new())
            }
            "G4" => {
                let p = get(&params, 'P')?.unwrap_or(0.).max(0.);
                self.dwell((p * 1e6) as u64);
                Ok(String::new())
            }
            "G90" => {
                gm.absolute_coord = true;
                Ok(String::new())
            }
            "G91" => {
                gm.absolute_coord = false;
                Ok(String::new())
            }
            "M82" => {
                gm.absolute_extrude = true;
                Ok(String::new())
            }
            "M83" => {
                gm.absolute_extrude = false;
                Ok(String::new())
            }
            "G92" => {
                let mut any = false;
                for (i, c) in ['X', 'Y', 'Z', 'E'].iter().enumerate() {
                    if let Some(v) = get(&params, *c)? {
                        gm.base_position[i] = gm.last_position[i] - mm64_to_pos(v);
                        any = true;
                    }
                }
                if !any {
                    gm.base_position = gm.last_position;
                }
                Ok(String::new())
            }
            "M400" => {
                self.wait_moves();
                Ok(String::new())
            }
            "M84" | "M18" => {
                self.motor_off();
                Ok(String::new())
            }
            "M114" => {
                let p = gm.last_position;
                let b = gm.base_position;
                Ok(format!(
                    "X:{:.3} Y:{:.3} Z:{:.3} E:{:.3}",
                    pos_mm(p[0] - b[0]),
                    pos_mm(p[1] - b[1]),
                    pos_mm(p[2] - b[2]),
                    pos_mm(p[3] - b[3])
                ))
            }
            "M105" => Ok(format!("ok {}", self.temperatures())),
            "GET_POSITION" => {
                self.wait_moves();
                let mut out = Vec::new();
                for s in 0..self.steppers.len() {
                    let st = self.sync(Some((self.steppers[s].motion, 0)));
                    out.push(format!("{}:{}", self.steppers[s].name, st.mcu_pos));
                }
                let c = self.th.commanded_pos;
                out.push(format!(
                    "toolhead: X:{:.6} Y:{:.6} Z:{:.6} E:{:.6}",
                    pos_mm(c[0]),
                    pos_mm(c[1]),
                    pos_mm(c[2]),
                    pos_mm(c[3])
                ));
                Ok(out.join("\n"))
            }
            "STATUS" => {
                let homed: String = ['x', 'y', 'z']
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| self.th.limits[*i].0 <= self.th.limits[*i].1)
                    .map(|(_, c)| *c)
                    .collect();
                Ok(format!(
                    "homed_axes={homed} print_stall={} {}",
                    self.th.print_stall,
                    self.temperatures()
                ))
            }
            "M104" | "M109" | "M140" | "M190" => {
                let temp = get(&params, 'S')?.unwrap_or(0.);
                let name = if cmd == "M140" || cmd == "M190" {
                    "heater_bed"
                } else {
                    "extruder"
                };
                let h = self.heater_index(name)?;
                self.set_temperature(h, temp, cmd == "M109" || cmd == "M190")?;
                Ok(String::new())
            }
            "SET_HEATER_TEMPERATURE" => {
                let name = word(&rest, "HEATER").ok_or("Error on 'SET_HEATER_TEMPERATURE': missing HEATER")?;
                let h = self.heater_index(&name)?;
                let t = word(&rest, "TARGET")
                    .map(|v| v.parse::<f64>().map_err(|_| format!("Unable to parse '{v}'")))
                    .transpose()?;
                self.set_temperature(h, t.unwrap_or(0.), false)?;
                Ok(String::new())
            }
            "M106" | "M107" => {
                if self.fans.is_empty() {
                    return Ok(String::new());
                }
                let value = if cmd == "M107" {
                    0.
                } else {
                    get(&params, 'S')?.unwrap_or(255.).clamp(0., 255.) / 255.
                };
                self.fan_at_last_move(0, value as f32);
                Ok(String::new())
            }
            "M220" => {
                let v = get(&params, 'S')?.unwrap_or(100.);
                if v <= 0. {
                    return Err("Error on 'M220': S must be above 0".into());
                }
                let value = v / (60. * 100.);
                gm.speed = gm.speed / gm.speed_factor * value;
                gm.speed_factor = value;
                Ok(String::new())
            }
            "M221" => {
                let v = get(&params, 'S')?.unwrap_or(100.);
                if v <= 0. {
                    return Err("Error on 'M221': S must be above 0".into());
                }
                let new = v / 100.;
                let last_e = gm.last_position[3];
                let e_value = (last_e - gm.base_position[3]) as f64 / gm.extrude_factor;
                gm.base_position[3] = last_e - (e_value * new) as Pos;
                gm.extrude_factor = new;
                Ok(String::new())
            }
            "SET_VELOCITY_LIMIT" | "M204" => {
                let mut lim = (
                    self.th.max_velocity,
                    self.th.max_accel,
                    self.th.square_corner_velocity,
                    self.th.min_cruise_ratio,
                );
                let num = |k: &str| -> PResult<Option<f64>> {
                    word(&rest, k)
                        .map(|v| v.parse::<f64>().map_err(|_| format!("Unable to parse '{v}'")))
                        .transpose()
                };
                if cmd == "M204" {
                    // M204 S, or the smaller of P and T
                    let a = match get(&params, 'S')? {
                        Some(s) => Some(s),
                        None => match (get(&params, 'P')?, get(&params, 'T')?) {
                            (Some(p), Some(t)) => Some(p.min(t)),
                            _ => None,
                        },
                    };
                    if let Some(a) = a {
                        lim.1 = a;
                    }
                } else {
                    if let Some(v) = num("VELOCITY")? {
                        lim.0 = v;
                    }
                    if let Some(v) = num("ACCEL")? {
                        lim.1 = v;
                    }
                    if let Some(v) = num("SQUARE_CORNER_VELOCITY")? {
                        lim.2 = v;
                    }
                    if let Some(v) = num("MINIMUM_CRUISE_RATIO")? {
                        lim.3 = v;
                    } else if let Some(a2d) = num("ACCEL_TO_DECEL")? {
                        lim.3 = 1. - (a2d / lim.1).min(1.);
                    }
                }
                self.set_velocity_limit(lim.0, lim.1, lim.2, lim.3);
                Ok(String::new())
            }
            "SET_PRESSURE_ADVANCE" => {
                let Some(e) = &self.ext else {
                    return Err("Active extruder does not have a stepper".into());
                };
                let (mut pa, mut st) = (e.pressure_advance, e.smooth_time);
                if let Some(v) = word(&rest, "ADVANCE") {
                    pa = v.parse().map_err(|_| format!("Unable to parse '{v}'"))?;
                }
                if let Some(v) = word(&rest, "SMOOTH_TIME") {
                    st = v.parse().map_err(|_| format!("Unable to parse '{v}'"))?;
                }
                if pa < 0. || !(0. ..=0.2).contains(&st) {
                    return Err("SET_PRESSURE_ADVANCE: ADVANCE must be at least 0, SMOOTH_TIME from 0 to 0.2".into());
                }
                self.set_pressure_advance(pa, st);
                Ok(format!("pressure_advance: {pa:.6}\npressure_advance_smooth_time: {st:.6}"))
            }
            "SET_INPUT_SHAPER" => {
                let Some(mut sh) = self.shapers.clone() else {
                    return Err("Unknown command:\"SET_INPUT_SHAPER\"".into());
                };
                if !rest.trim().is_empty() {
                    for (i, a) in ["X", "Y"].iter().enumerate() {
                        if let Some(v) = word(&rest, &format!("DAMPING_RATIO_{a}")) {
                            sh[i].damping_ratio = v.parse().map_err(|_| format!("Unable to parse '{v}'"))?;
                        }
                        if let Some(v) = word(&rest, &format!("SHAPER_FREQ_{a}")) {
                            sh[i].freq = v.parse().map_err(|_| format!("Unable to parse '{v}'"))?;
                        }
                        let kind = word(&rest, "SHAPER_TYPE").or_else(|| word(&rest, &format!("SHAPER_TYPE_{a}")));
                        if let Some(k) = kind {
                            let k = k.to_lowercase();
                            if mkl_motion::itersolve::shaper(&k, 50.0, 0.1).is_none() {
                                return Err(format!("Unsupported shaper type: {k}"));
                            }
                            sh[i].kind = k;
                        }
                    }
                    self.shapers = Some(sh.clone());
                    self.update_input_shaping();
                }
                Ok(sh
                    .iter()
                    .zip(["x", "y"])
                    .map(|(s, a)| {
                        format!(
                            "shaper_type_{a}:{} shaper_freq_{a}:{:.3} damping_ratio_{a}:{:.6}",
                            s.kind, s.freq, s.damping_ratio
                        )
                    })
                    .collect::<Vec<_>>()
                    .join("\n"))
            }
            "G21" | "M73" | "M117" => Ok(String::new()),
            "PAUSE_MS" => {
                // a test helper: let time pass (ms)
                let p = get(&params, 'P')?.unwrap_or(0.).max(0.);
                self.pause(ms(p as u64));
                Ok(String::new())
            }
            _ => Err(format!("Unknown command:\"{cmd}\"")),
        }
    }
}
