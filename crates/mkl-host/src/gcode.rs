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
        }
    }
}

type Parsed = (String, Vec<(char, String)>, String);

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
    fn reset_last_position(&mut self, gm: &mut GcodeMove) {
        gm.last_position = self.th.commanded_pos;
    }

    /// Runs one line; returns the text to answer with.
    pub fn run_gcode(&mut self, gm: &mut GcodeMove, line: &str) -> PResult<String> {
        let Some((cmd, params, _rest)) = parse(line) else {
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
                for (i, c) in ['X', 'Y', 'Z'].iter().enumerate() {
                    if let Some(v) = get(&params, *c)? {
                        let p = mm64_to_pos(v);
                        if gm.absolute_coord {
                            gm.last_position[i] = p + gm.base_position[i];
                        } else {
                            gm.last_position[i] += p;
                        }
                    }
                }
                if let Some(v) = get(&params, 'E')? {
                    let p = mm64_to_pos(v);
                    if gm.absolute_extrude {
                        gm.last_position[3] = p + gm.base_position[3];
                    } else {
                        gm.last_position[3] += p;
                    }
                }
                if let Some(f) = get(&params, 'F')? {
                    if f <= 0. {
                        return Err(format!("Invalid speed in '{}'", line.trim()));
                    }
                    gm.speed = f * gm.speed_factor;
                }
                let pos = gm.last_position;
                self.move_to(pos, gm.speed)?;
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
            "M104" | "M140" | "M109" | "M190" | "M106" | "M107" => Err(format!(
                "{cmd}: heaters and fans are configured but not controlled yet (phase 2)"
            )),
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
