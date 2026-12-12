// tuning_tower: a parameter changed with the height of the print. Klippy's
// toolhead always loads it (TUNING_TOWER exists on every printer).
//
// Follows klippy/extras/tuning_tower.py (Copyright (C) 2019 Kevin O'Connor
// <kevin@koconnor.net>), GPLv3, as the K1 firmware has it. Its move
// transform is the top of gcode_move's chain while a test runs.

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::Pos;

const CANCEL_Z_DELTA: f64 = 2.0;

#[derive(Default)]
pub struct TuningTower {
    pub active: bool,
    last_position: [Pos; 4],
    last_z: f64,
    start: f64,
    factor: f64,
    band: f64,
    step_delta: f64,
    step_height: f64,
    skip: f64,
    last_command_value: Option<f64>,
    /// the command and its parameter, and whether it is traditional G-code ("M221 S" + value)
    command: String,
    parameter: String,
    traditional: bool,
}

impl TuningTower {
    fn calc_value(&self, z: f64) -> f64 {
        let mut z = z;
        if self.skip != 0. {
            z = (z - self.skip).max(0.);
        }
        if self.step_height != 0. {
            return self.start + self.step_delta * (z / self.step_height).floor();
        }
        if self.band != 0. {
            z = ((z / self.band).floor() + 0.5) * self.band;
        }
        self.start + z * self.factor
    }

    fn command_line(&self, v: f64) -> String {
        if self.traditional {
            format!("{} {}{v:.9}", self.command, self.parameter)
        } else {
            format!("{} {}={v:.9}", self.command, self.parameter)
        }
    }
}

impl Printer {
    pub fn load_tuning_tower(&mut self) -> PResult<()> {
        self.tuning = TuningTower::default();
        self.register_command(
            "TUNING_TOWER",
            cmd_tuning_tower,
            false,
            Some("Tool to adjust a parameter at each Z height"),
        )
    }

    pub fn tuning_set_last_position(&mut self, p: [Pos; 4]) {
        self.tuning.last_position = p;
    }

    fn tuning_end_test(&mut self) {
        self.respond_info("Ending tuning test mode", true);
        self.tuning.active = false;
    }

    /// The transform's move(): true when it is in the chain (the move goes on below it either way).
    pub fn tuning_move(&mut self, newpos: [Pos; 4]) -> PResult<bool> {
        if !self.tuning.active {
            return Ok(false);
        }
        let t = &self.tuning;
        let z = pos_mm(newpos[2]);
        if newpos[3] > t.last_position[3] && z != t.last_z && newpos[..3] != t.last_position[..3] {
            if z < t.last_z - CANCEL_Z_DELTA {
                self.tuning_end_test();
            } else {
                let gcode_z = pos_mm(self.gm.last_position[2] - self.gm.base_position[2]);
                let newval = self.tuning.calc_value(gcode_z);
                self.tuning.last_z = z;
                if Some(newval) != self.tuning.last_command_value {
                    self.tuning.last_command_value = Some(newval);
                    let line = self.tuning.command_line(newval);
                    self.run_script(&line)?;
                }
            }
        }
        self.tuning.last_position = newpos;
        Ok(true)
    }
}

fn cmd_tuning_tower(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if p.tuning.active {
        p.tuning_end_test();
    }
    let command = g.get(p, "COMMAND", None)?;
    let parameter = g.get(p, "PARAMETER", None)?;
    let start = g.get_float(p, "START", Some(0.))?;
    let factor = g.get_float(p, "FACTOR", Some(0.))?;
    let band = g.get_float_lim(p, "BAND", Some(0.), Some(0.), None, None, None)?;
    let step_delta = g.get_float(p, "STEP_DELTA", Some(0.))?;
    let step_height = g.get_float_lim(p, "STEP_HEIGHT", Some(0.), Some(0.), None, None, None)?;
    let skip = g.get_float_lim(p, "SKIP", Some(0.), Some(0.), None, None, None)?;
    if factor != 0. && (step_height != 0. || step_delta != 0.) {
        return Err("Cannot specify both FACTOR and STEP_DELTA/STEP_HEIGHT".into());
    }
    if (step_delta != 0.) != (step_height != 0.) {
        return Err("Must specify both STEP_DELTA and STEP_HEIGHT".into());
    }
    let traditional = crate::gcode::is_traditional(&command);
    // the position of the transform below (exclude_object's, bed_mesh's or the toolhead's)
    let below = p.gm_below_tuning_position();
    p.tuning = TuningTower {
        active: true,
        last_position: below,
        last_z: -99999999.9,
        start,
        factor,
        band,
        step_delta,
        step_height,
        skip,
        last_command_value: None,
        command,
        parameter,
        traditional,
    };
    let mut parts = vec![format!("start={start:.6}")];
    if factor != 0. {
        parts.push(format!("factor={factor:.6}"));
        if band != 0. {
            parts.push(format!("band={band:.6}"));
        }
    } else {
        parts.push(format!("step_delta={step_delta:.6}"));
        parts.push(format!("step_height={step_height:.6}"));
    }
    if skip != 0. {
        parts.push(format!("skip={skip:.6}"));
    }
    p.respond_info(&format!("Starting tuning test ({})", parts.join(" ")), true);
    Ok(())
}
