// [safe_z_home]: G28 homes Z at a set X/Y position (the probe over the bed), with an optional
// Z lift before and after, and the head back where it was if asked.
//
// Follows Klipper's klippy/extras/safe_z_home.py as of v0.14 (Copyright (C) 2019 Florian
// Heilmann <Florian.Heilmann@gmx.net>), GPLv3.

use crate::bed_mesh::{cfg_float, cfg_floatlist};
use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;

#[derive(Clone, Debug, PartialEq)]
pub struct SafeZHome {
    pub home_x_pos: f64,
    pub home_y_pos: f64,
    pub z_hop: f64,
    pub z_hop_speed: f64,
    pub max_z: f64,
    pub speed: f64,
    pub move_to_previous: bool,
}

impl Printer {
    /// SafeZHoming.__init__()
    pub fn load_safe_z_home(&mut self, sec: &str) -> PResult<()> {
        let xy = cfg_floatlist(&self.cfg, sec, "home_xy_position", Some(2))?
            .ok_or_else(|| format!("Option 'home_xy_position' in section '{sec}' must be specified"))?;
        let z_hop = cfg_float(&self.cfg, sec, "z_hop", Some(0.), None, None, None)?;
        let z_hop_speed = cfg_float(&self.cfg, sec, "z_hop_speed", Some(15.), None, None, Some(0.))?;
        // manual_probe.lookup_z_endstop_config(): [stepper_z] (no [carriage z] here)
        if !self.cfg.has_section("stepper_z") {
            return Err("Missing Z endstop config for safe_z_homing".into());
        }
        let max_z = self.cfg.get_f64("stepper_z", "position_max", None)?;
        let speed = cfg_float(&self.cfg, sec, "speed", Some(50.), None, None, Some(0.))?;
        let move_to_previous = self.cfg.get_bool(sec, "move_to_previous", Some(false))?.unwrap_or(false);
        if self.cfg.has_section("homing_override") {
            return Err("homing_override and safe_z_homing cannot be used simultaneously".into());
        }
        self.safe_z_home = Some(SafeZHome {
            home_x_pos: xy[0],
            home_y_pos: xy[1],
            z_hop,
            z_hop_speed,
            max_z,
            speed,
            move_to_previous,
        });
        Ok(())
    }

    /// The kinematics' homed_axes test for one axis.
    fn axis_homed(&self, axis: usize) -> bool {
        let (lo, hi) = self.th.limits[axis];
        lo <= hi
    }
}

/// SafeZHoming.cmd_G28(): in G28's place while there is a [safe_z_home]. The G28 it calls for
/// the axes themselves is homing's own (prev_G28), never [homing_override]'s: the two sections
/// can't be used together.
pub fn cmd_g28(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let s = p.safe_z_home.clone().expect("safe_z_home loaded");

    // Perform Z Hop if necessary
    if s.z_hop != 0.0 {
        let pos = p.th.commanded_pos;
        if !p.axis_homed(2) {
            // Always perform the z_hop if the Z axis is not homed
            let mut pos = pos;
            pos[2] = 0;
            p.set_position(pos, &[2]);
            // toolhead:set_position's handler: gcode_move.reset_last_position()
            p.reset_last_position();
            p.manual_move([None, None, Some(s.z_hop)], s.z_hop_speed)?;
            // kinematics.clear_homing_state("z")
            p.th.limits[2] = (1.0, -1.0);
        } else if pos_mm(pos[2]) < s.z_hop {
            // If the Z axis is homed, and below z_hop, lift it to z_hop
            p.manual_move([None, None, Some(s.z_hop)], s.z_hop_speed)?;
        }
    }

    // Determine which axes we need to home
    let (mut need_x, mut need_y, mut need_z) = (g.has("X"), g.has("Y"), g.has("Z"));
    if !need_x && !need_y && !need_z {
        (need_x, need_y, need_z) = (true, true, true);
    }

    // Home XY axes if necessary
    let mut new_params = Vec::new();
    if need_x {
        new_params.push(("X".to_string(), "0".to_string()));
    }
    if need_y {
        new_params.push(("Y".to_string(), "0".to_string()));
    }
    if !new_params.is_empty() {
        p.real_g28(&g28_command(new_params))?;
    }

    // Home Z axis if necessary
    if need_z {
        // Throw an error if X or Y are not homed
        if !p.axis_homed(0) || !p.axis_homed(1) {
            return Err("Must home X and Y axes first".into());
        }
        // Move to safe XY homing position
        let prevpos = p.th.commanded_pos;
        p.manual_move([Some(s.home_x_pos), Some(s.home_y_pos), None], s.speed)?;
        // Home Z
        p.real_g28(&g28_command(vec![("Z".to_string(), "0".to_string())]))?;
        // Perform Z Hop again for pressure-based probes
        if s.z_hop != 0.0 && pos_mm(p.th.commanded_pos[2]) < s.z_hop {
            p.manual_move([None, None, Some(s.z_hop)], s.z_hop_speed)?;
        }
        // Move XY back to previous positions
        if s.move_to_previous {
            p.manual_move([Some(pos_mm(prevpos[0])), Some(pos_mm(prevpos[1])), None], s.speed)?;
        }
    }
    Ok(())
}

/// gcode.create_gcode_command("G28", "G28", params)
fn g28_command(params: Vec<(String, String)>) -> GCmd {
    GCmd {
        command: "G28".into(),
        commandline: "G28".into(),
        params,
        arg: 0,
    }
}

#[cfg(test)]
mod tests {
    use crate::bed_mesh::tests::test_printer;

    const BASE: &str = "[stepper_z]\nposition_max: 250\n";

    fn load(extra: &str) -> Result<super::SafeZHome, String> {
        let text = format!("{BASE}[safe_z_home]\n{extra}");
        let mut p = test_printer(&text, "mainline");
        p.load_safe_z_home("safe_z_home")?;
        Ok(p.safe_z_home.clone().unwrap())
    }

    #[test]
    fn options_and_defaults_as_klipper() {
        let s = load("home_xy_position: 175, 150\n").unwrap();
        assert_eq!(
            (
                s.home_x_pos,
                s.home_y_pos,
                s.z_hop,
                s.z_hop_speed,
                s.max_z,
                s.speed,
                s.move_to_previous
            ),
            (175., 150., 0., 15., 250., 50., false)
        );
        let s = load("home_xy_position: 10,20\nspeed: 120\nz_hop: 10\nz_hop_speed: 5\nmove_to_previous: True\n").unwrap();
        assert_eq!(
            (
                s.home_x_pos,
                s.home_y_pos,
                s.z_hop,
                s.z_hop_speed,
                s.speed,
                s.move_to_previous
            ),
            (10., 20., 10., 5., 120., true)
        );
    }

    #[test]
    fn config_errors_as_klipper() {
        assert_eq!(
            load("speed: 10\n").unwrap_err(),
            "Option 'home_xy_position' in section 'safe_z_home' must be specified"
        );
        assert_eq!(
            load("home_xy_position: 1\n").unwrap_err(),
            "Option 'home_xy_position' in section 'safe_z_home' must have 2 elements"
        );
        assert_eq!(
            load("home_xy_position: 1,2\nspeed: 0\n").unwrap_err(),
            "Option 'speed' in section 'safe_z_home' must be above 0.0"
        );
        let text = format!("{BASE}[homing_override]\ngcode: G28\n[safe_z_home]\nhome_xy_position: 1,2\n");
        let mut p = test_printer(&text, "mainline");
        assert_eq!(
            p.load_safe_z_home("safe_z_home").unwrap_err(),
            "homing_override and safe_z_homing cannot be used simultaneously"
        );
        let mut p = test_printer("[safe_z_home]\nhome_xy_position: 1,2\n", "mainline");
        assert_eq!(
            p.load_safe_z_home("safe_z_home").unwrap_err(),
            "Missing Z endstop config for safe_z_homing"
        );
    }
}
