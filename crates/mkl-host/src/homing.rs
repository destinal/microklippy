// Homing as the K1C needs it: homing_override, force_move, the TMC drivers'
// StallGuard set-up around a homing move, and Creality's G28 hand-over (X and
// Y one at a time; Z to the probe's own routine when there is a
// [prtouch_v2]).
//
// Follows Klipper's klippy/extras/homing_override.py (Copyright (C) 2018 Rui
// Caridade <rui.mcbc@gmail.com>), force_move.py and homing.py (Copyright (C)
// 2016-2021 Kevin O'Connor <kevin@koconnor.net>), GPLv3, with Creality's
// changes to homing.py and force_move.py (the creality-k1 profile).

use crate::gcode::GCmd;
use crate::msgs::ToMotion;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::mm64_to_pos;
use std::collections::BTreeMap;

pub struct HomingOverride {
    pub template: usize,
    pub axes: String,
    pub start_pos: [Option<f64>; 3],
    pub in_script: bool,
}

impl Printer {
    pub fn load_homing_override(&mut self, sec: &str) -> PResult<()> {
        let mut start_pos = [None; 3];
        for (i, a) in ["x", "y", "z"].iter().enumerate() {
            start_pos[i] = self.cfg.get_opt_f64(sec, &format!("set_position_{a}"))?;
        }
        let axes = self.cfg.get(sec, "axes").unwrap_or("XYZ").to_uppercase();
        let src = self.cfg.get_str(sec, "gcode")?;
        let template = self.add_template(&format!("{sec}:gcode"), &src)?;
        self.homing_override = Some(HomingOverride {
            template,
            axes,
            start_pos,
            in_script: false,
        });
        Ok(())
    }

    /// G28 (homing.cmd_G28, with Creality's hand-over when there is a [prtouch_v2]).
    pub fn real_g28(&mut self, g: &GCmd) -> PResult<()> {
        let mut axes = Vec::new();
        for (i, c) in ["X", "Y", "Z"].iter().enumerate() {
            if g.has(c) {
                axes.push(i);
            }
        }
        if axes.is_empty() {
            axes = vec![0, 1, 2];
        }
        if self.prtouch_handover() {
            for a in axes {
                if a < 2 {
                    self.home(&[a])?;
                } else {
                    // probe.mcu_probe.run_G28_Z()
                    let r = self.probe_run_g28_z();
                    if r.is_err() && self.shutdown.is_some() {
                        return Err(self.cx_raw(
                            r#"{"code": "key4", "msg": "Homing failed due to printer shutdown"}"#.into(),
                            "Homing failed due to printer shutdown".into(),
                        ));
                    }
                    if !r? {
                        let m = self.cx_raw(
                            r#"{"code": "key581", "msg":"Error during homing move", "values": []}"#.into(),
                            "Error during homing move".into(),
                        );
                        self.respond_info(&m, true);
                    }
                }
            }
        } else {
            self.home(&axes)?;
        }
        self.gm_reset_after_homing();
        Ok(())
    }

    /// probe.mcu_probe.run_G28_Z(): prtouch's Z homing.
    pub fn probe_run_g28_z(&mut self) -> PResult<bool> {
        self.prtouch_run_g28_z()
    }

    /// configfile.set(): staged for SAVE_CONFIG.
    pub fn configfile_set(&mut self, section: &str, option: &str, value: &str) {
        let i = match self.cfg_pending.iter().position(|(s, _)| s == section) {
            Some(i) => i,
            None => {
                self.cfg_pending.push((section.to_string(), Vec::new()));
                self.cfg_pending.len() - 1
            }
        };
        crate::klog!("save_config: set [{section}] {option} = {value}");
        let opts = &mut self.cfg_pending[i].1;
        match opts.iter_mut().find(|(k, _)| k == option) {
            Some(o) => o.1 = value.to_string(),
            None => opts.push((option.to_string(), value.to_string())),
        }
        self.cfg_status_cache = None;
    }

    /// configfile.remove_section()
    pub fn configfile_remove_section(&mut self, section: &str) {
        if let Some(i) = self.cfg_pending.iter().position(|(s, _)| s == section) {
            self.cfg_pending.remove(i);
        } else if self.cfg.has_section(section) && !self.cfg_remove_sections.iter().any(|s| s == section) {
            self.cfg_remove_sections.push(section.to_string());
        }
        self.cfg_status_cache = None;
    }

    pub fn cfg_save_pending(&self) -> bool {
        !self.cfg_pending.is_empty() || !self.cfg_remove_sections.is_empty()
    }
}

/// G28 through homing_override when it covers the axes asked for, or through safe_z_home.
pub fn cmd_g28(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if p.safe_z_home.is_some() {
        return crate::safe_z_home::cmd_g28(p, g);
    }
    let Some(ho) = &p.homing_override else {
        return p.real_g28(g);
    };
    if ho.in_script {
        return p.real_g28(g);
    }
    let no_axis = !["X", "Y", "Z"].iter().any(|a| g.has(a));
    let over = no_axis || ho.axes.chars().any(|a| g.has(&a.to_string()));
    if !over {
        return p.real_g28(g);
    }
    // the forced position, if configured
    let start = ho.start_pos;
    let tmpl = ho.template;
    let mut homing_axes = Vec::new();
    let mut pos = p.th.commanded_pos;
    for (i, v) in start.iter().enumerate() {
        if let Some(v) = v {
            pos[i] = mm64_to_pos(*v);
            homing_axes.push(i);
        }
    }
    if !homing_axes.is_empty() {
        p.set_position(pos, &homing_axes);
    }
    let mut names = BTreeMap::new();
    names.insert(
        "params".to_string(),
        mkl_jinja::Value::dict(
            g.params
                .iter()
                .map(|(k, v)| (k.as_str(), mkl_jinja::Value::from(v.as_str())))
                .collect(),
        ),
    );
    // rawparams (mainline since v0.12, and Kalico): the G28 line's parameters as written
    names.insert("rawparams".to_string(), mkl_jinja::Value::from(g.raw_params()));
    p.homing_override.as_mut().unwrap().in_script = true;
    let r = p.render_template(tmpl, names).and_then(|s| p.run_script(&s));
    p.homing_override.as_mut().unwrap().in_script = false;
    r
}

/// FORCE_MOVE STEPPER= DISTANCE= VELOCITY= [ACCEL=]
pub fn cmd_force_move(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if !p.force_move_enabled {
        return Err("FORCE_MOVE requires [force_move] enable_force_move: True".into());
    }
    let name = g.get(p, "STEPPER", None)?;
    let Some(s) = p.steppers.iter().position(|x| x.name == name) else {
        return Err(p.cx("key31", &format!("Unknown stepper {name}"), &[&name], None));
    };
    let distance = g.get_float(p, "DISTANCE", None)?;
    let speed = g.get_float_lim(p, "VELOCITY", None, None, None, Some(0.), None)?;
    let accel = g.get_float_lim(p, "ACCEL", Some(0.), Some(0.), None, None, None)?;
    crate::klog!("FORCE_MOVE {name} distance={distance:.3} velocity={speed:.3} accel={accel:.3}");
    p.flush_step_generation();
    let _ = p.get_last_move_time();
    if p.lent.as_ref().is_some_and(|l| l.steppers.contains(&s)) {
        return Err(format!("FORCE_MOVE: {name} is lent to {}", p.lent.as_ref().unwrap().to));
    }
    let motion = p.steppers[s].motion;
    p.motion(ToMotion::ForceMove {
        stepper: motion,
        dist: distance as f32,
        speed: speed as f32,
        accel: accel as f32,
    });
    let _ = p.sync(None);
    Ok(())
}

/// SET_KINEMATIC_POSITION [X=] [Y=] [Z=]
pub fn cmd_set_kinematic_position(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.wait_moves();
    let cur = p.th.commanded_pos;
    let mut pos = cur;
    for (i, a) in ["X", "Y", "Z"].iter().enumerate() {
        pos[i] = mm64_to_pos(g.get_float(p, a, Some(pos_mm(cur[i])))?);
    }
    // SET_HOMED (default all three) and CLEAR_HOMED (or its alias CLEAR): mainline v0.14; Klipper
    // v0.11 marks all three homed, as the default does
    let set_homed = g.get(p, "SET_HOMED", Some("xyz"))?.to_lowercase();
    let clear_homed = match g.get_raw("CLEAR_HOMED") {
        Some(v) => v.to_lowercase(),
        None => g.get(p, "CLEAR", Some(""))?.to_lowercase(),
    };
    let axes = |s: &str| -> Vec<usize> { (0..3).filter(|&i| s.contains(["x", "y", "z"][i])).collect() };
    crate::klog!(
        "SET_KINEMATIC_POSITION pos={:.3},{:.3},{:.3} set_homed={set_homed} clear_homed={clear_homed}",
        pos_mm(pos[0]),
        pos_mm(pos[1]),
        pos_mm(pos[2])
    );
    p.set_position(pos, &axes(&set_homed));
    // kinematics.clear_homing_state()
    for a in axes(&clear_homed) {
        p.th.limits[a] = (1.0, -1.0);
    }
    p.gm_reset_after_homing();
    Ok(())
}
