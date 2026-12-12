// Manual Z probing: Klipper's klippy/extras/manual_probe.py, mainline v0.14
// (Copyright (C) 2019-2026 Kevin O'Connor <kevin@koconnor.net>, GPLv3). Creality's
// firmware ships v0.11's file unchanged; what clients see differs from v0.14 only in
// MANUAL_METHOD, which v0.11 does not have (off on the Creality profiles).
//
// The helper registers ACCEPT, NEXT, ABORT and TESTZ while it runs; what
// happens with the result depends on who started it.

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use crate::probe::{PointsAccess, ProbeResult};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::Pos;

const Z_BOB_MINIMUM: f64 = 0.500;
const BISECT_MAX: f64 = 0.200;

/// Who started the helper: where its result goes.
#[derive(Clone, Copy, Debug)]
pub enum Finalize {
    ManualProbe,
    ZEndstop,
    ProbeCalibrate,
    /// ProbePointsHelper's manual probing (_manual_probe_finalize)
    Points(PointsAccess),
}

pub struct Helper {
    pub finalize: Finalize,
    pub speed: f64,
    pub past_positions: Vec<f64>,
    pub start_position: [Pos; 4],
    last_toolhead_pos: Option<[Pos; 4]>,
    last_kinematics_pos: [f64; 3],
}

#[derive(Default)]
pub struct ManualProbe {
    pub z_position_endstop: Option<f64>,
    pub is_active: bool,
    pub z_position: Option<f64>,
    pub z_position_lower: Option<f64>,
    pub z_position_upper: Option<f64>,
    pub helper: Option<Helper>,
}

impl Printer {
    pub fn load_manual_probe(&mut self) -> PResult<()> {
        if self.manual_probe.is_some() {
            return Ok(());
        }
        let z_position_endstop = self.cfg.get_opt_f64("stepper_z", "position_endstop")?;
        self.manual_probe = Some(ManualProbe {
            z_position_endstop,
            ..Default::default()
        });
        self.register_command(
            "MANUAL_PROBE",
            cmd_manual_probe,
            false,
            Some("Start manual probe helper script"),
        )?;
        if z_position_endstop.is_some() {
            self.register_command(
                "Z_ENDSTOP_CALIBRATE",
                cmd_z_endstop_calibrate,
                false,
                Some("Calibrate a Z endstop"),
            )?;
            self.register_command(
                "Z_OFFSET_APPLY_ENDSTOP",
                cmd_z_offset_apply_endstop,
                false,
                Some("Adjust the z endstop_position"),
            )?;
        }
        Ok(())
    }

    pub fn manual_probe_status(&self) -> Option<mkl_jinja::Value> {
        use mkl_jinja::Value;
        let m = self.manual_probe.as_ref()?;
        let f = |v: Option<f64>| v.map(Value::Float).unwrap_or(Value::None);
        Some(Value::dict(vec![
            ("is_active", Value::Bool(m.is_active)),
            ("z_position", f(m.z_position)),
            ("z_position_lower", f(m.z_position_lower)),
            ("z_position_upper", f(m.z_position_upper)),
        ]))
    }

    /// verify_no_manual_probe()
    pub fn verify_no_manual_probe(&self) -> PResult<()> {
        if self.manual_probe.as_ref().is_some_and(|m| m.helper.is_some()) {
            return Err("Already in a manual Z probe. Use ABORT to abort it.".into());
        }
        Ok(())
    }

    /// kin.calc_position() of the steppers' commanded positions.
    fn kin_calc_position(&mut self) -> [f64; 3] {
        let mut sp = [0f64; 3];
        for (a, v) in sp.iter_mut().enumerate() {
            if let Some(&s) = self.rails.get(a).and_then(|r| r.steppers.first()) {
                let m = self.steppers[s].motion;
                *v = pos_mm(self.sync(Some((m, 0))).commanded_pos);
            }
        }
        if self.corexy {
            [0.5 * (sp[0] + sp[1]), 0.5 * (sp[0] - sp[1]), sp[2]]
        } else {
            sp
        }
    }

    /// ManualProbeHelper(printer, gcmd, finalize_callback)
    pub fn manual_probe_start(&mut self, g: &GCmd, finalize: Finalize) -> PResult<()> {
        self.load_manual_probe()?;
        let speed = g.get_float(self, "SPEED", Some(5.))?;
        // MANUAL_METHOD (mainline v0.14): no other method is registered here
        if !self.profile.creality && g.get(self, "MANUAL_METHOD", Some("manual"))? != "manual" {
            return Err("Not supported manual method".into());
        }
        self.verify_no_manual_probe()?;
        self.register_command("ACCEPT", cmd_accept, false, Some("Accept the current Z position"))?;
        self.register_command("NEXT", cmd_accept, false, None)?;
        self.register_command("ABORT", cmd_abort, false, Some("Abort manual Z probing tool"))?;
        self.register_command("TESTZ", cmd_testz, false, Some("Move to new Z height"))?;
        self.respond_info(
            "Starting manual Z probe. Use TESTZ to adjust position.\nFinish with ACCEPT or ABORT command.",
            true,
        );
        let start_position = self.th.commanded_pos;
        self.manual_probe.as_mut().unwrap().helper = Some(Helper {
            finalize,
            speed,
            past_positions: Vec::new(),
            start_position,
            last_toolhead_pos: None,
            last_kinematics_pos: [0.; 3],
        });
        self.mp_report_z_status(false, None);
        Ok(())
    }

    fn mp_helper(&mut self) -> &mut Helper {
        self.manual_probe.as_mut().unwrap().helper.as_mut().unwrap()
    }

    fn mp_kinematics_pos(&mut self) -> [f64; 3] {
        let pos = self.th.commanded_pos;
        if self.mp_helper().last_toolhead_pos == Some(pos) {
            return self.mp_helper().last_kinematics_pos;
        }
        self.flush_step_generation();
        let k = self.kin_calc_position();
        let h = self.mp_helper();
        h.last_toolhead_pos = Some(pos);
        h.last_kinematics_pos = k;
        k
    }

    fn mp_move_z(&mut self, z_pos: f64) -> PResult<()> {
        let speed = self.mp_helper().speed;
        let cur = pos_mm(self.th.commanded_pos[2]);
        let r = (|| -> PResult<()> {
            let bob = z_pos + Z_BOB_MINIMUM;
            if cur < bob {
                self.manual_move([None, None, Some(bob)], speed)?;
            }
            self.manual_move([None, None, Some(z_pos)], speed)
        })();
        if r.is_err() {
            self.mp_finalize(false)?;
        }
        r
    }

    fn mp_report_z_status(&mut self, warn_no_change: bool, prev: Option<f64>) {
        let z_pos = self.mp_kinematics_pos()[2];
        if warn_no_change && Some(z_pos) == prev {
            self.respond_info("WARNING: No change in position (reached stepper resolution)", true);
        }
        let pp = self.mp_helper().past_positions.clone();
        let mut next = pp.partition_point(|v| *v < z_pos);
        let previ = next as isize - 1;
        if next < pp.len() && pp[next] == z_pos {
            next += 1;
        }
        let prev_val = (previ >= 0).then(|| pp[previ as usize]);
        let next_val = (next < pp.len()).then(|| pp[next]);
        let s = |v: Option<f64>| v.map(|x| format!("{x:.3}")).unwrap_or_else(|| "??????".into());
        let m = self.manual_probe.as_mut().unwrap();
        m.is_active = true;
        m.z_position = Some(z_pos);
        m.z_position_lower = prev_val;
        m.z_position_upper = next_val;
        self.respond_info(
            &format!("Z position: {} --> {z_pos:.3} <-- {}", s(prev_val), s(next_val)),
            true,
        );
    }

    fn mp_finalize(&mut self, success: bool) -> PResult<()> {
        {
            let m = self.manual_probe.as_mut().unwrap();
            m.is_active = false;
            m.z_position = None;
            m.z_position_lower = None;
            m.z_position_upper = None;
        }
        for c in ["ACCEPT", "NEXT", "ABORT", "TESTZ"] {
            self.unregister_command(c);
        }
        let kin_pos = if success { Some(self.mp_kinematics_pos()) } else { None };
        let fin = self.mp_helper().finalize;
        self.manual_probe.as_mut().unwrap().helper = None;
        // create_probe_result(kin_pos)
        let mpresult = kin_pos.map(|k| ProbeResult::new(k, [0.; 3]));
        match fin {
            Finalize::ManualProbe => {
                if let Some(mp) = mpresult {
                    self.respond_info(&format!("Z position is {:.3}", mp.bed_z), true);
                }
            }
            Finalize::ZEndstop => {
                let Some(mp) = mpresult else { return Ok(()) };
                let ep = self.manual_probe.as_ref().unwrap().z_position_endstop.unwrap_or(0.);
                let z = ep - mp.bed_z;
                self.respond_info(
                    &format!("stepper_z: position_endstop: {z:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
                    true,
                );
                self.configfile_set("stepper_z", "position_endstop", &format!("{z:.3}"));
            }
            Finalize::ProbeCalibrate => self.probe_calibrate_finalize(mpresult),
            Finalize::Points(h) => return self.pph_manual_probe_finalize(h, mpresult),
        }
        Ok(())
    }
}

fn cmd_manual_probe(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.manual_probe_start(g, Finalize::ManualProbe)
}

fn cmd_z_endstop_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.manual_probe_start(g, Finalize::ZEndstop)
}

fn cmd_z_offset_apply_endstop(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let offset = pos_mm(p.gm.homing_position[2]);
    if offset == 0. {
        p.respond_info("Nothing to do: Z Offset is 0", true);
        return Ok(());
    }
    let ep = p.manual_probe.as_ref().and_then(|m| m.z_position_endstop).unwrap_or(0.);
    let new = ep - offset;
    p.respond_info(
        &format!("stepper_z: position_endstop: {new:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
        true,
    );
    p.configfile_set("stepper_z", "position_endstop", &format!("{new:.3}"));
    Ok(())
}

fn cmd_accept(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let pos = p.th.commanded_pos;
    let start = p.mp_helper().start_position;
    if pos[..2] != start[..2] || pos[2] >= start[2] {
        p.respond_info(
            "Manual probe failed! Use TESTZ commands to position the\nnozzle prior to running ACCEPT.",
            true,
        );
        return p.mp_finalize(false);
    }
    p.mp_finalize(true)
}

fn cmd_abort(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.mp_finalize(false)
}

fn cmd_testz(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let z_pos = p.mp_kinematics_pos()[2];
    let pp = &mut p.mp_helper().past_positions;
    let insert = pp.partition_point(|v| *v < z_pos);
    if insert >= pp.len() || pp[insert] != z_pos {
        pp.insert(insert, z_pos);
    }
    let pp = pp.clone();
    let req = g.get(p, "Z", None)?;
    let next = match req.as_str() {
        "+" | "++" => {
            let mut check = 9999999999999.9;
            if insert + 1 < pp.len() {
                check = pp[insert + 1];
            }
            if req == "+" {
                check = (check + z_pos) / 2.;
            }
            f64::min(check, z_pos + BISECT_MAX)
        }
        "-" | "--" => {
            let mut check = -9999999999999.9;
            if insert > 0 {
                check = pp[insert - 1];
            }
            if req == "-" {
                check = (check + z_pos) / 2.;
            }
            f64::max(check, z_pos - BISECT_MAX)
        }
        _ => z_pos + g.get_float(p, "Z", None)?,
    };
    p.mp_move_z(next)?;
    p.mp_report_z_status(next != z_pos, Some(z_pos));
    Ok(())
}
