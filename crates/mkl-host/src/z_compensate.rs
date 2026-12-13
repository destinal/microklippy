// Creality's z_compensate (the Ender-3 V3 KE's automatic Z offset and nozzle
// clean), ported clean-room: written from the specification
// (Z-COMPENSATE-SPEC-CR.md, revision 1) and scribbler's bench captures of the
// stock firmware only, never from Creality's own source.
//
// It works through the KE's prtouch (prtouch_ke.rs): each "touch" is a group
// of nozzle strain-gauge touches the main board drives by itself. The Z offset
// is the difference between where the CR-Touch and the nozzle meet the bed.
//
// Deliberate differences from stock (the owner's decisions of 2026-12-12) are
// listed in docs/architecture/modules.md §3.4: all four calibration points are
// used (stock used two), the bed mesh and the speed limits come back after an
// error, and the error lift really happens. Every error still shuts Klipper
// down, as on stock. [inf] marks what the specification leaves open.

use super::*;
use crate::toolhead::pos_mm;

/// Never raised, by stock's code either (spec section 7): the one code it shares with
/// Z_OFFSET_CALIBRATION's (key401) can therefore never be ambiguous.
#[allow(dead_code)]
const ZC_CAL_DATA_ERROR: ErrCode = ErrCode {
    code: "key401",
    msg: "PR_ERR_CODE_CAL_DATA_ERROR: An error occurred during data calculation..",
};
const ZC_Z_OFFSET_CALIBRATION: ErrCode = ErrCode {
    code: "key401",
    msg: "PR_ERR_CODE_Z_OFFSET_CALIBRATION: Ceramic pressure sensitive mistrigger..",
};
const ZC_SSAP_TEST_ERROR: ErrCode = ErrCode {
    code: "key402",
    msg: "PR_ERR_CODE_SSAP_TEST_ERROR: Synchronization line communication is not available, please check the connection..",
};

/// The [z_compensate] section (spec section 2) and its state.
#[derive(Clone, Debug)]
pub struct ZCompensate {
    pub tri_expand_mm: f64,
    pub g29_down_min_z: f64,
    pub vs_start_z_pos: f64,
    pub show_msg: bool,
    pub bl_offset: [f64; 2],
    pub noz_pos_center: [f64; 2],
    pub noz_pos_offset: [f64; 2],
    pub pumpback_mm: f64,
    pub pr_probe_cnt: usize,
    pub pr_clear_probe_cnt: usize,
    pub type_nozz: i64,
    pub hot_start_temp: f64,
    pub hot_end_temp: f64,
    pub hot_rub_temp: f64,
    pub bed_add_temp: f64,
    pub pa_clr_dis_mm: f64,
    pub pa_clr_down_mm: f64,
    pub clr_noz_start_x: f64,
    pub clr_noz_start_y: f64,
    pub clr_noz_len_x: f64,
    pub clr_noz_len_y: f64,
    pub clr_xy_spd: f64,
    pub tri_min_hold: f64,
    pub tri_max_hold: f64,
    pub bed_max_err: f64,
    pub pa_clr_dis_mm_x: f64,
    pub pa_clr_dis_mm_y: f64,
    /// `speed`: the error lift's speed only
    pub tri_z_down_spd: f64,
    pub rdy_xy_spd: f64,
    pub rdy_z_spd: f64,
    pub run_max: [f64; 4],
    // state
    pub z_offset_move: f64,
    pub auto_alignment_status: i64,
    saved_par: Option<[f64; 4]>,
}

/// A float with a comment glued on (`180#...`): the number before it, as Creality's Klippy
/// reads stock's printer.cfg.
fn zc_float(cfg: &mkl_config::Config, sec: &str, key: &str, d: f64, min: Option<f64>, max: Option<f64>) -> PResult<f64> {
    let Some(raw) = cfg.get(sec, key) else { return Ok(d) };
    let v = raw.split('#').next().unwrap_or("").trim();
    let v: f64 = v
        .parse()
        .map_err(|_| format!("Unable to parse option '{key}' in section '{sec}'"))?;
    check_range(sec, key, v, min, max)?;
    Ok(v)
}

fn zc_pair(cfg: &mkl_config::Config, sec: &str, key: &str, d: Option<[f64; 2]>) -> PResult<[f64; 2]> {
    let Some(raw) = cfg.get(sec, key) else {
        return d.ok_or_else(|| format!("Option '{key}' in section '{sec}' must be specified"));
    };
    let v: Vec<f64> = raw
        .split('#')
        .next()
        .unwrap_or("")
        .split(',')
        .map(|x| x.trim().parse::<f64>())
        .collect::<Result<_, _>>()
        .map_err(|_| format!("Unable to parse option '{key}' in section '{sec}'"))?;
    if v.len() != 2 {
        return Err(format!("Option '{key}' in section '{sec}' must have 2 elements"));
    }
    Ok([v[0], v[1]])
}

impl Printer {
    fn zc(&self) -> &ZCompensate {
        self.z_compensate.as_ref().expect("z_compensate")
    }

    fn zc_mut(&mut self) -> &mut ZCompensate {
        self.z_compensate.as_mut().expect("z_compensate")
    }

    /// [z_compensate]: after [prtouch_v2], whose object it looks up at config time.
    pub fn load_z_compensate(&mut self, sec: &str) -> PResult<()> {
        let cfg = &self.cfg;
        let f = |key: &str, d: f64, min: Option<f64>, max: Option<f64>| zc_float(cfg, sec, key, d, min, max);
        let i = |key: &str, d: i64, min: i64, max: i64| -> PResult<i64> {
            let v = zc_float(cfg, sec, key, d as f64, Some(min as f64), Some(max as f64))?;
            if v.fract() != 0. {
                return Err(format!("Unable to parse option '{key}' in section '{sec}'"));
            }
            Ok(v as i64)
        };
        let b = |key: &str| -> PResult<bool> { Ok(cfg.get_bool(sec, key, Some(false))?.unwrap_or(false)) };
        let use_adc = b("use_adc")?;
        let tri_min_hold = i("tri_min_hold", if use_adc { 3 } else { 2000 }, 1, 200000)?;
        let tri_max_hold = i("tri_max_hold", if use_adc { 3072 } else { 6000 }, tri_min_hold, 600000)?;
        let speed = f("speed", 10., Some(0.1), Some(100.))?;
        let lift_speed = f("lift_speed", speed, Some(0.1), Some(100.))?;
        let z = ZCompensate {
            tri_expand_mm: f("tri_expand_mm", 0.05, Some(-0.2), Some(0.3))?,
            g29_down_min_z: f("g29_down_min_z", 25., Some(5.), Some(500.))?,
            vs_start_z_pos: f("vs_start_z_pos", 3., Some(0.), Some(10.))?,
            show_msg: b("show_msg")?,
            bl_offset: zc_pair(cfg, sec, "bl_offset", Some([0., 0.]))?,
            noz_pos_center: zc_pair(cfg, sec, "noz_pos_center", None)?,
            noz_pos_offset: zc_pair(cfg, sec, "noz_pos_offset", None)?,
            pumpback_mm: f("pumpback_mm", 5., Some(0.), Some(80.))?,
            pr_probe_cnt: i("pr_probe_cnt", 5, 1, 10)? as usize,
            pr_clear_probe_cnt: i("pr_clear_probe_cnt", 5, 1, 10)? as usize,
            type_nozz: i("type_nozz", 0, 0, 5)?,
            hot_start_temp: f("hot_start_temp", 140., Some(80.), Some(200.))?,
            hot_end_temp: f("hot_end_temp", 140., Some(80.), Some(200.))?,
            hot_rub_temp: f("hot_rub_temp", 200., Some(180.), Some(300.))?,
            bed_add_temp: f("bed_add_temp", 60., Some(45.), Some(100.))?,
            pa_clr_dis_mm: f("pa_clr_dis_mm", 30., Some(2.), Some(100.))?,
            pa_clr_down_mm: f("pa_clr_down_mm", -0.15, Some(-1.), Some(1.))?,
            clr_noz_start_x: f("clr_noz_start_x", 0., Some(-10.), Some(1000.))?,
            clr_noz_start_y: f("clr_noz_start_y", 0., Some(0.), Some(1000.))?,
            clr_noz_len_x: f("clr_noz_len_x", 0., Some(-10.), Some(1000.))?,
            clr_noz_len_y: f("clr_noz_len_y", 0., Some(-10.), Some(1000.))?,
            clr_xy_spd: f("clr_xy_spd", 2.0, Some(0.1), Some(10.))?,
            tri_min_hold: tri_min_hold as f64,
            tri_max_hold: tri_max_hold as f64,
            bed_max_err: f("bed_max_err", 5., Some(1.), Some(10.))?,
            pa_clr_dis_mm_x: f("pa_clr_dis_mm_x", 0., Some(0.), Some(100.))?,
            pa_clr_dis_mm_y: f("pa_clr_dis_mm_y", 30., Some(0.), Some(100.))?,
            tri_z_down_spd: speed,
            rdy_xy_spd: f("rdy_xy_spd", 250., Some(1.), Some(1000.))?,
            rdy_z_spd: f("rdy_z_spd", lift_speed, Some(1.), Some(50.))?,
            run_max: [
                f("run_max_velocity", 500., Some(1.), Some(5000.))?,
                f("run_max_accel", 500., Some(1.), Some(50000.))?,
                f("run_max_z_velocity", 20., Some(1.), Some(5000.))?,
                f("run_max_z_accel", 200., Some(1.), Some(50000.))?,
            ],
            z_offset_move: 0.,
            auto_alignment_status: 0,
            saved_par: None,
        };
        // read as stock reads them, not used by its flows
        let _ = (
            f("z_offset_cex_axis", 3., Some(1.), Some(10.))?,
            f("acc_ctl_mm", 0.5, Some(0.), Some(10.))?,
            i("low_spd_nul", 5, 1, 10)?,
            cfg.get(sec, "send_step_duty"),
            cfg.get(sec, "tri_wave_ip"),
        );
        self.z_compensate = Some(z);
        self.register_command(
            "Z_OFFSET_CALIBRATION",
            cmd_z_offset_calibration,
            false,
            Some("Z offset calibration"),
        )?;
        self.register_command("Z_OFFSET_AUTO", cmd_z_offset_auto, false, Some("Z offset auto"))?;
        self.register_command(
            "CRTENSE_NOZZLE_CLEAR",
            cmd_crtense_nozzle_clear,
            false,
            Some("Clear the nozzle on bed."),
        )?;
        Ok(())
    }

    /// get_status(): the screen's progress of the clean (0-3) and the calibration (4, 5).
    pub fn z_compensate_status(&self) -> Option<i64> {
        self.z_compensate.as_ref().map(|z| z.auto_alignment_status)
    }

    // ------------------------------------------------------------------
    // helpers (section 4.5)

    fn zc_msg(&mut self, msg: &str) {
        if self.zc().show_msg {
            self.respond_info(msg, true);
        }
    }

    /// move(): a G1, then wait for it (no log line, unlike prtouch's).
    fn zc_move(&mut self, pos: &[f64], speed: f64) -> PResult<()> {
        let f = (speed * 60.) as i64;
        let cmd = if pos.len() >= 3 {
            format!("G1 F{f} X{:.3} Y{:.3} Z{:.3}", pos[0], pos[1], pos[2])
        } else {
            format!("G1 F{f} X{:.3} Y{:.3}", pos[0], pos[1])
        };
        self.run_script(&cmd)?;
        self.wait_moves();
        if self.shutdown.is_some() {
            return Err(shutdown_err());
        }
        Ok(())
    }

    /// set_hot_temps() / set_bed_temps(): the target, then (wait) until the heater is within
    /// `err` of it [inf: on either side].
    fn zc_temp(&mut self, heater: &str, temp: f64, wait: bool, err: f64) -> PResult<()> {
        let h = self.heater_index(heater)?;
        self.set_temperature(h, temp, false)?;
        if !wait {
            return Ok(());
        }
        loop {
            let (t, target) = self.heater_get_temp(h);
            if target <= 0. || (target - t).abs() <= err {
                return Ok(());
            }
            self.pr_delay(0.1)?;
        }
    }

    /// set_step_par(): the run limits, or (load_sys) the printer's own back.
    fn zc_step_par(&mut self, load_sys: bool) {
        let (scv, mcr) = (self.th.square_corner_velocity, self.th.min_cruise_ratio);
        if load_sys {
            if let Some([v, a, zv, za]) = self.zc_mut().saved_par.take() {
                self.set_velocity_limit(v, a, scv, mcr);
                self.th.max_z_velocity = zv;
                self.th.max_z_accel = za;
            }
            return;
        }
        if self.zc().saved_par.is_none() {
            let s = [
                self.th.max_velocity,
                self.th.max_accel,
                self.th.max_z_velocity,
                self.th.max_z_accel,
            ];
            self.zc_mut().saved_par = Some(s);
        }
        let [v, a, zv, za] = self.zc().run_max;
        self.set_velocity_limit(v, a, scv, mcr);
        self.th.max_z_velocity = zv;
        self.th.max_z_accel = za;
    }

    /// The G-code Z offset an earlier run left, taken off again (`SET_GCODE_OFFSEt` in stock).
    fn zc_clear_offset(&mut self) -> PResult<()> {
        let zom = pos_mm(self.gm.homing_position[2]);
        self.zc_mut().z_offset_move = zom;
        self.run_script(&format!("SET_GCODE_OFFSET Z_ADJUST={:.6} MOVE=1", 0. - zom))?;
        self.zc_mut().z_offset_move = 0.;
        Ok(())
    }

    fn zc_raise(&mut self, e: &ErrCode, vals: &str) -> String {
        let spd = self.zc().tri_z_down_spd;
        self.pk_raise(e, vals, spd)
    }

    /// TEST_SWAP (a method, not a command): the swap pin, 0 then 1.
    fn zc_test_swap(&mut self) -> PResult<()> {
        let (a, b) = self.pk_swap_test()?;
        if a == 0 && b == 1 {
            self.respond_info("[SWAP_TEST]---Swap Test Success---", true);
            return Ok(());
        }
        self.respond_info("[SWAP_TEST]!!!Swap Test ERROR!!!", true);
        Err(self.zc_raise(&ZC_SSAP_TEST_ERROR, &format!("[{a}, {b}]")))
    }

    // ------------------------------------------------------------------
    // the flows (section 4)

    /// cr10se_clear_nozzle(): probe both ends of the cleaning line, wipe along it hot, cool.
    fn zc_clear_nozzle(&mut self, hot_start: f64, hot_rub: f64, hot_end: f64, bed_add: f64) -> PResult<()> {
        self.zc_mut().auto_alignment_status = 0;
        let zom = pos_mm(self.gm.homing_position[2]);
        self.zc_msg(&format!("gcode_move.homing_position[2] = {:.6} ", 0. - zom));
        self.zc_clear_offset()?;
        let z = self.zc().clone();
        let (hot_start, hot_end) = if z.type_nozz == 1 {
            (hot_rub, hot_rub)
        } else {
            (hot_start, hot_end)
        };
        self.zc_temp("heater_bed", bed_add, false, 5.)?;
        self.zc_temp("extruder", hot_start, false, 10.)?;
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        self.bed_mesh_set_mesh(None)?;
        self.zc_step_par(false);
        let r = self.zc_clear_nozzle_inner(&z, hot_start, hot_rub, hot_end, bed_add);
        // owner's fix (Z1): the limits and the mesh come back on an error too
        self.zc_step_par(true);
        let m = self.bed_mesh_set_mesh(mesh);
        r?;
        m?;
        self.run_script("G28 Z")
    }

    fn zc_clear_nozzle_inner(
        &mut self,
        z: &ZCompensate,
        hot_start: f64,
        hot_rub: f64,
        hot_end: f64,
        bed_add: f64,
    ) -> PResult<()> {
        let pos = self.pr_pos();
        let p = self.pt_mut();
        let ux = p.uniform(0., z.clr_noz_len_x - z.pa_clr_dis_mm_x);
        let uy = p.uniform(0., z.clr_noz_len_y - z.pa_clr_dis_mm_y);
        let mut src = [z.clr_noz_start_x + ux, z.clr_noz_start_y + uy, z.bed_max_err, pos[3]];
        let mut end = [src[0] + z.pa_clr_dis_mm_x, src[1] + z.pa_clr_dis_mm_y, src[2], src[3]];
        let holds = Some((z.tri_min_hold, z.tri_max_hold));
        let n = z.pr_clear_probe_cnt;
        self.zc_mut().auto_alignment_status = 1;
        self.zc_temp("extruder", hot_start, true, 10.)?;
        self.zc_mut().auto_alignment_status = 2;
        self.zc_temp("heater_bed", bed_add, true, 5.)?;
        self.zc_mut().auto_alignment_status = 3;
        self.zc_move(&src[..3], z.rdy_xy_spd)?;
        src[2] = self.pk_run_step_prtouch(z.g29_down_min_z, 0., false, n, n, true, holds)?;
        self.zc_move(&end[..3], z.rdy_xy_spd)?;
        end[2] = self.pk_run_step_prtouch(z.g29_down_min_z, 0., false, n, n, true, holds)?;
        self.zc_move(&[src[0], src[1], z.bed_max_err], z.rdy_xy_spd)?;
        // pa_clr_down_mm (-0.15) has opposite signs at the two ends: the wipe slopes 0.3 mm
        // into the plate, as stock's does (Z8)
        self.zc_move(&[src[0], src[1] + 5., src[2] - z.pa_clr_down_mm], z.rdy_z_spd)?;
        self.zc_temp("extruder", hot_rub, true, 10.)?;
        self.run_script("G91")?;
        self.run_script(&format!("G0 E-{:.6}", z.pumpback_mm))?;
        self.run_script("G90")?;
        end[3] = self.pr_pos()[3];
        self.zc_move(&[end[0], end[1] - 5., end[2] + z.pa_clr_down_mm], z.clr_xy_spd)?;
        self.run_script("M106 S255")?;
        self.zc_temp("extruder", hot_end, true, 5.)?;
        self.zc_temp("heater_bed", bed_add, true, 5.)?;
        self.zc_move(&[end[0] + z.pa_clr_dis_mm, end[1], end[2] + z.bed_max_err], 100.)?;
        self.run_script("M107")?;
        self.zc_temp("heater_bed", bed_add, true, 5.)
    }

    /// cmd_Z_OFFSET_CALIBRATION: the CR-Touch and the nozzle gauge at four points around
    /// noz_pos_center; the new z_offset is the mean difference less tri_expand_mm.
    fn zc_z_offset_calibration(&mut self, g: &GCmd) -> PResult<()> {
        self.zc_mut().auto_alignment_status = 4;
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        self.bed_mesh_set_mesh(None)?;
        let r = self.zc_z_offset_calibration_inner(g);
        // owner's fix (Z1): the mesh comes back on an error too
        let m = self.bed_mesh_set_mesh(mesh);
        r?;
        m?;
        self.zc_mut().auto_alignment_status = 5;
        Ok(())
    }

    fn zc_z_offset_calibration_inner(&mut self, g: &GCmd) -> PResult<()> {
        let zom = pos_mm(self.gm.homing_position[2]);
        self.zc_msg(&format!("gcode_move.homing_position[2] = {zom:.6} "));
        self.zc_clear_offset()?;
        let z = self.zc().clone();
        let p = self.pt_mut();
        let dx = p.uniform(z.noz_pos_offset[0], z.noz_pos_offset[1]);
        let dy = p.uniform(z.noz_pos_offset[0], z.noz_pos_offset[1]);
        let [cx, cy] = z.noz_pos_center;
        let pr_pos = [[cx + dx, cy + dy], [cx - dx, cy - dy], [cx + dx, cy - dy], [cx - dx, cy + dy]];
        let mut z_offset = [0f64; 4];
        let mut bl_z = [0f64; 4];
        let mut pr_z = [0f64; 4];
        // Owner's fix (Z2): all four points. Stock built four and probed only the first two.
        for (i, xy) in pr_pos.iter().enumerate() {
            self.zc_move(&[xy[0] - z.bl_offset[0], xy[1] - z.bl_offset[1], 8.], 100.)?;
            bl_z[i] = self.run_single_probe(g)?.test_z;
            self.pr_move(&[xy[0], xy[1], z.vs_start_z_pos], 100.)?;
            self.pr_get_mm_per_step(true);
            pr_z[i] = self.pk_run_step_prtouch(z.g29_down_min_z, 0., false, z.pr_probe_cnt, z.pr_probe_cnt, true, None)?;
            z_offset[i] = bl_z[i] - pr_z[i];
        }
        let z_offset_old = self.probe.as_ref().map(|p| p.z_offset).unwrap_or(0.);
        for i in 0..4 {
            self.zc_msg(&format!(
                "bl_data[{i}]= {:.6}, pr_data[{i}] = {:.6}, z_offset[{i}] = {:.6}",
                bl_z[i] - z_offset_old,
                pr_z[i] - z_offset_old,
                z_offset[i]
            ));
        }
        let z_offset_new = z_offset.iter().sum::<f64>() / 4. - z.tri_expand_mm;
        self.zc_msg(&format!("z_offset_new = {z_offset_new:.6} "));
        let zom = z_offset_old - z_offset_new;
        self.zc_mut().z_offset_move = zom;
        self.run_script(&format!("SET_GCODE_OFFSET Z_ADJUST={zom:.6} MOVE=1"))?;
        if z_offset_new < 0. {
            self.run_script(&format!("SET_GCODE_OFFSET Z_ADJUST={:.6} MOVE=1", -zom))?;
            self.zc_mut().z_offset_move = 0.;
            // [inf] stock's values for this error are not known; the offset it computed
            return Err(self.zc_raise(&ZC_Z_OFFSET_CALIBRATION, &format!("[{}]", pf(z_offset_new))));
        }
        self.run_script("Z_OFFSET_APPLY_PROBE")?;
        self.run_script("CXSAVE_CONFIG")
    }
}

// ----------------------------------------------------------------------
// the G-code commands (section 3)

/// Z_OFFSET_AUTO: clean the nozzle, calibrate, save (stock saves twice: Z7, kept).
fn cmd_z_offset_auto(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.zc_test_swap()?;
    p.zc_clear_offset()?;
    cmd_crtense_nozzle_clear(p, g)?;
    p.zc_z_offset_calibration(g)?;
    p.run_script("CXSAVE_CONFIG")
}

fn cmd_z_offset_calibration(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.zc_z_offset_calibration(g)
}

/// CRTENSE_NOZZLE_CLEAR [HOT_START_TEMP=] [HOT_RUB_TEMP=] [HOT_END_TEMP=] [BED_ADDTEMP=]
fn cmd_crtense_nozzle_clear(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    p.zc_test_swap()?;
    let z = p.zc().clone();
    let hs = g.get_float(p, "HOT_START_TEMP", Some(z.hot_start_temp))?;
    let hr = g.get_float(p, "HOT_RUB_TEMP", Some(z.hot_rub_temp))?;
    let he = g.get_float(p, "HOT_END_TEMP", Some(z.hot_end_temp))?;
    let ba = g.get_float(p, "BED_ADDTEMP", Some(z.bed_add_temp))?;
    p.zc_clear_nozzle(hs, hr, he, ba)
}
