// Creality's prtouch_v2 on the Nebula Pad line (the Ender-3 V3 KE's nozzle
// strain gauge, PR_VERSION 307), ported clean-room: written from the KE
// specification (KE-PRTOUCH-SPEC-CR.md, revision 1) and scribbler's bench
// captures of the stock firmware only, never from Creality's own source.
//
// The MCU protocol and the low-level helpers are the K1's (the parent module,
// prtouch.rs). On the KE, prtouch is not the probe: the CR-Touch ([bltouch])
// homes Z and probes the mesh. z_compensate (z_compensate.rs) drives this
// module for the nozzle clean and the automatic Z offset; the rest of its
// G-code commands are for debugging.
//
// Deliberate differences from stock (the owner's decisions of 2026-12-12) are
// listed in docs/architecture/modules.md §3.4. Places where the specification
// is silent or inferred are marked [inf].

use super::*;

/// The Nebula build's error dictionaries (KE spec section 11).
pub(super) const KE_SWAP_PIN_DETECTI: ErrCode = ErrCode {
    code: "key532",
    msg: "PR_ERR_CODE_SWAP_PIN_DETECTI: The synchronization pin test failed, pres_swap_pin={0}, step_swap_pin={1}.",
};
const KE_PRES_READ_DATA_TIMEOUT: ErrCode = ErrCode {
    code: "key520",
    msg: "PR_ERR_CODE_PRES_READ_DATA_TIMEOUT: The data read interval is too large, need=11ms, actual={0}.",
};
const KE_PRES_VAL_IS_CONSTANT: ErrCode = ErrCode {
    code: "key521",
    msg: "PR_ERR_CODE_PRES_VAL_IS_CONSTANT: The pressure data for channel={0} is incorrect. The value is constant {1}.",
};
const KE_PRES_NOT_BE_SENSED: ErrCode = ErrCode {
    code: "key522",
    msg: "PR_ERR_CODE_PRES_NOT_BE_SENSED: The pressure data in channel={0} cannot be properly sensed.",
};
const KE_PRES_LOST_RUN_DATA: ErrCode = ErrCode {
    code: "key523",
    msg: "PR_ERR_CODE_PRES_LOST_RUN_DATA: The pressure data is lost when the probe is over and waiting for the data to be sent back.",
};
const KE_PRES_NOISE_TOO_BIG: ErrCode = ErrCode {
    code: "key524",
    msg: "PR_ERR_CODE_PRES_NOISE_TOO_BIG: Sensor data noise is too big, channel={0}.",
};
const KE_STEP_LOST_RUN_DATA: ErrCode = ErrCode {
    code: "key527",
    msg: "PR_ERR_CODE_STEP_LOST_RUN_DATA: The motor step data is lost when the probe is over and waiting for data return",
};
const KE_G28_Z_DETECTION_TIMEOUT: ErrCode = ErrCode {
    code: "key529",
    msg: "PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT: G28 Z try probe out of times.",
};
const KE_CK_BED_MESH_OUT_RANGE: ErrCode = ErrCode {
    code: "key533",
    msg: "PR_ERR_CODE_CK_BED_MESH_OUT_RANGE: A hot bed tilting procedure that differs too much from bed_mesh data.",
};

/// Why a touch group failed: one of the module's errors (stock's lift and shutdown follow) or
/// a plain one (a shutdown already, a lost board).
enum GroupErr {
    Raise(&'static ErrCode, String),
    Plain(String),
}

/// The gauge counts self tests 4 and 5 compare with (non-adc).
const SELF_TEST_NOISE: f64 = 200.;

impl Printer {
    /// Is Z homed (Klipper knows where the nozzle is)?
    pub(super) fn pk_z_homed(&self) -> bool {
        self.th.limits[2].0 <= self.th.limits[2].1
    }

    // ------------------------------------------------------------------
    // configuration (sections 2 and 3.1)

    /// [prtouch_v2] on the Nebula Pad line: no probe object, scalar trigger options.
    pub fn load_prtouch_ke(&mut self, sec: &str) -> PResult<()> {
        let cfg = &self.cfg;
        let f = |key: &str, d: f64, min: Option<f64>, max: Option<f64>| -> PResult<f64> {
            let set = cfg.get(sec, key).is_some();
            let v = cfg.get_f64(sec, key, Some(d))?;
            if set {
                check_range(sec, key, v, min, max)?;
            }
            Ok(v)
        };
        let i = |key: &str, d: i64, min: Option<i64>, max: Option<i64>| -> PResult<i64> {
            let set = cfg.get(sec, key).is_some();
            let v = cfg.get_i64(sec, key, Some(d))?;
            if set {
                check_range(sec, key, v as f64, min.map(|x| x as f64), max.map(|x| x as f64))?;
            }
            Ok(v)
        };
        let b = |key: &str, d: bool| -> PResult<bool> { Ok(cfg.get_bool(sec, key, Some(d))?.unwrap_or(d)) };
        let use_adc = b("use_adc", false)?;
        let adc = |a: f64, n: f64| if use_adc { a } else { n };
        let tri_acq_ms = i("tri_acq_ms", if use_adc { 1 } else { 12 }, Some(1), Some(1000))?;
        let tri_min_hold = i("tri_min_hold", if use_adc { 3 } else { 2000 }, Some(1), Some(200000))?;
        let tri_max_hold = i(
            "tri_max_hold",
            if use_adc { 3072 } else { 6000 },
            Some(tri_min_hold),
            Some(600000),
        )?;
        let speed = f("speed", adc(10., 2.5), Some(0.1), Some(adc(30., 5.)))?;
        let tri_z_up_spd = f("lift_speed", speed * adc(1.0, 2.0), Some(0.1), Some(100.))?;
        let bed_set = cfg.get(sec, "bed_max_err").is_some();
        let bed_max_err = f("bed_max_err", adc(5., 3.), Some(1.), Some(10.))?;
        let max_z = cfg.get_f64("stepper_z", "position_max", Some(300.))?;
        let min_z = cfg.get_f64("stepper_z", "position_min", Some(0.))?;
        let pa_clr_dis_mm = f("pa_clr_dis_mm", 30., Some(2.), Some(100.))?;
        let c = PrCfg {
            use_adc,
            tri_acq_ms,
            tri_send_ms: i("tri_send_ms", 10, Some(1), Some(1000))?,
            tri_need_cnt: i("tri_need_cnt", 1, Some(1), Some(4))?,
            // the K1's option; the KE's coarse homing gives up after as many passes [inf]
            tri_try_max_times: 10,
            cal_hftr_cut: f("cal_hftr_cut", 10., Some(0.01), Some(100.))?,
            cal_lftr_k1: f("cal_lftr_k1", adc(0.65, 0.85), Some(0.), Some(1.))?,
            tri_min_hold: vec![tri_min_hold as f64],
            tri_max_hold: vec![tri_max_hold as f64],
            tri_hftr_cut: vec![f("tri_hftr_cut", 2., Some(0.01), Some(100.))?],
            tri_lftr_k1: vec![f("tri_lftr_k1", adc(0.5, 0.7), Some(0.), Some(1.))?],
            show_msg: b("show_msg", false)?,
            shake_cnt: i("shake_cnt", 8, Some(1), Some(512))?,
            shake_range: f("shake_range", 0.5, Some(0.1), Some(2.))?,
            hot_min_temp: f("hot_min_temp", 140., Some(80.), Some(200.))?,
            hot_max_temp: f("hot_max_temp", 200., Some(180.), Some(300.))?,
            bed_max_temp: f("bed_max_temp", 60., Some(45.), Some(100.))?,
            pa_clr_dis_mm,
            pa_clr_down_mm: f("pa_clr_down_mm", -0.15, Some(-1.), Some(1.))?,
            clr_noz_start_x: f("clr_noz_start_x", 0., Some(0.), Some(1000.))?,
            clr_noz_start_y: f("clr_noz_start_y", 0., Some(0.), Some(1000.))?,
            clr_noz_len_x: f("clr_noz_len_x", 0., Some(pa_clr_dis_mm + 6.), Some(1000.))?,
            clr_noz_len_y: f("clr_noz_len_y", 0., Some(0.), Some(1000.))?,
            clr_xy_spd: f("clr_xy_spd", 2.0, Some(0.1), Some(10.))?,
            clr_noz_quick: false,
            clr_quick_times: 0,
            clr_quick_high: 0.,
            clr_xy_quick_spd: 0.,
            clr_quick_react_dis: 0.,
            tri_z_up_spd,
            rdy_xy_spd: f("rdy_xy_spd", adc(300., 200.), Some(1.), Some(1000.))?,
            rdy_z_spd: f("rdy_z_spd", tri_z_up_spd, Some(1.), Some(50.))?,
            acc_ctl_mm: f("acc_ctl_mm", adc(0.5, 0.25), Some(0.), Some(10.))?,
            low_spd_nul: i("low_spd_nul", 5, Some(1), Some(10))?,
            // the binary's bounds (0..10) with a default of 16: only a set value is checked
            send_step_duty: i("send_step_duty", 16, Some(0), Some(10))?,
            run_max_velocity: f("run_max_velocity", 500., Some(1.), Some(5000.))?,
            run_max_accel: f("run_max_accel", 500., Some(1.), Some(50000.))?,
            run_max_z_velocity: f("run_max_z_velocity", 20., Some(1.), Some(5000.))?,
            run_max_z_accel: f("run_max_z_accel", 200., Some(1.), Some(50000.))?,
            check_bed_mesh_max_err: f("check_bed_mesh_max_err", 0.2, Some(0.01), Some(1.))?,
            need_self_check: b("need_self_check", false)?,
            bed_max_err,
            bed_max_err_repr: if bed_set { pf(bed_max_err) } else { adc(5., 3.).to_string() },
            max_z,
            min_z,
            g29_down_min_z: f("g29_down_min_z", 25., Some(5.), Some(500.))?,
            probe_min_3err: f("probe_min_3err", 0.1, Some(0.01), Some(1.))?,
            step_base: i("step_base", 1, Some(1), Some(10))?,
            g28_wait_cool_down: b("g28_wait_cool_down", false)?,
            best_above_z: f("best_above_z", adc(3., 2.), Some(2.), Some(10.))?,
            safe_z_dead_dis: f("safe_z_dead_dis", 2., Some(0.), Some(10.))?,
            fan_heat_min_spd: f("fan_heat_min_spd", 0.3, Some(0.), Some(255.))?,
            fan_heat_max_spd: f("fan_heat_max_spd", 1.0, Some(0.), Some(255.))?,
            lost_step_dis: f("lost_step_dis", 0.5, Some(0.), Some(10.))?,
            tilt_corr_dis: f("tilt_corr_dis", 0., Some(-0.1), Some(0.1))?,
            noz_ex_com: f("noz_ex_com", 0.0, Some(0.), Some(1.))?,
            sys_time_duty: f("sys_time_duty", 0.001, Some(1e-5), Some(0.01))?,
            shake_z_velocity: 0,
            shake_z_accel: 0,
            shake_num: 0,
            check_std_max: 0,
            check_std_mim: 0,
            pres_cnt: i("pres_cnt", 1, Some(1), Some(4))? as usize,
        };
        // read as stock reads them; the gap measurement and the lost-step re-levelling are only
        // reachable through the probe path the KE does not use (section 13)
        let _ = (
            f("z_gap_spd", adc(2., 0.6), Some(0.), Some(1.))?,
            b("need_measure_gap", false)?,
            f("gap_dis_range", 0.6, Some(0.2), Some(2.))?,
            b("auto_reg29_after_lost_step", true)?,
            cfg.get(sec, "tri_wave_ip"),
        );
        let step_swap_pin = cfg.get_str(sec, "step_swap_pin")?;
        let pres_swap_pin = cfg.get_str(sec, "pres_swap_pin")?;
        let mut pres_pins = Vec::new();
        for n in 0..c.pres_cnt {
            let (clk, sdo) = if c.use_adc {
                (cfg.get_str(sec, &format!("pres{n}_adc_pins"))?, String::new())
            } else {
                (
                    cfg.get_str(sec, &format!("pres{n}_clk_pins"))?,
                    cfg.get_str(sec, &format!("pres{n}_sdo_pins"))?,
                )
            };
            pres_pins.push((clk, sdo));
        }
        let sp = mkl_config::pins::parse_pin(&step_swap_pin, false, false)?;
        let pp = mkl_config::pins::parse_pin(&pres_swap_pin, false, false)?;
        let step_mcu = self.mcu_of(&sp.chip)?;
        let pres_mcu = self.mcu_of(&pp.chip)?;
        // step first (oid 0), pressure second (oid 1), both on the main board
        let step_oid = self.mcus[step_mcu].create_oid_pub();
        let pres_oid = self.mcus[pres_mcu].create_oid_pub();
        self.mcus[step_mcu].callbacks.push(Cb::PrtouchStep);
        self.mcus[pres_mcu].callbacks.push(Cb::PrtouchPres);
        let step_q = self.alloc_queue_pub(step_mcu);
        let pres_q = self.alloc_queue_pub(pres_mcu);
        let seed = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(1)
            | 1;
        self.prtouch = Some(Prtouch {
            section: sec.to_string(),
            tri_z_down_spd: vec![speed],
            c,
            ke: true,
            step_mcu,
            step_oid,
            step_q,
            step_swap_pin: sp.pin,
            pres_mcu,
            pres_oid,
            pres_q,
            pres_swap_pin: pp.pin,
            pres_pins,
            step_res: Vec::new(),
            pres_res: Vec::new(),
            read_res: Vec::new(),
            step_tri_time: 0.,
            pres_tri_time: 0.,
            pres_tri_chs: 0,
            pres_buf_cnt: 0,
            ver_step: "V0.0".into(),
            ver_pres: "V0.0".into(),
            mm_per_step: 0.,
            g29_cnt: 0,
            mesh_idx: None,
            jump_probe_ready: false,
            after_g28z_skip: false,
            z_set_status: false,
            rdy_z: [bed_max_err; 4],
            rdy_probed: false,
            saved_par: None,
            tri_bed_test_z: Vec::new(),
            last_cal_tri_z: Vec::new(),
            rng: seed,
        });
        let cmds: [(&str, crate::gcode::Handler, &str); 13] = [
            ("TEST_PRTH", cmd_test_prth, "For Debug Cmd"),
            ("READ_PRES", cmd_read_pres, "Read The Press Vals."),
            ("TEST_SWAP", cmd_test_swap, "Test The Swap Pin."),
            ("DEAL_AVGS", cmd_deal_avgs, "Read And Cal The Avgs."),
            ("TRIG_TEST", cmd_trig_test, "Test The Tri is Normal"),
            ("CHECK_BED_MESH", cmd_check_bed_mesh, "Check the bed mesh."),
            ("PRTOUCH_READY", cmd_prtouch_ready, "Test the ready point."),
            ("NOZZLE_CLEAR", cmd_nozzle_clear, "Clear the nozzle on bed."),
            ("SAFE_DOWN_Z", cmd_safe_down_z, "Safe down z before G28"),
            ("SAFE_MOVE_Z", cmd_safe_move_z, "Safe move z"),
            ("COARSE_HOME_Z", cmd_coarse_home_z, "Coarse home z"),
            ("SELF_CHECK_PRTOUCH", cmd_self_check_prtouch, "Self check the pres."),
            ("START_STEP_PRTOUCH", cmd_start_step_prtouch, "Start the step prtouch."),
        ];
        for (name, h, help) in cmds {
            self.register_command(name, h, false, Some(help))?;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // errors (section 11)

    /// ck_and_raise_error(): the safety lift, motors off, the error line, then Klipper shuts
    /// down as on stock (the owner kept that: Creality's screen expects it). Returns the error.
    ///
    /// Owner's fixes: the lift really happens (stock's waited for records the buffer already
    /// held and stopped at once), Klipper is told where Z ended (stock reset it to the height
    /// before the lift), and the message gets "Shutdown due to " once (stock prefixed its
    /// module-wide dict again on every error of the same kind).
    ///
    /// `lift_spd`: prtouch lifts at its lift_speed, z_compensate at its own `speed` [inf].
    pub(super) fn pk_raise(&mut self, e: &ErrCode, vals: &str, lift_spd: f64) -> String {
        if self.shutdown.is_none() {
            let _ = self.pr_enable_steps();
            self.pk_safety_lift(lift_spd);
            let _ = self.pr_disable_steps();
        }
        let shown = format!("{{'code': '{}', 'msg': {}, 'values': {vals}}}", e.code, py_str_repr(e.msg));
        pl("RAISE_ERROR", &shown);
        self.respond_info(&format!("[RAISE_ERROR]{shown}"), false);
        let msg = format!("Shutdown due to {}", e.msg);
        let s = format!("{{'code': '{}', 'msg': {}, 'values': {vals}}}", e.code, py_str_repr(&msg));
        crate::klog!("+++++++++++++++invoke_shutdown");
        self.invoke_shutdown_quiet(&s);
        s
    }

    /// The error's lift: g29_down_min_z (25 mm) on the board, no higher than position_max,
    /// and only when Z is homed (otherwise no one knows the room above).
    fn pk_safety_lift(&mut self, spd: f64) {
        if !self.pk_z_homed() || self.lent.is_some() {
            pl("RAISE_ERROR", "no safety lift: Z is not homed");
            return;
        }
        let c = self.pt().c.clone();
        let z = self.pr_pos()[2];
        let dis = c.g29_down_min_z.min(c.max_z - z);
        if dis <= 0. {
            return;
        }
        let (cnt, us, acc) = self.pr_get_step_cnts(dis, spd);
        if cnt <= 0 {
            return;
        }
        let Ok(lease) = self.lend_z() else { return };
        self.pt_mut().step_res.clear();
        let send = self.pt().c.tri_send_ms;
        let mut left = cnt;
        if self.pr_step_start(1, send, cnt, us, acc).is_ok() {
            let _ = self.pr_wait(dis / spd + 5., |p| {
                p.step_res.len() >= MAX_BUF_LEN && p.step_res.last().is_some_and(|s| s.step == 0.)
            });
            let _ = self.pr_step_stop(1);
            left = self.pt().step_res.last().map(|s| s.step as i64).unwrap_or(cnt).clamp(0, cnt);
        }
        let mm = self.pt().mm_per_step;
        let _ = self.return_z(lease, z + (cnt - left) as f64 * mm);
    }

    // ------------------------------------------------------------------
    // the records (section 6.1)

    /// ck_and_manual_get_step() / ck_and_manual_get_pres(): fewer than 8 records is "no data";
    /// missing ones are asked for again. Some(error, values) when the records stay short.
    /// Owner's fix (K11 as on the K1, B5): the pressure records are asked of the pressure
    /// object (stock asked the step object).
    fn pk_check_records(&mut self, step: bool) -> PResult<Option<(&'static ErrCode, String)>> {
        let (len, tag, err, stride) = if step {
            (self.pt().step_res.len(), "CK_AND_MANUAL_GET_STEP", &KE_STEP_LOST_RUN_DATA, 4)
        } else {
            (self.pt().pres_res.len(), "CK_AND_MANUAL_GET_PRES", &KE_PRES_LOST_RUN_DATA, 2)
        };
        if len == MAX_BUF_LEN {
            return Ok(None);
        }
        if len < MAX_BUF_LEN / 4 {
            return Ok(Some((err, format!("[{len}]"))));
        }
        pl(tag, &format!("need={MAX_BUF_LEN}, recv={len}"));
        for idx in (0..MAX_BUF_LEN as i64).step_by(stride) {
            let have = if step {
                self.pt().step_res.iter().any(|r| r.index == idx)
            } else {
                self.pt().pres_res.iter().any(|r| r.index == idx)
            };
            if have {
                continue;
            }
            pl(tag, &format!("Re trans index={idx}"));
            let (mcu, oid) = if step {
                (self.pt().step_mcu, self.pt().step_oid)
            } else {
                (self.pt().pres_mcu, self.pt().pres_oid)
            };
            let (cmd, resp) = if step {
                ("manual_get_steps", "result_manual_get_steps")
            } else {
                ("manual_get_pres", "resault_manual_get_pres")
            };
            let m = self.query_text(mcu, &format!("{cmd} oid={oid} index={idx}"), resp, Some(oid as i64))?;
            if step {
                push_step(self.pt_mut(), &m);
            } else {
                push_pres(self.pt_mut(), &m);
            }
        }
        let p = self.pt_mut();
        p.step_res.sort_by_key(|r| r.index);
        p.pres_res.sort_by_key(|r| r.index);
        let len = if step { p.step_res.len() } else { p.pres_res.len() };
        if len != MAX_BUF_LEN {
            return Ok(Some((err, format!("[{len}]"))));
        }
        Ok(None)
    }

    // ------------------------------------------------------------------
    // the trigger computation with the KE's logs (section 7)

    fn pk_cal_tri_data(&mut self, start_step: f64, start_pos_z: f64, oft_z: f64) -> PResult<f64> {
        let (lo, hi) = self.mesh_limits()?;
        let pos = self.pr_pos();
        let p = self.pt();
        let n = p.c.pres_cnt;
        let mut lines: Vec<(String, String)> = Vec::new();
        // print_res() and send_wave_tri() first
        let st: Vec<f64> = p.step_res.iter().map(|s| s.tick).collect();
        let sd: Vec<f64> = p.step_res.iter().map(|s| s.step).collect();
        let pt: Vec<f64> = p.pres_res.iter().map(|s| s.tick).collect();
        lines.push(("STEP_TICK".into(), print_ary(&st, 2)));
        lines.push(("STEP_DATA".into(), print_ary(&sd, 2)));
        lines.push(("PRES_TICK".into(), print_ary(&pt, 2)));
        for ch in 0..n {
            let v: Vec<f64> = p.pres_res.iter().map(|s| s.ch[ch]).collect();
            let w: Vec<String> = v.iter().map(|x| (*x as i64).to_string()).collect();
            lines.push(("SHOW_WAVE".into(), format!("{ch},{}", w.join(","))));
            lines.push((format!("PRES_CH{ch}"), print_ary(&v, 2)));
        }
        let (best, scores) = cal::channel_scores(p.pres_tri_chs, [pos[0], pos[1]], lo, hi);
        lines.push((
            "VALID_CH".into(),
            format!("Tri_mark={} best_ch={best} Chs=  {}", p.pres_tri_chs, py_floats(&scores)),
        ));
        let invalid = cal::invalid_score(hi);
        let inp = cal::CalInput {
            step_res: &p.step_res,
            pres_res: &p.pres_res,
            step_tri_time: p.step_tri_time,
            pres_tri_time: p.pres_tri_time,
            start_step,
            start_pos_z,
            oft_z,
            mm_per_step: p.mm_per_step,
            hftr_cut: p.c.cal_hftr_cut,
            lftr_k1: p.c.cal_lftr_k1,
            acq_ms: p.c.tri_acq_ms as f64,
            max_buf_len: MAX_BUF_LEN,
            despike: !p.c.use_adc,
        };
        let mut out_mms = Vec::new();
        for (ch, &score) in scores.iter().enumerate() {
            if score == invalid {
                continue;
            }
            let r = cal::channel(&inp, ch);
            let fl = &r.filtered;
            lines.push((format!("CAL_TRI_DATA_FILTER_CH{ch}"), print_ary(fl, 0)));
            lines.push((
                "TRI_PRES_MSG".into(),
                format!(
                    "start_pres={}, tri_pres={}, end_pres={}, pres_tri_index={}, pres_tri_tick={:.3}",
                    fl[0] as i64,
                    fl[r.pres_tri_index] as i64,
                    fl[fl.len() - 1] as i64,
                    r.pres_tri_index,
                    r.pres_tri_tick
                ),
            ));
            lines.push((
                "TRI_STEP_MSG".into(),
                format!(
                    "start_step={}, tri_step={}, end_step={}, step_tri_index={}, step_tri_tick={:.3}",
                    start_step as i64,
                    r.tri_step as i64,
                    p.step_res.last().map(|s| s.step).unwrap_or(0.) as i64,
                    r.step_tri_index,
                    r.step_tri_tick
                ),
            ));
            lines.push((
                "TRI_OUT_MM".into(),
                format!("mm_pre_step={:.6}, out_mm={:.6}", p.mm_per_step, r.out_mm),
            ));
            out_mms.push(r.out_mm);
        }
        lines.push(("OUT_MMS".into(), print_ary(&out_mms, 2)));
        for (t, l) in &lines {
            pl(t, l);
        }
        if out_mms.is_empty() {
            return Err("prtouch: no gauge triggered".into());
        }
        Ok(out_mms.iter().sum::<f64>() / out_mms.len() as f64)
    }

    // ------------------------------------------------------------------
    // the probing core (section 6)

    /// run_step_prtouch(): one height from a group of up to `pro_cnt` touches at the current
    /// XY, driven by the main board behind Klipper's back; returns the median, in toolhead Z.
    /// `holds`: tri_min_hold / tri_max_hold for this group (the config's when None).
    /// `rt_last` is accepted as stock takes it; the bench shows no use of it [inf].
    #[allow(clippy::too_many_arguments)]
    pub(super) fn pk_run_step_prtouch(
        &mut self,
        down_min_z: f64,
        probe_min_3err: f64,
        rt_last: bool,
        pro_cnt: usize,
        crt_cnt: usize,
        fast_probe: bool,
        holds: Option<(f64, f64)>,
    ) -> PResult<f64> {
        let c = self.pt().c.clone();
        let (min_hold, max_hold) = holds.unwrap_or((c.tri_min_hold[0], c.tri_max_hold[0]));
        let now_pos = self.pr_pos();
        pl(
            "RUN_STEP_PRTOUCH",
            &format!(
                "down_min_z={down_min_z:.6}, probe_min_3err={probe_min_3err:.6}, rt_last={}, pro_cnt={pro_cnt}, crt_cnt={crt_cnt}, fast_probe={}, tri_min_hold={}, tri_max_hold={}",
                rt_last as i32, fast_probe as i32, min_hold as i64, max_hold as i64
            ),
        );
        if self.pt().mm_per_step == 0. {
            self.pr_get_mm_per_step(true);
        }
        let spd = self.pt().tri_z_down_spd[0];
        let t = UseTri {
            spd,
            hftr: c.tri_hftr_cut[0],
            lftr: c.tri_lftr_k1[0],
            min_hold,
            max_hold,
        };
        let lease = self.lend_z()?;
        match self.pk_group(now_pos[2], t, probe_min_3err, pro_cnt, crt_cnt, fast_probe) {
            Ok(res_z) => {
                self.return_z(lease, now_pos[2])?;
                let mut s = res_z;
                s.sort_by(|a, b| a.total_cmp(b));
                pl("RES_Z", &print_ary(&s, 2));
                let n = s.len();
                Ok(if n % 2 == 1 {
                    s[n / 2]
                } else {
                    (s[n / 2 - 1] + s[n / 2]) / 2.
                })
            }
            // Z handed back where the nozzle is, then stock's error and shutdown
            Err((z, GroupErr::Raise(err, vals))) => {
                let _ = self.return_z(lease, z);
                let up = self.pt().c.tri_z_up_spd;
                Err(self.pk_raise(err, &vals, up))
            }
            Err((z, GroupErr::Plain(e))) => {
                let _ = self.return_z(lease, z);
                Err(e)
            }
        }
    }

    /// run_step_prtouch()'s touches, Z lent. The heights found, or the error with the toolhead
    /// Z the nozzle ended at.
    fn pk_group(
        &mut self,
        start_z0: f64,
        t: UseTri,
        probe_min_3err: f64,
        pro_cnt: usize,
        crt_cnt: usize,
        fast_probe: bool,
    ) -> Result<Vec<f64>, (f64, GroupErr)> {
        let c = self.pt().c.clone();
        let mm = self.pt().mm_per_step;
        let homed = self.pk_z_homed();
        let plain = |z: f64| move |e: String| (z, GroupErr::Plain(e));
        let mut res_z: Vec<f64> = Vec::new();
        // steps below the group's start height, and the steps a short lift left to return
        let (mut net, mut owed) = (0i64, 0i64);
        for i in 0..pro_cnt {
            let start_z = start_z0 - net as f64 * mm;
            self.pr_clear();
            self.pr_deal_avgs(8, false).map_err(plain(start_z))?;
            let (mut cnt, mut us, acc) = self.pr_get_step_cnts(c.g29_down_min_z, t.spd);
            // Owner's fix (K5): a touch never takes the nozzle below stepper_z's position_min.
            // Stock always travels g29_down_min_z (25 mm): a gauge that never triggers drove
            // the nozzle 20 mm and more into the bed.
            if homed {
                let room = ((start_z - c.min_z) / mm + 1e-9).floor() as i64;
                if room < cnt {
                    pl(
                        "RUN_STEP_PRTOUCH",
                        &format!(
                            "travel cut to {:.2} mm: no lower than position_min {}",
                            room.max(0) as f64 * mm,
                            pf(c.min_z)
                        ),
                    );
                    cnt = room.max(0);
                }
            }
            if i == 0 && fast_probe {
                us = (us as f64 * 0.8) as i64;
            }
            if cnt > 0 {
                self.pr_pres_start(0, Some(t)).map_err(plain(start_z))?;
                self.pr_step_start(0, c.tri_send_ms, cnt, us, acc).map_err(plain(start_z))?;
                // both sides' 32 records, or the steps ran out with no trigger (the step side
                // then reports 0 steps left and the pressure side nothing): stock waited out
                // its whole timeout (35 s) here
                let r = self.pr_wait(cnt as f64 * us as f64 / 1e6 + 10., |p| {
                    (p.step_res.len() >= MAX_BUF_LEN && p.pres_res.len() >= MAX_BUF_LEN)
                        || (p.step_res.len() >= MAX_BUF_LEN
                            && p.pres_res.is_empty()
                            && p.step_res.last().is_some_and(|s| s.step == 0.))
                });
                let _ = self.pr_step_stop(0);
                let _ = self.pr_pres_stop_acked(0);
                let left = self.pt().step_res.last().map(|s| s.step as i64).unwrap_or(cnt).clamp(0, cnt);
                r.map_err(plain(start_z - (cnt - left) as f64 * mm))?;
            }
            let left = self
                .pt()
                .step_res
                .last()
                .map(|s| s.step as i64)
                .unwrap_or(cnt)
                .clamp(0, cnt.max(0));
            let n_down = cnt.max(0) - left;
            let end_z = start_z - n_down as f64 * mm;
            for step in [true, false] {
                if let Some((err, vals)) = self.pk_check_records(step).map_err(plain(end_z))? {
                    if !step {
                        pl(
                            "RUN_STEP_PRTOUCH",
                            &format!("no touch within {:.2} mm (down to Z {end_z:.2})", n_down as f64 * mm),
                        );
                    }
                    return Err((end_z, GroupErr::Raise(err, vals)));
                }
            }
            let buf = self.pt().pres_buf_cnt;
            pl(
                "RUN_STEP_PRTOUCH",
                &format!("pres_buf_cnt = {buf}, tri_base_radio = {:.6}", 1.0),
            );
            let oft_z = -(net as f64) * mm;
            let out = self.pk_cal_tri_data(cnt as f64, start_z0, oft_z).map_err(plain(end_z))?;
            res_z.push(out);
            let max = res_z.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
            let min = res_z.iter().cloned().fold(f64::INFINITY, f64::min);
            let agree = res_z.len() + 1 >= crt_cnt && max - min <= probe_min_3err;
            let can_rt = agree || i + 1 == pro_cnt;
            let up_min_z = n_down as f64 * mm;
            let (mut cnt_up, us_up, acc_up) = self.pr_get_step_cnts(up_min_z, c.tri_z_up_spd);
            // Stock slip: the travel goes through millimetres and back, truncated, so a travel such
            // as 969 steps (4.845 mm) comes back as 968 and the group ends a step below its start,
            // without Klipper knowing. The lift is the travel in steps.
            if cnt_up != n_down {
                pl(
                    "RUN_STEP_PRTOUCH",
                    &format!("lift of {n_down} steps, not {cnt_up} ({up_min_z:.6} mm rounded down)"),
                );
                cnt_up = n_down;
            }
            let lift = if !can_rt && up_min_z > c.best_above_z / 2. {
                let half = (c.best_above_z / 2. / mm) as i64;
                owed += cnt_up - half;
                half
            } else if can_rt {
                let l = cnt_up + owed;
                owed = 0;
                l
            } else {
                cnt_up
            };
            net += n_down;
            if lift > 0 {
                self.pr_lift(lift, us_up, acc_up).map_err(plain(end_z))?;
                if let Some((err, vals)) = self.pk_check_records(true).map_err(plain(end_z))? {
                    return Err((end_z, GroupErr::Raise(err, vals)));
                }
            }
            net -= lift;
            if res_z.len() >= 2 && agree {
                break;
            }
        }
        if net != 0 {
            pl("RUN_STEP_PRTOUCH", &format!("group ended {net} steps below its start"));
            return Err((
                start_z0 - net as f64 * mm,
                GroupErr::Plain("prtouch: the touches did not return to their start".into()),
            ));
        }
        Ok(res_z)
    }

    // ------------------------------------------------------------------
    // the swap pin, the static data and the self test (section 8)

    /// The swap test, 0 then 1, read through the step object. Ok((sta0, sta1)).
    pub(super) fn pk_swap_test(&mut self) -> PResult<(i64, i64)> {
        let (pm, po, sm, so) = {
            let p = self.pt();
            (p.pres_mcu, p.pres_oid, p.step_mcu, p.step_oid)
        };
        let mut sta = [0; 2];
        for (i, v) in [0, 1].iter().enumerate() {
            self.query_text(
                pm,
                &format!("write_swap_prtouch oid={po} sta={v}"),
                "resault_write_swap_prtouch",
                Some(po as i64),
            )?;
            let m = self.query_text(
                sm,
                &format!("read_swap_prtouch oid={so}"),
                "result_read_swap_prtouch",
                Some(so as i64),
            )?;
            sta[i] = m.int("sta");
        }
        Ok((sta[0], sta[1]))
    }

    /// read_pres_prtouch for `cnt` readings, `shake` moves meanwhile; the readings that came.
    fn pk_read_pres(&mut self, cnt: i64, timeout: f64, shake: Option<i64>) -> PResult<Vec<PresRec>> {
        let (oid, acq) = (self.pt().pres_oid, self.pt().c.tri_acq_ms);
        self.pt_mut().read_res.clear();
        self.pr_send(false, &format!("read_pres_prtouch oid={oid} acq_ms={acq} cnt={cnt}"))?;
        let mut r = Ok(());
        if let Some(n) = shake {
            r = self.pk_shake_motor(n);
        }
        WANT.with(|w| w.set(64));
        let w = self.pr_wait(timeout, |p| p.read_res.len() >= WANT.with(|w| w.get()));
        self.pr_send(false, &format!("read_pres_prtouch oid={oid} acq_ms={acq} cnt=0"))?;
        r?;
        w?;
        Ok(self.pt().read_res.clone())
    }

    /// shake_motor(cnt): cnt rounds of the diamond, ±shake_range in X and Y and half of it in
    /// Z, then back to the start [inf: the corner order; the first is (-r, -r, -r/2)].
    fn pk_shake_motor(&mut self, cnt: i64) -> PResult<()> {
        pl("SHAKE_MOTOR", &format!("cnt={cnt}"));
        let pos = self.pr_pos();
        let r = self.pt().c.shake_range;
        let d = [[-r, -r, -r / 2.], [r, -r, r / 2.], [r, r, -r / 2.], [-r, r, r / 2.]];
        for _ in 0..cnt.max(0) {
            for v in d {
                self.run_script(&format!(
                    "G1 X{:.3} Y{:.3} Z{:.3}",
                    pos[0] + v[0],
                    pos[1] + v[1],
                    pos[2] + v[2]
                ))?;
            }
        }
        self.run_script(&format!("G1 X{:.3} Y{:.3} Z{:.3}", pos[0], pos[1], pos[2]))?;
        self.wait_moves();
        Ok(())
    }

    /// env_self_check(force): the swap test always; the gauge tests with need_self_check or
    /// force (SELF_CHECK_PRTOUCH).
    pub(super) fn pk_env_self_check(&mut self, force: bool) -> PResult<()> {
        let c = self.pt().c.clone();
        let up = c.tri_z_up_spd;
        let dbg = |p: &mut Printer, m: &str| {
            pl("DEBUG", m);
            if force {
                p.respond_info(&format!("[DEBUG]{m}"), false);
            }
        };
        let (a, b) = self.pk_swap_test()?;
        if a != 0 || b != 1 {
            let (ps, ss) = {
                let p = self.pt();
                (py_str_repr(&p.c_pres_swap()), py_str_repr(&p.c_step_swap()))
            };
            return Err(self.pk_raise(&KE_SWAP_PIN_DETECTI, &format!("[{ps}, {ss}]"), up));
        }
        dbg(self, "--Self Test 1 = PR_ERR_CODE_SWAP_PIN_DETECTI, Pass!!--");
        if !(c.need_self_check || force) {
            return Ok(());
        }
        let acq = c.tri_acq_ms as f64 / 1000.;
        self.pr_deal_avgs(0, false)?;
        self.pt_mut().pres_res.clear();
        let data = self.pk_read_pres(40, 40. * acq * 1.5, None)?;
        if data.len() < MAX_BUF_LEN {
            return Err(self.pk_raise(&KE_PRES_READ_DATA_TIMEOUT, &format!("[{}]", data.len()), up));
        }
        let n = c.pres_cnt;
        let win = &data[4..28.min(data.len())];
        let ticks: Vec<f64> = win.iter().map(|r| (r.tick * 1000.).round() / 1000.).collect();
        pl("SELF_CHECK_TICK", &py_floats(&ticks));
        let chans: Vec<Vec<f64>> = (0..4)
            .map(|ch| {
                if ch < n {
                    win.iter().map(|r| r.ch[ch]).collect()
                } else {
                    Vec::new()
                }
            })
            .collect();
        let ints = |v: &Vec<f64>| {
            format!(
                "[{}]",
                v.iter().map(|x| (*x as i64).to_string()).collect::<Vec<_>>().join(", ")
            )
        };
        pl(
            "SELF_CHECK_DATA",
            &format!("[{}]", chans.iter().map(ints).collect::<Vec<_>>().join(", ")),
        );
        let gap = win.windows(2).map(|w| w[1].tick - w[0].tick).fold(0., f64::max);
        if gap > 2. * acq {
            return Err(self.pk_raise(&KE_PRES_READ_DATA_TIMEOUT, &format!("[{}]", pf(gap)), up));
        }
        dbg(self, "--Self Test 2 = PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, Pass!!--");
        for (ch, v) in chans.iter().enumerate().take(n) {
            let mean = v.iter().sum::<f64>() / v.len().max(1) as f64;
            if v.iter().map(|x| (x - mean).abs()).sum::<f64>() == 0. {
                return Err(self.pk_raise(&KE_PRES_VAL_IS_CONSTANT, &format!("[{ch}, {}]", v[0] as i64), up));
            }
        }
        dbg(self, "--Self Test 3 = PR_ERR_CODE_PRES_VAL_IS_CONSTANT, Pass!!--");
        for (ch, v) in chans.iter().enumerate().take(n) {
            let mean = v.iter().sum::<f64>() / v.len().max(1) as f64;
            // [inf] any sample that far from the mean fails the test
            if v.iter().any(|x| (x - mean).abs() > SELF_TEST_NOISE) {
                return Err(self.pk_raise(&KE_PRES_NOISE_TOO_BIG, &format!("[{ch}]"), up));
            }
        }
        dbg(self, "--Self Test 4 = PR_ERR_CODE_PRES_NOISE_TOO_BIG, Pass!!--");
        // test 5: the gauge must feel the head's own shake
        self.pr_enable_steps()?;
        self.pr_deal_avgs(16, false)?;
        let pos = self.pr_pos();
        let mut zero = self.th.commanded_pos;
        zero[2] = 0;
        self.set_position(zero, &[2]);
        let data = self.pk_read_pres(40, 40. * acq * 1.5, Some(c.shake_cnt))?;
        for ch in 0..n {
            if !data.iter().any(|r| r.ch[ch].abs() > SELF_TEST_NOISE) {
                return Err(self.pk_raise(&KE_PRES_NOT_BE_SENSED, &format!("[{ch}]"), up));
            }
        }
        self.pr_move(&[pos[0], pos[1], 0.], up)?;
        dbg(self, "--Self Test 5 = PR_ERR_CODE_PRES_NOT_BE_SENSED, Pass!!--");
        Ok(())
    }

    // ------------------------------------------------------------------
    // probe_ready, the mesh check and the nozzle clean (sections 5 and 10)

    fn pk_probe_ready(&mut self) -> PResult<()> {
        pl("PROBE_READY", "Start probe_ready()...");
        if self.pt().jump_probe_ready {
            self.pt_mut().jump_probe_ready = false;
            return Ok(());
        }
        self.pr_ck_g28ed()?;
        let c = self.pt().c.clone();
        let home = self.home_xy()?;
        self.pr_move(&[home[0], home[1], c.bed_max_err], c.rdy_z_spd)?;
        let pts = self.rdy_xy()?;
        for (i, xy) in pts.iter().enumerate() {
            pl(
                "PROBE_READY",
                &format!("Start Probe Point=[{}, {}, {}]", pf(xy[0]), pf(xy[1]), c.bed_max_err_repr),
            );
            self.pr_move(&[xy[0], xy[1], c.bed_max_err], c.rdy_xy_spd)?;
            let z = self.pk_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, true, 5, 3, true, None)?;
            self.pt_mut().rdy_z[i] = z;
        }
        let p = self.pt_mut();
        p.rdy_probed = true;
        let z = p.rdy_z;
        pl(
            "RDY_POS",
            &format!("[00={:.2}, 01={:.2}, 11={:.2}, 10={:.2}]", z[0], z[1], z[2], z[3]),
        );
        Ok(())
    }

    /// check_bed_mesh(): the four corners by gauge against the mesh.
    ///
    /// Owner's fix (K7): the check passes when the corners agree with the mesh. Stock also
    /// compared PR_VERSION with a `[prtouch default] version` the KE never writes (its mesh
    /// comes from the CR-Touch), so the check failed every time. The mesh is put back
    /// whatever happens (stock left it off). Corners too far off still end in key533 and a
    /// shutdown, as on stock.
    fn pk_check_bed_mesh(&mut self, _auto_g29: bool) -> PResult<()> {
        pl("CK_BED_MESH", "Start check_bed_mesh()...");
        self.pr_ck_g28ed()?;
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        self.bed_mesh_set_mesh(None)?;
        pl("CK_BED_MESH", "Start probe_ready()...");
        let r = self.pk_probe_ready();
        self.pt_mut().jump_probe_ready = true;
        if let Err(e) = r {
            let _ = self.bed_mesh_set_mesh(mesh);
            return Err(e);
        }
        let c = self.pt().c.clone();
        let pts = self.rdy_xy()?;
        let mut errs = [0f64; 4];
        for (i, xy) in pts.iter().enumerate() {
            let mest = match &mesh {
                Some(m) => m.borrow().calc_z(xy[0], xy[1]) + c.noz_ex_com,
                None => 0.,
            };
            let probe = self.pt().rdy_z[i];
            errs[i] = (probe - mest).abs();
            pl(
                "CK_BED_MESH",
                &format!(
                    "P{i} = [x={:.2}, y={:.2}, mest_z={mest:.2}, probe_z={probe:.2}, err_z={:.2}]",
                    xy[0], xy[1], errs[i]
                ),
            );
        }
        let cfg_ver = self
            .cfg
            .get("prtouch default", "version")
            .and_then(|v| v.trim().parse::<i64>().ok())
            .unwrap_or(0);
        pl("CK_BED_MESH", &format!("Now Version={PR_VERSION}, Cfg Version={cfg_ver}"));
        self.bed_mesh_set_mesh(mesh.clone())?;
        if mesh.is_some() && errs.iter().all(|e| *e <= c.check_bed_mesh_max_err) {
            self.respond_info("[CK_BED_MESH]check_bed_mesh: Pass!!", true);
            return Ok(());
        }
        let vals = format!("[{}, {}]", py_floats(&errs), pf(c.check_bed_mesh_max_err));
        let up = c.tri_z_up_spd;
        Err(self.pk_raise(&KE_CK_BED_MESH_OUT_RANGE, &vals, up))
    }

    /// clear_nozzle() (NOZZLE_CLEAR): prtouch's own nozzle clean, unused by the stock flows.
    /// The mesh and the speed limits are restored on an error too (owner's fix, as Z1).
    fn pk_clear_nozzle(&mut self, hot_min: f64, hot_max: f64, bed_max: f64) -> PResult<()> {
        pl(
            "CLEAR_NOZZLE",
            &format!("Start clear_nozzle(), hot_min_temp={hot_min:.2}, hot_max_temp={hot_max:.2}, bed_max_temp={bed_max:.2}"),
        );
        self.pr_set_temps("heater_bed", "SET_BED_TEMPS", bed_max, false, 5.)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min, false, 10.)?;
        self.pr_ck_g28ed()?;
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        self.bed_mesh_set_mesh(None)?;
        self.pr_set_step_par(false);
        let r = self.pk_clear_nozzle_inner(hot_min, hot_max, bed_max);
        self.pr_set_step_par(true);
        let m = self.bed_mesh_set_mesh(mesh);
        r?;
        m?;
        self.run_script("G28 Z")
    }

    fn pk_clear_nozzle_inner(&mut self, hot_min: f64, hot_max: f64, bed_max: f64) -> PResult<()> {
        let c = self.pt().c.clone();
        let (lo, hi) = self.mesh_limits()?;
        // the cleaning area defaults to the mesh's back edge [inf: KE spec section 2]
        let sx = if c.clr_noz_start_x <= 0. { lo[0] } else { c.clr_noz_start_x };
        let sy = if c.clr_noz_start_y <= 0. { hi[1] } else { c.clr_noz_start_y };
        let lx = if c.clr_noz_len_x <= 0. {
            hi[0] - lo[0]
        } else {
            c.clr_noz_len_x
        };
        let ly = if c.clr_noz_len_y <= 0. { 0. } else { c.clr_noz_len_y };
        let e = self.pr_pos()[3];
        let p = self.pt_mut();
        let ux = p.uniform(0., (lx - c.pa_clr_dis_mm - 5.).max(0.));
        let uy = p.uniform(0., ly);
        let mut src = [sx + ux, sy + uy, c.bed_max_err, e];
        let mut end = [src[0] + c.pa_clr_dis_mm, src[1], src[2], e];
        let (mn, mx) = (c.tri_min_hold[0], c.tri_max_hold[0]);
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min, true, 10.)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min + 40., false, 10.)?;
        pl("CLEAR_NOZZLE", "Start Src Pos Probe...");
        self.pr_move(&src[..3], c.rdy_xy_spd)?;
        src[2] = self.pk_run_step_prtouch(c.g29_down_min_z, 0.1, false, 5, 3, true, Some((mn, mx)))?;
        pl("CLEAR_NOZZLE", "Start End Pos Probe...");
        self.pr_move(&end[..3], c.rdy_xy_spd)?;
        self.pr_set_fan_speed("fan", 0.)?;
        end[2] = self.pk_run_step_prtouch(c.g29_down_min_z, 0.1, false, 5, 3, true, Some((mn, mx)))?;
        pl("CLEAR_NOZZLE", &format!("Down And Wait Temp For {hot_max:.2}..."));
        self.pr_move(&[src[0], src[1], c.bed_max_err], c.rdy_xy_spd)?;
        self.pr_move(&[src[0], src[1], src[2] - c.pa_clr_down_mm], c.rdy_z_spd)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_max, true, 10.)?;
        pl("CLEAR_NOZZLE", "Start Clear The Noz...");
        self.pr_move(&[end[0], end[1], end[2] + c.pa_clr_down_mm], c.clr_xy_spd)?;
        self.pr_set_fan_speed("fan", 1.0)?;
        pl("CLEAR_NOZZLE", "Start Cool Down The Noz...");
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min, true, 5.)?;
        pl("CLEAR_NOZZLE", "Start Finish Clear...");
        self.pr_move(&[end[0] + c.pa_clr_dis_mm, end[1], end[2] + c.bed_max_err], c.clr_xy_spd)?;
        self.pr_set_fan_speed("fan", 0.)?;
        self.pr_set_temps("heater_bed", "SET_BED_TEMPS", bed_max, true, 5.)
    }

    // ------------------------------------------------------------------
    // COARSE_HOME_Z: Z homed by the gauge (section 9)

    fn pk_run_g28_z(&mut self) -> PResult<()> {
        pl("RUN_G28_Z", "Start run_G28_Z(False)...");
        self.pr_enable_steps()?;
        let first = self.pt().mm_per_step == 0.;
        self.pr_get_mm_per_step(first);
        self.wait_moves();
        let was_homed = self.pk_z_homed();
        let z_before = self.pr_pos()[2];
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        if self.bed_mesh.is_some() {
            self.bed_mesh_set_mesh(None)?;
        }
        self.pr_set_step_par(false);
        let r = self.pk_coarse(was_homed, z_before);
        self.pr_set_step_par(true);
        if self.bed_mesh.is_some() {
            let _ = self.bed_mesh_set_mesh(mesh);
        }
        r
    }

    fn pk_coarse(&mut self, was_homed: bool, z_before: f64) -> PResult<()> {
        let c = self.pt().c.clone();
        let up = c.tri_z_up_spd;
        // Z declared 0 where it is: the gauge finds the bed below
        self.pr_set_z(0.);
        let home = self.home_xy()?;
        let ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as i64)
            .unwrap_or(0);
        let s1 = if ms % 2 == 0 { 1. } else { -1. };
        let s2 = if (ms / 10) % 2 == 0 { 1. } else { -1. };
        let p = self.pt_mut();
        let x = home[0] + s1 * p.uniform(4., 8.);
        let y = home[1] + s2 * p.uniform(4., 8.);
        self.pr_move(&[x, y, 0.], c.rdy_xy_spd / 5.)?;
        self.pk_env_self_check(false)?;
        let t = UseTri {
            spd: self.pt().tri_z_down_spd[0] * 2.,
            hftr: c.tri_hftr_cut[0],
            lftr: c.tri_lftr_k1[0] * 0.85,
            min_hold: c.tri_min_hold[0] * 2.,
            max_hold: c.tri_max_hold[0] * 2.,
        };
        let mm = self.pt().mm_per_step;
        let mut recent: Vec<f64> = Vec::new();
        for idx in 0..c.tri_try_max_times {
            pl("RUN_G28_Z", &format!("Start Coarse Probe, Test Index={idx}..."));
            self.pr_clear();
            self.pr_deal_avgs(8, false)?;
            let pos_z = self.pr_pos()[2];
            let (mut cnt, us, acc) = self.pr_get_step_cnts(c.max_z * 1.2, t.spd);
            // the same floor as a touch's when Z was homed before (owner's fix K5)
            if was_homed {
                let floor = c.min_z - z_before;
                let room = ((pos_z - floor) / mm).floor() as i64;
                cnt = cnt.min(room.max(0));
            }
            let lease = self.lend_z()?;
            self.pr_pres_start(0, Some(t))?;
            self.pr_step_start(0, c.tri_send_ms, cnt, us, acc)?;
            let r = self.pr_wait(cnt as f64 * us as f64 / 1e6 + 10., |p| {
                (p.step_res.len() >= MAX_BUF_LEN && p.pres_res.len() >= MAX_BUF_LEN)
                    || (p.step_res.len() >= MAX_BUF_LEN
                        && p.pres_res.is_empty()
                        && p.step_res.last().is_some_and(|s| s.step == 0.))
            });
            let _ = self.pr_step_stop(0);
            let _ = self.pr_pres_stop_acked(0);
            let left = self
                .pt()
                .step_res
                .last()
                .map(|s| s.step as i64)
                .unwrap_or(cnt)
                .clamp(0, cnt.max(0));
            let end_z = pos_z - (cnt - left) as f64 * mm;
            if let Err(e) = r {
                let _ = self.return_z(lease, end_z);
                return Err(e);
            }
            for step in [true, false] {
                match self.pk_check_records(step) {
                    Ok(None) => {}
                    Ok(Some((err, vals))) => {
                        let _ = self.return_z(lease, end_z);
                        return Err(self.pk_raise(err, &vals, up));
                    }
                    Err(e) => {
                        let _ = self.return_z(lease, end_z);
                        return Err(e);
                    }
                }
            }
            let out = match self.pk_cal_tri_data(cnt as f64, pos_z, 0.) {
                Ok(o) => o,
                Err(e) => {
                    let _ = self.return_z(lease, end_z);
                    return Err(e);
                }
            };
            // the bed is where the touch found it: Z there is 0 [inf: as the K1's coarse pass]
            self.return_z(lease, end_z - out)?;
            self.pr_move(&[x, y, c.best_above_z * 2.], up * 2.)?;
            recent.push(out.abs());
            if recent.len() > 3 {
                recent.remove(0);
            }
            let mut s = recent.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            pl("G28_FIRST_MMS", &print_ary(&s, 3));
            if s.len() == 3 && s[0] + s[1] < 2.0 {
                return Ok(());
            }
        }
        Err(self.pk_raise(&KE_G28_Z_DETECTION_TIMEOUT, "[]", up))
    }
}

// ----------------------------------------------------------------------
// the G-code commands (section 10)

/// TEST_PRTH ("For Debug Cmd"). Owner's fix (K3): stock raises key529 and shuts Klipper down
/// (after up to 20 s of Z moving up behind Klipper's back); here it only says what it is.
fn cmd_test_prth(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.respond_info(
        "TEST_PRTH: a debug command of Creality's; it has no function on this printer",
        true,
    );
    Ok(())
}

fn cmd_read_pres(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let (vs, vp) = (p.pt().ver_pres.clone(), p.pt().ver_step.clone());
    pl(
        "VERSION",
        &format!("ARM(PRTH)=V{}, MCU(PRES)={vp}, MCU(STEP)={vs}", pf(PR_VERSION as f64 / 100.)),
    );
    let cnt = g.get_int(p, "C", Some(1))?;
    let _ = g.get_int(p, "F", Some(0))?;
    let acq = p.pt().c.tri_acq_ms as f64;
    let data = p.pr_read_pres_simple(cnt, cnt as f64 * acq / 1000. * 1.5)?;
    let ticks: Vec<f64> = data.iter().map(|r| r.tick).collect();
    p.respond_info(&format!("[READ_PRES_TICKS]{}", print_ary(&ticks, 3)), true);
    for ch in 0..p.pt().c.pres_cnt {
        let v: Vec<f64> = data.iter().map(|r| r.ch[ch]).collect();
        p.respond_info(&format!("[READ_PRES_CH{ch}]{}", print_ary(&v, 0)), true);
    }
    Ok(())
}

fn cmd_test_swap(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let (a, b) = p.pk_swap_test()?;
    let msg = if a == 0 && b == 1 {
        "[SWAP_TEST]---Swap Test Success---"
    } else {
        "[SWAP_TEST]!!!Swap Test ERROR!!!"
    };
    p.respond_info(msg, true);
    Ok(())
}

fn cmd_deal_avgs(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let c = g.get_int(p, "C", Some(8))?;
    let s = p.pr_deal_avgs(c, true)?;
    p.respond_info(&format!("[AVGS_RESAULT]{s}"), false);
    Ok(())
}

/// TRIG_TEST C=n: one group of n touches here. Stock passes 20 for the travel and goes
/// g29_down_min_z all the same (K10); kept.
fn cmd_trig_test(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let n = g.get_int(p, "C", Some(1))?.max(1) as usize;
    p.pr_enable_steps()?;
    p.pr_get_mm_per_step(true);
    p.pk_run_step_prtouch(20., 0., false, n, n, true, None)?;
    Ok(())
}

fn cmd_check_bed_mesh(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let a = g.get_int(p, "AUTO_G29", Some(0))?;
    p.pr_set_step_par(false);
    let r = p.pk_check_bed_mesh(a > 0);
    p.pr_set_step_par(true);
    r
}

fn cmd_prtouch_ready(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pr_set_step_par(false);
    let r = p.pk_probe_ready();
    p.pr_set_step_par(true);
    r
}

fn cmd_nozzle_clear(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let c = p.pt().c.clone();
    let hot_min = g.get_float(p, "HOT_MIN_TEMP", Some(c.hot_min_temp))?;
    let hot_max = g.get_float(p, "HOT_MAX_TEMP", Some(c.hot_max_temp))?;
    let bed_max = g.get_float(p, "BED_MAX_TEMP", Some(c.bed_max_temp))?;
    p.pk_clear_nozzle(hot_min, hot_max, bed_max)
}

/// SAFE_DOWN_Z [DOWN_DIS=5]: as on the bench, a lift of safe_z_dead_dis, then a
/// pressure-armed move of DOWN_DIS less that, both upwards on the board [inf: the role of
/// DOWN_DIS]. Z is then unhomed: stock left Klipper's position wrong (K9; the K1's B6).
fn cmd_safe_down_z(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let down = g.get_float(p, "DOWN_DIS", Some(5.))?;
    let _ = g.get_float(p, "UP_DIS", Some(0.))?;
    let c = p.pt().c.clone();
    let spd = p.pt().tri_z_down_spd[0];
    p.pr_enable_steps()?;
    let lease = p.lend_z()?;
    let z = p.pr_pos()[2];
    let r = (|| -> PResult<()> {
        let (cnt, us, acc) = p.pr_get_step_cnts(c.safe_z_dead_dis, spd);
        if cnt > 0 {
            p.pr_lift(cnt, us, acc)?;
        }
        p.pr_deal_avgs(8, true)?;
        let dis = down - c.safe_z_dead_dis;
        let (cnt, us, acc) = p.pr_get_step_cnts(dis, spd);
        if cnt > 0 {
            let t = UseTri {
                spd,
                hftr: c.tri_hftr_cut[0],
                lftr: c.tri_lftr_k1[0],
                min_hold: c.tri_min_hold[0] * 2.,
                max_hold: c.tri_max_hold[0] * 2.,
            };
            p.pr_clear();
            p.pr_pres_start(1, Some(t))?;
            p.pr_step_start(1, c.tri_send_ms, cnt, us, acc)?;
            let w = p.pr_wait(dis / spd + 5., |x| x.step_res.len() >= MAX_BUF_LEN);
            let _ = p.pr_step_stop(1);
            let _ = p.pr_pres_stop_acked(1);
            w?;
        }
        Ok(())
    })();
    p.return_z(lease, z)?;
    p.th.limits[2] = (1.0, -1.0);
    r
}

/// SAFE_MOVE_Z: STA=0 sends its two stops, as stock. Owner's fix (K6): STA=1 crashed with an
/// internal error (key60) and a shutdown; here it does stock's steps up to that point and then
/// gives a plain error, because what stock meant it to do next is not known.
fn cmd_safe_move_z(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let sta = g.get_int(p, "STA", Some(0))?;
    let dis = g.get_float(p, "DIS", Some(10.))?;
    let spd = g.get_float(p, "SPD", Some(5.0))?;
    let rdo = g.get_float(p, "RDO", Some(1.0))?;
    pl(
        "SAFE_MOVE_Z",
        &format!("run_sta={sta}, run_dis={dis:.6}, run_spd={spd:.6}, run_rdo={rdo:.6}"),
    );
    let dir = if dis > 0. { 1 } else { 0 };
    p.pr_step_stop(dir)?;
    p.pr_pres_start(dir, None)?;
    if sta != 1 {
        return Ok(());
    }
    p.pr_enable_steps()?;
    let _ = p.pr_get_step_cnts(dis.abs(), spd);
    p.pr_clear();
    p.pr_deal_avgs(8, false)?;
    Err("SAFE_MOVE_Z: STA=1 (a pressure-guarded move) is not available on this printer".into())
}

fn cmd_coarse_home_z(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pk_run_g28_z()
}

fn cmd_self_check_prtouch(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pk_env_self_check(true)
}

/// START_STEP_PRTOUCH: a board-driven Z move with nothing armed; Z is then unhomed (stock
/// left Klipper's position wrong: K9, the owner's K1 decision B6).
fn cmd_start_step_prtouch(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let dir = g.get_int(p, "DIR", Some(0))?;
    let spd = g.get_float(p, "SPD", Some(10.))?;
    let dis = g.get_float(p, "DIS", Some(10.))?;
    let (cnt, us, acc) = p.pr_get_step_cnts(dis, spd);
    let lease = p.lend_z()?;
    let z = p.pr_pos()[2];
    p.pt_mut().step_res.clear();
    let send = p.pt().c.tri_send_ms;
    let r = p
        .pr_step_start(dir, send, cnt, us, acc)
        .and_then(|_| p.pr_wait(dis / spd + 5., |x| x.step_res.len() >= MAX_BUF_LEN));
    let _ = p.pr_step_stop(dir);
    p.return_z(lease, z)?;
    p.th.limits[2] = (1.0, -1.0);
    r.map(|_| ())
}
