// Creality's prtouch (the K1 family's strain-gauge Z probe, `pr_version: 1`),
// ported clean-room: written from the prtouch specification
// (PRTOUCH-SPEC-CR.md, revision 2) and scribbler's bench captures of the
// stock firmware only, never from Creality's own source. The trigger
// arithmetic is in prtouch_cal.rs.
//
// For a touch the host has the main board step Z by itself (start_step_prtouch)
// while the bed board watches four load cells (start_pres_prtouch); the
// trigger travels between the boards over a wire. Afterwards the host reads
// back step and pressure records and works out the height. Z is lent to the
// module for each MCU-driven move (lending.rs), so Klipper's queue never steps
// it meanwhile.
//
// Deliberate differences from stock are listed in docs/architecture/modules.md
// §3.4. Places where the specification is silent or inferred are marked [inf].

use crate::gcode::GCmd;
use crate::lending::Resync;
use crate::msgs::{Queue, ToMotion};
use crate::printer::{Cb, PResult, Printer};
use crate::prtouch_cal::{self as cal, print_ary, PresRec, StepRec};
use crate::toolhead::pos_mm;
use mkl_jinja::pyfmt::float_repr as pf;
use mkl_motion::trapq::mm64_to_pos;
use mkl_proto::dict::Msg;
use mkl_time::{secs, HOST_HZ};

// the Nebula Pad line's build of the module, and z_compensate that drives it there
#[path = "prtouch_ke.rs"]
mod ke;
#[path = "z_compensate.rs"]
mod zc;
pub use zc::ZCompensate;

const MAX_BUF_LEN: usize = 32;
const PR_VERSION: i64 = 307;

/// The module's error dictionaries (section 11): code and message, placeholders unfilled.
pub struct ErrCode {
    code: &'static str,
    msg: &'static str,
}

const PR_ERR_CODE_PRES_READ_DATA_TIMEOUT: ErrCode = ErrCode {
    code: "key520",
    msg: "PR_ERR_CODE_PRES_READ_DATA_TIMEOUT: The data read interval is too large, need=11ms, actual={0}.",
};
const PR_ERR_CODE_PRES_VAL_IS_CONSTANT: ErrCode = ErrCode {
    code: "key521",
    msg: "PR_ERR_CODE_PRES_VAL_IS_CONSTANT: The pressure data for channel={0} is incorrect. The value is constant {1}.",
};
const PR_ERR_CODE_PRES_NOT_BE_SENSED: ErrCode = ErrCode {
    code: "key522",
    msg: "PR_ERR_CODE_PRES_NOT_BE_SENSED: The pressure data in channel={0} cannot be properly sensed.",
};
const PR_ERR_CODE_PRES_LOST_RUN_DATA: ErrCode = ErrCode {
    code: "key523",
    msg: "PR_ERR_CODE_PRES_LOST_RUN_DATA: The pressure data is lost when the probe is over and waiting for the data to be sent back.",
};
const PR_ERR_CODE_PRES_NOISE_TOO_BIG: ErrCode = ErrCode {
    code: "key524",
    msg: "PR_ERR_CODE_PRES_NOISE_TOO_BIG: Sensor data noise is too big, channel={0}.",
};
const PR_ERR_CODE_HAVE_LOST_STEP: ErrCode = ErrCode {
    code: "key526",
    msg: "PR_ERR_CODE_HAVE_LOST_STEP: Z-axis motor step loss was found.",
};
const PR_ERR_CODE_STEP_LOST_RUN_DATA: ErrCode = ErrCode {
    code: "key527",
    msg: "PR_ERR_CODE_STEP_LOST_RUN_DATA: The motor step data is lost when the probe is over and waiting for data return",
};
const PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT: ErrCode = ErrCode {
    code: "key529",
    msg: "PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT: G28 Z try probe out of times.",
};
const PR_ERR_CODE_SWAP_PIN_DETECTI: ErrCode = ErrCode {
    code: "key532",
    msg: "PR_ERR_CODE_SWAP_PIN_DETECTI: The synchronization pin test failed, pres_swap_pin={0}, step_swap_pin={1}.",
};
const PR_ERR_CODE_PR_NOT_TRIGGER: ErrCode = ErrCode {
    code: "key533",
    msg: "PR_ERR_CODE_PR_NOT_TRIGGER: Prtouch Z Move But loadcell No Trigger",
};

/// A Python value inside an error's `values` list.
enum PyV {
    S(String),
    F(f64),
    I(i64),
}

fn py_str_repr(s: &str) -> String {
    if s.contains('\'') && !s.contains('"') {
        format!("\"{s}\"")
    } else {
        format!("'{}'", s.replace('\\', "\\\\").replace('\'', "\\'"))
    }
}

fn py_list(v: &[PyV]) -> String {
    let parts: Vec<String> = v
        .iter()
        .map(|x| match x {
            PyV::S(s) => py_str_repr(s),
            PyV::F(f) => pf(*f),
            PyV::I(i) => i.to_string(),
        })
        .collect();
    format!("[{}]", parts.join(", "))
}

fn py_floats(v: &[f64]) -> String {
    format!("[{}]", v.iter().map(|x| pf(*x)).collect::<Vec<_>>().join(", "))
}

fn py_bool(b: bool) -> &'static str {
    if b {
        "True"
    } else {
        "False"
    }
}

/// The [prtouch_v2] options (section 2), K1C non-adc defaults.
#[derive(Clone, Debug)]
#[allow(dead_code)] // read as stock reads them; the quick-wipe passes are not seen on the bench
pub struct PrCfg {
    pub use_adc: bool,
    pub tri_acq_ms: i64,
    pub tri_send_ms: i64,
    pub tri_need_cnt: i64,
    pub tri_try_max_times: i64,
    pub cal_hftr_cut: f64,
    pub cal_lftr_k1: f64,
    pub tri_min_hold: Vec<f64>,
    pub tri_max_hold: Vec<f64>,
    pub tri_hftr_cut: Vec<f64>,
    pub tri_lftr_k1: Vec<f64>,
    pub show_msg: bool,
    pub shake_cnt: i64,
    pub shake_range: f64,
    pub hot_min_temp: f64,
    pub hot_max_temp: f64,
    pub bed_max_temp: f64,
    pub pa_clr_dis_mm: f64,
    pub pa_clr_down_mm: f64,
    pub clr_noz_start_x: f64,
    pub clr_noz_start_y: f64,
    pub clr_noz_len_x: f64,
    pub clr_noz_len_y: f64,
    pub clr_xy_spd: f64,
    pub clr_noz_quick: bool,
    pub clr_quick_times: i64,
    pub clr_quick_high: f64,
    pub clr_xy_quick_spd: f64,
    pub clr_quick_react_dis: f64,
    pub tri_z_up_spd: f64,
    pub rdy_xy_spd: f64,
    pub rdy_z_spd: f64,
    pub acc_ctl_mm: f64,
    pub low_spd_nul: i64,
    pub send_step_duty: i64,
    pub run_max_velocity: f64,
    pub run_max_accel: f64,
    pub run_max_z_velocity: f64,
    pub run_max_z_accel: f64,
    pub check_bed_mesh_max_err: f64,
    pub need_self_check: bool,
    pub bed_max_err: f64,
    /// bed_max_err as stock prints it: an int when the option is not set (its default is 5)
    pub bed_max_err_repr: String,
    pub max_z: f64,
    pub min_z: f64,
    pub g29_down_min_z: f64,
    pub probe_min_3err: f64,
    pub step_base: i64,
    pub g28_wait_cool_down: bool,
    pub best_above_z: f64,
    pub safe_z_dead_dis: f64,
    pub fan_heat_min_spd: f64,
    pub fan_heat_max_spd: f64,
    pub lost_step_dis: f64,
    pub tilt_corr_dis: f64,
    pub noz_ex_com: f64,
    pub sys_time_duty: f64,
    pub shake_z_velocity: i64,
    pub shake_z_accel: i64,
    pub shake_num: i64,
    pub check_std_max: i64,
    pub check_std_mim: i64,
    pub pres_cnt: usize,
}

/// The [prtouch_v2] section's state.
#[allow(dead_code)] // kept as stock keeps them: buf_cnt and the versions are only reported
pub struct Prtouch {
    pub section: String,
    pub c: PrCfg,
    /// the Nebula Pad line's build (pr_version 307, prtouch_ke.rs)
    pub ke: bool,
    /// speeds (tri_z_down_spd); TRIG_BED_TEST changes element 0 for a while
    tri_z_down_spd: Vec<f64>,
    step_mcu: usize,
    step_oid: u8,
    step_q: Queue,
    step_swap_pin: String,
    pres_mcu: usize,
    pres_oid: u8,
    pres_q: Queue,
    pres_swap_pin: String,
    pres_pins: Vec<(String, String)>,
    // what the boards sent
    step_res: Vec<StepRec>,
    pres_res: Vec<PresRec>,
    read_res: Vec<PresRec>,
    step_tri_time: f64,
    pres_tri_time: f64,
    pres_tri_chs: i64,
    pres_buf_cnt: i64,
    ver_step: String,
    ver_pres: String,
    // the run
    mm_per_step: f64,
    g29_cnt: usize,
    /// The running mesh's own point count (owner's fix of stock bug B2): Some from its
    /// BED_MESH_CALIBRATE on.
    pub mesh_idx: Option<usize>,
    jump_probe_ready: bool,
    after_g28z_skip: bool,
    z_set_status: bool,
    /// the four probe-ready corners' heights: 00, 01, 11, 10
    rdy_z: [f64; 4],
    rdy_probed: bool,
    saved_par: Option<[f64; 4]>,
    tri_bed_test_z: Vec<f64>,
    last_cal_tri_z: Vec<f64>,
    rng: u64,
}

impl Prtouch {
    fn rand(&mut self) -> f64 {
        // xorshift64*: the jitter only needs to differ from run to run
        let mut x = self.rng;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng = x;
        (x.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.rand()
    }
}

/// The trigger thresholds of one touch: speed, high-pass cut, low-pass k1, min and max hold.
#[derive(Clone, Copy)]
struct UseTri {
    spd: f64,
    hftr: f64,
    lftr: f64,
    min_hold: f64,
    max_hold: f64,
}

fn pl(tag: &str, msg: &str) {
    crate::klog!("[{tag}] {msg}");
}

fn shutdown_err() -> String {
    "Printer is shutdown".to_string()
}

fn cfg_list(cfg: &mkl_config::Config, sec: &str, key: &str, default: &[f64]) -> PResult<Vec<f64>> {
    match cfg.get(sec, key) {
        None => Ok(default.to_vec()),
        Some(v) => v
            .split(',')
            .map(|x| x.trim())
            .filter(|x| !x.is_empty())
            .map(|x| {
                x.parse::<f64>()
                    .map_err(|_| format!("Unable to parse option '{key}' in section '{sec}'"))
            })
            .collect(),
    }
}

fn check_range(sec: &str, key: &str, v: f64, min: Option<f64>, max: Option<f64>) -> PResult<()> {
    if let Some(m) = min {
        if v < m {
            return Err(format!("Option '{key}' in section '{sec}' must have minimum of {}", pf(m)));
        }
    }
    if let Some(m) = max {
        if v > m {
            return Err(format!("Option '{key}' in section '{sec}' must have maximum of {}", pf(m)));
        }
    }
    Ok(())
}

impl Printer {
    fn pt(&self) -> &Prtouch {
        self.prtouch.as_ref().expect("prtouch")
    }

    fn pt_mut(&mut self) -> &mut Prtouch {
        self.prtouch.as_mut().expect("prtouch")
    }

    // ------------------------------------------------------------------
    // configuration (sections 2 and 3.1)

    /// [prtouch_v2]: the loader picks version 1 or 2 by pr_version and adds the `probe` object.
    pub fn load_prtouch(&mut self, sec: &str) -> PResult<()> {
        let v = self.cfg.get_i64(sec, "pr_version", Some(1))?;
        if v != 1 {
            return Err(format!("[{sec}] pr_version {v}: only version 1 is ported"));
        }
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
        let tri_acq_ms = i("tri_acq_ms", if use_adc { 1 } else { 12 }, Some(1), Some(1000))?;
        let speeds = cfg_list(cfg, sec, "speeds", if use_adc { &[10., 10.] } else { &[2.5, 1.0] })?;
        let tri_min_hold = cfg_list(cfg, sec, "tri_min_hold", &[2000., 20000.])?;
        let tri_max_hold = cfg_list(cfg, sec, "tri_max_hold", &[6000., 60000.])?;
        let tri_z_up_spd = f(
            "tri_z_up_spd",
            speeds[0] * if use_adc { 0.5 } else { 2.0 },
            Some(0.1),
            Some(100.),
        )?;
        let bed_set = cfg.get(sec, "bed_max_err").is_some();
        let bed_max_err = f("bed_max_err", 5., Some(1.), Some(10.))?;
        let max_z = cfg.get_f64("stepper_z", "position_max", Some(300.))?;
        let min_z = cfg.get_f64("stepper_z", "position_min", Some(-10.))?;
        let c = PrCfg {
            use_adc,
            tri_acq_ms,
            tri_send_ms: i("tri_send_ms", 10, Some(1), None)?,
            tri_need_cnt: i("tri_need_cnt", 1, Some(1), None)?,
            tri_try_max_times: i("tri_try_max_times", 10, Some(0), None)?,
            cal_hftr_cut: f("cal_hftr_cut", 10., Some(0.01), Some(100.))?,
            cal_lftr_k1: f("cal_lftr_k1", if use_adc { 0.65 } else { 0.85 }, None, None)?,
            tri_min_hold: tri_min_hold.clone(),
            tri_max_hold,
            tri_hftr_cut: cfg_list(cfg, sec, "tri_hftr_cut", &[2., 1.])?,
            tri_lftr_k1: cfg_list(cfg, sec, "tri_lftr_k1", &[0.7, 0.3])?,
            show_msg: b("show_msg", false)?,
            shake_cnt: i("shake_cnt", 8, Some(1), Some(512))?,
            shake_range: f("shake_range", 0.5, Some(0.1), Some(2.))?,
            hot_min_temp: f("hot_min_temp", 140., Some(80.), Some(200.))?,
            hot_max_temp: f("hot_max_temp", 200., Some(180.), Some(300.))?,
            bed_max_temp: f("bed_max_temp", 60., Some(45.), Some(100.))?,
            pa_clr_dis_mm: f("pa_clr_dis_mm", 30., Some(2.), Some(100.))?,
            pa_clr_down_mm: f("pa_clr_down_mm", -0.15, Some(-1.), Some(1.))?,
            clr_noz_start_x: f("clr_noz_start_x", 0., Some(0.), Some(1000.))?,
            clr_noz_start_y: f("clr_noz_start_y", 0., Some(0.), Some(1000.))?,
            clr_noz_len_x: f("clr_noz_len_x", 0., None, Some(1000.))?,
            clr_noz_len_y: f("clr_noz_len_y", 0., Some(0.), Some(1000.))?,
            clr_xy_spd: f("clr_xy_spd", 2.0, Some(0.1), Some(10.))?,
            clr_noz_quick: b("clr_noz_quick", false)?,
            clr_quick_times: i("clr_quick_times", 5, Some(1), Some(10))?,
            clr_quick_high: f("clr_quick_high", 2.0, Some(0.1), Some(10.))?,
            clr_xy_quick_spd: f("clr_xy_quick_spd", 100., Some(10.), Some(300.))?,
            clr_quick_react_dis: f("clr_quick_react_dis", 5.0, Some(0.), Some(15.))?,
            tri_z_up_spd,
            rdy_xy_spd: f("rdy_xy_spd", if use_adc { 300. } else { 200. }, Some(1.), Some(1000.))?,
            rdy_z_spd: f("rdy_z_spd", tri_z_up_spd, Some(1.), Some(50.))?,
            acc_ctl_mm: f("acc_ctl_mm", if use_adc { 0.5 } else { 0.25 }, Some(0.), Some(10.))?,
            low_spd_nul: i("low_spd_nul", 5, Some(1), Some(10))?,
            // the binary's bounds (0..10) with a default of 16: only a set value is checked
            send_step_duty: i("send_step_duty", 16, Some(0), Some(10))?,
            run_max_velocity: f("run_max_velocity", 500., Some(1.), Some(5000.))?,
            run_max_accel: f("run_max_accel", 500., Some(1.), Some(50000.))?,
            run_max_z_velocity: f("run_max_z_velocity", 20., Some(1.), Some(5000.))?,
            run_max_z_accel: f("run_max_z_accel", 200., Some(1.), Some(50000.))?,
            check_bed_mesh_max_err: f("check_bed_mesh_max_err", 0.2, Some(0.01), Some(1.))?,
            need_self_check: b("need_self_check", true)?,
            bed_max_err,
            bed_max_err_repr: if bed_set { pf(bed_max_err) } else { "5".into() },
            max_z,
            min_z,
            g29_down_min_z: f("g29_down_min_z", 25., Some(25.), Some(500.))?,
            probe_min_3err: f("probe_min_3err", 0.1, Some(0.01), Some(1.))?,
            step_base: i("step_base", 1, Some(1), Some(10))?,
            g28_wait_cool_down: b("g28_wait_cool_down", false)?,
            best_above_z: f("best_above_z", if use_adc { 4. } else { 3. }, Some(2.), Some(10.))?,
            safe_z_dead_dis: f("safe_z_dead_dis", 2., Some(0.), Some(10.))?,
            fan_heat_min_spd: f("fan_heat_min_spd", 0.3, Some(0.), Some(255.))?,
            fan_heat_max_spd: f("fan_heat_max_spd", 1.0, Some(0.), Some(255.))?,
            lost_step_dis: f("lost_step_dis", 0.5, Some(0.), Some(10.))?,
            tilt_corr_dis: f("tilt_corr_dis", 0., Some(-0.1), Some(0.1))?,
            noz_ex_com: f("noz_ex_com", 0.0, Some(0.), Some(1.))?,
            sys_time_duty: f("sys_time_duty", 0.001, Some(1e-5), Some(0.01))?,
            shake_z_velocity: i("shake_z_velocity", 100, Some(1), Some(1000))?,
            shake_z_accel: i("shake_z_accel", 500, Some(1), Some(10000))?,
            shake_num: i("shake_num", 20, Some(1), Some(100))?,
            check_std_max: i("check_std_max", tri_min_hold[0] as i64, Some(1), Some(8000))?,
            check_std_mim: i("check_std_mim", 250, Some(1), Some(8000))?,
            pres_cnt: i("pres_cnt", 4, Some(1), Some(4))? as usize,
        };
        let _ = (f("shake_sample_num", 100., None, None)?, cfg.get(sec, "tri_wave_ip"));
        let _ = cfg.get(sec, "z_offset");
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
        // the objects' oids now (oid 4 on the K1C's main board), their configuration at connect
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
            tri_z_down_spd: speeds,
            c,
            ke: false,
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
        self.load_probe(sec, crate::probe::ProbeKind::Prtouch)?;
        let cmds: [(&str, crate::gcode::Handler, &str); 14] = [
            ("TEST_PRTH", cmd_test_prth, "For Debug Cmd"),
            ("READ_PRES", cmd_read_pres, "Read The Press Vals."),
            ("TEST_SWAP", cmd_test_swap, "Test The Swap Pin."),
            ("DEAL_AVGS", cmd_deal_avgs, "Read And Cal The Avgs."),
            ("NOZZLE_CLEAR", cmd_nozzle_clear, "Clear the nozzle on bed."),
            ("CHECK_BED_MESH", cmd_check_bed_mesh, "Check the bed mesh."),
            ("START_STEP_PRTOUCH", cmd_start_step_prtouch, "Start the step prtouch."),
            ("PRTOUCH_READY", cmd_prtouch_ready, "Test the ready point."),
            ("SAFE_MOVE_Z", cmd_safe_move_z, "Safe move z"),
            ("ACCURATE_HOME_Z", cmd_accurate_home_z, "Coarse home z"),
            ("SAFE_DOWN_Z", cmd_safe_down_z, "Safe down z before G28"),
            ("TRIG_TEST", cmd_trig_test, "Test The Tri is Normal"),
            ("TRIG_BED_TEST", cmd_trig_bed_test, "Test The Tri in bed mesh"),
            ("SELF_CHECK_PRTOUCH", cmd_self_check_prtouch, "Self check the pres."),
        ];
        for (name, h, help) in cmds {
            self.register_command(name, h, false, Some(help))?;
        }
        Ok(())
    }

    /// _build_step_config(): the step object on the main board.
    pub fn prtouch_build_step_config(&mut self) -> PResult<()> {
        let (mcu, oid, duty, swap) = {
            let p = self.pt();
            (p.step_mcu, p.step_oid, p.c.sys_time_duty, p.step_swap_pin.clone())
        };
        let zs = self.rails.get(2).map(|r| r.steppers.clone()).unwrap_or_default();
        let swap = self.mcus[mcu].resolve_pin(&swap)?;
        let duty = (duty * 100000.) as i64;
        let mut cmds = vec![format!(
            "config_step_prtouch oid={oid} step_cnt={} swap_pin={swap} sys_time_duty={duty}",
            zs.len()
        )];
        for (i, &s) in zs.iter().enumerate() {
            let st = &self.steppers[s];
            let m = &self.mcus[mcu];
            cmds.push(format!(
                "add_step_prtouch oid={oid} index={i} dir_pin={} step_pin={} dir_invert={} step_invert={}",
                m.resolve_pin(&st.dir_pin)?,
                m.resolve_pin(&st.step_pin)?,
                st.invert_dir as i32,
                st.invert_step as i32
            ));
        }
        self.mcus[mcu].config_cmds.extend(cmds);
        Ok(())
    }

    /// _build_pres_config(): the pressure object on the bed board.
    pub fn prtouch_build_pres_config(&mut self) -> PResult<()> {
        let (mcu, oid, duty, swap, pins, adc) = {
            let p = self.pt();
            (
                p.pres_mcu,
                p.pres_oid,
                p.c.sys_time_duty,
                p.pres_swap_pin.clone(),
                p.pres_pins.clone(),
                p.c.use_adc,
            )
        };
        let m = &self.mcus[mcu];
        let duty = (duty * 100000.) as i64;
        let mut cmds = vec![format!(
            "config_pres_prtouch oid={oid} use_adc={} pres_cnt={} swap_pin={} sys_time_duty={duty}",
            adc as i32,
            pins.len(),
            m.resolve_pin(&swap)?
        )];
        for (i, (clk, sda)) in pins.iter().enumerate() {
            let clk = mkl_config::pins::parse_pin(clk, false, false)?.pin;
            let sda = if sda.is_empty() {
                clk.clone()
            } else {
                mkl_config::pins::parse_pin(sda, false, false)?.pin
            };
            cmds.push(format!(
                "add_pres_prtouch oid={oid} index={i} clk_pin={} sda_pin={}",
                m.resolve_pin(&clk)?,
                m.resolve_pin(&sda)?
            ));
        }
        self.mcus[mcu].config_cmds.extend(cmds);
        Ok(())
    }

    /// The boards' prtouch messages (section 3.2). True when the message was prtouch's.
    pub fn prtouch_handle(&mut self, board: crate::msgs::BoardId, msg: &Msg) -> bool {
        let Some(p) = self.prtouch.as_ref() else { return false };
        let step_board = self.mcus[p.step_mcu].board;
        let pres_board = self.mcus[p.pres_mcu].board;
        let (soid, poid) = (p.step_oid as i64, p.pres_oid as i64);
        let oid = msg.int("oid");
        let p = self.prtouch.as_mut().unwrap();
        match msg.name() {
            "debug_prtouch" => {
                let v = format!("V{}", pf(msg.int("version") as f64 / 100.));
                if board == step_board && oid == soid {
                    p.ver_step = v;
                } else if board == pres_board && oid == poid {
                    p.ver_pres = v;
                }
                true
            }
            "result_run_step_prtouch" if board == step_board => {
                push_step(p, msg);
                true
            }
            "result_run_pres_prtouch" if board == pres_board => {
                push_pres(p, msg);
                true
            }
            "result_read_pres_prtouch" if board == pres_board => {
                p.read_res.push(PresRec {
                    tick: msg.int("tick") as f64 / 10000.,
                    ch: [
                        msg.int("ch0") as f64,
                        msg.int("ch1") as f64,
                        msg.int("ch2") as f64,
                        msg.int("ch3") as f64,
                    ],
                    index: 0,
                });
                true
            }
            _ => false,
        }
    }

    // ------------------------------------------------------------------
    // traffic helpers (section 3.5)

    fn pr_send(&mut self, step: bool, text: &str) -> PResult<()> {
        let (mcu, q) = {
            let p = self.pt();
            if step {
                (p.step_mcu, p.step_q)
            } else {
                (p.pres_mcu, p.pres_q)
            }
        };
        let data = self.mcus[mcu].dict.encode_text(text).map_err(|e| e.to_string())?;
        self.send(mcu, data, 0, 0, q);
        Ok(())
    }

    fn pr_step_start(&mut self, dir: i64, send_ms: i64, cnt: i64, us: i64, acc: i64) -> PResult<()> {
        let (oid, low, duty) = {
            let p = self.pt();
            (p.step_oid, p.c.low_spd_nul, p.c.send_step_duty)
        };
        self.pr_send(
            true,
            &format!("start_step_prtouch oid={oid} dir={dir} send_ms={send_ms} step_cnt={cnt} step_us={us} acc_ctl_cnt={acc} low_spd_nul={low} send_step_duty={duty} auto_rtn=0"),
        )
    }

    fn pr_step_stop(&mut self, dir: i64) -> PResult<()> {
        self.pr_step_start(dir, 0, 0, 0, 0)
    }

    fn pr_pres_start(&mut self, dir: i64, t: Option<UseTri>) -> PResult<()> {
        let (oid, acq, send, need) = {
            let p = self.pt();
            (p.pres_oid, p.c.tri_acq_ms, p.c.tri_send_ms, p.c.tri_need_cnt)
        };
        let text = match t {
            Some(t) => format!(
                "start_pres_prtouch oid={oid} tri_dir={dir} acq_ms={acq} send_ms={send} need_cnt={need} tri_hftr_cut={} tri_lftr_k1={} min_hold={} max_hold={}",
                (t.hftr * 1000.) as i64,
                (t.lftr * 1000.) as i64,
                t.min_hold as i64,
                t.max_hold as i64
            ),
            None => format!("start_pres_prtouch oid={oid} tri_dir={dir} acq_ms=0 send_ms=0 need_cnt=0 tri_hftr_cut=0 tri_lftr_k1=0 min_hold=0 max_hold=0"),
        };
        self.pr_send(false, &text)
    }

    /// The pressure side's stop, waited for: until the bed board has it, it holds the trigger
    /// wire, and a lift the main board starts meanwhile ends at once as "triggered" (seen on
    /// prtv: a 1363-step lift that moved nothing). Stock's Python is slow enough never to meet
    /// this; microklippy's next command follows within milliseconds.
    fn pr_pres_stop_acked(&mut self, dir: i64) -> PResult<()> {
        let (mcu, q, oid) = {
            let p = self.pt();
            (p.pres_mcu, p.pres_q, p.pres_oid)
        };
        let text = format!(
            "start_pres_prtouch oid={oid} tri_dir={dir} acq_ms=0 send_ms=0 need_cnt=0 tri_hftr_cut=0 tri_lftr_k1=0 min_hold=0 max_hold=0"
        );
        let data = self.mcus[mcu].dict.encode_text(&text).map_err(|e| e.to_string())?;
        self.send_acked(mcu, data, q, secs(1.))
    }

    fn pr_clear(&mut self) {
        let p = self.pt_mut();
        p.step_res.clear();
        p.pres_res.clear();
    }

    /// deal_avgs_prtouch: the bed board's resting averages (a query).
    fn pr_deal_avgs(&mut self, base_cnt: i64, log: bool) -> PResult<String> {
        let (mcu, oid) = (self.pt().pres_mcu, self.pt().pres_oid);
        let sent = crate::clock::now();
        let m = self.query_text(
            mcu,
            &format!("deal_avgs_prtouch oid={oid} base_cnt={base_cnt}"),
            "result_deal_avgs_prtouch",
            Some(oid as i64),
        )?;
        let s = format!(
            "{{'oid': {oid}, 'ch0': {}, 'ch1': {}, 'ch2': {}, 'ch3': {}, '#name': 'result_deal_avgs_prtouch', '#sent_time': {}, '#receive_time': {}}}",
            m.int("ch0"),
            m.int("ch1"),
            m.int("ch2"),
            m.int("ch3"),
            pf(sent as f64 / HOST_HZ as f64),
            pf(self.last_query_receive as f64 / HOST_HZ as f64)
        );
        if log {
            pl("AVGS_RESAULT", &s);
        }
        Ok(s)
    }

    /// Waits until `done` holds, the time runs out (Ok(false)) or the printer shuts down
    /// (an error: stock waited on, bug B4).
    fn pr_wait(&mut self, timeout_s: f64, done: fn(&Prtouch) -> bool) -> PResult<bool> {
        let r = self.wait_for(secs(timeout_s.max(0.)), |p, m| match m {
            crate::msgs::FromMotion::Error(e) if e.is_empty() => {
                if p.shutdown.is_some() {
                    Some(false)
                } else if done(p.prtouch.as_ref().unwrap()) {
                    Some(true)
                } else {
                    None
                }
            }
            _ => None,
        });
        match r {
            Some(true) => Ok(true),
            Some(false) => Err(shutdown_err()),
            None if self.shutdown.is_some() => Err(shutdown_err()),
            None => Ok(done(self.pt())),
        }
    }

    /// delay_s(): a pause that ends the command on a shutdown.
    fn pr_delay(&mut self, s: f64) -> PResult<()> {
        self.pause(secs(s));
        if self.shutdown.is_some() {
            return Err(shutdown_err());
        }
        Ok(())
    }

    /// get_step_cnts(run_dis, run_spd) (section 3.4).
    fn pr_get_step_cnts(&mut self, run_dis: f64, run_spd: f64) -> (i64, i64, i64) {
        if self.pt().mm_per_step == 0. {
            self.pr_get_mm_per_step(false);
        }
        let (mm, acc_mm) = (self.pt().mm_per_step, self.pt().c.acc_ctl_mm);
        let step_cnt = (run_dis / mm) as i64;
        if step_cnt == 0 {
            crate::klog!(
                "run_dis:{} mm_per_step:{} step_cnt:{step_cnt} run_spd:{}",
                pf(run_dis),
                pf(mm),
                pf(run_spd)
            );
            return (0, 0, (acc_mm / mm) as i64);
        }
        let step_us = (run_dis / run_spd * 1000. * 1000. / step_cnt as f64) as i64;
        let acc = (acc_mm / mm) as i64;
        pl(
            "GET_STEP_CNTS",
            &format!("run_dis={run_dis:.2}, run_spd={run_spd:.2}, step_cnt={step_cnt}, step_us={step_us} acc_ctl_cnt={acc}"),
        );
        (step_cnt, step_us, acc)
    }

    fn pr_get_mm_per_step(&mut self, log: bool) -> f64 {
        let dist = self
            .rails
            .get(2)
            .and_then(|r| r.steppers.first())
            .map(|&s| self.steppers[s].step_dist())
            .unwrap_or(0.);
        if log {
            pl("GET_MM_PER_STEP", &pf(dist));
        }
        let p = self.pt_mut();
        p.mm_per_step = dist * p.c.step_base as f64;
        p.mm_per_step
    }

    fn z_steppers(&self) -> Vec<usize> {
        self.rails.get(2).map(|r| r.steppers.clone()).unwrap_or_default()
    }

    fn kin_steppers(&self) -> Vec<usize> {
        self.rails.iter().flat_map(|r| r.steppers.iter().copied()).collect()
    }

    /// enable_steps(): every kinematic motor that is off goes on.
    fn pr_enable_steps(&mut self) -> PResult<()> {
        pl("ENABLE_STEPS", "Start enable_steps()...");
        let off: Vec<usize> = self
            .kin_steppers()
            .into_iter()
            .map(|s| self.steppers[s].motion)
            .filter(|m| !self.motors_on.contains(m))
            .collect();
        if off.is_empty() {
            return Ok(());
        }
        let pt = self.get_last_move_time();
        self.motion(ToMotion::EnableSteppers {
            steppers: off,
            on: true,
            print_time: pt,
        });
        // [inf] the 0.1 s dwell and 0.5 s pause only when a motor came on (the bench's
        // enable_steps() lines take a few ms with the motors already on)
        self.dwell(secs(0.1));
        self.pr_delay(0.5)
    }

    /// disable_steps(): every kinematic motor off.
    fn pr_disable_steps(&mut self) -> PResult<()> {
        pl("DISABLE_STEPS", "Start disable_steps()...");
        let on: Vec<usize> = self
            .kin_steppers()
            .into_iter()
            .map(|s| self.steppers[s].motion)
            .filter(|m| self.motors_on.contains(m))
            .collect();
        if on.is_empty() {
            return Ok(());
        }
        let pt = self.get_last_move_time();
        self.motion(ToMotion::EnableSteppers {
            steppers: on,
            on: false,
            print_time: pt,
        });
        self.dwell(secs(0.1));
        self.pr_delay(0.5)
    }

    /// set_step_par(): the run limits, or (load_sys) the printer's own back.
    fn pr_set_step_par(&mut self, load_sys: bool) {
        if load_sys {
            if let Some([v, a, zv, za]) = self.pt_mut().saved_par.take() {
                let (scv, mcr) = (self.th.square_corner_velocity, self.th.min_cruise_ratio);
                self.set_velocity_limit(v, a, scv, mcr);
                self.th.max_z_velocity = zv;
                self.th.max_z_accel = za;
            }
            return;
        }
        if self.pt().saved_par.is_none() {
            let s = [
                self.th.max_velocity,
                self.th.max_accel,
                self.th.max_z_velocity,
                self.th.max_z_accel,
            ];
            self.pt_mut().saved_par = Some(s);
        }
        let c = &self.pt().c;
        let (v, a, zv, za) = (c.run_max_velocity, c.run_max_accel, c.run_max_z_velocity, c.run_max_z_accel);
        let (scv, mcr) = (self.th.square_corner_velocity, self.th.min_cruise_ratio);
        self.set_velocity_limit(v, a, scv, mcr);
        self.th.max_z_velocity = zv;
        self.th.max_z_accel = za;
    }

    fn pr_pos(&self) -> [f64; 4] {
        let c = self.th.commanded_pos;
        [pos_mm(c[0]), pos_mm(c[1]), pos_mm(c[2]), pos_mm(c[3])]
    }

    fn pr_set_z(&mut self, z: f64) {
        let mut p = self.th.commanded_pos;
        p[2] = mm64_to_pos(z);
        self.set_position(p, &[2]);
    }

    /// move(): a G1 through the G-code layer, then wait for it.
    fn pr_move(&mut self, pos: &[f64], speed: f64) -> PResult<()> {
        let f = (speed * 60.) as i64;
        let cmd = if pos.len() == 2 {
            format!("G1 F{f} X{:.3} Y{:.3}", pos[0], pos[1])
        } else {
            format!("G1 F{f} X{:.3} Y{:.3} Z{:.3}", pos[0], pos[1], pos[2])
        };
        pl("PRTOUCH_MOVE", &format!("Start Move, gcmd={cmd}"));
        self.run_script(&cmd)?;
        self.wait_moves();
        if self.shutdown.is_some() {
            return Err(shutdown_err());
        }
        Ok(())
    }

    fn pr_set_fan_speed(&mut self, name: &str, spd: f64) -> PResult<()> {
        pl("SET_FAN_SPEED", &format!("fan_name={name}, fan_spd={spd:.6}"));
        if self.cfg.has_section(name) {
            let p = if name == "fan" { 0 } else { 2 };
            self.run_script(&format!("M106 P{p} S{}", (spd * 255.) as i64))?;
        }
        Ok(())
    }

    fn pr_set_temps(&mut self, heater: &str, tag: &str, temp: f64, wait: bool, err: f64) -> PResult<()> {
        pl(tag, &format!("temp={temp:.2}, wait={}, err={err:.6}", wait as i32));
        let Ok(h) = self.heater_index(heater) else { return Ok(()) };
        self.set_temperature(h, temp, false)?;
        if wait {
            loop {
                let (t, _) = self.heater_get_temp(h);
                if (t - temp).abs() <= err {
                    break;
                }
                self.pr_delay(1.0)?;
            }
        }
        Ok(())
    }

    fn mesh_limits(&self) -> PResult<([f64; 2], [f64; 2])> {
        let bm = self.bed_mesh.as_ref().ok_or("prtouch needs [bed_mesh]")?;
        Ok((bm.bmc.mesh_min, bm.bmc.mesh_max))
    }

    fn home_xy(&self) -> PResult<[f64; 2]> {
        let (lo, hi) = self.mesh_limits()?;
        Ok([lo[0] + (hi[0] - lo[0]) / 2., lo[1] + (hi[1] - lo[1]) / 2.])
    }

    fn rdy_xy(&self) -> PResult<[[f64; 2]; 4]> {
        let (lo, hi) = self.mesh_limits()?;
        Ok([[lo[0], lo[1]], [lo[0], hi[1]], [hi[0], hi[1]], [hi[0], lo[1]]])
    }

    // ------------------------------------------------------------------
    // the MCU-driven moves

    fn lend_z(&mut self) -> PResult<crate::lending::Lease> {
        let zs = self.z_steppers();
        self.lend_steppers(&zs, "prtouch")
    }

    fn return_z(&mut self, lease: crate::lending::Lease, z: f64) -> PResult<()> {
        self.return_steppers(lease, Resync::Toolhead { axis: 2, pos: z })
    }

    /// One touch down (section 3.3). Returns the step count asked for.
    fn pr_touch(&mut self, dis: f64, t: UseTri, g28: bool, timeout: f64) -> PResult<i64> {
        self.pr_clear();
        self.pr_deal_avgs(8, g28)?;
        let (cnt, us, acc) = self.pr_get_step_cnts(dis, t.spd);
        let send = self.pt().c.tri_send_ms;
        if g28 {
            self.pr_pres_start(0, Some(t))?;
            self.pr_step_start(0, send, cnt, us, acc)?;
        } else {
            self.pr_step_start(0, send, cnt, us, acc)?;
            self.pr_pres_start(0, Some(t))?;
        }
        let r = self.pr_wait(timeout, |p| {
            p.step_res.len() >= MAX_BUF_LEN && p.pres_res.len() >= MAX_BUF_LEN
        });
        // the boards are stopped whatever happened
        self.pr_step_stop(0)?;
        self.pr_pres_stop_acked(0)?;
        r?;
        Ok(cnt)
    }

    /// An MCU-driven lift of `cnt` steps (dir 1), waiting for its 32 records.
    fn pr_lift(&mut self, cnt: i64, us: i64, acc: i64) -> PResult<()> {
        let mut cnt = cnt;
        for attempt in 0..2 {
            self.pt_mut().step_res.clear();
            let send = self.pt().c.tri_send_ms;
            self.pr_step_start(1, send, cnt, us, acc)?;
            let t = cnt as f64 * us as f64 / 1e6 + 5.;
            let r = self.pr_wait(t, |p| p.step_res.len() >= MAX_BUF_LEN);
            self.pr_step_stop(1)?;
            r?;
            // the records count the steps still to go: a finished lift ends at 0. One that
            // ended early (the board took the trigger wire as a contact) loses Z's position:
            // the rest is lifted again. Not seen with stock's timing; a safety net.
            let left = self.pt().step_res.last().map(|s| s.step as i64).unwrap_or(0);
            if left <= 0 || left > cnt || attempt == 1 {
                if left > 0 && left <= cnt {
                    pl("WHY ERROR", &format!("board-driven lift ended {left} steps short"));
                }
                return Ok(());
            }
            pl(
                "WHY ERROR",
                &format!("board-driven lift ended {left} of {cnt} steps short: lifting the rest"),
            );
            cnt = left;
            self.pr_delay(0.05)?;
        }
        Ok(())
    }

    /// ck_and_manual_get_step(): the missing step records, read again index by index.
    fn pr_manual_get_steps(&mut self) -> PResult<bool> {
        let (mcu, oid) = (self.pt().step_mcu, self.pt().step_oid);
        for idx in (0..MAX_BUF_LEN as i64).step_by(4) {
            if self.pt().step_res.iter().any(|r| r.index == idx) {
                continue;
            }
            let m = self.query_text(
                mcu,
                &format!("manual_get_steps oid={oid} index={idx}"),
                "result_manual_get_steps",
                Some(oid as i64),
            )?;
            push_step(self.pt_mut(), &m);
        }
        let p = self.pt_mut();
        p.step_res.sort_by_key(|r| r.index);
        Ok(p.step_res.len() >= MAX_BUF_LEN)
    }

    /// ck_and_manual_get_pres(): the same for the pressure records.
    fn pr_manual_get_pres(&mut self) -> PResult<bool> {
        let (mcu, oid) = (self.pt().pres_mcu, self.pt().pres_oid);
        for idx in (0..MAX_BUF_LEN as i64).step_by(2) {
            if self.pt().pres_res.iter().any(|r| r.index == idx) {
                continue;
            }
            let m = self.query_text(
                mcu,
                &format!("manual_get_pres oid={oid} index={idx}"),
                "resault_manual_get_pres",
                Some(oid as i64),
            )?;
            push_pres(self.pt_mut(), &m);
        }
        let p = self.pt_mut();
        p.pres_res.sort_by_key(|r| r.index);
        Ok(p.pres_res.len() >= MAX_BUF_LEN)
    }

    /// Short records after a touch: read again, then key527 / key523 after 3 failures.
    fn pr_check_records(&mut self, fun: &str) -> PResult<()> {
        let mut n = 0;
        while self.pt().step_res.len() < MAX_BUF_LEN {
            if self.pr_manual_get_steps()? {
                break;
            }
            n += 1;
            pl("WHY ERROR", &format!("FUN:{fun} ck_and_manual_get_step() ERROR Times:{n}"));
            if n > 2 {
                let l = self.pt().step_res.len();
                return Err(self.pr_raise(&PR_ERR_CODE_STEP_LOST_RUN_DATA, vec![PyV::S(format!("step_res len:{l}"))]));
            }
        }
        let mut n = 0;
        while self.pt().pres_res.len() < MAX_BUF_LEN {
            if self.pr_manual_get_pres()? {
                break;
            }
            n += 1;
            pl("WHY ERROR", &format!("FUN:{fun} ck_and_manual_get_pres() ERROR Times:{n}"));
            if n > 2 {
                let l = self.pt().pres_res.len();
                return Err(self.pr_raise(&PR_ERR_CODE_PRES_LOST_RUN_DATA, vec![PyV::S(format!("pres_res len:{l}"))]));
            }
        }
        Ok(())
    }

    /// ck_and_raise_error(): lift Z 5 mm on the board, motors off, then the G-code error
    /// (a Python dict repr). Returns the error text.
    fn pr_raise(&mut self, e: &ErrCode, vals: Vec<PyV>) -> String {
        pl("RAISE_ERROR", "Start Raise Error");
        if self.shutdown.is_none() {
            let _ = self.pr_enable_steps();
            let (cnt, us, acc) = self.pr_get_step_cnts(5., 10.);
            // inside a touch group Z is lent already
            let lease = if self.lent.is_none() { self.lend_z().ok() } else { None };
            let z = self.pr_pos()[2];
            self.pt_mut().step_res.clear();
            let send = self.pt().c.tri_send_ms;
            if self.pr_step_start(1, send, cnt, us, acc).is_ok() {
                let _ = self.pr_wait(5. / 10. + 10., |p| p.step_res.len() >= MAX_BUF_LEN);
                let _ = self.pr_step_stop(1);
            }
            // stock does not tell Klipper about the lift; the motors go off next
            if let Some(l) = lease {
                let _ = self.return_z(l, z);
            }
            let _ = self.pr_disable_steps();
        }
        let s = format!(
            "{{'code': '{}', 'msg': {}, 'values': {}}}",
            e.code,
            py_str_repr(e.msg),
            py_list(&vals)
        );
        pl("RAISE_ERROR", &s);
        self.respond_info(&format!("[RAISE_ERROR]{s}"), false);
        s
    }

    // ------------------------------------------------------------------
    // the trigger computation with stock's logs (section 6)

    /// cal_tri_data(): the mean touch height over the triggered gauges.
    fn pr_cal_tri_data(&mut self, start_step: f64, start_pos_z: f64, oft_z: f64) -> PResult<f64> {
        let (lo, hi) = self.mesh_limits()?;
        let pos = self.pr_pos();
        let p = self.pt();
        let (best, scores) = cal::channel_scores(p.pres_tri_chs, [pos[0], pos[1]], lo, hi);
        pl(
            "VALID_CH",
            &format!("Tri_mark={} best_ch={best} Chs=  {}", p.pres_tri_chs, py_floats(&scores)),
        );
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
            despike: false,
        };
        let mut out_mms = Vec::new();
        let mut cal_z = Vec::new();
        let mut trig = [-1i64; 4];
        let mut lines = Vec::new();
        for ch in 0..4 {
            if scores[ch] == invalid {
                continue;
            }
            let r = cal::channel(&inp, ch);
            lines.push((format!("CAL_TRI_DATA_FILTER_CH{ch}"), print_ary(&r.filtered, 0)));
            lines.push((
                "TRI_PRES_MSG".into(),
                format!(
                    "start_pres={:.3}, tri_pres={:.3}, end_pres={:.3}, pres_tri_index={:.3}, pres_tri_tick={:.3}",
                    r.filtered[0],
                    r.filtered[r.pres_tri_index],
                    r.filtered[r.filtered.len() - 1],
                    r.pres_tri_index as f64,
                    r.pres_tri_tick
                ),
            ));
            lines.push((
                "TRI_STEP_MSG".into(),
                format!(
                    "start_step={start_step:.3}, tri_step={:.3}, end_step={:.3}, step_tri_index={:.3}, step_tri_tick={:.3}",
                    r.tri_step,
                    p.step_res.last().map(|s| s.step).unwrap_or(0.),
                    r.step_tri_index as f64,
                    r.step_tri_tick
                ),
            ));
            lines.push((
                "TRI_OUT_MM".into(),
                format!(
                    "mm_pre_step={:.3}, out_mm={:.3} start_pos_z={start_pos_z:.3} cal_tri_z={:.3} oft_z={oft_z:.3}",
                    p.mm_per_step, r.out_mm, r.cal_tri_z
                ),
            ));
            trig[ch] = r.pres_tri_index as i64;
            out_mms.push(r.out_mm);
            cal_z.push(r.cal_tri_z);
        }
        // print_res() and send_wave_tri()
        let st: Vec<f64> = p.step_res.iter().map(|s| s.tick).collect();
        let sd: Vec<f64> = p.step_res.iter().map(|s| s.step).collect();
        let pt: Vec<f64> = p.pres_res.iter().map(|s| s.tick).collect();
        lines.push(("STEP_TICK".into(), print_ary(&st, 3)));
        lines.push(("STEP_DATA".into(), print_ary(&sd, 3)));
        lines.push(("PRES_TICK".into(), print_ary(&pt, 3)));
        for (ch, trig_ch) in trig.iter().enumerate() {
            let v: Vec<f64> = p.pres_res.iter().map(|s| s.ch[ch]).collect();
            let mut w = ch.to_string();
            for x in &v {
                w.push_str(&format!(",{}", *x as i64));
            }
            w.push_str(&format!(",{trig_ch}"));
            lines.push(("SHOW_WAVE".into(), w));
            lines.push((format!("PRES_CH{ch}"), print_ary(&v, 3)));
        }
        lines.push(("OUT_MMS".into(), print_ary(&out_mms, 2)));
        for (t, l) in &lines {
            pl(t, l);
        }
        if out_mms.is_empty() {
            return Err("prtouch: no gauge triggered".into());
        }
        let n = out_mms.len() as f64;
        self.pt_mut().last_cal_tri_z = cal_z;
        Ok(out_mms.iter().sum::<f64>() / n)
    }

    // ------------------------------------------------------------------
    // motion helpers (section 4)

    /// shake_motor(cnt): the settle shake before probing. [inf] 2*cnt moves round the
    /// diamond (x, y-r, z-r/2), (x+r, y, z+r/2), (x, y+r, z-r/2), (x-r, y, z+r/2): the
    /// bench shows four Z moves of 0.5 mm for cnt=2.
    fn pr_shake_motor(&mut self, cnt: i64) -> PResult<()> {
        pl("SHAKE_MOTOR", &format!("cnt={cnt}"));
        let pos = self.pr_pos();
        let r = self.pt().c.shake_range;
        let f = (self.th.max_z_velocity / 2. * 60. * 0.25) as i64;
        let d = [[0., -r, -r / 2.], [r, 0., r / 2.], [0., r, -r / 2.], [-r, 0., r / 2.]];
        for i in 0..(2 * cnt.max(0)) as usize {
            let v = d[i % 4];
            self.run_script(&format!(
                "G1 X{:.2} Y{:.2} Z{:.2} F{f}",
                pos[0] + v[0],
                pos[1] + v[1],
                pos[2] + v[2]
            ))?;
        }
        let s = self.pt().c.rdy_z_spd;
        self.pr_move(&pos[..3], s)
    }

    /// quick_shake_motor(cnt): the self test's Z shake, between z+range and z.
    fn pr_quick_shake_motor(&mut self, cnt: i64) -> PResult<()> {
        let (zv, za) = (self.th.max_z_velocity, self.th.max_z_accel);
        let c = self.pt().c.clone();
        self.th.max_z_velocity = c.shake_z_velocity as f64;
        self.th.max_z_accel = c.shake_z_accel as f64;
        pl(
            "SHAKE_MOTOR",
            &format!(
                "shake_cnt={cnt} shake_z_velocity={} shake_z_accel:{} shake_range:{} max_z_v:{} max_z_accel:{}",
                c.shake_z_velocity,
                c.shake_z_accel,
                pf(c.shake_range),
                pf_int(zv),
                pf_int(za)
            ),
        );
        let pos = self.pr_pos();
        let mut r = Ok(());
        for i in 0..cnt.max(0) {
            let z = if i % 2 == 0 { pos[2] + c.shake_range } else { pos[2] };
            r = self.run_script(&format!("G1 Z{z:.3} F{}", c.shake_z_velocity * 60));
            if r.is_err() {
                break;
            }
        }
        self.th.max_z_velocity = zv;
        self.th.max_z_accel = za;
        r?;
        self.pr_move(&pos[..3], c.rdy_z_spd)
    }

    /// get_best_rdy_z(): the bed's height at (x, y) from the four probed corners.
    fn pr_get_best_rdy_z(&mut self, x: f64, y: f64) -> PResult<f64> {
        let (lo, hi) = self.mesh_limits()?;
        let p = self.pt();
        let z = if !p.rdy_probed {
            p.c.bed_max_err
        } else {
            let [z00, z01, z11, z10] = p.rdy_z;
            let tx = if hi[0] != lo[0] { (x - lo[0]) / (hi[0] - lo[0]) } else { 0. };
            let ty = if hi[1] != lo[1] { (y - lo[1]) / (hi[1] - lo[1]) } else { 0. };
            let zlo = z00 + (z10 - z00) * tx;
            let zhi = z01 + (z11 - z01) * tx;
            zlo + (zhi - zlo) * ty
        };
        pl("GET_BEST_RDY_Z", &format!("Src=RDY, x={x:.2}, y={y:.2}, cal_z={z:.2}"));
        Ok(z)
    }

    /// run_to_next(): the stock probe helper's travel to the next point.
    pub fn prtouch_run_to_next(&mut self, next: [f64; 2]) -> PResult<()> {
        self.pr_run_to_next(&next)
    }

    fn pr_run_to_next(&mut self, next: &[f64]) -> PResult<()> {
        let c = self.pt().c.clone();
        if self.pt().after_g28z_skip {
            pl(
                "RUN_TO_NEXT",
                &format!(
                    "After G28Z first run fun(run_to_next) skip bed tilt flag:True nextpos:{} cal_nextpos_z:{}",
                    py_floats(next),
                    c.bed_max_err_repr
                ),
            );
            return self.pr_move(&[next[0], next[1], c.bed_max_err], c.rdy_xy_spd);
        }
        pl("RUN_TO_NEXT", &format!("nextpos={}, wait=1", py_floats(next)));
        let z = self.pr_get_best_rdy_z(next[0], next[1])?;
        self.pr_move(&[next[0], next[1], z + c.best_above_z], c.rdy_xy_spd)
    }

    // ------------------------------------------------------------------
    // the probing core (section 5)

    /// run_step_prtouch(): one height from a group of touches at the current XY.
    fn pr_run_step_prtouch(
        &mut self,
        down_min_z: f64,
        probe_min_3err: f64,
        pro_cnt: usize,
        crt_cnt: usize,
        single: bool,
    ) -> PResult<f64> {
        let c = self.pt().c.clone();
        let spd = self.pt().tri_z_down_spd[0];
        pl(
            "RUN_STEP_PRTOUCH",
            &format!(
                "tri_z_down_spd={spd:.2}, tri_hftr_cut={:.2}, tri_lftr_k1={:.2}, tri_min_hold={:.0}, tri_max_hold={:.0}",
                c.tri_hftr_cut[0], c.tri_lftr_k1[0], c.tri_min_hold[0], c.tri_max_hold[0]
            ),
        );
        let t = UseTri {
            spd,
            hftr: c.tri_hftr_cut[0],
            lftr: c.tri_lftr_k1[0],
            min_hold: c.tri_min_hold[0],
            max_hold: c.tri_max_hold[0],
        };
        let mut no_tri_cnt = 0;
        'retry: loop {
            let now_pos = self.pr_pos();
            let mut res_z: Vec<f64> = Vec::new();
            let mut cal_zs: Vec<f64> = Vec::new();
            let (mut down, mut lifted, mut owed) = (0i64, 0i64, 0i64);
            let lease = self.lend_z()?;
            loop {
                let oft_z = -((down - lifted) as f64) * self.pt().mm_per_step;
                let r = self.pr_touch(down_min_z, t, false, down_min_z / spd * 2.);
                let cnt = match r {
                    Ok(c) => c,
                    Err(e) => {
                        let _ = self.return_z(lease, now_pos[2]);
                        return Err(e);
                    }
                };
                if self.pt().pres_res.is_empty() || self.pt().step_res.is_empty() {
                    // no data at all: Z went down by an unknown amount
                    self.return_z(lease, now_pos[2])?;
                    self.pr_run_g28_z_inner(true)?;
                    self.pr_probe_ready()?;
                    no_tri_cnt += 1;
                    if self.pt().z_set_status {
                        self.pr_move(&[now_pos[0], now_pos[1], c.bed_max_err], c.tri_z_up_spd)?;
                        pl(
                            "WHY DEBUG",
                            &format!("Prtouch Z Move {}mm but loadcell No Trigger times:{no_tri_cnt},reset z level and prtouch z again!", pf(down_min_z)),
                        );
                        continue 'retry;
                    }
                    pl(
                        "WHY DEBUG",
                        &format!(
                            "Prtouch Z Move {}mm but loadcell No Trigger times:{no_tri_cnt}",
                            pf(down_min_z)
                        ),
                    );
                    return Err(self.pr_raise(
                        &PR_ERR_CODE_PR_NOT_TRIGGER,
                        vec![PyV::S(format!(
                            "Z Move {}mm but loadcell No Trigger times:{no_tri_cnt}",
                            pf(down_min_z)
                        ))],
                    ));
                }
                if let Err(e) = self.pr_check_records("run_step_prtouch") {
                    let _ = self.return_z(lease, now_pos[2]);
                    return Err(e);
                }
                let out = match self.pr_cal_tri_data(cnt as f64, now_pos[2], oft_z) {
                    Ok(o) => o,
                    Err(e) => {
                        let _ = self.return_z(lease, now_pos[2]);
                        return Err(e);
                    }
                };
                res_z.push(out);
                cal_zs.extend(self.pt().last_cal_tri_z.clone());
                let mm = self.pt().mm_per_step;
                let end = self.pt().step_res.last().map(|s| s.step).unwrap_or(0.) as i64;
                let n_down = cnt - end;
                down += n_down;
                let up_min_z = n_down as f64 * mm;
                let can_rt = single || (res_z.len() >= 2 && (res_z[0] - res_z[1]).abs() < 0.05);
                pl(
                    "WHY DEBUG",
                    &format!("run_step_prtouch up_min_z:{} can_rt:{}", pf(up_min_z), py_bool(can_rt)),
                );
                let max = res_z.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let min = res_z.iter().cloned().fold(f64::INFINITY, f64::min);
                let stop = single || (res_z.len() + 1 >= crt_cnt && max - min <= probe_min_3err) || res_z.len() >= pro_cnt;
                let (cnt_up, us_up, acc_up) = self.pr_get_step_cnts(up_min_z, c.tri_z_up_spd);
                // [inf from the bench] only the first lift that is not a return is cut to
                // best_above_z/2 (the rest owed); later ones lift what they went down; the
                // group's last lift returns everything owed
                let lift = if can_rt || stop {
                    let l = cnt_up + owed;
                    owed = 0;
                    l
                } else if owed == 0 && up_min_z > c.best_above_z / 2. {
                    let half = (c.best_above_z / 2. / mm) as i64;
                    owed = cnt_up - half;
                    half
                } else {
                    cnt_up
                };
                if let Err(e) = self.pr_lift(lift, us_up, acc_up) {
                    let _ = self.return_z(lease, now_pos[2]);
                    return Err(e);
                }
                lifted += lift;
                if can_rt || stop {
                    // back at the group's start height
                    down = 0;
                    lifted = 0;
                }
                if stop {
                    break;
                }
            }
            self.return_z(lease, now_pos[2])?;
            pl("RES_Z", &print_ary(&res_z, 3));
            let mut s = res_z.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            let n = s.len();
            let res = if n % 2 == 1 {
                s[n / 2]
            } else {
                (s[n / 2 - 1] + s[n / 2]) / 2.
            };
            pl("WHY DEBUG", &format!("OUT_RES_Z:{res:.3}"));
            let p = self.pt_mut();
            p.tri_bed_test_z = s;
            p.last_cal_tri_z = cal_zs;
            return Ok(res);
        }
    }

    /// probe_ready(): the four mesh corners, probed for the travel heights.
    fn pr_probe_ready(&mut self) -> PResult<()> {
        pl("PROBE_READY", "Start probe_ready()...");
        self.pt_mut().after_g28z_skip = false;
        if self.pt().jump_probe_ready {
            self.pt_mut().jump_probe_ready = false;
            return Ok(());
        }
        self.pr_ck_g28ed()?;
        let c = self.pt().c.clone();
        let pos = self.pr_pos();
        self.pr_move(&[pos[0], pos[1], c.bed_max_err], c.rdy_z_spd)?;
        let pts = self.rdy_xy()?;
        for (i, xy) in pts.iter().enumerate() {
            pl(
                "PROBE_READY",
                &format!("Start Probe Point=[{}, {}, {}]", pf(xy[0]), pf(xy[1]), c.bed_max_err_repr),
            );
            self.pr_move(&[xy[0], xy[1], c.bed_max_err], c.rdy_xy_spd)?;
            match self.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 3, 3, false) {
                Ok(z) => self.pt_mut().rdy_z[i] = z,
                Err(e) => {
                    pl("WHY ERROR", "FUN:probe_ready run_step_prtouch() ERROR");
                    return Err(e);
                }
            }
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

    /// ck_g28ed(): G28 when Z is not homed.
    fn pr_ck_g28ed(&mut self) -> PResult<()> {
        if self.th.limits[2].0 > self.th.limits[2].1 {
            self.run_script("G28")?;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // G28 Z (section 7)

    /// Z homing (homing's hand-over for G28 Z): true when it homed.
    pub fn prtouch_run_g28_z(&mut self) -> PResult<bool> {
        self.pr_run_g28_z_inner(false)
    }

    fn pr_run_g28_z_inner(&mut self, accurate: bool) -> PResult<bool> {
        pl("RUN_G28_Z", &format!("Start run_G28_Z({})...", py_bool(accurate)));
        self.pr_enable_steps()?;
        // logged the first time only (once a session on the bench)
        let first = self.pt().mm_per_step == 0.;
        self.pr_get_mm_per_step(first);
        {
            let p = self.pt_mut();
            p.g29_cnt = 0;
            p.jump_probe_ready = false;
            p.after_g28z_skip = true;
        }
        self.wait_moves();
        let has_default = self
            .bed_mesh
            .as_ref()
            .is_some_and(|b| b.z_mesh.is_none() && b.pmgr.profiles.iter().any(|(n, _)| n == "default"));
        if has_default {
            self.run_script("BED_MESH_PROFILE LOAD=\"default\"")?;
        }
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        if self.bed_mesh.is_some() {
            self.bed_mesh_set_mesh(None)?;
        }
        self.pr_set_step_par(false);
        self.pr_set_z(0.);
        let c = self.pt().c.clone();
        let home = self.home_xy()?;
        let ext = self.heater_index("extruder").ok();
        let target = ext.map(|h| self.heaters[h].target).unwrap_or(0.);
        if let Some(h) = ext {
            let (t, _) = self.heater_get_temp(h);
            if c.g28_wait_cool_down && t > c.hot_min_temp + 5. {
                pl(
                    "DEBUG",
                    &format!("G28_Z: Wait for Nozzle to cool down[{target:.2} -> {:.2}]...", c.hot_min_temp),
                );
                self.pr_set_fan_speed("fan", 1.0)?;
                self.pr_set_temps("extruder", "SET_HOT_TEMPS", c.hot_min_temp, true, 5.)?;
                self.pr_set_fan_speed("fan", 0.0)?;
            }
        }
        // a random point a few mm from the bed's middle, a new one every G28
        let ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as i64)
            .unwrap_or(0);
        let s1 = if ms % 2 == 0 { 1. } else { -1. };
        let s2 = if (ms / 10) % 2 == 0 { 1. } else { -1. };
        let p = self.pt_mut();
        let x = home[0] + s1 * p.uniform(4., 8.);
        let y = home[1] + s2 * p.uniform(4., 8.);
        let rdy = [x + p.uniform(-1., 1.), y + p.uniform(-1., 1.), c.best_above_z * 2.];
        if c.use_adc {
            self.pr_set_fan_speed("heater_fan", c.fan_heat_min_spd)?;
        } else {
            self.pr_set_fan_speed("fan", 0.0)?;
        }
        self.pr_move(&[x, y, 0.], c.rdy_xy_spd / 5.)?;
        if c.need_self_check {
            if let Err(e) = self.pr_env_self_check(false) {
                pl("WHY ERROR", "FUN:G28_Z env_self_check() ERROR");
                return Err(e);
            }
        }
        self.pr_coarse_loop(x, y, &c)?;
        if accurate {
            self.pr_precision(rdy, &c)?;
        }
        if c.g28_wait_cool_down {
            pl(
                "DEBUG",
                &format!("G28_Z: Wait for Nozzle to recovery[{:.2} -> {target:.2}]...", c.hot_min_temp),
            );
            self.pr_set_temps("extruder", "SET_HOT_TEMPS", target, false, 5.)?;
        }
        if c.use_adc {
            self.pr_set_fan_speed("heater_fan", c.fan_heat_max_spd)?;
        }
        self.pr_set_step_par(true);
        if self.bed_mesh.is_some() {
            self.bed_mesh_set_mesh(mesh)?;
        }
        Ok(true)
    }

    /// The coarse loop (section 7.4): touches until two of the last three agree.
    fn pr_coarse_loop(&mut self, x: f64, y: f64, c: &PrCfg) -> PResult<()> {
        let mut idx: i64 = 0;
        let mut out_all: Vec<f64> = Vec::new();
        let mut recent: Vec<f64> = Vec::new();
        let mut move_down_cnt = 0;
        let mut no_tri: i64 = 0;
        let mut t = UseTri {
            spd: self.pt().tri_z_down_spd[0],
            hftr: c.tri_hftr_cut[0],
            lftr: c.tri_lftr_k1[0],
            min_hold: c.tri_min_hold[0],
            max_hold: c.tri_max_hold[0],
        };
        let fac = if c.use_adc { 1.2 } else { 2.0 };
        loop {
            pl(
                "RUN_G28_Z",
                &format!(
                    "use_tri_times={idx}, use_tri_z_down_spd={:.2}, use_tri_hftr_cut={:.2}, use_tri_lftr_k1={:.2}, use_tri_min_hold={:.0}, use_tri_max_hold={:.0}",
                    t.spd, t.hftr, t.lftr, t.min_hold, t.max_hold
                ),
            );
            self.pr_clear();
            self.pr_enable_steps()?;
            pl("RUN_G28_Z", &format!("Start Coarse Probe, Test Index={idx}..."));
            let pos_z = self.pr_pos()[2];
            let spd = t.spd * fac;
            let lease = self.lend_z()?;
            let dis = c.max_z * 1.2;
            let r = self.pr_touch(dis, UseTri { spd, ..t }, true, c.max_z * 2. / spd);
            let cnt = match r {
                Ok(n) => n,
                Err(e) => {
                    let _ = self.return_z(lease, pos_z);
                    return Err(e);
                }
            };
            if self.pt().pres_res.is_empty() || self.pt().step_res.is_empty() {
                // Owner's fix of stock bug B3: untriggered tries count against
                // tri_try_max_times, then the module's no-trigger error (key533)
                no_tri += 1;
                pl(
                    "WHY DEBUG",
                    &format!("Prtouch Z Move {}mm but loadcell No Trigger times:{no_tri}", pf(dis)),
                );
                if c.tri_try_max_times > 0 && no_tri >= c.tri_try_max_times {
                    self.return_z(lease, pos_z)?;
                    return Err(self.pr_raise(
                        &PR_ERR_CODE_PR_NOT_TRIGGER,
                        vec![PyV::S(format!("Z Move {}mm but loadcell No Trigger times:{no_tri}", pf(dis)))],
                    ));
                }
                if move_down_cnt < 2 {
                    move_down_cnt += 1;
                    self.return_z(lease, 0.)?;
                    self.pr_move(&[x, y, c.best_above_z * 2.], c.tri_z_up_spd * fac)?;
                } else {
                    self.return_z(lease, pos_z)?;
                    self.pr_delay(0.1)?;
                }
                continue;
            }
            let mut n = 0;
            while self.pt().step_res.len() < MAX_BUF_LEN {
                if self.pr_manual_get_steps()? {
                    break;
                }
                n += 1;
                pl("WHY ERROR", &format!("FUN:G28_Z ck_and_manual_get_step() ERROR Times:{n}"));
                if n > 2 {
                    let l = self.pt().step_res.len();
                    self.return_z(lease, pos_z)?;
                    return Err(self.pr_raise(&PR_ERR_CODE_STEP_LOST_RUN_DATA, vec![PyV::S(format!("step_res len:{l}"))]));
                }
            }
            let (out_mm, z_new) = if self.pt().pres_res.len() != MAX_BUF_LEN {
                // [inf] the residual of a touch without full pressure data is its own end height
                let end = self.pt().step_res.last().map(|s| s.step).unwrap_or(0.);
                let z = pos_z - (cnt as f64 - end) * self.pt().mm_per_step;
                (z, z)
            } else {
                match self.pr_cal_tri_data(cnt as f64, pos_z, 0.) {
                    // the touch's end (the nozzle pressed on the bed) becomes Z=0: the bench's
                    // lift that follows is exactly best_above_z*2
                    Ok(o) => (o, 0.),
                    Err(e) => {
                        let _ = self.return_z(lease, pos_z);
                        return Err(e);
                    }
                }
            };
            self.return_z(lease, z_new)?;
            self.pr_move(&[x, y, c.best_above_z * 2.], c.tri_z_up_spd * fac)?;
            out_all.push(out_mm);
            recent.push(out_mm.abs());
            if recent.len() > 3 {
                recent.remove(0);
            }
            let mut s = recent.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            pl("G28_FIRST_MMS", &print_ary(&s, 3));
            if s.len() == 3 && s[0] + s[1] < 2.0 {
                return Ok(());
            }
            idx += 1;
            if c.tri_try_max_times > 0 && idx >= c.tri_try_max_times {
                pl(
                    "WHY ERROR",
                    &format!(
                        "FUN:G28_Z Coarse Probe Out of max {} times:{idx}. all data:{}",
                        c.tri_try_max_times,
                        py_floats(&out_all)
                    ),
                );
                return Err(self.pr_raise(&PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT, vec![]));
            } else if (5..=20).contains(&idx) {
                let r = (idx - 5) as f64 / 15.;
                let lerp = |v: &[f64]| v[0] + (v.get(1).copied().unwrap_or(v[0]) - v[0]) * r;
                t = UseTri {
                    spd: lerp(&self.pt().tri_z_down_spd.clone()),
                    hftr: lerp(&c.tri_hftr_cut),
                    lftr: lerp(&c.tri_lftr_k1),
                    min_hold: lerp(&c.tri_min_hold),
                    max_hold: lerp(&c.tri_max_hold),
                };
            }
            if idx % 5 == 0 {
                self.pr_move(&[x, y, c.best_above_z * 2.], c.tri_z_up_spd * fac)?;
            }
            if idx == 19 {
                pl(
                    "WHY ERROR",
                    &format!(
                        "FUN:G28_Z Coarse Probe Out of max 19 times:{idx}. all data:{}",
                        py_floats(&out_all)
                    ),
                );
                return Err(self.pr_raise(&PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT, vec![]));
            }
        }
    }

    /// ACCURATE_HOME_Z's precision probe: the bed's trigger height becomes Z=0, then a check.
    fn pr_precision(&mut self, rdy: [f64; 3], c: &PrCfg) -> PResult<()> {
        let mut ck_all = Vec::new();
        for index in 0..2 {
            pl("RUN_G28_Z", &format!("Start Precision Probe, index={index}..."));
            let pos = self.pr_pos();
            self.pr_move(&[pos[0], pos[1], rdy[2]], c.rdy_z_spd)?;
            self.pr_move(&rdy, c.rdy_xy_spd / 5.)?;
            self.pr_shake_motor(c.shake_cnt)?;
            self.pt_mut().z_set_status = true;
            let r = self.pr_run_step_prtouch(c.max_z * 1.2, c.probe_min_3err, 3, 3, false);
            self.pt_mut().z_set_status = false;
            let res = match r {
                Ok(z) => z,
                Err(e) => {
                    pl("WHY ERROR", "FUN:run_G28_Z run_step_prtouch() ERROR");
                    return Err(e);
                }
            };
            let z = self.pr_pos()[2];
            self.pr_set_z(z - res);
            pl("RUN_G28_Z", "Start Result Check Probe...");
            self.pr_move(&[rdy[0], rdy[1], c.bed_max_err], c.rdy_z_spd)?;
            let ck = match self.pr_run_step_prtouch(c.max_z * 1.2, c.probe_min_3err, 3, 3, false) {
                Ok(z) => z,
                Err(e) => {
                    pl("WHY ERROR", "FUN:run_G28_Z run_step_prtouch() ERROR");
                    return Err(e);
                }
            };
            ck_all.push(ck);
            if ck.abs() < 0.5 {
                return Ok(());
            }
        }
        pl(
            "WHY ERROR",
            &format!(
                "FUN:G28_Z Precision Probe Out of max 2 times:2. ck_z data:{}",
                py_floats(&ck_all)
            ),
        );
        Err(self.pr_raise(&PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT, vec![]))
    }

    // ------------------------------------------------------------------
    // the self test (section 8)

    /// The swap-pin test: the bed board sets the wire, the main board reads it.
    fn pr_swap_test(&mut self, read_oid: u8) -> PResult<(i64, i64)> {
        let (pm, po, sm, so) = {
            let p = self.pt();
            (p.pres_mcu, p.pres_oid, p.step_mcu, p.step_oid)
        };
        let mut sta = [0; 2];
        for (i, v) in [1, 0].iter().enumerate() {
            self.query_text(
                pm,
                &format!("write_swap_prtouch oid={po} sta={v}"),
                "resault_write_swap_prtouch",
                Some(po as i64),
            )?;
            // the board answers for its step object whichever oid is asked
            let m = self.query_text(
                sm,
                &format!("read_swap_prtouch oid={read_oid}"),
                "result_read_swap_prtouch",
                Some(so as i64),
            )?;
            sta[i] = m.int("sta");
        }
        Ok((sta[0], sta[1]))
    }

    /// read_pres_prtouch: `cnt` readings streamed; stop once `want` came or the time ran out.
    fn pr_read_pres(&mut self, cnt: i64, want: usize, timeout: f64, during: Option<i64>) -> PResult<Vec<PresRec>> {
        let (oid, acq) = (self.pt().pres_oid, self.pt().c.tri_acq_ms);
        self.pt_mut().read_res.clear();
        self.pr_send(false, &format!("read_pres_prtouch oid={oid} acq_ms={acq} cnt={cnt}"))?;
        if let Some(n) = during {
            self.pr_quick_shake_motor(n)?;
        }
        WANT.with(|w| w.set(want));
        let r = self.pr_wait(timeout, |p| p.read_res.len() >= WANT.with(|w| w.get()));
        self.pr_send(false, &format!("read_pres_prtouch oid={oid} acq_ms={acq} cnt=0"))?;
        r?;
        Ok(self.pt().read_res.clone())
    }

    /// env_self_check(): the gauges' static and shake tests.
    fn pr_env_self_check(&mut self, _force: bool) -> PResult<()> {
        let c = self.pt().c.clone();
        pl("WHY_DEBUG", "Static Check Sensor data! times:0");
        let so = self.pt().step_oid;
        let (a, b) = self.pr_swap_test(so)?;
        if a == 1 && b == 0 {
            pl("DEBUG", "--Self Test 1 = PR_ERR_CODE_SWAP_PIN_DETECTI, Pass!!--");
        } else {
            pl(
                "DEBUG",
                &format!("--Self Test 1 = PR_ERR_CODE_SWAP_PIN_DETECTI, Error!! params0:{a} params1:{b}--"),
            );
            let (ps, ss) = {
                let p = self.pt();
                (p.c_pres_swap(), p.c_step_swap())
            };
            return Err(self.pr_raise(&PR_ERR_CODE_SWAP_PIN_DETECTI, vec![PyV::S(ps), PyV::S(ss)]));
        }
        self.pr_deal_avgs(16, true)?;
        let acq = c.tri_acq_ms as f64 / 1000.;
        let data = self.pr_read_pres(40, MAX_BUF_LEN, 40. * acq * 1.5 + 1., None)?;
        if data.len() < MAX_BUF_LEN {
            pl(
                "DEBUG",
                &format!(
                    "--Self Test 5 = PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, Error!!-- read {} pres data len {} < 32",
                    40,
                    data.len()
                ),
            );
            return Err(self.pr_raise(&PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, vec![PyV::I(data.len() as i64)]));
        }
        // [inf] the tests use the 24 readings stock logs (the 5th to the 28th)
        let win = &data[4..28];
        let ticks: Vec<f64> = win.iter().map(|r| (r.tick * 1000.).round() / 1000.).collect();
        pl("SELF_CHECK_TICK", &format!("TICK:{}", py_floats(&ticks)));
        let chans: Vec<Vec<f64>> = (0..4).map(|ch| win.iter().map(|r| r.ch[ch]).collect()).collect();
        let ints = |v: &Vec<f64>| {
            format!(
                "[{}]",
                v.iter().map(|x| (*x as i64).to_string()).collect::<Vec<_>>().join(", ")
            )
        };
        pl(
            "SELF_CHECK_DATA",
            &format!("DATA:[{}]", chans.iter().map(ints).collect::<Vec<_>>().join(", ")),
        );
        for (ch, v) in chans.iter().enumerate() {
            let w: Vec<String> = v.iter().map(|x| (*x as i64).to_string()).collect();
            pl("SHOW_WAVE", &format!("{ch},{},-1", w.join(",")));
        }
        // [inf] test 2: no gap between readings above twice the acquisition period
        let gap = win.windows(2).map(|w| w[1].tick - w[0].tick).fold(0., f64::max);
        if gap > 2. * acq {
            pl(
                "DEBUG",
                &format!(
                    "--Self Test 2 = PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, Error!!-- error time:{} Normal:{}",
                    pf(gap),
                    pf(acq)
                ),
            );
            return Err(self.pr_raise(&PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, vec![PyV::F(gap)]));
        }
        pl("DEBUG", "--Self Test 2 = PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, Pass!!--");
        for (ch, v) in chans.iter().enumerate() {
            if v.iter().all(|x| *x == v[0]) {
                pl(
                    "DEBUG",
                    &format!("--Self Test 3 = PR_ERR_CODE_PRES_VAL_IS_CONSTANT, Error!!-- IS_CONSTANT_CH:{ch}"),
                );
                return Err(self.pr_raise(
                    &PR_ERR_CODE_PRES_VAL_IS_CONSTANT,
                    vec![PyV::I(ch as i64), PyV::I(v[0] as i64)],
                ));
            }
        }
        pl("DEBUG", "--Self Test 3 = PR_ERR_CODE_PRES_VAL_IS_CONSTANT, Pass!!--");
        for (ch, v) in chans.iter().enumerate() {
            // [inf] the spread is the standard deviation
            if std_dev(v) > c.check_std_max as f64 {
                pl(
                    "DEBUG",
                    &format!("--Self Test 4 = PR_ERR_CODE_PRES_NOISE_TOO_BIG, Error!!-- TOO_BIG_CH:{ch}"),
                );
                return Err(self.pr_raise(&PR_ERR_CODE_PRES_NOISE_TOO_BIG, vec![PyV::I(ch as i64)]));
            }
        }
        pl("DEBUG", "--Self Test 4 = PR_ERR_CODE_PRES_NOISE_TOO_BIG, Pass!!--");
        // the shake: Klipper shakes Z while the gauges stream
        for times in 0..3 {
            pl("WHY_DEBUG", &format!("Shake Check Sensor data! times:{times}"));
            self.pr_deal_avgs(16, false)?;
            self.pr_deal_avgs(8, true)?;
            let data = self.pr_read_pres(125, 125, 125. * acq * 1.5 + 1., Some(c.shake_num))?;
            if data.len() < MAX_BUF_LEN {
                pl("DEBUG", &format!("--Self Test 5 pres data len {} < 32--", data.len()));
                pl("DEBUG", "--Self Test 5 bed move max_z*1.2 is not probe,move again--");
                continue;
            }
            let mut stds = [0.; 4];
            for (ch, sd) in stds.iter_mut().enumerate() {
                let v: Vec<f64> = data.iter().map(|r| r.ch[ch]).collect();
                let w: Vec<String> = v.iter().map(|x| (*x as i64).to_string()).collect();
                pl("SHOW_WAVE", &format!("{ch},{},-1", w.join(",")));
                pl("SELF_CHECK_DATA", &format!("SHAKE DATA CH[{ch}]:[{}]", w.join(", ")));
                *sd = std_dev(&v);
            }
            for (ch, sd) in stds.iter().enumerate() {
                pl("DEBUG", &format!(" pres_std[{ch}]:{sd:.2} normal:[{}]", c.check_std_mim));
            }
            if let Some(ch) = stds.iter().position(|s| *s <= c.check_std_mim as f64) {
                pl(
                    "DEBUG",
                    &format!("--Self Test 5 = PR_ERR_CODE_PRES_NOT_BE_SENSED, Error!!-- Error CH:{ch}"),
                );
                return Err(self.pr_raise(&PR_ERR_CODE_PRES_NOT_BE_SENSED, vec![PyV::I(ch as i64)]));
            }
            pl("DEBUG", "--Self Test 5 = PR_ERR_CODE_PRES_NOT_BE_SENSED, Pass!!--");
            return Ok(());
        }
        Err(self.pr_raise(&PR_ERR_CODE_PRES_NOT_BE_SENSED, vec![PyV::I(0)]))
    }

    // ------------------------------------------------------------------
    // probing through PROBE and the mesh (section 9)

    /// One probe at the current XY (homing's probing_move): the toolhead's X, Y and the touch's Z.
    pub fn prtouch_run_g29_z(&mut self) -> PResult<[f64; 3]> {
        pl("RUN_G29_Z", "Start run_G29_Z()...");
        self.pr_set_step_par(false);
        let r = self.pr_run_g29_z_inner();
        self.pr_set_step_par(true);
        r
    }

    fn pr_run_g29_z_inner(&mut self) -> PResult<[f64; 3]> {
        let c = self.pt().c.clone();
        let (x_cnt, npoints) = {
            let bm = self.bed_mesh.as_ref().ok_or("prtouch needs [bed_mesh]")?;
            (
                bm.bmc.mesh_config.x_count.max(1) as usize,
                bm.bmc.probe_mgr.probe_helper.probe_points.len(),
            )
        };
        self.wait_moves();
        let now_pos = self.pr_pos();
        // the mesh's own count during a mesh (owner's fix of B2), stock's count otherwise
        let count = self.pt().mesh_idx.unwrap_or(self.pt().g29_cnt);
        if count.is_multiple_of(x_cnt) {
            self.pr_shake_motor(c.shake_cnt / 4)?;
        }
        pl(
            "RUN_G29_Z",
            &format!(
                "g29_cnt={count}, x={:.2}, y={:.2}, z={:.2}",
                now_pos[0], now_pos[1], now_pos[2]
            ),
        );
        if c.use_adc {
            self.pr_set_fan_speed("heater_fan", c.fan_heat_min_spd)?;
        } else {
            self.pr_set_fan_speed("fan", 0.0)?;
        }
        if self.pt().g29_cnt == 0 && !self.pt().jump_probe_ready {
            if let Err(e) = self.pr_probe_ready() {
                pl("WHY ERROR", "FUN:run_G29_Z probe_ready() ERROR");
                return Err(e);
            }
            self.pr_run_to_next(&now_pos)?;
            self.pr_shake_motor(c.shake_cnt / 4)?;
        }
        {
            let p = self.pt_mut();
            p.g29_cnt += 1;
            if let Some(i) = p.mesh_idx.as_mut() {
                *i += 1;
            }
        }
        let res = match self.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 3, 3, false) {
            Ok(z) => z,
            Err(e) => {
                pl("WHY ERROR", "FUN:run_G29_Z run_step_prtouch() ERROR");
                return Err(e);
            }
        };
        let last = match self.pt().mesh_idx {
            Some(i) => i == npoints,
            None => false,
        };
        if !last {
            return Ok([now_pos[0], now_pos[1], res]);
        }
        self.pt_mut().g29_cnt = 0;
        pl("RUN_G29_Z", "Start Step Lost Check...");
        let home = self.home_xy()?;
        let z = self.pr_get_best_rdy_z(home[0], home[1])?;
        self.pr_move(&[home[0], home[1], z + c.best_above_z], c.rdy_xy_spd)?;
        let tri = self.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 5, 3, false)?;
        pl("RUN_G29_Z", &format!("Step Lost Check, need=0, tri={tri:.2}"));
        if c.lost_step_dis > 0. && tri.abs() > c.lost_step_dis {
            let m = format!(
                "RUN_G29_Z check last point res_z:({}) out of lost_step_dis:{}",
                pf(tri),
                pf(c.lost_step_dis)
            );
            pl(
                "WHY ERROR",
                &format!(
                    "FUN:run_G29_Z check last point res_z:({}) out of lost_step_dis:{}",
                    pf(tri),
                    pf(c.lost_step_dis)
                ),
            );
            return Err(self.pr_raise(&PR_ERR_CODE_HAVE_LOST_STEP, vec![PyV::S(m)]));
        }
        let res = match self.pr_bed_mesh_post_proc([now_pos[0], now_pos[1], res, now_pos[3]]) {
            Ok(z) => z,
            Err(e) => {
                pl("WHY ERROR", "FUN:run_G29_Z bed_mesh_post_proc ERROR");
                return Err(e);
            }
        };
        // [inf] up to twice bed_max_err (Z10 on the bench), then over the bed's middle
        let pos = self.pr_pos();
        self.pr_move(&[pos[0], pos[1], c.bed_max_err * 2.], c.rdy_z_spd)?;
        self.pr_move(&[home[0], home[1], c.bed_max_err * 2.], c.rdy_xy_spd)?;
        Ok([now_pos[0], now_pos[1], res])
    }

    /// bed_mesh_post_proc() (section 9.1): outliers probed again, the nozzle and tilt
    /// corrections; returns the last point's corrected height.
    fn pr_bed_mesh_post_proc(&mut self, last: [f64; 4]) -> PResult<f64> {
        let c = self.pt().c.clone();
        let (x_cnt, y_cnt, lo, hi) = {
            let bm = self.bed_mesh.as_ref().ok_or("prtouch needs [bed_mesh]")?;
            let m = &bm.bmc.mesh_config;
            (
                m.x_count.max(1) as usize,
                m.y_count.max(1) as usize,
                bm.bmc.mesh_min,
                bm.bmc.mesh_max,
            )
        };
        pl("WHY DEBUG", &format!("bed mesh last point=:{}", py_floats(&last)));
        // the mesh's points probed so far (the probe session's results)
        let mut pts: Vec<Vec<f64>> = self
            .probe
            .as_ref()
            .unwrap()
            .results
            .iter()
            .map(|r| r.test().to_vec())
            .collect();
        pts.push(last.to_vec());
        let show = |v: &Vec<Vec<f64>>| format!("[{}]", v.iter().map(|p| py_floats(p)).collect::<Vec<_>>().join(", "));
        pl("BED_MESH_POST_PROC", &format!("Before={}", show(&pts)));
        // [inf] the outlier pass: three rounds; a point is re-probed when the slope to every
        // grid neighbour (in the serpentine probing order's grid) is above 0.75 mm over the
        // point spacing (stock logs max_tan 0.0142857 for 52.5 mm)
        let dx = if x_cnt > 1 { (hi[0] - lo[0]) / (x_cnt - 1) as f64 } else { 1. };
        let dy = if y_cnt > 1 { (hi[1] - lo[1]) / (y_cnt - 1) as f64 } else { 1. };
        let max_tan = 0.75 / dx.min(dy);
        let grid_idx = |row: usize, col: usize| -> usize {
            if row % 2 == 1 {
                row * x_cnt + (x_cnt - 1 - col)
            } else {
                row * x_cnt + col
            }
        };
        for _ in 0..3 {
            let mut err_ps: Vec<usize> = Vec::new();
            if pts.len() == x_cnt * y_cnt {
                for row in 0..y_cnt {
                    for col in 0..x_cnt {
                        let i = grid_idx(row, col);
                        let mut slopes = Vec::new();
                        if col > 0 {
                            slopes.push((pts[i][2] - pts[grid_idx(row, col - 1)][2]).abs() / dx);
                        }
                        if col + 1 < x_cnt {
                            slopes.push((pts[i][2] - pts[grid_idx(row, col + 1)][2]).abs() / dx);
                        }
                        if row > 0 {
                            slopes.push((pts[i][2] - pts[grid_idx(row - 1, col)][2]).abs() / dy);
                        }
                        if row + 1 < y_cnt {
                            slopes.push((pts[i][2] - pts[grid_idx(row + 1, col)][2]).abs() / dy);
                        }
                        if !slopes.is_empty() && slopes.iter().all(|s| *s > max_tan) {
                            err_ps.push(i);
                        }
                    }
                }
            }
            let list: Vec<Vec<f64>> = err_ps.iter().map(|&i| pts[i].clone()).collect();
            pl(
                "RE_PROBE_POINT",
                &format!("max_tan:{} len:{} err_ps:{}", pf(max_tan), err_ps.len(), show(&list)),
            );
            for &i in &err_ps {
                let (x, y) = (pts[i][0], pts[i][1]);
                self.pr_run_to_next(&[x, y])?;
                match self.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 3, 3, false) {
                    Ok(z) => {
                        pl(
                            "WHY DEBUG",
                            &format!("new_res1[{i}]:{}  old_res1{i}:{}", pf(z), pf(pts[i][2])),
                        );
                        pts[i][2] = z;
                    }
                    Err(e) => {
                        pl("WHY ERROR", "FUN:bed_mesh_post_proc run_step_prtouch() ERROR");
                        return Err(e);
                    }
                }
            }
        }
        for p in pts.iter_mut() {
            p[2] += c.noz_ex_com;
            // [inf] the tilt runs along X
            if c.tilt_corr_dis != 0. && hi[0] != lo[0] {
                let t = (p[0] - lo[0]) / (hi[0] - lo[0]);
                p[2] += c.tilt_corr_dis * (2. * t - 1.);
            }
        }
        pl("BED_MESH_POST_PROC", &format!("After={}", show(&pts)));
        let last = pts.pop().unwrap();
        let z_offset = self.probe_get_offsets()[2];
        let results = &mut self.probe.as_mut().unwrap().results;
        for (r, p) in results.iter_mut().zip(pts.iter()) {
            r.test_z = p[2];
            r.bed_z = p[2] - z_offset;
        }
        Ok(last[2])
    }

    /// The start of a BED_MESH_CALIBRATE: its points are counted from here.
    pub fn prtouch_mesh_begin(&mut self, on: bool) {
        if let Some(p) = self.prtouch.as_mut() {
            p.mesh_idx = if on { Some(0) } else { None };
        }
    }

    /// QUERY_PROBE's query: the bench shows "probe: open" and no board traffic.
    pub fn prtouch_query_endstop(&mut self, _print_time: u64) -> PResult<bool> {
        Ok(false)
    }

    pub fn prtouch_multi_probe_begin(&mut self) -> PResult<()> {
        Ok(())
    }

    pub fn prtouch_multi_probe_end(&mut self) -> PResult<()> {
        Ok(())
    }

    /// custom_macro's prtouch.change_hot_min_temp().
    pub fn prtouch_change_hot_min_temp(&mut self, t: f64) {
        if let Some(p) = self.prtouch.as_mut() {
            p.c.hot_min_temp = t;
        }
    }

    // ------------------------------------------------------------------
    // nozzle clear (section 10.1)

    fn pr_clear_nozzle(&mut self, hot_min: f64, hot_max: f64, bed_max: f64) -> PResult<()> {
        let c = self.pt().c.clone();
        let quick = c.clr_noz_quick;
        let tag = if quick { "CLEAR_NOZZLE_QUICK" } else { "CLEAR_NOZZLE" };
        // [inf] the extruder's current goes back to its run current first (the bench's
        // "Run Current" reply comes before anything else)
        if self.macro_exists("RESTORE_E_CURRENT") {
            self.run_script("RESTORE_E_CURRENT")?;
        }
        pl(
            tag,
            &format!(
                "Start {}(), hot_min_temp={hot_min:.2}, hot_max_temp={hot_max:.2}, bed_max_temp={bed_max:.2}",
                if quick { "clear_nozzle_quick" } else { "clear_nozzle" }
            ),
        );
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        if self.bed_mesh.is_some() {
            self.bed_mesh_set_mesh(None)?;
        }
        let saved = (
            self.th.max_accel,
            self.th.max_accel_to_decel,
            self.th.square_corner_velocity,
            self.th.max_velocity,
        );
        self.pr_set_temps("heater_bed", "SET_BED_TEMPS", bed_max, false, 5.)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min, false, 10.)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min, true, 10.)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min + 40., false, 10.)?;
        let (sx, sy) = (c.clr_noz_start_x, c.clr_noz_start_y);
        let ex = sx + c.clr_noz_len_x;
        let mut tries = 0;
        let (src, end) = loop {
            pl(tag, "Start Src Pos Probe...");
            self.pr_move(&[sx, sy, c.best_above_z * 2.], c.rdy_xy_spd)?;
            self.pt_mut().z_set_status = true;
            let src = self.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 3, 3, false);
            self.pt_mut().z_set_status = false;
            let src = src.inspect_err(|_| pl("ERROR", &format!("FUN:{} run_step_prtouch() ERROR", tag.to_lowercase())))?;
            self.respond_info(&format!("[{tag}] src_pos[2]:{}", pf(src)), true);
            pl(tag, "Start End Pos Probe...");
            self.pr_move(&[ex, sy, c.best_above_z * 2.], c.rdy_xy_spd)?;
            self.pr_set_fan_speed("fan", 0.0)?;
            self.pt_mut().z_set_status = true;
            let end = self.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 3, 3, false);
            self.pt_mut().z_set_status = false;
            let end = end.inspect_err(|_| pl("ERROR", &format!("FUN:{} run_step_prtouch() ERROR", tag.to_lowercase())))?;
            self.respond_info(&format!("[{tag}] end_pos[2]:{}", pf(end)), true);
            if (src < c.min_z || end < c.min_z) && tries == 0 {
                tries += 1;
                pl(
                    tag,
                    &format!(
                        "nozzle clear src_pos_z:{} / end_pos_z:{} less than z_min:{},resetflag:True z level and prtouch z again!",
                        pf(src),
                        pf(end),
                        pf(c.min_z)
                    ),
                );
                self.pr_run_g28_z_inner(false)?;
                continue;
            }
            break (src, end);
        };
        pl(tag, "move to start position... ");
        // [inf] the wipe starts clr_quick_react_dis plus up to 1 mm along X and up to
        // clr_noz_len_y along Y from the probed start, at the start probe's height less
        // pa_clr_down_mm, and ends pa_clr_dis_mm on at the end probe's height plus it
        // (bench: X92.170 Y225.858 Z0.329, then X122.170 Z0.019)
        let x0 = sx + c.clr_quick_react_dis + self.pt_mut().uniform(0., 1.);
        let y0 = sy + self.pt_mut().uniform(0., c.clr_noz_len_y);
        pl("CLEAR_NOZZLE", &format!("Down And Wait Temp For {hot_max:.2}..."));
        self.pr_move(&[x0, y0, 5.], c.rdy_xy_spd)?;
        self.pr_move(&[x0, y0, src - c.pa_clr_down_mm], c.rdy_z_spd)?;
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_max, true, 10.)?;
        pl("CLEAR_NOZZLE", "Start Clear The Noz...");
        self.pr_move(&[x0 + c.pa_clr_dis_mm, y0, end + c.pa_clr_down_mm], c.clr_xy_spd)?;
        self.pr_set_fan_speed("fan", 1.0)?;
        pl("CLEAR_NOZZLE", "Start Cool Down The Noz...");
        self.pr_set_temps("extruder", "SET_HOT_TEMPS", hot_min, true, 5.)?;
        pl("CLEAR_NOZZLE", "Start Finish Clear...");
        self.pr_move(&[x0 + 2. * c.pa_clr_dis_mm, y0, end + 5.], c.clr_xy_spd)?;
        self.pr_set_fan_speed("fan", 0.0)?;
        self.pr_set_temps("heater_bed", "SET_BED_TEMPS", bed_max, true, 5.)?;
        let (a, atd, scv, v) = saved;
        self.th.max_accel_to_decel = atd;
        let mcr = self.th.min_cruise_ratio;
        self.set_velocity_limit(v, a, scv, mcr);
        if self.bed_mesh.is_some() {
            self.bed_mesh_set_mesh(mesh)?;
        }
        Ok(())
    }

    fn macro_exists(&self, name: &str) -> bool {
        self.cfg.has_section(&format!("gcode_macro {name}"))
            || self.cfg.has_section(&format!("gcode_macro {}", name.to_lowercase()))
    }

    // ------------------------------------------------------------------
    // check_bed_mesh (section 10.2)

    fn pr_check_bed_mesh(&mut self, auto_g29: bool) -> PResult<()> {
        pl("CK_BED_MESH", &format!("Start check_bed_mesh({})...", py_bool(auto_g29)));
        self.pr_ck_g28ed()?;
        let mesh = self.bed_mesh.as_ref().and_then(|b| b.z_mesh.clone());
        self.bed_mesh_set_mesh(None)?;
        pl("CK_BED_MESH", "Start probe_ready()...");
        if let Err(e) = self.pr_probe_ready() {
            pl("WHY ERROR", "FUN:check_bed_mesh probe_ready() ERROR");
            return Err(e);
        }
        self.pt_mut().jump_probe_ready = true;
        let c = self.pt().c.clone();
        let pts = self.rdy_xy()?;
        let mut err_cnt = 0;
        let mut detail = String::new();
        for (i, xy) in pts.iter().enumerate() {
            let mest = match &mesh {
                Some(m) => m.borrow().calc_z(xy[0], xy[1]) + c.noz_ex_com,
                None => 0.,
            };
            let probe = self.pt().rdy_z[i];
            let err = probe - mest;
            if err.abs() > c.check_bed_mesh_max_err {
                err_cnt += 1;
            }
            let l = format!(
                "P{i} = [x={:.2}, y={:.2}, mest_z={mest:.2}, probe_z={probe:.2}, err_z={err:.2}]",
                xy[0], xy[1]
            );
            pl("CK_BED_MESH", &l);
            detail.push_str(&l);
        }
        let cfg_ver = self
            .cfg
            .get("prtouch default", "version")
            .and_then(|v| v.trim().parse::<i64>().ok())
            .unwrap_or(0);
        pl("CK_BED_MESH", &format!("Now Version={PR_VERSION}, Cfg Version={cfg_ver}"));
        if err_cnt == 0 && cfg_ver == PR_VERSION && mesh.is_some() {
            pl("DEBUG", "check_bed_mesh: Pass!!");
            self.bed_mesh_set_mesh(mesh)?;
            return Ok(());
        }
        pl(
            "CK_BED_MESH",
            &format!("check_bed_mesh: Due to the great change of the hot bed or version, it needs to be re-leveled. {detail}"),
        );
        self.run_script("BED_MESH_CALIBRATE")?;
        self.configfile_set("prtouch default", "version", &PR_VERSION.to_string());
        // [inf] the save goes with AUTO_G29 (the bench ran AUTO_G29=0 and saved nothing)
        if auto_g29 {
            self.run_script("CXSAVE_CONFIG")?;
        }
        Ok(())
    }
}

impl Prtouch {
    fn c_pres_swap(&self) -> String {
        self.pres_swap_pin.clone()
    }

    fn c_step_swap(&self) -> String {
        self.step_swap_pin.clone()
    }
}

thread_local! {
    static WANT: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

fn push_step(p: &mut Prtouch, msg: &Msg) {
    p.step_tri_time = msg.int("tri_time") as f64 / 10000.;
    let index = msg.int("index");
    for d in 0..4 {
        p.step_res.push(StepRec {
            tick: msg.int(&format!("tick{d}")) as f64 / 10000.,
            step: msg.int(&format!("step{d}")) as f64,
            index,
        });
    }
}

fn push_pres(p: &mut Prtouch, msg: &Msg) {
    p.pres_tri_time = msg.int("tri_time") as f64 / 10000.;
    p.pres_tri_chs = msg.int("tri_chs");
    p.pres_buf_cnt = msg.int("buf_cnt");
    let index = msg.int("index");
    for k in 0..2 {
        p.pres_res.push(PresRec {
            tick: msg.int(&format!("tick_{k}")) as f64 / 10000.,
            ch: [
                msg.int(&format!("ch0_{k}")) as f64,
                msg.int(&format!("ch1_{k}")) as f64,
                msg.int(&format!("ch2_{k}")) as f64,
                msg.int(&format!("ch3_{k}")) as f64,
            ],
            index,
        });
    }
}

fn std_dev(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.;
    }
    let n = v.len() as f64;
    let m = v.iter().sum::<f64>() / n;
    (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / n).sqrt()
}

/// A float as stock prints an int-valued setting ("20", not "20.0").
fn pf_int(v: f64) -> String {
    if v.fract() == 0. && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        pf(v)
    }
}

// ----------------------------------------------------------------------
// the G-code commands (section 10)

fn cmd_test_prth(_p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    Ok(())
}

fn cmd_read_pres(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let cnt = g.get_int(p, "C", Some(1))?;
    let f = g.get_int(p, "F", Some(0))?;
    if f != 0 {
        p.pr_deal_avgs(cnt, true)?;
    }
    let acq = p.pt().c.tri_acq_ms as f64;
    let data = p.pr_read_pres_simple(cnt, cnt as f64 * acq / 1000. * 1.5)?;
    let ticks: Vec<f64> = data.iter().map(|r| r.tick).collect();
    p.respond_info(&format!("[READ_PRES_TICKS]{}", print_ary(&ticks, 3)), true);
    for ch in 0..4 {
        let v: Vec<f64> = data.iter().map(|r| r.ch[ch]).collect();
        p.respond_info(&format!("[READ_PRES_CH{ch}]{}", print_ary(&v, 0)), true);
    }
    for ch in 0..4 {
        let w: Vec<String> = data.iter().map(|r| (r.ch[ch] as i64).to_string()).collect();
        pl("SHOW_WAVE", &format!("{ch},{},-1", w.join(",")));
    }
    Ok(())
}

impl Printer {
    /// READ_PRES's read: `cnt` readings, no stop command.
    fn pr_read_pres_simple(&mut self, cnt: i64, timeout: f64) -> PResult<Vec<PresRec>> {
        let (oid, acq) = (self.pt().pres_oid, self.pt().c.tri_acq_ms);
        self.pt_mut().read_res.clear();
        self.pr_send(false, &format!("read_pres_prtouch oid={oid} acq_ms={acq} cnt={cnt}"))?;
        WANT.with(|w| w.set(cnt.max(0) as usize));
        self.pr_wait(timeout, |p| p.read_res.len() >= WANT.with(|w| w.get()))?;
        Ok(self.pt().read_res.clone())
    }
}

fn cmd_test_swap(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    // owner's decision: object 4 (stock asks object 0 and works because the board answers anyway)
    let so = p.pt().step_oid;
    let (a, b) = p.pr_swap_test(so)?;
    let msg = if a == 1 && b == 0 {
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

fn cmd_nozzle_clear(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let c = p.pt().c.clone();
    let hot_min = g.get_float(p, "HOT_MIN_TEMP", Some(c.hot_min_temp))?;
    let hot_max = g.get_float(p, "HOT_MAX_TEMP", Some(c.hot_max_temp))?;
    let bed_max = g.get_float(p, "BED_MAX_TEMP", Some(c.bed_max_temp))?;
    p.pr_set_step_par(false);
    let r = p.pr_clear_nozzle(hot_min, hot_max, bed_max);
    p.pr_set_step_par(true);
    r
}

fn cmd_check_bed_mesh(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let a = g.get_int(p, "AUTO_G29", Some(0))?;
    p.pr_check_bed_mesh(a > 0)
}

/// START_STEP_PRTOUCH: the board moves Z by itself; owner's decision: then Z is unhomed
/// (stock left Klipper's position wrong, bug B6).
fn cmd_start_step_prtouch(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let dir = g.get_int(p, "DIR", Some(0))?;
    let dis = g.get_float(p, "DIS", Some(10.))?;
    let spd = g.get_float(p, "SPD", Some(10.))?;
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

fn cmd_prtouch_ready(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pr_set_step_par(false);
    let r = p.pr_probe_ready();
    p.pr_set_step_par(true);
    r
}

/// SAFE_MOVE_Z: owner's decision, a no-op as on stock (its stop commands, enable_steps with
/// STA=1). Stock would start a pressure-armed move with STA=1 and DIS, SPD and RDO all
/// non-zero; that path was never benched and is not done here.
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
    if sta == 1 {
        p.pr_enable_steps()?;
    }
    Ok(())
}

fn cmd_accurate_home_z(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pr_run_g28_z_inner(true).map(|_| ())
}

/// SAFE_DOWN_Z: stock crashes before it moves (bug B1). Owner's decision: do what the
/// command is for. [inf] A guarded MCU move DOWN_DIS mm down at the probing speed with the
/// gauges armed, so it stops on contact, then UP_DIS mm up; Z is then unhomed (it is meant
/// for before G28). safe_z_dead_dis is not used.
fn cmd_safe_down_z(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let down = g.get_float(p, "DOWN_DIS", Some(5.))?;
    let up = g.get_float(p, "UP_DIS", Some(0.))?;
    if down < 0. || up < 0. {
        return Err("SAFE_DOWN_Z: DOWN_DIS and UP_DIS must not be negative".into());
    }
    let c = p.pt().c.clone();
    let spd = p.pt().tri_z_down_spd[0];
    p.pr_enable_steps()?;
    let lease = p.lend_z()?;
    let z = p.pr_pos()[2];
    let t = UseTri {
        spd,
        hftr: c.tri_hftr_cut[0],
        lftr: c.tri_lftr_k1[0],
        min_hold: c.tri_min_hold[0],
        max_hold: c.tri_max_hold[0],
    };
    let mut r = if down > 0. {
        // the step records come when the steps run out or on contact
        p.pt_mut().step_res.clear();
        p.pr_touch(down, t, false, down / spd + 5.).map(|_| ())
    } else {
        Ok(())
    };
    if r.is_ok() && up > 0. {
        let (cnt, us, acc) = p.pr_get_step_cnts(up, c.tri_z_up_spd);
        r = p.pr_lift(cnt, us, acc);
    }
    p.return_z(lease, z)?;
    p.th.limits[2] = (1.0, -1.0);
    r
}

fn cmd_trig_test(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let n = g.get_int(p, "C", Some(1))?;
    let e = p.pt().c.probe_min_3err;
    for _ in 0..n.max(1) {
        p.pr_run_step_prtouch(20., e, 1, 1, true)?;
    }
    Ok(())
}

fn cmd_trig_bed_test(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let file = g.get_int(p, "F", Some(1))?;
    let run_cnt = g.get_int(p, "C", Some(1))?.max(1);
    let speed = g.get_float(p, "S", Some(1.0))?;
    let c = p.pt().c.clone();
    let pos = p.pr_pos();
    p.manual_move([None, None, Some(pos[2] + 1.)], c.rdy_z_spd)?;
    let old = p.pt().tri_z_down_spd.clone();
    p.pt_mut().tri_z_down_spd[0] = speed;
    let r = trig_bed_test_points(p, run_cnt, speed, file != 0);
    p.pt_mut().tri_z_down_spd = old;
    r
}

fn trig_bed_test_points(p: &mut Printer, run_cnt: i64, speed: f64, file: bool) -> PResult<()> {
    let c = p.pt().c.clone();
    let (lo, hi) = p.mesh_limits()?;
    let (xc, yc) = {
        let m = &p.bed_mesh.as_ref().unwrap().bmc.mesh_config;
        (m.x_count.max(2) as usize, m.y_count.max(2) as usize)
    };
    let dx = (hi[0] - lo[0]) / (xc - 1) as f64;
    let dy = (hi[1] - lo[1]) / (yc - 1) as f64;
    if dx < 1. || dy < 1. {
        return Err(
            r#"{"code":"key555", "msg":"cmd_TRIG_BED_TEST bed_mesh: min/max points too close together", "values": []}"#.into(),
        );
    }
    let mut rows = Vec::new();
    for j in 0..yc {
        for i in 0..xc {
            let i = if j % 2 == 1 { xc - 1 - i } else { i };
            let (x, y) = (lo[0] + dx * i as f64, lo[1] + dy * j as f64);
            p.pr_move(&[x, y, c.bed_max_err], c.rdy_xy_spd)?;
            let mut tri = Vec::new();
            for _ in 0..run_cnt {
                p.pr_run_step_prtouch(c.g29_down_min_z, c.probe_min_3err, 1, 1, true)?;
                // [inf] the gauges' mean when several triggered
                let z = &p.pt().last_cal_tri_z;
                if !z.is_empty() {
                    tri.push(z.iter().sum::<f64>() / z.len() as f64);
                }
            }
            let mx = tri.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
            let mn = tri.iter().cloned().fold(f64::INFINITY, f64::min);
            let ptxt = format!("[{}, {}, {}]", pf(x), pf(y), c.bed_max_err_repr);
            p.respond_info(
                &format!(
                    "[WHY DEBUG]speed:{} pos:{ptxt} tri_z:{} Max:{mx:.3} Min:{mn:.3} (Max-Min):{:.3}",
                    pf(speed),
                    py_floats(&tri),
                    mx - mn
                ),
                true,
            );
            rows.push((x, y, tri, mx, mn));
        }
    }
    if file {
        let dir = "/usr/share/klipper/pres_data/";
        let _ = std::fs::create_dir_all(dir);
        let now = local_time();
        let name = format!("{dir}[{}]_Tri_bedmesh_data_{run_cnt}_{}.csv", now.0, pf(speed));
        let mut out = String::from("Time,Speed,Pos_X,Pos_Y,Pos_Z");
        for k in 0..run_cnt {
            out.push_str(&format!(",Tri_Z{k}"));
        }
        out.push_str(",MAX,MIN,(MAX-MIN)\n");
        for (x, y, tri, mx, mn) in rows {
            out.push_str(&format!(
                "[{}],{},{}, {}, {}",
                now.1,
                pf(speed),
                pf(x),
                pf(y),
                pf(c.bed_max_err)
            ));
            for t in tri {
                out.push_str(&format!(",{t:.3}"));
            }
            out.push_str(&format!(",{mx:.3},{mn:.3},{:.3}\n", mx - mn));
        }
        std::fs::write(&name, out).map_err(|e| format!("TRIG_BED_TEST: {name}: {e}"))?;
    }
    Ok(())
}

/// SAVE_CONFIG's backup stamp, "%Y%m%d_%H%M%S".
pub fn local_stamp() -> String {
    local_time().2
}

/// The time as "%Y-%m-%d_%H_%M_%S", "%Y/%m/%d-%H:%M:%S" and "%Y%m%d_%H%M%S" (UTC: the
/// K1's system has no time zone set).
fn local_time() -> (String, String, String) {
    let s = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let (days, rem) = (s.div_euclid(86400), s.rem_euclid(86400));
    let (h, mi, se) = (rem / 3600, rem % 3600 / 60, rem % 60);
    // civil from days (Howard Hinnant's algorithm)
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    (
        format!("{y:04}-{m:02}-{d:02}_{h:02}_{mi:02}_{se:02}"),
        format!("{y:04}/{m:02}/{d:02}-{h:02}:{mi:02}:{se:02}"),
        format!("{y:04}{m:02}{d:02}_{h:02}{mi:02}{se:02}"),
    )
}

fn cmd_self_check_prtouch(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.pr_env_self_check(true)
}
