// TMC2209 drivers over the MCU's bit-banged UART: the register set-up at
// connect and at each motor enable, run and hold currents, the error checks,
// StallGuard homing through the driver's DIAG pin (the virtual endstop), and
// SET_TMC_CURRENT, SET_TMC_FIELD, INIT_TMC, DUMP_TMC.
//
// Follows Klipper's klippy/extras/tmc.py, tmc_uart.py, tmc2130.py (its
// current helper), tmc2208.py and tmc2209.py (Copyright (C) 2018-2021 Kevin
// O'Connor <kevin@koconnor.net>), GPLv3, with Creality's error keys in the
// creality-k1 profile.

use crate::gcode::GCmd;
use crate::klippy::NEVER;
use crate::klog;
use crate::msgs::Queue;
use crate::printer::{PResult, Printer};
use crate::tmc_regs::{self, Fields};
use mkl_jinja::Value;
use mkl_time::{ms, HOST_HZ};

const MAX_CURRENT: f64 = 2.0;
const TMC_FREQUENCY: f64 = 12_000_000.;
const TMC_BAUD_RATE: f64 = 40000.;

/// A UART line on an MCU (MCU_TMC_uart_bitbang), shared by the drivers on its pins.
pub struct TmcUart {
    pub mcu: usize,
    pub rx_pin: String,
    pub tx_pin: String,
    pub pullup: i32,
    pub oid: u8,
    pub queue: Queue,
    pub busy: bool,
}

pub struct TmcDriver {
    /// "stepper_x"
    pub stepper_name: String,
    pub section: String,
    pub uart: usize,
    pub addr: u8,
    pub fields: Fields,
    pub sense_resistor: f64,
    pub req_hold_current: f64,
    pub ifcnt: Option<u32>,
    pub diag_pin: Option<String>,
    /// virtual enable (shared enable line): toff restored on enable
    pub toff: Option<i64>,
    pub en_pwm: bool,
    pub pwmthrs: i64,
    pub checking: bool,
    pub drv_status: Option<u32>,
    pub phase_offset: Option<i64>,
    /// stepper.mcu_to_commanded_position(mcu_phase_offset), as of the last sync
    pub phase_offset_position: Option<f64>,
    pub step_both_edge: bool,
    /// v0.14's TMCVirtualPinHelper._prev_state: the fields a homing move changed, with their
    /// values before it, in the order first changed
    pub homing_prev: Vec<(&'static str, i64)>,
}

#[derive(Default)]
pub struct Tmc {
    pub uarts: Vec<TmcUart>,
    pub drivers: Vec<TmcDriver>,
    /// drivers whose motor was enabled and wait for their register set-up
    pub enable_pending: Vec<usize>,
}

fn calc_current_bits(sense: f64, current: f64, vsense: bool) -> i64 {
    let r = sense + 0.020;
    let vref = if vsense { 0.18 } else { 0.32 };
    let cs = (32. * r * current * 2f64.sqrt() / vref + 0.5) as i64 - 1;
    cs.clamp(0, 31)
}

fn calc_current_from_bits(sense: f64, cs: i64, vsense: bool) -> f64 {
    let r = sense + 0.020;
    let vref = if vsense { 0.18 } else { 0.32 };
    (cs + 1) as f64 * vref / (32. * r * 2f64.sqrt())
}

fn calc_current(sense: f64, run: f64, hold: f64) -> (bool, i64, i64) {
    let mut vsense = true;
    let mut irun = calc_current_bits(sense, run, true);
    if irun == 31 {
        let cur = calc_current_from_bits(sense, irun, true);
        if cur < run {
            let irun2 = calc_current_bits(sense, run, false);
            let cur2 = calc_current_from_bits(sense, irun2, false);
            if (run - cur2).abs() < (run - cur).abs() {
                vsense = false;
                irun = irun2;
            }
        }
    }
    let ihold = calc_current_bits(sense, hold.min(run), vsense);
    (vsense, irun, ihold)
}

impl Printer {
    /// [tmc2209 STEPPER]
    pub fn load_tmc2209(&mut self, sec: &str) -> PResult<()> {
        self.load_tmc_uart_driver(sec, true)
    }

    /// [tmc2208 STEPPER]: Klipper's tmc2208.py, the TMC2209 without StallGuard (no SGTHRS).
    pub fn load_tmc2208(&mut self, sec: &str) -> PResult<()> {
        self.load_tmc_uart_driver(sec, false)
    }

    fn load_tmc_uart_driver(&mut self, sec: &str, is_2209: bool) -> PResult<()> {
        let stepper_name = sec.split_whitespace().skip(1).collect::<Vec<_>>().join(" ");
        if !self.cfg.has_section(&stepper_name) {
            return Err(format!(
                "Could not find config section '[{stepper_name}]' required by tmc driver"
            ));
        }
        // lookup_tmc_uart_bitbang(): one line per (mcu, rx pin)
        let rx = mkl_config::pins::parse_pin(&self.cfg.get_str(sec, "uart_pin")?, false, true)?;
        let tx = match self.cfg.get(sec, "tx_pin").map(|s| s.to_string()) {
            Some(t) => mkl_config::pins::parse_pin(&t, false, false)?,
            None => rx.clone(),
        };
        if rx.chip != tx.chip {
            return Err("TMC uart rx and tx pins must be on the same mcu".into());
        }
        if self.cfg.get(sec, "select_pins").is_some() {
            return Err("TMC select_pins are not supported yet".into());
        }
        let addr = self.cfg.get_i64(sec, "uart_address", Some(0))?;
        if !(0..=3).contains(&addr) {
            return Err(format!("Option 'uart_address' in section '{sec}' must have maximum of 3"));
        }
        let mcu = self.mcu_of(&rx.chip)?;
        let uart = match self.tmc.uarts.iter().position(|u| u.mcu == mcu && u.rx_pin == rx.pin) {
            Some(u) => {
                if self.tmc.uarts[u].tx_pin != tx.pin {
                    return Err("Shared TMC uarts must use the same pins".into());
                }
                u
            }
            None => {
                let oid = self.mcus[mcu].create_oid_pub();
                let queue = self.alloc_queue_pub(mcu);
                self.tmc.uarts.push(TmcUart {
                    mcu,
                    rx_pin: rx.pin.clone(),
                    tx_pin: tx.pin.clone(),
                    pullup: rx.pullup,
                    oid,
                    queue,
                    busy: false,
                });
                let u = self.tmc.uarts.len() - 1;
                self.mcus[mcu].callbacks.push(crate::printer::Cb::TmcUart(u));
                u
            }
        };
        let mut f = Fields::default();
        f.set_field("pdn_disable", 1);
        // tmc2209.py adds SLAVECONF's senddelay; tmc2208.py has none
        if is_2209 {
            f.set_field("senddelay", 2);
        }
        let diag_pin = self.cfg.get(sec, "diag_pin").map(|s| s.to_string());
        // TMCCurrentHelper
        let run = self.cfg.get_f64(sec, "run_current", None)?;
        if run <= 0. || run > MAX_CURRENT {
            return Err(format!(
                "Option 'run_current' in section '{sec}' must be above 0.0 and at most 2.0"
            ));
        }
        let hold = self.cfg.get_f64(sec, "hold_current", Some(MAX_CURRENT))?;
        let sense = self.cfg.get_f64(sec, "sense_resistor", Some(0.110))?;
        let (vsense, irun, ihold) = calc_current(sense, run, hold);
        f.set_field("vsense", vsense as i64);
        f.set_field("ihold", ihold);
        f.set_field("irun", irun);
        // TMCMicrostepHelper
        let ms = match self.cfg.get(sec, "microsteps").map(|s| s.to_string()) {
            Some(m) if self.cfg.get(&stepper_name, "microsteps").is_none() => m,
            _ => self.cfg.get_str(&stepper_name, "microsteps")?,
        };
        let mres = match ms.trim() {
            "256" => 0,
            "128" => 1,
            "64" => 2,
            "32" => 3,
            "16" => 4,
            "8" => 5,
            "4" => 6,
            "2" => 7,
            "1" => 8,
            m => {
                return Err(format!(
                    "Choice '{m}' for option 'microsteps' in section '{stepper_name}' is not a valid choice"
                ))
            }
        };
        f.set_field("mres", mres);
        let intpol = self.cfg.get_bool(sec, "interpolate", Some(true))?.unwrap_or(true);
        f.set_field("intpol", intpol as i64);
        if !self.profile.creality {
            self.tmc_fields_v014(sec, &stepper_name, &ms, mres, is_2209, &mut f)?;
        } else {
            self.tmc_fields_v011(sec, &stepper_name, &ms, mres, is_2209, &mut f)?;
        }
        let en_pwm = f.get_field("en_spreadcycle", None) == 0;
        let pwmthrs = f.get_field("tpwmthrs", None);
        self.tmc_push_driver(sec, &stepper_name, uart, addr, f, sense, hold, diag_pin, en_pwm, pwmthrs)
    }

    /// Klipper v0.11's tmc2208.py / tmc2209.py fields after the current and the microsteps (the
    /// Creality profiles).
    #[allow(clippy::too_many_arguments)]
    fn tmc_fields_v011(
        &mut self,
        sec: &str,
        stepper_name: &str,
        ms: &str,
        mres: i64,
        is_2209: bool,
        f: &mut Fields,
    ) -> PResult<()> {
        let stepper_name = stepper_name.to_string();
        f.set_field("pdn_disable", 1);
        f.set_field("mstep_reg_select", 1);
        f.set_field("multistep_filt", 1);
        // TMCStealthchopHelper
        let velocity = self.cfg.get_f64(sec, "stealthchop_threshold", Some(0.))?;
        let mut en_pwm_mode = false;
        if velocity > 0. {
            let rd = self.cfg.get_f64(&stepper_name, "rotation_distance", None)?;
            let fs = self.cfg.get_i64(&stepper_name, "full_steps_per_rotation", Some(200))?;
            let msteps: f64 = ms.trim().parse().unwrap_or(16.);
            let step_dist = rd / (fs as f64 * msteps);
            let step_dist_256 = step_dist / (1 << mres) as f64;
            let threshold = (TMC_FREQUENCY * step_dist_256 / velocity + 0.5) as i64;
            f.set_field("tpwmthrs", threshold.clamp(0, 0xfffff));
            en_pwm_mode = true;
        }
        f.set_field("en_spreadcycle", (!en_pwm_mode) as i64);
        // the TMC2209's defaults, each overridable as driver_NAME
        for (field, def) in [
            ("toff", 3),
            ("hstrt", 5),
            ("hend", 0),
            ("tbl", 2),
            ("iholddelay", 8),
            ("tpowerdown", 20),
            ("pwm_ofs", 36),
            ("pwm_grad", 14),
            ("pwm_freq", 1),
            ("pwm_autoscale", 1),
            ("pwm_autograd", 1),
            ("pwm_reg", 8),
            ("pwm_lim", 12),
            ("sgthrs", 0),
        ] {
            if field == "sgthrs" && !is_2209 {
                continue;
            }
            let opt = format!("driver_{field}");
            let maxval = Fields::max_value(field) as i64;
            let v = if maxval == 1 {
                self.cfg.get_bool(sec, &opt, Some(def != 0))?.unwrap_or(def != 0) as i64
            } else {
                let v = self.cfg.get_i64(sec, &opt, Some(def))?;
                if v < 0 || v > maxval {
                    return Err(format!("Option '{opt}' in section '{sec}' must have maximum of {maxval}"));
                }
                v
            };
            f.set_field(field, v);
        }
        Ok(())
    }

    /// Klipper v0.14's tmc2208.py / tmc2209.py fields after the current and the microsteps (the
    /// mainline profile), in v0.14's order (the order the registers are written in): the
    /// stealthChop threshold given at all (0 included) means stealthChop, TPWMTHRS 0xfffff
    /// otherwise; TCOOLTHRS from coolstep_threshold; COOLCONF and freewheel among the
    /// configurable fields; TPOWERDOWN after PWMCONF.
    #[allow(clippy::too_many_arguments)]
    fn tmc_fields_v014(
        &mut self,
        sec: &str,
        stepper_name: &str,
        ms: &str,
        mres: i64,
        is_2209: bool,
        f: &mut Fields,
    ) -> PResult<()> {
        let tstep = |p: &Printer, velocity: f64| -> PResult<i64> {
            if velocity <= 0. {
                return Ok(0xfffff);
            }
            let rd = p.cfg.get_f64(stepper_name, "rotation_distance", None)?;
            let fs = p.cfg.get_i64(stepper_name, "full_steps_per_rotation", Some(200))?;
            let msteps: f64 = ms.trim().parse().unwrap_or(16.);
            let step_dist_256 = rd / (fs as f64 * msteps) / (1 << mres) as f64;
            Ok(((TMC_FREQUENCY * step_dist_256 / velocity + 0.5) as i64).clamp(0, 0xfffff))
        };
        f.set_field("mstep_reg_select", 1);
        // TMCStealthchopHelper
        let velocity = crate::bed_mesh::cfg_float_opt(&self.cfg, sec, "stealthchop_threshold", Some(0.))?;
        let tpwmthrs = match velocity {
            Some(v) => tstep(self, v)?,
            None => 0xfffff,
        };
        f.set_field("tpwmthrs", tpwmthrs);
        f.set_field("en_spreadcycle", velocity.is_none() as i64);
        if is_2209 {
            // TMCVcoolthrsHelper
            let tcoolthrs = match crate::bed_mesh::cfg_float_opt(&self.cfg, sec, "coolstep_threshold", Some(0.))? {
                Some(v) => tstep(self, v)?,
                None => 0,
            };
            f.set_field("tcoolthrs", tcoolthrs);
        }
        let mut fields: Vec<(&str, i64)> = vec![("multistep_filt", 1), ("toff", 3), ("hstrt", 5), ("hend", 0), ("tbl", 2)];
        if is_2209 {
            fields.extend([("semin", 0), ("seup", 0), ("semax", 0), ("sedn", 0), ("seimin", 0)]);
        }
        fields.extend([
            ("iholddelay", 8),
            ("pwm_ofs", 36),
            ("pwm_grad", 14),
            ("pwm_freq", 1),
            ("pwm_autoscale", 1),
            ("pwm_autograd", 1),
            ("freewheel", 0),
            ("pwm_reg", 8),
            ("pwm_lim", 12),
            ("tpowerdown", 20),
        ]);
        if is_2209 {
            fields.push(("sgthrs", 0));
        }
        for (field, def) in fields {
            self.tmc_config_field(sec, f, field, def)?;
        }
        Ok(())
    }

    /// set_config_field(): driver_NAME from the config, or the default.
    fn tmc_config_field(&self, sec: &str, f: &mut Fields, field: &str, def: i64) -> PResult<()> {
        let opt = format!("driver_{field}");
        let maxval = Fields::max_value(field) as i64;
        let v = if maxval == 1 {
            self.cfg.get_bool(sec, &opt, Some(def != 0))?.unwrap_or(def != 0) as i64
        } else {
            let v = self.cfg.get_i64(sec, &opt, Some(def))?;
            if v < 0 || v > maxval {
                return Err(format!("Option '{opt}' in section '{sec}' must have maximum of {maxval}"));
            }
            v
        };
        f.set_field(field, v);
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn tmc_push_driver(
        &mut self,
        sec: &str,
        stepper_name: &str,
        uart: usize,
        addr: i64,
        f: Fields,
        sense: f64,
        hold: f64,
        diag_pin: Option<String>,
        en_pwm: bool,
        pwmthrs: i64,
    ) -> PResult<()> {
        let stepper_name = stepper_name.to_string();
        let idx = self.tmc.drivers.len();
        self.tmc.drivers.push(TmcDriver {
            stepper_name: stepper_name.clone(),
            section: sec.to_string(),
            uart,
            addr: addr as u8,
            fields: f,
            sense_resistor: sense,
            req_hold_current: hold,
            ifcnt: None,
            diag_pin,
            toff: None,
            en_pwm,
            pwmthrs,
            checking: false,
            drv_status: None,
            phase_offset: None,
            phase_offset_position: None,
            homing_prev: Vec::new(),
            step_both_edge: false,
        });
        let short = sec.split_whitespace().last().unwrap_or("").to_string();
        let reg = |p: &mut Printer, c: &str, h: crate::gcode::Handler, help: &str| {
            p.register_mux_command(c, "STEPPER", Some(&short), h, idx, Some(help))
        };
        reg(
            self,
            "SET_TMC_FIELD",
            cmd_set_tmc_field,
            "Set a register field of a TMC driver",
        )?;
        reg(self, "INIT_TMC", cmd_init_tmc, "Initialize TMC stepper driver registers")?;
        reg(
            self,
            "SET_TMC_CURRENT",
            cmd_set_tmc_current,
            "Set the current of a TMC driver",
        )?;
        reg(
            self,
            "DUMP_TMC",
            cmd_dump_tmc,
            "Read and display TMC stepper driver registers",
        )?;
        Ok(())
    }

    /// The driver whose virtual pin chip is `chip` ("tmc2209_stepper_x").
    pub fn tmc_by_chip(&self, chip: &str) -> Option<usize> {
        self.tmc.drivers.iter().position(|d| {
            let parts: Vec<&str> = d.section.split_whitespace().collect();
            format!("{}_{}", parts[0], parts.last().unwrap_or(&"")) == chip
        })
    }

    pub fn tmc_for_stepper(&self, stepper: &str) -> Option<usize> {
        self.tmc.drivers.iter().position(|d| d.stepper_name == stepper)
    }

    /// MCU_TMC_uart_bitbang.build_config()
    pub fn tmc_uart_config(&mut self, u: usize) -> PResult<()> {
        let mcu = self.tmc.uarts[u].mcu;
        let bit_ticks = self.mcus[mcu].seconds_to_clock(1. / TMC_BAUD_RATE);
        let rx = self.mcus[mcu].resolve_pin(&self.tmc.uarts[u].rx_pin)?;
        let tx = self.mcus[mcu].resolve_pin(&self.tmc.uarts[u].tx_pin)?;
        let (oid, pu) = (self.tmc.uarts[u].oid, self.tmc.uarts[u].pullup);
        self.mcus[mcu].config_cmds.push(format!(
            "config_tmcuart oid={oid} rx_pin={rx} pull_up={pu} tx_pin={tx} bit_time={bit_ticks}"
        ));
        Ok(())
    }

    // ---- the UART

    fn tmcuart_send(&mut self, u: usize, write: &[u8], read: usize, min_clock: u64) -> PResult<Vec<u8>> {
        let (mcu, oid, q) = (self.tmc.uarts[u].mcu, self.tmc.uarts[u].oid, self.tmc.uarts[u].queue);
        let hex: String = write.iter().map(|b| format!("{b:02x}")).collect();
        self.tmc.uarts[u].busy = true;
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("tmcuart_send oid={oid} write={hex} read={read}"))
            .map_err(|e| e.to_string())?;
        let r = self.query(mcu, data, "tmcuart_response", Some(oid as i64), q, min_clock, 0);
        self.tmc.uarts[u].busy = false;
        Ok(r?.bytes("read").to_vec())
    }

    /// stepper:sync_mcu_position's handler (TMCCommandHelper._handle_sync_mcu_pos): the driver's
    /// microstep counter against the stepper's position on its board gives the phase offset.
    pub fn tmc_sync_mcu_pos(&mut self, s: usize) -> PResult<()> {
        let name = self.steppers[s].name.clone();
        let Some(d) = self.tmc.drivers.iter().position(|x| x.stepper_name == name) else {
            return Ok(());
        };
        let reg = match self.tmc_reg_read(d, "MSCNT") {
            Ok(v) => v,
            Err(e) => {
                crate::klog!("Unable to obtain tmc {name} phase");
                self.tmc.drivers[d].phase_offset = None;
                self.tmc.drivers[d].phase_offset_position = None;
                if self.motors_on.contains(&s) {
                    return Err(e);
                }
                return Ok(());
            }
        };
        let mut driver_phase = self.tmc.drivers[d].fields.get_field("mscnt", Some(reg));
        if !self.steppers[s].invert_dir {
            driver_phase = 1023 - driver_phase;
        }
        let phases = (256 >> self.tmc.drivers[d].fields.get_field("mres", None)) * 4;
        let phase = ((driver_phase as f64) / 1024. * phases as f64 + 0.5) as i64 % phases;
        let st = self.stepper_state(s, 0);
        let moff = (phase - st.mcu_pos).rem_euclid(phases);
        if let Some(old) = self.tmc.drivers[d].phase_offset {
            if old != moff {
                crate::klog!("Stepper {name} phase change (was {old} now {moff})");
            }
        }
        let pos = crate::toolhead::pos_mm(st.commanded_pos) + (moff - st.mcu_pos) as f64 * self.steppers[s].step_dist();
        self.tmc.drivers[d].phase_offset = Some(moff);
        self.tmc.drivers[d].phase_offset_position = Some(pos);
        Ok(())
    }

    pub(crate) fn tmc_reg_read(&mut self, d: usize, reg: &str) -> PResult<u32> {
        let addr = tmc_regs::reg_addr(reg).ok_or_else(|| format!("unknown TMC register {reg}"))?;
        let (u, a) = (self.tmc.drivers[d].uart, self.tmc.drivers[d].addr);
        for _ in 0..5 {
            let msg = tmc_regs::encode_read(0xf5, a, addr);
            let r = self.tmcuart_send(u, &msg, 10, 0)?;
            if let Some(v) = tmc_regs::decode_read(addr, &r) {
                return Ok(v);
            }
        }
        let name = self.tmc.drivers[d].stepper_name.clone();
        Err(format!("Unable to read tmc uart '{name}' register {reg}"))
    }

    fn tmc_reg_write(&mut self, d: usize, reg: &str, val: u32, print_time: Option<u64>) -> PResult<()> {
        let addr = tmc_regs::reg_addr(reg).ok_or_else(|| format!("unknown TMC register {reg}"))?;
        let (u, a) = (self.tmc.drivers[d].uart, self.tmc.drivers[d].addr);
        let mcu = self.tmc.uarts[u].mcu;
        let min_clock = print_time.map(|pt| self.print_time_to_clock(mcu, pt)).unwrap_or(0);
        let msg = tmc_regs::encode_write(0xf5, a, addr | 0x80, val);
        self.tmcuart_send(u, &msg, 0, min_clock)?;
        Ok(())
    }

    /// MCU_TMC_uart.set_register(): written, then checked through the interface counter.
    pub fn tmc_set_register(&mut self, d: usize, reg: &str, val: u32, print_time: Option<u64>) -> PResult<()> {
        for _ in 0..5 {
            let ifcnt = match self.tmc.drivers[d].ifcnt {
                Some(c) => c,
                None => {
                    let c = self.tmc_reg_read(d, "IFCNT")?;
                    self.tmc.drivers[d].ifcnt = Some(c);
                    c
                }
            };
            self.tmc_reg_write(d, reg, val, print_time)?;
            let now_cnt = self.tmc_reg_read(d, "IFCNT")?;
            self.tmc.drivers[d].ifcnt = Some(now_cnt);
            if now_cnt == (ifcnt + 1) & 0xff {
                return Ok(());
            }
        }
        let name = self.tmc.drivers[d].stepper_name.clone();
        Err(self.cx_raw(
            format!(r#"{{"code":"key570", "msg":"Unable to write tmc uart '{name}' register {reg}"}}"#),
            format!("Unable to write tmc uart '{name}' register {reg}"),
        ))
    }

    fn tmc_init_registers(&mut self, d: usize, print_time: Option<u64>) -> PResult<()> {
        let regs = self.tmc.drivers[d].fields.registers.clone();
        for (r, v) in regs {
            self.tmc_set_register(d, &r, v, print_time)?;
        }
        Ok(())
    }

    // ---- identify and connect

    /// _handle_mcu_identify(): the stepper steps on both edges where the board can.
    pub fn tmc_identify(&mut self) {
        for d in 0..self.tmc.drivers.len() {
            let name = self.tmc.drivers[d].stepper_name.clone();
            let Some(s) = self.steppers.iter().position(|s| s.name == name) else {
                continue;
            };
            let mcu = self.steppers[s].mcu;
            let constant = |k: &str| self.mcus[mcu].dict.constant_f64(k).unwrap_or(0.) != 0.;
            let sbe = constant("STEPPER_BOTH_EDGE");
            if !self.profile.creality {
                // Klipper v0.14's MCU_stepper._build_config(): the newer firmware's
                // STEPPER_STEP_BOTH_EDGE keeps the pulse duration, the older STEPPER_BOTH_EDGE sets
                // it to 0, an optimised unstep is preferred to both edges
                let (ssbe, sou) = (constant("STEPPER_STEP_BOTH_EDGE"), constant("STEPPER_OPTIMIZED_UNSTEP"));
                let pulse = *self.steppers[s].step_pulse_duration.get_or_insert(0.000000100);
                let want = !(pulse > 0.000000500 || (sbe && pulse > 0.000000150) || (!sbe && !ssbe) || sou);
                if want {
                    self.steppers[s].step_both_edge = true;
                    self.tmc.drivers[d].step_both_edge = true;
                    if sbe {
                        self.steppers[s].step_pulse_duration = Some(0.);
                    }
                }
                continue;
            }
            if self.steppers[s].step_pulse_duration.is_none() {
                self.steppers[s].step_pulse_duration = Some(0.000000100);
            }
            if sbe && !self.steppers[s].invert_step {
                self.steppers[s].step_both_edge = true;
                self.steppers[s].step_pulse_duration = Some(0.);
                self.tmc.drivers[d].step_both_edge = true;
            }
        }
    }

    /// _handle_connect(): dedge, the virtual enable on a shared enable line, the registers.
    pub fn tmc_connect(&mut self) {
        for d in 0..self.tmc.drivers.len() {
            if self.tmc.drivers[d].step_both_edge {
                self.tmc.drivers[d].fields.set_field("dedge", 1);
            }
            let name = self.tmc.drivers[d].stepper_name.clone();
            if !self.stepper_has_dedicated_enable(&name) {
                let toff = self.tmc.drivers[d].fields.get_field("toff", None);
                self.tmc.drivers[d].toff = Some(toff);
                self.tmc.drivers[d].fields.set_field("toff", 0);
                klog!("Enabling TMC virtual enable for '{name}'");
            }
            if let Err(e) = self.tmc_init_registers(d, None) {
                klog!("TMC {name} failed to init: {e}");
            }
        }
    }

    /// A motor went on or off (stepper_enable's state callback).
    pub fn tmc_stepper_enable(&mut self, stepper: usize, on: bool, print_time: u64) {
        let name = self.steppers[stepper].name.clone();
        let Some(d) = self.tmc_for_stepper(&name) else { return };
        if on {
            if !self.tmc.enable_pending.contains(&d) {
                self.tmc.enable_pending.push(d);
            }
        } else {
            let r = (|| -> PResult<()> {
                if self.tmc.drivers[d].toff.is_some() {
                    let val = self.tmc.drivers[d].fields.set_field("toff", 0);
                    self.tmc_set_register(d, "CHOPCONF", val, Some(print_time))?;
                }
                self.tmc.drivers[d].checking = false;
                Ok(())
            })();
            if let Err(e) = r {
                self.invoke_shutdown(&e);
            }
        }
    }

    /// _do_enable() of the drivers whose motor went on (run from the main loop). Klippy runs
    /// one greenlet per driver, and the TMC UART lines of a board share one mutex, held for
    /// each register access: drivers enabled together take turns, one register each.
    pub fn tmc_run_enables(&mut self) {
        enum Op {
            Set(String, u32),
            Check(&'static str, bool),
        }
        let mut jobs: Vec<(usize, std::collections::VecDeque<Op>)> = Vec::new();
        // a driver enabled while others wait for the mutex queues behind them
        let take_pending = |p: &mut Printer, jobs: &mut Vec<(usize, std::collections::VecDeque<Op>)>| {
            while let Some(d) = p.tmc.enable_pending.pop() {
                if jobs.iter().any(|(x, _)| *x == d) {
                    continue;
                }
                if let Some(t) = p.tmc.drivers[d].toff {
                    p.tmc.drivers[d].fields.set_field("toff", t);
                }
                let mut ops: std::collections::VecDeque<Op> = p.tmc.drivers[d]
                    .fields
                    .registers
                    .clone()
                    .into_iter()
                    .map(|(r, v)| Op::Set(r, v))
                    .collect();
                ops.push_back(Op::Check("DRV_STATUS", false));
                ops.push_back(Op::Check("GSTAT", true));
                jobs.push((d, ops));
            }
        };
        take_pending(self, &mut jobs);
        while !jobs.is_empty() {
            let mut i = 0;
            while i < jobs.len() {
                let d = jobs[i].0;
                let op = jobs[i].1.pop_front();
                let r = match op {
                    Some(Op::Set(reg, v)) => self.tmc_set_register(d, &reg, v, None),
                    Some(Op::Check(reg, clear)) => self.tmc_check_reg(d, reg, clear).map(|_| ()),
                    None => Ok(()),
                };
                if let Err(e) = r {
                    self.invoke_shutdown(&e);
                    jobs.remove(i);
                    continue;
                }
                if jobs[i].1.is_empty() {
                    self.tmc.drivers[d].checking = true;
                    jobs.remove(i);
                } else {
                    i += 1;
                }
                take_pending(self, &mut jobs);
            }
        }
    }

    // ---- TMCErrorCheck

    fn tmc_check_reg(&mut self, d: usize, reg: &str, try_clear: bool) -> PResult<u32> {
        let err_fields = ["ot", "s2ga", "s2gb", "s2vsa", "s2vsb"];
        let warn_fields = ["otpw", "t120", "t143", "t150", "t157"];
        let (mask, err_mask) = if reg == "DRV_STATUS" {
            let m = |names: &[&str]| -> u32 {
                names
                    .iter()
                    .filter_map(|n| {
                        tmc_regs::FIELDS
                            .iter()
                            .find(|(r, f, _)| *r == "DRV_STATUS" && f == n)
                            .map(|(_, _, m)| *m)
                    })
                    .fold(0, |a, b| a | b)
            };
            (m(&err_fields) | m(&warn_fields), m(&err_fields))
        } else {
            (0xffff_ffff, 0x2)
        };
        let mut cleared = 0;
        let mut count = 0;
        let mut try_clear = try_clear;
        loop {
            let val = match self.tmc_reg_read(d, reg) {
                Ok(v) => v,
                Err(e) => {
                    count += 1;
                    if count < 3 {
                        self.pause(ms(50));
                        continue;
                    }
                    return Err(e);
                }
            };
            if reg == "DRV_STATUS" {
                let last = self.tmc.drivers[d].drv_status.unwrap_or(0);
                if val & mask != last & mask {
                    let name = self.tmc.drivers[d].stepper_name.clone();
                    klog!("TMC '{name}' reports {}", self.tmc.drivers[d].fields.pretty_format(reg, val));
                }
                self.tmc.drivers[d].drv_status = Some(val);
            }
            if val & err_mask == 0 {
                return Ok(cleared);
            }
            count += 1;
            if count >= 3 {
                let name = self.tmc.drivers[d].stepper_name.clone();
                let fmt = self.tmc.drivers[d].fields.pretty_format(reg, val);
                let key = match name.as_str() {
                    "stepper_x" => "key566",
                    "stepper_y" => "key567",
                    "stepper_z" => "key568",
                    "extruder" => "key569",
                    _ => "key505",
                };
                return Err(self.cx_raw(
                    format!(r#"{{"code":"{key}","msg":"TMC '{name}' reports error: {fmt}"}}"#),
                    format!("TMC '{name}' reports error: {fmt}"),
                ));
            }
            if try_clear && val & err_mask != 0 {
                try_clear = false;
                cleared |= val & err_mask;
                self.tmc_set_register(d, reg, val & err_mask, None)?;
            }
        }
    }

    /// The once-a-second check of every running driver.
    pub fn tmc_check_timer(p: &mut Printer, _arg: usize, t: u64) -> u64 {
        if p.kx.mutex_held > 0 && !p.tmc.enable_pending.is_empty() {
            return t + HOST_HZ;
        }
        for d in 0..p.tmc.drivers.len() {
            if !p.tmc.drivers[d].checking {
                continue;
            }
            let u = p.tmc.drivers[d].uart;
            if p.tmc.uarts[u].busy {
                continue;
            }
            p.tmc.uarts[u].busy = true;
            let r = p
                .tmc_check_reg(d, "DRV_STATUS", false)
                .and_then(|_| p.tmc_check_reg(d, "GSTAT", false));
            p.tmc.uarts[u].busy = false;
            if let Err(e) = r {
                p.invoke_shutdown(&e);
                return NEVER;
            }
        }
        t + HOST_HZ
    }

    // ---- the virtual endstop (StallGuard on the DIAG pin)

    /// handle_homing_move_begin / _end: StallGuard needs spreadCycle off and TCOOLTHRS set.
    /// Klipper v0.14's on the mainline profile, v0.11's on the Creality profiles.
    pub fn tmc_homing(&mut self, d: usize, begin: bool) -> PResult<()> {
        if !self.profile.creality {
            return self.tmc_homing_v014(d, begin);
        }
        let (tp, sc, tc) = if begin {
            (0, 0, 0xfffff)
        } else {
            let x = &self.tmc.drivers[d];
            (x.pwmthrs, (!x.en_pwm) as i64, 0)
        };
        let tp_val = self.tmc.drivers[d].fields.set_field("tpwmthrs", tp);
        self.tmc_set_register(d, "TPWMTHRS", tp_val, None)?;
        let val = self.tmc.drivers[d].fields.set_field("en_spreadcycle", sc);
        self.tmc_set_register(d, "GCONF", val, None)?;
        let tc_val = self.tmc.drivers[d].fields.set_field("tcoolthrs", tc);
        self.tmc_set_register(d, "TCOOLTHRS", tc_val, None)
    }

    /// Klipper v0.14's TMCVirtualPinHelper: at the start the fields StallGuard needs are set
    /// (spreadCycle off with no StealthChop threshold on a TMC2209, TCOOLTHRS only where it is
    /// 0), each changed register written once in the order first changed; at the end every
    /// changed field is put back to its value before, the same way.
    fn tmc_homing_v014(&mut self, d: usize, begin: bool) -> PResult<()> {
        let mut dirty: Vec<(&'static str, u32)> = Vec::new();
        let mut set = |x: &mut TmcDriver, field: &'static str, value: i64| {
            let old = x.fields.get_field(field, None);
            match x.homing_prev.iter_mut().find(|(f, _)| *f == field) {
                Some(slot) => slot.1 = old,
                None => x.homing_prev.push((field, old)),
            }
            let Some(reg) = tmc_regs::lookup_register(field) else { return };
            let val = x.fields.set_field(field, value);
            match dirty.iter_mut().find(|(r, _)| *r == reg) {
                Some(slot) => slot.1 = val,
                None => dirty.push((reg, val)),
            }
        };
        let x = &mut self.tmc.drivers[d];
        if begin {
            // (no en_pwm_mode on these drivers: "stealthchop" must be enabled for StallGuard4)
            set(x, "tpwmthrs", 0);
            set(x, "en_spreadcycle", 0);
            if x.fields.get_field("tcoolthrs", None) == 0 {
                set(x, "tcoolthrs", 0xfffff);
            }
            if tmc_regs::lookup_register("thigh").is_some() {
                set(x, "thigh", 0);
            }
        } else {
            let prev = x.homing_prev.clone();
            for (field, val) in prev {
                set(x, field, val);
            }
            x.homing_prev.clear();
        }
        for (reg, val) in dirty {
            self.tmc_set_register(d, reg, val, None)?;
        }
        Ok(())
    }

    pub fn tmc_status(&self, name: &str) -> Option<Value> {
        let d = self.tmc.drivers.iter().position(|d| d.section == name)?;
        let x = &self.tmc.drivers[d];
        let f = &x.fields;
        let vsense = f.get_field("vsense", None) != 0;
        let run = calc_current_from_bits(x.sense_resistor, f.get_field("irun", None), vsense);
        let hold = calc_current_from_bits(x.sense_resistor, f.get_field("ihold", None), vsense);
        let drv = match (x.checking, x.drv_status) {
            (true, Some(v)) => {
                let items: Vec<(&str, Value)> = tmc_regs::FIELDS
                    .iter()
                    .filter(|(r, _, _)| *r == "DRV_STATUS")
                    .filter_map(|(_, n, _)| {
                        let fv = f.get_field(n, Some(v));
                        (fv != 0).then_some((*n, Value::Int(fv)))
                    })
                    .collect();
                Value::dict(items)
            }
            _ => Value::None,
        };
        Some(Value::dict(vec![
            ("mcu_phase_offset", x.phase_offset.map(Value::Int).unwrap_or(Value::None)),
            (
                "phase_offset_position",
                x.phase_offset_position.map(Value::Float).unwrap_or(Value::None),
            ),
            ("run_current", Value::Float(run)),
            ("hold_current", Value::Float(hold)),
            ("drv_status", drv),
        ]))
    }
}

fn cmd_set_tmc_field(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let d = g.arg;
    let field = g.get(p, "FIELD", None)?.to_lowercase();
    let Some(reg) = tmc_regs::lookup_register(&field) else {
        return Err(format!("Unknown field name '{field}'"));
    };
    let value = g.get_int(p, "VALUE", None)?;
    let val = p.tmc.drivers[d].fields.set_field(&field, value);
    let pt = p.get_last_move_time();
    p.tmc_set_register(d, reg, val, Some(pt))
}

fn cmd_init_tmc(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let pt = p.get_last_move_time();
    p.tmc_init_registers(g.arg, Some(pt))
}

fn cmd_set_tmc_current(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let d = g.arg;
    let sense = p.tmc.drivers[d].sense_resistor;
    let cur = |p: &Printer| {
        let f = &p.tmc.drivers[d].fields;
        let vs = f.get_field("vsense", None) != 0;
        (
            calc_current_from_bits(sense, f.get_field("irun", None), vs),
            calc_current_from_bits(sense, f.get_field("ihold", None), vs),
        )
    };
    let (prev_cur, _) = cur(p);
    let run = g.get_opt_float(p, "CURRENT")?;
    let hold = g.get_opt_float(p, "HOLDCURRENT")?;
    if run.is_some() || hold.is_some() {
        let run = run.unwrap_or(prev_cur);
        let hold = hold.unwrap_or(p.tmc.drivers[d].req_hold_current);
        #[allow(clippy::manual_range_contains)] // as tmc.py: a NaN passes
        if run < 0. || run > MAX_CURRENT || hold <= 0. || hold > MAX_CURRENT {
            return Err(format!("Error on '{}': current out of range", g.commandline));
        }
        let pt = p.get_last_move_time();
        p.tmc.drivers[d].req_hold_current = hold;
        let (vsense, irun, ihold) = calc_current(sense, run, hold);
        if vsense as i64 != p.tmc.drivers[d].fields.get_field("vsense", None) {
            let val = p.tmc.drivers[d].fields.set_field("vsense", vsense as i64);
            p.tmc_set_register(d, "CHOPCONF", val, Some(pt))?;
        }
        p.tmc.drivers[d].fields.set_field("ihold", ihold);
        let val = p.tmc.drivers[d].fields.set_field("irun", irun);
        p.tmc_set_register(d, "IHOLD_IRUN", val, Some(pt))?;
    }
    let (r, h) = cur(p);
    p.respond_info(&format!("Run Current: {r:.2}A Hold Current: {h:.2}A"), true);
    Ok(())
}

fn cmd_dump_tmc(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let d = g.arg;
    let _ = p.get_last_move_time();
    p.respond_info("========== Write-only registers ==========", true);
    let regs = p.tmc.drivers[d].fields.registers.clone();
    for (r, v) in &regs {
        if !tmc_regs::READ_REGISTERS.contains(&r.as_str()) {
            let s = p.tmc.drivers[d].fields.pretty_format(r, *v);
            p.respond_info(&s, true);
        }
    }
    p.respond_info("========== Queried registers ==========", true);
    for r in tmc_regs::READ_REGISTERS {
        let v = p.tmc_reg_read(d, r)?;
        let s = p.tmc.drivers[d].fields.pretty_format(r, v);
        p.respond_info(&s, true);
    }
    Ok(())
}

impl Printer {
    /// stepper_enable: an enable pin shared with another stepper is not dedicated.
    pub fn stepper_has_dedicated_enable(&self, name: &str) -> bool {
        let Some(s) = self.steppers.iter().find(|s| s.name == name) else {
            return true;
        };
        match s.enable {
            Some(e) => self.steppers.iter().filter(|x| x.enable == Some(e)).count() == 1,
            None => false,
        }
    }
}
