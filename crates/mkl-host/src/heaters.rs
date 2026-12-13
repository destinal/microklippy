// Heaters: the control loop on each temperature reading (PID or bang-bang),
// the heater's PWM sent ahead of time, the check that a heater heats, and
// M104/M109/M140/M190.
//
// Follows Klipper's klippy/extras/heaters.py and verify_heater.py
// (Copyright (C) 2016-2024 Kevin O'Connor <kevin@koconnor.net>), GPLv3.

use crate::clock::now;
use crate::printer::{PResult, Printer};
use mkl_config::Config;
use mkl_time::{ms, HOST_HZ};

/// The longest a heater's PWM value stands without a refresh: Klipper v0.11's (the Creality profiles)
/// and v0.14's.
pub const MAX_HEAT_TIME: f64 = 5.0;
pub const MAX_HEAT_TIME_V014: f64 = 3.0;
const AMBIENT_TEMP: f64 = 25.;
const PID_PARAM_BASE: f64 = 255.;
const PID_SETTLE_DELTA: f64 = 1.;
const PID_SETTLE_SLOPE: f64 = 0.1;
// Creality's heaters.py widens the settle limits
const CX_PID_SETTLE_DELTA: f64 = 2.;
const CX_PID_SETTLE_SLOPE: f64 = 0.5;
/// adc_temperature's report time: the delay a heater's PWM is sent with
const REPORT_TIME: f64 = 0.300;

pub enum Control {
    BangBang {
        max_delta: f64,
        heating: bool,
    },
    /// Creality's watermark control: for 20-120 C targets bands that follow the target, and a
    /// power factor that backs off after overshoot (Creality's heaters.py ControlBangBang).
    CxWatermark {
        max_delta: f64,
        heating: bool,
        long_temp: bool,
        old_temp: f64,
        cnt_temp: i64,
        prev_temp: f64,
        temp_coff: f64,
        diff_a: f64,
        diff_b: f64,
    },
    Pid {
        kp: f64,
        ki: f64,
        kd: f64,
        min_deriv_time: f64,
        temp_integ_max: f64,
        prev_temp: f64,
        prev_temp_time: f64,
        prev_temp_deriv: f64,
        prev_temp_integ: f64,
    },
    /// PID_CALIBRATE's ControlAutoTune, in place of the heater's own control while it runs
    AutoTune(Box<crate::pid_calibrate::AutoTune>),
}

/// verify_heater's state.
pub struct Verify {
    hysteresis: f64,
    max_error: f64,
    heating_gain: f64,
    check_gain_time: f64,
    approaching_target: bool,
    starting_approach: bool,
    last_target: f64,
    goal_temp: f64,
    goal_systime: f64,
    error: f64,
    next_check: f64,
}

pub struct HeaterCtl {
    pub control: Control,
    pub max_power: f64,
    pub smooth_time: f64,
    pub min_extrude_temp: f64,
    pub can_extrude: bool,
    pub smoothed_temp: f64,
    pub last_temp_time: f64,
    pub next_pwm_time: f64,
    pub last_pwm_value: f64,
    verify: Verify,
    pub creality: bool,
}

impl HeaterCtl {
    pub fn from_config(cfg: &mut Config, sec: &str, min_temp: f64, max_temp: f64, creality: bool) -> PResult<Self> {
        // (a default is not checked against the limits, as Klipper's config does it)
        let given = cfg.get(sec, "min_extrude_temp").is_some();
        let min_extrude_temp = cfg.get_f64(sec, "min_extrude_temp", Some(170.))?;
        if given && (min_extrude_temp < min_temp || min_extrude_temp > max_temp) {
            return Err(format!("min_extrude_temp in [{sec}] must be between min_temp and max_temp"));
        }
        let max_power = cfg.get_f64(sec, "max_power", Some(1.))?;
        let smooth_time = cfg.get_f64(sec, "smooth_time", Some(1.))?;
        let control = match cfg.get_str(sec, "control")?.as_str() {
            "watermark" if creality => Control::CxWatermark {
                max_delta: cfg.get_f64(sec, "max_delta", Some(2.0))?,
                heating: false,
                long_temp: false,
                old_temp: 0.,
                cnt_temp: 0,
                prev_temp: AMBIENT_TEMP,
                temp_coff: 1.,
                diff_a: 0.,
                diff_b: 0.,
            },
            "watermark" => Control::BangBang {
                max_delta: cfg.get_f64(sec, "max_delta", Some(2.0))?,
                heating: false,
            },
            "pid" => {
                let kp = cfg.get_f64(sec, "pid_kp", None)? / PID_PARAM_BASE;
                let ki = cfg.get_f64(sec, "pid_ki", None)? / PID_PARAM_BASE;
                let kd = cfg.get_f64(sec, "pid_kd", None)? / PID_PARAM_BASE;
                Control::Pid {
                    kp,
                    ki,
                    kd,
                    min_deriv_time: smooth_time,
                    temp_integ_max: if ki != 0. { max_power / ki } else { 0. },
                    prev_temp: AMBIENT_TEMP,
                    prev_temp_time: 0.,
                    prev_temp_deriv: 0.,
                    prev_temp_integ: 0.,
                }
            }
            c => {
                return Err(format!(
                    "Choice '{c}' for option 'control' in section '{sec}' is not a valid choice"
                ))
            }
        };
        let _ = cfg.get(sec, "gcode_id");
        let vsec = format!("verify_heater {sec}");
        let get = |cfg: &mut Config, k: &str, d: f64| cfg.get_f64(&vsec, k, Some(d));
        let verify = Verify {
            hysteresis: get(cfg, "hysteresis", 5.)?,
            max_error: get(cfg, "max_error", 120.)?,
            heating_gain: get(cfg, "heating_gain", 2.)?,
            check_gain_time: get(cfg, "check_gain_time", if sec == "heater_bed" { 60. } else { 20. })?,
            approaching_target: false,
            starting_approach: false,
            last_target: 0.,
            goal_temp: 0.,
            goal_systime: f64::MAX,
            error: 0.,
            next_check: 0.,
        };
        Ok(HeaterCtl {
            control,
            max_power,
            smooth_time,
            min_extrude_temp,
            can_extrude: min_extrude_temp <= 0.,
            smoothed_temp: 0.,
            last_temp_time: 0.,
            next_pwm_time: 0.,
            last_pwm_value: 0.,
            verify,
            creality,
        })
    }

    pub fn check_busy(&self, target: f64) -> bool {
        match &self.control {
            Control::BangBang { max_delta, .. } | Control::CxWatermark { max_delta, .. } => {
                self.smoothed_temp < target - max_delta
            }
            Control::Pid { prev_temp_deriv, .. } => {
                let (d, sl) = if self.creality {
                    (CX_PID_SETTLE_DELTA, CX_PID_SETTLE_SLOPE)
                } else {
                    (PID_SETTLE_DELTA, PID_SETTLE_SLOPE)
                };
                (target - self.smoothed_temp).abs() > d || prev_temp_deriv.abs() > sl
            }
            Control::AutoTune(a) => a.check_busy(),
        }
    }
}

fn secs(t: u64) -> f64 {
    t as f64 / HOST_HZ as f64
}

impl Printer {
    /// Heater.temperature_callback(): the control, then the smoothed temperature.
    pub fn temperature_callback(&mut self, h: usize, read_time: u64, temp: f64) {
        let rt = secs(read_time);
        let target = self.heaters[h].target;
        self.heaters[h].last_temp = temp;
        let time_diff = rt - self.heaters[h].ctl.last_temp_time;
        self.heaters[h].ctl.last_temp_time = rt;
        let max_power = self.heaters[h].ctl.max_power;
        let mut retarget = None;
        let value = match &mut self.heaters[h].ctl.control {
            Control::BangBang { max_delta, heating } => {
                if *heating && temp >= target + *max_delta {
                    *heating = false;
                } else if !*heating && temp <= target - *max_delta {
                    *heating = true;
                }
                if *heating {
                    max_power
                } else {
                    0.
                }
            }
            Control::CxWatermark {
                max_delta,
                heating,
                long_temp,
                old_temp,
                cnt_temp,
                prev_temp,
                temp_coff,
                diff_a,
                diff_b,
            } => {
                if temp + 5.0 < target {
                    *long_temp = true;
                    *old_temp = 0.0;
                    *cnt_temp = 0;
                }
                if (20. ..=120.).contains(&target) {
                    if temp + 0.7 > target {
                        *long_temp = false;
                    }
                    if *long_temp {
                        if *old_temp <= 0.01 || *old_temp < temp {
                            *old_temp = temp;
                            *cnt_temp = 0;
                            *diff_a = 16.1 + 1.029 * (target - 20.0);
                            *diff_b = 16.3 + 1.032 * (target - 20.0);
                        } else if *old_temp > temp {
                            *cnt_temp += 1;
                            if *cnt_temp > 10 {
                                *long_temp = false;
                            }
                        }
                    } else {
                        *diff_a = 19.1 + 1.006 * (target - 20.0);
                        *diff_b = 19.3 + 1.009 * (target - 20.0);
                    }
                    if *heating && temp >= *diff_b {
                        *heating = false;
                    } else if !*heating && temp <= *diff_a {
                        *heating = true;
                    }
                } else if *heating && temp >= target {
                    *heating = false;
                } else if !*heating && temp <= target - *max_delta {
                    *heating = true;
                }
                if *heating {
                    if *prev_temp > 0.1 {
                        let over = *prev_temp - target;
                        if over > 3. {
                            *temp_coff *= 0.3;
                        } else if over > 2. {
                            *temp_coff *= 0.5;
                        } else if over > 1.5 {
                            *temp_coff *= 0.65;
                        } else if over > 1. {
                            *temp_coff *= 0.8;
                        } else if *prev_temp < target {
                            *temp_coff *= 1.5;
                        }
                    }
                    if temp + 1.5 < target {
                        *temp_coff = 1.0;
                    }
                    *temp_coff = temp_coff.clamp(0.3, 1.0);
                    *prev_temp = 0.;
                    max_power * *temp_coff
                } else {
                    if target > 0.1 {
                        if *prev_temp < temp {
                            *prev_temp = temp;
                        }
                    } else {
                        *prev_temp = 0.;
                        *temp_coff = 1.0;
                    }
                    0.
                }
            }
            Control::Pid {
                kp,
                ki,
                kd,
                min_deriv_time,
                temp_integ_max,
                prev_temp,
                prev_temp_time,
                prev_temp_deriv,
                prev_temp_integ,
            } => {
                let td = rt - *prev_temp_time;
                let temp_diff = temp - *prev_temp;
                let temp_deriv = if td >= *min_deriv_time {
                    temp_diff / td
                } else {
                    (*prev_temp_deriv * (*min_deriv_time - td) + temp_diff) / *min_deriv_time
                };
                let temp_err = target - temp;
                let temp_integ = (*prev_temp_integ + temp_err * td).clamp(0., *temp_integ_max);
                let co = *kp * temp_err + *ki * temp_integ - *kd * temp_deriv;
                let bounded = co.clamp(0., max_power);
                *prev_temp = temp;
                *prev_temp_time = rt;
                *prev_temp_deriv = temp_deriv;
                if co == bounded {
                    *prev_temp_integ = temp_integ;
                }
                bounded
            }
            Control::AutoTune(a) => {
                let (v, new_target) = a.temperature_update(rt, temp, target);
                retarget = new_target;
                v
            }
        };
        if let Some(t) = retarget {
            // Heater.alter_target(): within the heater's limits
            let (lo, hi) = (self.heaters[h].min_temp, self.heaters[h].max_temp);
            self.heaters[h].target = if t != 0. { t.min(hi).max(lo) } else { t };
        }
        self.heater_set_pwm(h, rt, value);
        let c = &mut self.heaters[h].ctl;
        let adj = (time_diff / c.smooth_time).min(1.);
        c.smoothed_temp += (temp - c.smoothed_temp) * adj;
        c.can_extrude = c.smoothed_temp >= c.min_extrude_temp;
        self.verify_heater(h);
    }

    /// Heater.set_pwm(): sent REPORT_TIME after the reading, again at least every 3.75 s (v0.11)
    /// or every 2.099 s (v0.14).
    fn heater_set_pwm(&mut self, h: usize, read_time: f64, value: f64) {
        let value = if self.heaters[h].target <= 0. || self.shutdown.is_some() {
            0.
        } else {
            value
        };
        let c = &self.heaters[h].ctl;
        if (read_time < c.next_pwm_time || c.last_pwm_value == 0.) && (value - c.last_pwm_value).abs() < 0.05 {
            return;
        }
        let pwm_time = read_time + REPORT_TIME;
        let c = &mut self.heaters[h].ctl;
        c.next_pwm_time = if c.creality {
            pwm_time + 0.75 * MAX_HEAT_TIME
        } else {
            pwm_time + MAX_HEAT_TIME_V014 - (3. * REPORT_TIME + 0.001)
        };
        c.last_pwm_value = value;
        if std::env::var_os("MKL_HEAT_DEBUG").is_some() {
            eprintln!(
                "heat {} now {:.3} read {:.3} pwm {:.3} value {value:.3}",
                self.heaters[h].name,
                secs(now()),
                read_time,
                pwm_time
            );
        }
        self.pwm_set(self.heaters[h].pwm, mkl_time::secs(pwm_time), value);
    }

    /// MCU_pwm.set_pwm() of a soft PWM pin: queue_digital_out at the print time.
    pub fn pwm_set(&mut self, i: usize, print_time: u64, value: f64) {
        let (mcu, oid, queue, invert, pwm_max, last) = {
            let p = &self.pwms[i];
            (p.mcu, p.oid.unwrap_or(0), p.queue, p.invert, p.pwm_max, p.last_clock)
        };
        let v = if invert { 1. - value } else { value };
        let on = (v.clamp(0., 1.) * pwm_max + 0.5) as i64;
        let clock = self.print_time_to_clock(mcu, print_time);
        let Ok(data) = self.mcus[mcu]
            .dict
            .encode_text(&format!("queue_digital_out oid={oid} clock={clock} on_ticks={on}"))
        else {
            return;
        };
        self.send(mcu, data, last, clock, queue);
        self.pwms[i].last_clock = clock;
    }

    /// verify_heater's check_event, once a second of this computer's time.
    fn verify_heater(&mut self, h: usize) {
        let t = secs(now());
        let (temp, target) = (self.heaters[h].ctl.smoothed_temp, self.heaters[h].target);
        let v = &mut self.heaters[h].ctl.verify;
        if t < v.next_check {
            return;
        }
        v.next_check = t + 1.;
        if temp >= target - v.hysteresis || target <= 0. {
            v.approaching_target = false;
            v.starting_approach = false;
            if temp <= target + v.hysteresis {
                v.error = 0.;
            }
            v.last_target = target;
            return;
        }
        v.error += (target - v.hysteresis) - temp;
        if !v.approaching_target {
            if target != v.last_target {
                v.approaching_target = true;
                v.starting_approach = true;
                v.goal_temp = temp + v.heating_gain;
                v.goal_systime = t + v.check_gain_time;
            } else if v.error >= v.max_error {
                let name = self.heaters[h].name.clone();
                self.heater_fault(h, &format!("Heater {name} not heating at expected rate"));
                return;
            }
        } else if temp >= v.goal_temp {
            v.starting_approach = false;
            v.error = 0.;
            v.goal_temp = temp + v.heating_gain;
            v.goal_systime = t + v.check_gain_time;
        } else if t >= v.goal_systime {
            v.approaching_target = false;
        } else if v.starting_approach {
            v.goal_temp = v.goal_temp.min(temp + v.heating_gain);
        }
        v.last_target = target;
    }

    /// verify_heater's fault: shutdown (Creality turns the heaters off first and reports a key).
    fn heater_fault(&mut self, h: usize, msg: &str) {
        crate::klog!("{msg}");
        let pt = self.est_print_time(now()) + ms(100);
        for i in 0..self.heaters.len() {
            self.heaters[i].target = 0.;
            self.heaters[i].ctl.last_pwm_value = 0.;
            self.pwm_set(self.heaters[i].pwm, pt, 0.);
        }
        if self.profile.creality {
            let name = self.heaters[h].name.clone();
            let key = if name == "heater_bed" { "key565" } else { "key564" };
            let m = format!(r#"{{"code":"{key}","msg":"Heater {name} not heating at expected rate"}}"#);
            self.invoke_shutdown(&m);
        } else {
            let hint = "\nThis error is the result of the heater not reaching the target temperature\nin the expected time. See the verify_heater section of docs/Config_Reference.md\nfor the parameters that control this check.\n";
            self.invoke_shutdown(&format!("{msg}{hint}"));
        }
    }

    /// Heater.get_temp(): (smoothed temperature, target); 0 if no reading came for 5 s.
    pub fn heater_get_temp(&self, h: usize) -> (f64, f64) {
        let x = &self.heaters[h];
        let pt = self.est_print_time(now()) as f64 / HOST_HZ as f64 - 5.;
        if x.ctl.last_temp_time < pt {
            (0., x.target)
        } else {
            (x.ctl.smoothed_temp, x.target)
        }
    }

    pub fn heater_check_busy(&self, h: usize) -> bool {
        self.heaters[h].ctl.check_busy(self.heaters[h].target)
    }

    pub fn heater_index(&self, name: &str) -> PResult<usize> {
        self.heaters
            .iter()
            .position(|h| h.name == name)
            .ok_or_else(|| format!("Unknown heater '{name}'"))
    }

    /// heaters.set_temperature(): the target, and with `wait` until the heater has settled.
    pub fn set_temperature(&mut self, h: usize, temp: f64, wait: bool) -> PResult<()> {
        let (min, max) = (self.heaters[h].min_temp, self.heaters[h].max_temp);
        if temp != 0. && (temp < min || temp > max) {
            let name = self.heaters[h].name.clone();
            return Err(self.cx_raw(
                format!(
                    r#"{{"code":"key340", "msg":"Heaters {name} Requested temperature ({temp:.1}) out of range ({min:.1}:{max:.1})", "values":["{name}", {temp:.1}, {min:.1}, {max:.1}]}}"#
                ),
                format!("Requested temperature ({temp:.1}) out of range ({min:.1}:{max:.1})"),
            ));
        }
        // register_lookahead_callback(lambda pt: None)
        if self.th.lookahead.queue.is_empty() {
            let _ = self.get_last_move_time();
        }
        self.heaters[h].target = temp;
        if !wait || temp == 0. {
            return Ok(());
        }
        // _wait_for_temperature()
        let bed = self.heaters[h].name.contains("heater_bed");
        if self.profile.creality {
            self.cr.can_break_flag = 1;
            self.kx.break_heater = false;
            if bed {
                self.cr.bed_temperature_wait = true;
            } else {
                self.cr.extruder_temperature_wait = true;
            }
        }
        while self.kx.state != crate::klippy::State::Shutdown && self.heater_check_busy(h) {
            if self.profile.creality && self.kx.break_heater {
                self.cr.can_break_flag = 2;
                self.kx.break_heater = false;
                break;
            }
            let _ = self.get_last_move_time();
            let t = self.temperatures();
            self.respond_raw_ack(&t);
            self.pause(HOST_HZ);
        }
        if self.profile.creality {
            if self.cr.can_break_flag != 2 {
                self.cr.can_break_flag = 3;
            }
            if bed {
                self.cr.bed_temperature_wait = false;
            } else {
                self.cr.extruder_temperature_wait = false;
            }
        }
        Ok(())
    }

    pub fn can_extrude(&self) -> bool {
        self.heaters
            .iter()
            .find(|h| h.name == "extruder")
            .is_none_or(|h| h.ctl.can_extrude)
    }
}
