// PID_CALIBRATE: the heater switched fully on and off around the target until
// twelve peaks are seen, then PID values from the oscillation (Astrom-Hagglund
// for the ultimate gain and period, Ziegler-Nichols for the values).
//
// Follows Klipper's klippy/extras/pid_calibrate.py (Copyright (C) 2016-2018
// Kevin O'Connor <kevin@koconnor.net>), GPLv3, with Creality's error key of
// the K1 firmware 1.3.3.46. Every heater loads it (heaters.Heater), so the
// command is there whenever a heater is.

use crate::gcode::GCmd;
use crate::heaters::Control;
use crate::printer::{PResult, Printer};

const TUNE_PID_DELTA: f64 = 5.0;
const PID_PARAM_BASE: f64 = 255.;
/// adc_temperature's report time: Heater.get_pwm_delay()
const PWM_DELAY: f64 = 0.300;

/// ControlAutoTune
#[derive(Clone, Debug, Default)]
pub struct AutoTune {
    pub heater_max_power: f64,
    pub calibrate_temp: f64,
    pub heating: bool,
    pub peak: f64,
    pub peak_time: f64,
    pub peaks: Vec<(f64, f64)>,
    pub last_pwm: f64,
    pub pwm_samples: Vec<(f64, f64)>,
    pub temp_samples: Vec<(f64, f64)>,
}

impl AutoTune {
    pub fn new(max_power: f64, target: f64) -> Self {
        AutoTune {
            heater_max_power: max_power,
            calibrate_temp: target,
            ..Default::default()
        }
    }

    fn set_pwm(&mut self, read_time: f64, value: f64) -> f64 {
        if value != self.last_pwm {
            self.pwm_samples.push((read_time + PWM_DELAY, value));
            self.last_pwm = value;
        }
        value
    }

    /// temperature_update(): the PWM to set, and the heater's new target when it changes.
    pub fn temperature_update(&mut self, read_time: f64, temp: f64, target: f64) -> (f64, Option<f64>) {
        self.temp_samples.push((read_time, temp));
        let mut new_target = None;
        if self.heating && temp >= target {
            self.heating = false;
            self.check_peaks();
            new_target = Some(self.calibrate_temp - TUNE_PID_DELTA);
        } else if !self.heating && temp <= target {
            self.heating = true;
            self.check_peaks();
            new_target = Some(self.calibrate_temp);
        }
        let v = if self.heating {
            if temp < self.peak {
                self.peak = temp;
                self.peak_time = read_time;
            }
            self.set_pwm(read_time, self.heater_max_power)
        } else {
            if temp > self.peak {
                self.peak = temp;
                self.peak_time = read_time;
            }
            self.set_pwm(read_time, 0.)
        };
        (v, new_target)
    }

    pub fn check_busy(&self) -> bool {
        self.heating || self.peaks.len() < 12
    }

    fn check_peaks(&mut self) {
        self.peaks.push((self.peak, self.peak_time));
        self.peak = if self.heating { 9999999. } else { -9999999. };
        if self.peaks.len() < 4 {
            return;
        }
        self.calc_pid(self.peaks.len() - 1);
    }

    pub fn calc_pid(&self, pos: usize) -> (f64, f64, f64) {
        let temp_diff = self.peaks[pos].0 - self.peaks[pos - 1].0;
        let time_diff = self.peaks[pos].1 - self.peaks[pos - 2].1;
        let amplitude = 0.5 * temp_diff.abs();
        let ku = 4. * self.heater_max_power / (core::f64::consts::PI * amplitude);
        let tu = time_diff;
        let ti = 0.5 * tu;
        let td = 0.125 * tu;
        let kp = 0.6 * ku * PID_PARAM_BASE;
        let ki = kp / ti;
        let kd = kp * td;
        crate::klog!(
            "Autotune: raw={temp_diff:.6}/{:.6} Ku={ku:.6} Tu={tu:.6}  Kp={kp:.6} Ki={ki:.6} Kd={kd:.6}",
            self.heater_max_power
        );
        (kp, ki, kd)
    }

    pub fn calc_final_pid(&self) -> (f64, f64, f64) {
        let mut cycle_times: Vec<(f64, usize)> = (4..self.peaks.len())
            .map(|pos| (self.peaks[pos].1 - self.peaks[pos - 2].1, pos))
            .collect();
        cycle_times.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let midpoint_pos = cycle_times[cycle_times.len() / 2].1;
        self.calc_pid(midpoint_pos)
    }

    pub fn write_file(&self, filename: &str) {
        let mut lines: Vec<String> = self.pwm_samples.iter().map(|(t, v)| format!("pwm: {t:.3} {v:.3}")).collect();
        lines.extend(self.temp_samples.iter().map(|(t, v)| format!("{t:.3} {v:.3}")));
        let _ = std::fs::write(filename, lines.join("\n"));
    }
}

impl Printer {
    pub fn register_pid_calibrate(&mut self) -> PResult<()> {
        if self.heaters.is_empty() || self.gcode.cmds.contains_key("PID_CALIBRATE") {
            return Ok(());
        }
        self.register_command("PID_CALIBRATE", cmd_pid_calibrate, false, Some("Run PID calibration test"))
    }

    /// Heater.set_control(): the old control back; the target is 0 afterwards.
    fn heater_set_control(&mut self, h: usize, c: Control) -> Control {
        let old = std::mem::replace(&mut self.heaters[h].ctl.control, c);
        self.heaters[h].target = 0.;
        old
    }
}

fn cmd_pid_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let heater_name = g.get(p, "HEATER", None)?;
    let target = g.get_float(p, "TARGET", None)?;
    let write_file = g.get_int(p, "WRITE_FILE", Some(0))?;
    let h = p.heater_index(&heater_name)?;
    let _ = p.get_last_move_time();
    let max_power = p.heaters[h].ctl.max_power;
    let old = p.heater_set_control(h, Control::AutoTune(Box::new(AutoTune::new(max_power, target))));
    let r = p.set_temperature(h, target, true);
    let cal = match p.heater_set_control(h, old) {
        Control::AutoTune(a) => *a,
        _ => AutoTune::default(),
    };
    r?;
    if write_file != 0 {
        cal.write_file("/tmp/heattest.txt");
    }
    if cal.check_busy() {
        return Err(p.cx("key7", "pid_calibrate interrupted", &[], None));
    }
    let (kp, ki, kd) = cal.calc_final_pid();
    crate::klog!("Autotune: final: Kp={kp:.6} Ki={ki:.6} Kd={kd:.6}");
    p.respond_info(
        &format!(
            "PID parameters: pid_Kp={kp:.3} pid_Ki={ki:.3} pid_Kd={kd:.3}\nThe SAVE_CONFIG command will update the printer config file\nwith these parameters and restart the printer."
        ),
        true,
    );
    p.configfile_set(&heater_name, "control", "pid");
    p.configfile_set(&heater_name, "pid_Kp", &format!("{kp:.3}"));
    p.configfile_set(&heater_name, "pid_Ki", &format!("{ki:.3}"));
    p.configfile_set(&heater_name, "pid_Kd", &format!("{kd:.3}"));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn autotune_on_a_simulated_heater() {
        // a first-order heater with a dead time, sampled every 0.3 s
        let mut at = AutoTune::new(1.0, 100.);
        // set_control() leaves the target 0; set_temperature() then sets it
        let mut target = 100.;
        let mut temp = 25.;
        let mut t = 0.;
        let mut hist = std::collections::VecDeque::from(vec![0.; 10]);
        while at.check_busy() && t < 5000. {
            let (pwm, nt) = at.temperature_update(t, temp, target);
            if let Some(n) = nt {
                target = n;
            }
            hist.push_back(pwm);
            let applied = hist.pop_front().unwrap();
            temp += (applied * 2.0 - (temp - 25.) * 0.01) * 0.3;
            t += 0.3;
        }
        assert!(!at.check_busy(), "no result after {t} s");
        let (kp, ki, kd) = at.calc_final_pid();
        assert!(kp > 0. && ki > 0. && kd > 0.);
        // the oscillation's 12 peaks were recorded alternately low and high
        assert!(at.peaks.len() >= 12);
    }
}
