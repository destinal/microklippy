// BLTouch (and Creality's CR-Touch) probes: a servo-driven pin on a soft PWM output and a
// sensor input that is homed on like an endstop.
//
// Ported from Klipper's klippy/extras/bltouch.py (Copyright (C) 2018-2026 Kevin O'Connor
// <kevin@koconnor.net>, GPLv3), mainline v0.14. Creality's copy on the Nebula Pad printers
// (firmware 1.1.0.x of the Ender-3 V3 KE, from Klipper of 2021) differs in four places, switched
// by the profile (`profile.creality`): z_offset has a minimum of 0; a sensor check that times out
// is an error instead of a failed try; the pin's deploy is checked at the end of every move on
// the sensor (key194; mainline checks only probing moves, in probing_move); and its texts are
// JSON objects (key8, key194, key218).

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use mkl_time::HOST_HZ;

const SIGNAL_PERIOD: f64 = 0.020;
const MIN_CMD_TIME: f64 = 5. * SIGNAL_PERIOD;
const TEST_TIME: f64 = 5. * 60.;
const RETRY_RESET_TIME: f64 = 1.;
const ENDSTOP_REST_TIME: f64 = 0.001;

fn command(name: &str) -> Option<f64> {
    Some(match name {
        "pin_down" => 0.000650,
        "touch_mode" => 0.001165,
        "pin_up" => 0.001475,
        "self_test" => 0.001780,
        "reset" => 0.002190,
        "set_5V_output_mode" => 0.001988,
        "set_OD_output_mode" => 0.002091,
        "output_mode_store" => 0.001884,
        _ => return None,
    })
}

const COMMAND_NAMES: [&str; 8] = [
    "output_mode_store",
    "pin_down",
    "pin_up",
    "reset",
    "self_test",
    "set_5V_output_mode",
    "set_OD_output_mode",
    "touch_mode",
];

#[derive(Clone, Copy, PartialEq)]
enum Multi {
    Off,
    First,
    On,
}

pub struct BlTouch {
    /// the control pin (pins index into Printer::pwms)
    pub pwm: usize,
    /// the sensor pin's endstop (index into Printer::endstops)
    pub endstop: usize,
    pub position_endstop: f64,
    stow_on_each_sample: bool,
    probe_touch_mode: bool,
    output_mode: Option<&'static str>,
    pin_up_not_triggered: bool,
    pin_up_touch_triggered: bool,
    pin_move_time: f64,
    // command timing, in print-time seconds as Klippy keeps them
    next_cmd_time: f64,
    action_end_time: f64,
    next_test_time: f64,
    multi: Multi,
}

fn secs(t: u64) -> f64 {
    t as f64 / HOST_HZ as f64
}

impl Printer {
    /// [bltouch]: the wrapper, then probe.PrinterProbe(config, blt) as `probe`.
    pub fn load_bltouch(&mut self, sec: &str) -> PResult<()> {
        let position_endstop = self.cfg.get_f64(sec, "z_offset", None)?;
        // Creality's BLTouchEndstopWrapper reads z_offset itself, with minval=0
        if self.profile.creality && position_endstop < 0. {
            return Err(format!("Option 'z_offset' in section '{sec}' must have minimum of 0.0"));
        }
        let stow_on_each_sample = self.cfg.get_bool(sec, "stow_on_each_sample", Some(true))?.unwrap_or(true);
        let probe_touch_mode = self.cfg.get_bool(sec, "probe_with_touch_mode", Some(false))?.unwrap_or(false);
        // Create a pwm object to handle the control pin
        let control = self.cfg.get_str(sec, "control_pin")?;
        let pwm = self.setup_pwm(&control)?;
        self.pwms[pwm].max_duration = 0.;
        self.pwms[pwm].cycle_time = SIGNAL_PERIOD;
        // Create an "endstop" object to handle the sensor pin
        let sensor = self.cfg.get_str(sec, "sensor_pin")?;
        let endstop = self.setup_endstop(&sensor, "probe")?;
        // output mode
        let output_mode = match self.cfg.get(sec, "set_output_mode") {
            None => None,
            Some("5V") => Some("5V"),
            Some("OD") => Some("OD"),
            Some(v) => {
                return Err(format!(
                    "Choice '{v}' for option 'set_output_mode' in section '{sec}' is not a valid choice"
                ))
            }
        };
        let pin_up_not_triggered = self
            .cfg
            .get_bool(sec, "pin_up_reports_not_triggered", Some(true))?
            .unwrap_or(true);
        let pin_up_touch_triggered = self
            .cfg
            .get_bool(sec, "pin_up_touch_mode_reports_triggered", Some(true))?
            .unwrap_or(true);
        let pin_move_time = self.cfg.get_f64(sec, "pin_move_time", Some(0.680))?;
        if pin_move_time <= 0. {
            return Err(format!("Option 'pin_move_time' in section '{sec}' must be above 0.0"));
        }
        self.bltouch = Some(BlTouch {
            pwm,
            endstop,
            position_endstop,
            stow_on_each_sample,
            probe_touch_mode,
            output_mode,
            pin_up_not_triggered,
            pin_up_touch_triggered,
            pin_move_time,
            next_cmd_time: 0.,
            action_end_time: 0.,
            next_test_time: 0.,
            multi: Multi::Off,
        });
        self.register_command(
            "BLTOUCH_DEBUG",
            cmd_bltouch_debug,
            false,
            Some("Send a command to the bltouch for debugging"),
        )?;
        self.register_command(
            "BLTOUCH_STORE",
            cmd_bltouch_store,
            false,
            Some("Store an output mode in the BLTouch EEPROM"),
        )?;
        self.load_probe(sec)
    }

    fn blt(&mut self) -> &mut BlTouch {
        self.bltouch.as_mut().expect("bltouch")
    }

    /// handle_mcu_identify(): the Z steppers stop on the sensor's trigger.
    pub fn bltouch_add_z_steppers(&mut self, steppers: &[usize]) {
        let Some(b) = &self.bltouch else { return };
        let e = b.endstop;
        for &s in steppers {
            let mcu = self.steppers[s].mcu;
            let Some(&ti) = self.endstops[e].trsyncs.iter().find(|&&t| self.trsyncs[t].mcu == mcu) else {
                continue;
            };
            if !self.trsyncs[ti].steppers.contains(&s) {
                self.trsyncs[ti].steppers.push(s);
            }
        }
    }

    /// klippy:connect: the pin raised and checked (an error is only logged).
    pub fn bltouch_connect(&mut self) {
        if self.bltouch.is_none() {
            return;
        }
        self.bltouch_sync_mcu_print_time();
        self.blt().next_cmd_time += 0.200;
        if let Some(mode) = self.blt().output_mode {
            crate::klog!("BLTouch set output mode: {mode}");
            self.bltouch_sync_mcu_print_time();
            let cmd = if mode == "5V" {
                "set_5V_output_mode"
            } else {
                "set_OD_output_mode"
            };
            self.bltouch_send_cmd(cmd, MIN_CMD_TIME);
        }
        let r = self.bltouch_raise_probe().and_then(|_| self.bltouch_verify_raise_probe());
        if let Err(e) = r {
            crate::klog!("BLTouch raise probe error: {e}");
        }
    }

    fn bltouch_sync_mcu_print_time(&mut self) {
        let est = secs(self.est_print_time(crate::clock::now()));
        let b = self.blt();
        b.next_cmd_time = b.next_cmd_time.max(est + MIN_CMD_TIME);
    }

    fn bltouch_sync_print_time(&mut self) {
        let print_time = secs(self.get_last_move_time());
        let next = self.blt().next_cmd_time;
        if next > print_time {
            self.dwell(mkl_time::secs(next - print_time));
        } else {
            self.blt().next_cmd_time = print_time;
        }
    }

    fn bltouch_send_cmd(&mut self, cmd: &str, duration: f64) {
        let Some(width) = command(cmd) else { return };
        // Translate duration to ticks to avoid any secondary mcu clock skew
        let (pwm, next) = (self.blt().pwm, self.blt().next_cmd_time);
        let mcu = self.pwms[pwm].mcu;
        let mut cmd_clock = self.print_time_to_clock(mcu, mkl_time::secs(next));
        let pulse = ((duration - MIN_CMD_TIME) / SIGNAL_PERIOD).trunc() * SIGNAL_PERIOD;
        cmd_clock += self.mcus[mcu].seconds_to_clock(MIN_CMD_TIME.max(pulse)) as u64;
        let end_time = secs(self.clock_to_print_time(mcu, cmd_clock));
        // Schedule command followed by PWM disable
        self.pwm_set(pwm, mkl_time::secs(next), width / SIGNAL_PERIOD);
        self.pwm_set(pwm, mkl_time::secs(end_time), 0.);
        // Update time tracking
        let b = self.blt();
        b.action_end_time = next + duration;
        b.next_cmd_time = b.action_end_time.max(end_time + MIN_CMD_TIME);
    }

    /// verify_state(): the sensor homed on with no move, until action_end_time + 0.1. A wait that
    /// fails is a failed check in mainline; Creality's copy lets the error through.
    fn bltouch_verify_state(&mut self, triggered: bool) -> PResult<bool> {
        let (e, t) = (self.blt().endstop, self.blt().action_end_time);
        self.home_start(e, mkl_time::secs(t), ENDSTOP_REST_TIME, triggered)?;
        let trigger_time = match self.home_wait(e, mkl_time::secs(t + 0.100)) {
            Ok(t) => t,
            Err(err) if self.profile.creality => return Err(err),
            Err(_) => return Ok(false),
        };
        Ok(trigger_time.is_some_and(|t| t > 0))
    }

    fn bltouch_raise_probe(&mut self) -> PResult<()> {
        self.bltouch_sync_mcu_print_time();
        if !self.blt().pin_up_not_triggered {
            self.bltouch_send_cmd("reset", MIN_CMD_TIME);
        }
        let d = self.blt().pin_move_time;
        self.bltouch_send_cmd("pin_up", d);
        Ok(())
    }

    fn bltouch_verify_raise_probe(&mut self) -> PResult<()> {
        if !self.blt().pin_up_not_triggered {
            // No way to verify raise attempt
            return Ok(());
        }
        for retry in 0..3 {
            if self.bltouch_verify_state(false)? {
                // The "probe raised" test completed successfully
                break;
            }
            if retry >= 2 {
                let msg = "BLTouch failed to raise probe";
                return Err(self.cx_raw(format!(r#"{{"code": "key8", "msg": "{msg}"}}"#), msg.into()));
            }
            self.respond_info("Failed to verify BLTouch probe is raised; retrying.", true);
            self.bltouch_sync_mcu_print_time();
            self.bltouch_send_cmd("reset", RETRY_RESET_TIME);
            let d = self.blt().pin_move_time;
            self.bltouch_send_cmd("pin_up", d);
        }
        Ok(())
    }

    fn bltouch_lower_probe(&mut self) -> PResult<()> {
        self.bltouch_test_sensor()?;
        self.bltouch_sync_print_time();
        let d = self.blt().pin_move_time;
        self.bltouch_send_cmd("pin_down", d);
        if self.blt().probe_touch_mode {
            self.bltouch_send_cmd("touch_mode", MIN_CMD_TIME);
        }
        Ok(())
    }

    fn bltouch_test_sensor(&mut self) -> PResult<()> {
        if !self.blt().pin_up_touch_triggered {
            // Nothing to test
            return Ok(());
        }
        let print_time = secs(self.get_last_move_time());
        if print_time < self.blt().next_test_time {
            self.blt().next_test_time = print_time + TEST_TIME;
            return Ok(());
        }
        // Raise the bltouch probe and test if probe is raised
        self.bltouch_sync_print_time();
        for retry in 0..3 {
            let d = self.blt().pin_move_time;
            self.bltouch_send_cmd("pin_up", d);
            self.bltouch_send_cmd("touch_mode", MIN_CMD_TIME);
            let success = self.bltouch_verify_state(true)?;
            self.bltouch_sync_print_time();
            if success {
                // The "bltouch connection" test completed successfully
                self.blt().next_test_time = print_time + TEST_TIME;
                return Ok(());
            }
            let msg = "BLTouch failed to verify sensor state";
            if retry >= 2 {
                return Err(msg.into());
            }
            self.respond_info(&format!("{msg}; retrying."), true);
            self.bltouch_send_cmd("reset", RETRY_RESET_TIME);
        }
        Ok(())
    }

    pub fn bltouch_multi_probe_begin(&mut self) {
        if self.blt().stow_on_each_sample {
            return;
        }
        self.blt().multi = Multi::First;
    }

    pub fn bltouch_multi_probe_end(&mut self) -> PResult<()> {
        if self.blt().stow_on_each_sample {
            return Ok(());
        }
        self.bltouch_sync_print_time();
        self.bltouch_raise_probe()?;
        self.bltouch_verify_raise_probe()?;
        self.bltouch_sync_print_time();
        self.blt().multi = Multi::Off;
        Ok(())
    }

    /// probe_prepare(hmove): homing:homing_move_begin.
    pub fn bltouch_probe_prepare(&mut self) -> PResult<()> {
        let m = self.blt().multi;
        if m == Multi::Off || m == Multi::First {
            self.bltouch_lower_probe()?;
            if m == Multi::First {
                self.blt().multi = Multi::On;
            }
        }
        self.bltouch_sync_print_time();
        Ok(())
    }

    /// home_start()'s rest time: at most ENDSTOP_REST_TIME.
    pub fn bltouch_rest_time(&self, e: usize, rest_time: f64) -> f64 {
        match &self.bltouch {
            Some(b) if b.endstop == e => rest_time.min(ENDSTOP_REST_TIME),
            _ => rest_time,
        }
    }

    pub fn is_bltouch_endstop(&self, e: usize) -> bool {
        self.bltouch.as_ref().is_some_and(|b| b.endstop == e)
    }

    /// wait_for_trigger() (after the trigger: the pin up again unless several probes follow) and
    /// probe_finish(hmove): homing:homing_move_end. `no_movement`: hmove.check_no_movement(),
    /// an error here on Creality's line only (mainline: probing_move's own check).
    pub fn bltouch_probe_finish(&mut self, no_movement: bool) -> PResult<()> {
        if self.blt().multi == Multi::Off {
            self.bltouch_raise_probe()?;
            self.bltouch_verify_raise_probe()?;
        }
        self.bltouch_sync_print_time();
        if no_movement && self.profile.creality {
            return Err(r#"{"code":"key194", "msg": "BLTouch failed to deploy.", "values": []}"#.into());
        }
        Ok(())
    }

    /// query_endstop(print_time): the sensor's state.
    pub fn bltouch_query(&mut self) -> PResult<bool> {
        let e = self.blt().endstop;
        let pt = self.get_last_move_time();
        self.endstop_query(e, pt)
    }

    fn bltouch_store_output_mode(&mut self, mode: &str) {
        crate::klog!("BLTouch store output mode: {mode}");
        self.bltouch_sync_print_time();
        self.bltouch_send_cmd("pin_down", MIN_CMD_TIME);
        let m = if mode == "5V" {
            "set_5V_output_mode"
        } else {
            "set_OD_output_mode"
        };
        self.bltouch_send_cmd(m, MIN_CMD_TIME);
        self.bltouch_send_cmd("output_mode_store", MIN_CMD_TIME);
        self.bltouch_send_cmd(m, MIN_CMD_TIME);
        self.bltouch_send_cmd("pin_up", MIN_CMD_TIME);
    }
}

/// BLTOUCH_DEBUG COMMAND=
fn cmd_bltouch_debug(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let cmd = g.get(p, "COMMAND", Some("")).unwrap_or_default();
    if command(&cmd).is_none() {
        let names = COMMAND_NAMES.join(", ");
        let msg = p.cx_raw(
            format!(r#"{{"code":"key218", "msg": "BLTouch commands: {names}.", "values": ["{names}"]}}"#),
            format!("BLTouch commands: {names}"),
        );
        p.respond_info(&msg, true);
        return Ok(());
    }
    p.respond_info(&format!("Sending BLTOUCH_DEBUG COMMAND={cmd}"), true);
    p.bltouch_sync_print_time();
    let d = p.blt().pin_move_time;
    p.bltouch_send_cmd(&cmd, d);
    p.bltouch_sync_print_time();
    Ok(())
}

/// BLTOUCH_STORE MODE=
fn cmd_bltouch_store(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let mode = g.get(p, "MODE", Some("")).unwrap_or_default();
    if mode != "5V" && mode != "OD" {
        p.respond_info("BLTouch output modes: 5V, OD", true);
        return Ok(());
    }
    p.respond_info(&format!("Storing BLTouch output mode: {mode}"), true);
    p.bltouch_sync_print_time();
    p.bltouch_store_output_mode(&mode);
    p.bltouch_sync_print_time();
    Ok(())
}
