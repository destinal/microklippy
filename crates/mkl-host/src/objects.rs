// The printer objects of stage 1 besides heaters: temperature sensors
// (thermistors and the MCU's own sensor), temperature_fan, heater_fan,
// output_pin, multi_pin, static_digital_output, filament_switch_sensor (on
// the MCU's button reports), idle_timeout, and the job objects' status
// (print_stats, virtual_sdcard, pause_resume, display_status).
//
// Follows Klipper's klippy/extras/temperature_sensor.py, temperature_mcu.py,
// adc_temperature.py, temperature_fan.py, heater_fan.py, fan.py,
// output_pin.py, multi_pin.py, static_digital_output.py, buttons.py,
// filament_switch_sensor.py, idle_timeout.py, print_stats.py and
// display_status.py (Copyright (C) 2016-2024 Kevin O'Connor
// <kevin@koconnor.net> and contributors), temperature_host.py (Copyright
// (C) 2020 Al Crate <al3ph@users.noreply.github.com>), GPLv3, with Creality's changes
// (the GD32F303 calibration, runout only while printing) in the creality-k1
// profile.

use crate::clock::now;
use crate::gcode::GCmd;
use crate::klippy::NEVER;
use crate::klog;
use crate::msgs::*;
use crate::printer::{Cb, PResult, Printer};
use mkl_config::thermistor::{builtin, Thermistor};
use mkl_jinja::Value;
use mkl_time::{ms, HOST_HZ};

const SAMPLE_TIME: f64 = 0.001;
const SAMPLE_COUNT: i64 = 8;
const REPORT_TIME: f64 = 0.300;
const RANGE_CHECK_COUNT: i64 = 4;
const PIN_MIN_TIME: u64 = ms(100);
/// temperature_host's default file and its report time
const HOST_TEMP_FILE: &str = "/sys/class/thermal/thermal_zone0/temp";
const HOST_REPORT_TIME: u64 = HOST_HZ;

/// Who receives an ADC's readings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AdcOwner {
    None,
    Heater(usize),
    Sensor(usize),
    TempFan(usize),
}

/// temperature_mcu's calibration points: (temperature, ADC) and an optional second one.
pub type CalPoints = ((f64, f64), Option<(f64, f64)>);

pub enum SensorKind {
    Thermistor(Thermistor),
    /// temperature_mcu: temp = base + adc * slope (set once the MCU's type is known)
    Mcu {
        slope: f64,
        base: f64,
        mcu: usize,
        /// sensor_temperature1/sensor_adc1 and, optionally, sensor_temperature2/sensor_adc2:
        /// the user's own calibration points, which replace the chip's figures
        points: Option<CalPoints>,
    },
    /// temperature_host: the host computer's own sensor, a file read each second (no ADC)
    Host {
        path: String,
    },
}

impl SensorKind {
    pub fn calc_temp(&self, v: f64) -> f64 {
        match self {
            SensorKind::Thermistor(t) => t.calc_temp(v),
            SensorKind::Mcu { slope, base, .. } => base + v * slope,
            SensorKind::Host { .. } => v,
        }
    }
    pub fn calc_adc(&self, t: f64) -> f64 {
        match self {
            SensorKind::Thermistor(th) => th.calc_adc(t),
            SensorKind::Mcu { slope, base, .. } => (t - base) / slope,
            SensorKind::Host { .. } => t,
        }
    }
}

/// [temperature_sensor NAME]
pub struct TempSensor {
    pub name: String,
    pub kind: SensorKind,
    pub adc: usize,
    pub min_temp: f64,
    pub max_temp: f64,
    pub last_temp: f64,
    pub measured_min: f64,
    pub measured_max: f64,
}

/// fan.Fan's settings, kept here; the motion core sets the pins.
pub struct FanCfg {
    /// index of the motion core's fan
    pub motion: usize,
    pub pwm: usize,
    pub more_pwms: Vec<usize>,
    pub max_power: f64,
    pub kick_start_time: f64,
    pub off_below: f64,
    pub last_value: f64,
    /// enable_pin: a digital output (Printer::douts) switched on with the fan
    pub enable: Option<usize>,
}

/// [fan_generic NAME]
pub struct GenericFan {
    pub name: String,
    pub fan: usize,
}

/// [temperature_fan NAME]
pub struct TempFan {
    pub name: String,
    pub sensor: SensorKind,
    #[allow(dead_code)] // the sensor's ADC, as configured
    pub adc: usize,
    pub fan: usize,
    pub min_temp: f64,
    pub max_temp: f64,
    pub target: f64,
    pub target_conf: f64,
    pub min_speed: f64,
    pub max_speed: f64,
    pub max_delta: f64,
    pub heating: bool,
    pub last_temp: f64,
    pub last_temp_time: f64,
    pub next_speed_time: f64,
    pub last_speed_value: f64,
}

/// [heater_fan NAME]
pub struct HeaterFan {
    pub name: String,
    pub fan: usize,
    pub heaters: Vec<String>,
    pub heater_temp: f64,
    pub fan_speed: f64,
    pub last_speed: f64,
}

/// [output_pin NAME]
pub struct OutputPin {
    pub name: String,
    pub is_pwm: bool,
    pub scale: f64,
    pub last_value: f64,
    /// the motion core's fan used to set it at a print time
    pub fan: usize,
    pub cycle_time: f64,
}

/// [filament_switch_sensor NAME] on buttons.py's MCU_buttons.
pub struct FilamentSensor {
    pub name: String,
    pub mcu: usize,
    pub pin: String,
    pub pullup: i32,
    pub invert: bool,
    pub oid: Option<u8>,
    pub ack_count: u32,
    pub last_button: u32,
    pub last_state: Option<bool>,
    pub filament_present: bool,
    pub enabled: bool,
    pub pause_on_runout: bool,
    pub runout_gcode: Option<usize>,
    pub insert_gcode: Option<usize>,
    #[allow(dead_code)] // as configured; the runout's pause is run at once
    pub pause_delay: f64,
    pub event_delay: f64,
    pub min_event_time: u64,
}

#[derive(Default)]
pub struct IdleTimeout {
    pub state: String,
    pub timeout: f64,
    pub idle_gcode: Option<usize>,
    pub last_print_start: u64,
}

#[derive(Default)]
pub struct PrintStats {
    pub filename: String,
    pub state: String,
    pub message: String,
    pub total_duration: f64,
    pub print_duration: f64,
    pub filament_used: f64,
    pub power_loss: i64,
    /// an int until the first Z move sets a float, as Creality's print_stats has it
    pub z_pos: Value,
    /// seconds of the host's monotonic clock
    pub print_start_time: Option<f64>,
    pub last_pause_time: Option<f64>,
    pub prev_pause_duration: f64,
    pub last_epos: f64,
    pub init_duration: f64,
    pub info_total_layer: Option<i64>,
    pub info_current_layer: Option<i64>,
}

#[derive(Default)]
pub struct DisplayStatus {
    pub message: Option<String>,
    pub progress: Option<f64>,
    pub expire_progress: u64,
}

/// The objects of this file, held by the printer.
#[derive(Default)]
pub struct Objects {
    pub sensors: Vec<TempSensor>,
    pub fans: Vec<FanCfg>,
    pub temp_fans: Vec<TempFan>,
    pub heater_fans: Vec<HeaterFan>,
    pub generic_fans: Vec<GenericFan>,
    pub save_variables: Option<crate::save_variables::SaveVariables>,
    pub output_pins: Vec<OutputPin>,
    pub multi_pins: Vec<(String, Vec<String>)>,
    pub filament: Vec<FilamentSensor>,
    pub idle: Option<IdleTimeout>,
    pub print_stats: Option<PrintStats>,
    pub vsd_path: Option<String>,
    pub pause_resume: Option<bool>,
    pub display_status: Option<DisplayStatus>,
    pub has_exclude_object: bool,
    pub recover_velocity: f64,
    /// heaters' available_sensors: sensors in the order they were set up
    pub sensor_order: Vec<String>,
    pub pause_command_sent: bool,
    /// pause_resume's sd_paused: the pause stopped the file being printed
    pub sd_paused: bool,
    /// [respond]'s default prefix (None without the section)
    pub respond_prefix: Option<String>,
}

fn secs(t: u64) -> f64 {
    t as f64 / HOST_HZ as f64
}

impl Printer {
    // ---- pins

    /// The pins a description names: one, or a multi_pin's list.
    fn expand_pins(&self, desc: &str) -> PResult<Vec<String>> {
        let d = desc.trim();
        let (inv, rest) = match d.strip_prefix('!') {
            Some(r) => (true, r.trim()),
            None => (false, d),
        };
        if let Some(name) = rest.strip_prefix("multi_pin:") {
            let name = name.trim();
            let Some((_, pins)) = self.obj.multi_pins.iter().find(|(n, _)| n == name) else {
                return Err(format!("Unknown multi_pin '{name}'"));
            };
            if inv {
                return Err("Can not invert a multi_pin".into());
            }
            return Ok(pins.clone());
        }
        Ok(vec![d.to_string()])
    }

    /// A temperature sensor's ADC (adc_temperature / temperature_mcu set it up the same way).
    fn sensor_adc(&mut self, pin: &str, kind: &SensorKind, min_temp: f64, max_temp: f64, owner: AdcOwner) -> PResult<usize> {
        let adc = self.setup_adc(pin)?;
        let a = [kind.calc_adc(min_temp), kind.calc_adc(max_temp)];
        let o = &mut self.adcs[adc];
        o.report_time = REPORT_TIME;
        o.sample_time = SAMPLE_TIME;
        o.sample_count = SAMPLE_COUNT;
        o.min_sample = a[0].min(a[1]);
        o.max_sample = a[0].max(a[1]);
        o.range_check_count = RANGE_CHECK_COUNT;
        o.owner = owner;
        Ok(adc)
    }

    fn thermistor_from(&self, sec: &str) -> PResult<Thermistor> {
        let sensor_type = self.cfg.get_str(sec, "sensor_type")?;
        let params = builtin(&sensor_type).ok_or_else(|| format!("Unknown temperature sensor '{sensor_type}'"))?;
        let pullup = self.cfg.get_f64(sec, "pullup_resistor", Some(4700.))?;
        let inline = self.cfg.get_f64(sec, "inline_resistor", Some(0.))?;
        Ok(Thermistor::new(pullup, inline, params))
    }

    /// [temperature_sensor NAME]
    pub fn load_temperature_sensor(&mut self, sec: &str) -> PResult<()> {
        let min_temp = self.cfg.get_f64(sec, "min_temp", Some(-273.15))?;
        let max_temp = self.cfg.get_f64(sec, "max_temp", Some(99999999.9))?;
        let sensor_type = self.cfg.get_str(sec, "sensor_type")?;
        let idx = self.obj.sensors.len();
        if sensor_type == "temperature_host" {
            // temperature_host.py: the file opened at the start, read each second from klippy:connect on
            let path = self.cfg.get(sec, "sensor_path").unwrap_or(HOST_TEMP_FILE).to_string();
            if std::fs::File::open(&path).is_err() {
                return Err(format!("Unable to open temperature file '{path}'"));
            }
            let _ = self.cfg.get(sec, "gcode_id");
            self.obj.sensor_order.push(sec.to_string());
            self.obj.sensors.push(TempSensor {
                name: sec.to_string(),
                kind: SensorKind::Host { path },
                adc: usize::MAX,
                min_temp,
                max_temp,
                last_temp: 0.,
                measured_min: f64::INFINITY,
                measured_max: f64::NEG_INFINITY,
            });
            return Ok(());
        }
        let (kind, pin) = if sensor_type == "temperature_mcu" {
            let mcu = self.cfg.get(sec, "sensor_mcu").unwrap_or("mcu").to_string();
            let cfg_adc = |k: &str| crate::bed_mesh::cfg_float(&self.cfg, sec, k, None, Some(0.), Some(1.), None);
            let points = match self.cfg.get_opt_f64(sec, "sensor_temperature1")? {
                None => None,
                Some(temp1) => {
                    let adc1 = cfg_adc("sensor_adc1")?;
                    let second = match self.cfg.get_opt_f64(sec, "sensor_temperature2")? {
                        None => None,
                        Some(temp2) => Some((temp2, cfg_adc("sensor_adc2")?)),
                    };
                    Some(((temp1, adc1), second))
                }
            };
            let m = self.mcu_of(&mcu)?;
            // the calibration follows the MCU's type, known once it has been identified
            (
                SensorKind::Mcu {
                    slope: 1.,
                    base: 0.,
                    mcu: m,
                    points,
                },
                format!("{mcu}:ADC_TEMPERATURE"),
            )
        } else {
            (
                SensorKind::Thermistor(self.thermistor_from(sec)?),
                self.cfg.get_str(sec, "sensor_pin")?,
            )
        };
        let adc = self.sensor_adc(&pin, &kind, min_temp, max_temp, AdcOwner::Sensor(idx))?;
        let _ = self.cfg.get(sec, "gcode_id");
        self.obj.sensor_order.push(sec.to_string());
        self.obj.sensors.push(TempSensor {
            name: sec.to_string(),
            kind,
            adc,
            min_temp,
            max_temp,
            last_temp: 0.,
            measured_min: f64::INFINITY,
            measured_max: f64::NEG_INFINITY,
        });
        Ok(())
    }

    /// temperature_mcu's read16(): a 16-bit word of the chip's memory (debug_read order=1).
    fn mcu_read16(&mut self, mcu: usize, addr: u32) -> PResult<f64> {
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("debug_read order=1 addr={addr}"))
            .map_err(|e| e.to_string())?;
        let m = self.query(mcu, data, "debug_result", None, crate::msgs::Queue::Default, 0, 0)?;
        Ok(m.int("val") as f64)
    }

    /// temperature_mcu's read32(): a 32-bit word (debug_read order=2).
    fn mcu_read32(&mut self, mcu: usize, addr: u32) -> PResult<u32> {
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("debug_read order=2 addr={addr}"))
            .map_err(|e| e.to_string())?;
        let m = self.query(mcu, data, "debug_result", None, crate::msgs::Queue::Default, 0, 0)?;
        Ok(m.int("val") as u32)
    }

    /// Klipper v0.14's handle_mcu_identify() table: the slope and base for the MCU's type, or
    /// its refusal. Besides, Kalico's figures for the GD32 chips (which only Kalico's and the
    /// vendors' builds name as such: mainline Klipper builds a GD32F303 as an STM32F103).
    fn mcu_temp_figures_v014(&mut self, mcu: usize, mcu_type: &str) -> PResult<(f64, f64)> {
        let t = mcu_type;
        let calc_base = |slope: f64, temp: f64, adc: f64| temp - adc * slope;
        let fixed = |slope: f64, temp: f64, volts: f64| (slope, calc_base(slope, temp, volts / 3.3));
        if t.starts_with("rp2") {
            return Ok(fixed(3.3 / -0.001721, 27., 0.706));
        } else if t.starts_with("sam3") {
            return Ok(fixed(3.3 / 0.002650, 27., 0.8));
        } else if t.starts_with("sam4") {
            return Ok(fixed(3.3 / 0.004700, 27., 1.44));
        } else if t.starts_with("same70") {
            return Ok(fixed(3.3 / 0.002330, 25., 0.72));
        } else if t.starts_with("samd21") || t.starts_with("samd51") || t.starts_with("same5") {
            // config_samd21 / config_samd51: the chip's factory calibration row
            let addr = if t.starts_with("samd21") { 0x00806030 } else { 0x00800100 };
            let cal1 = self.mcu_read32(mcu, addr)?;
            let cal2 = self.mcu_read32(mcu, addr + 4)?;
            let get1v = |val: u32| {
                let val = if val & 0x80 != 0 { 0x100 - val } else { val };
                1. - val as f64 / 1000.
            };
            let room_temp = (cal1 & 0xff) as f64 + ((cal1 >> 8) & 0xf) as f64 / 10.;
            let hot_temp = ((cal1 >> 12) & 0xff) as f64 + ((cal1 >> 20) & 0xf) as f64 / 10.;
            let room_1v = get1v((cal1 >> 24) & 0xff);
            let hot_1v = get1v(cal2 & 0xff);
            let room_adc = ((cal2 >> 8) & 0xfff) as f64 * room_1v / (3.3 * 4095.);
            let hot_adc = ((cal2 >> 20) & 0xfff) as f64 * hot_1v / (3.3 * 4095.);
            let slope = (hot_temp - room_temp) / (hot_adc - room_adc);
            return Ok((slope, calc_base(slope, room_temp, room_adc)));
        } else if t.starts_with("stm32f1") {
            return Ok(fixed(3.3 / -0.004300, 25., 1.43));
        } else if t.starts_with("stm32f2") {
            return Ok(fixed(3.3 / 0.002500, 25., 0.76));
        } else if t.starts_with("stm32f070") {
            // config_stm32f070: the f1 slope, the 30 C word as the base
            let slope = 3.3 / -0.004300;
            let r1 = self.mcu_read16(mcu, 0x1FFFF7B8)? / 4095.;
            return Ok((slope, calc_base(slope, 30., r1)));
        } else if let Some((a1, a2, t2, scale)) = stm32_cal(t) {
            // config_stm32f4 / f0x2 / g0 / h723 / h7: the chip's factory calibration words
            let r1 = self.mcu_read16(mcu, a1)? * scale;
            let r2 = self.mcu_read16(mcu, a2)? * scale;
            let slope = (t2 - 30.) / (r2 - r1);
            return Ok((slope, calc_base(slope, 30., r1)));
        } else if t.starts_with("gd32e230x8") {
            // Kalico
            return Ok(fixed(3.3 / -0.004300, 25., 1.45));
        } else if t.starts_with("gd32f303xe") || t.starts_with("gd32f303xb") {
            // Kalico
            return Ok(fixed(3.3 / -0.004100, 25., 1.45));
        }
        Err(format!("MCU temperature not supported on {t}"))
    }

    /// temperature_mcu's handle_mcu_identify(): the slope and base for the MCU's type (Klipper
    /// v0.14's table; Creality's on the Creality profiles), the user's own points, then the
    /// ADC's limits.
    pub fn mcu_sensors_identified(&mut self) -> PResult<()> {
        for i in 0..self.obj.sensors.len() {
            let SensorKind::Mcu { mcu, points, .. } = self.obj.sensors[i].kind else {
                continue;
            };
            let d = self.mcus[mcu].dict.clone();
            let mcu_type = d
                .constants
                .get("MCU")
                .map(|v| v.trim_matches('"').to_string())
                .unwrap_or_default();
            let adc_max = d.constant_f64("ADC_MAX").unwrap_or(4095.);
            let calc_base = |slope: f64, temp: f64, adc: f64| temp - adc * slope;
            let (slope, base) = if !self.profile.creality {
                self.mcu_temp_figures_v014(mcu, &mcu_type)?
            } else if mcu_type.starts_with("gd32f303xe") {
                let s = 3.3 / -0.004100;
                (s, calc_base(s, 25., 1.45 / 3.3))
            } else if mcu_type.starts_with("stm32f2") {
                // config_stm32f2
                let s = 3.3 / 0.002500;
                (s, calc_base(s, 25., 0.76 / 3.3))
            } else if let Some((a1, a2, t2, scale)) = stm32_cal(&mcu_type) {
                // config_stm32f4 / f0x2 / g0 / h7: the chip's factory calibration words, read with debug_read
                let r1 = self.mcu_read16(mcu, a1)? * scale;
                let r2 = self.mcu_read16(mcu, a2)? * scale;
                let s = (t2 - 30.) / (r2 - r1);
                (s, calc_base(s, 30., r1))
            } else if mcu_type.starts_with("stm32f070") {
                // config_stm32f070: the f1 slope, the 30 C word as the base
                let s = 3.3 / -0.004300;
                let r1 = self.mcu_read16(mcu, 0x1FFFF7B8)? / 4095.;
                (s, calc_base(s, 30., r1))
            } else if mcu_type.starts_with("stm32f1") || mcu_type.starts_with("gd32f303") {
                // config_stm32f1
                let s = 3.3 / -0.004300;
                (s, calc_base(s, 25., 1.43 / 3.3))
            } else if mcu_type.starts_with("linux") {
                (1., 0.)
            } else {
                let s = 3.3 / -0.004300;
                (s, calc_base(s, 25., 1.43 / 3.3))
            };
            let _ = adc_max;
            crate::klog!(
                "mcu_temperature '{}' nominal base={base:.6} slope={slope:.6}",
                self.mcus[mcu].name
            );
            // Setup manual base/slope override
            let (mut slope, mut base) = (slope, base);
            if let Some(((temp1, adc1), second)) = points {
                if let Some((temp2, adc2)) = second {
                    slope = (temp2 - temp1) / (adc2 - adc1);
                }
                base = temp1 - adc1 * slope;
            }
            self.obj.sensors[i].kind = SensorKind::Mcu {
                slope,
                base,
                mcu,
                points,
            };
            let (min_t, max_t, adc) = (
                self.obj.sensors[i].min_temp,
                self.obj.sensors[i].max_temp,
                self.obj.sensors[i].adc,
            );
            let a = [
                self.obj.sensors[i].kind.calc_adc(min_t),
                self.obj.sensors[i].kind.calc_adc(max_t),
            ];
            self.adcs[adc].min_sample = a[0].min(a[1]).max(0.);
            self.adcs[adc].max_sample = a[0].max(a[1]).min(1.);
            if self.adcs[adc].max_sample < self.adcs[adc].min_sample {
                self.adcs[adc].max_sample = 1.;
            }
        }
        Ok(())
    }

    // ---- fans (fan.Fan) and pins

    /// fan.Fan(): its PWM pin(s), the motion core's fan; `shutdown_speed` default as the module has it.
    fn setup_fan_cfg(&mut self, sec: &str, default_shutdown: f64) -> PResult<usize> {
        let max_power = self.cfg.get_f64(sec, "max_power", Some(1.))?;
        let kick_start_time = self.cfg.get_f64(sec, "kick_start_time", Some(0.1))?;
        let off_below = self.cfg.get_f64(sec, "off_below", Some(0.))?;
        let cycle_time = self.cfg.get_f64(sec, "cycle_time", Some(0.010))?;
        let hardware = self.cfg.get_bool(sec, "hardware_pwm", Some(false))?.unwrap_or(false);
        let shutdown_speed = self.cfg.get_f64(sec, "shutdown_speed", Some(default_shutdown))?;
        let pin = self.cfg.get_str(sec, "pin")?;
        let pins = self.expand_pins(&pin)?;
        let shutdown_power = shutdown_speed.min(max_power).max(0.);
        let mut pwms = Vec::new();
        for p in &pins {
            let pwm = self.setup_pwm(p)?;
            let o = &mut self.pwms[pwm];
            o.max_duration = 0.;
            o.cycle_time = cycle_time;
            o.hardware = hardware;
            let (mut sv, mut shv) = (0., shutdown_power);
            if o.invert {
                sv = 1. - sv;
                shv = 1. - shv;
            }
            o.start_value = f64::clamp(sv, 0., 1.);
            o.shutdown_value = f64::clamp(shv, 0., 1.);
            o.motion_fan = true;
            pwms.push(pwm);
        }
        // enable_pin: on while the fan turns (fan.Fan._apply_speed())
        let enable = match self.cfg.get(sec, "enable_pin").map(|s| s.to_string()) {
            Some(pin) => {
                let d = self.setup_digital_out(&pin, false)?;
                self.douts[d].max_duration = 0.;
                Some(d)
            }
            None => None,
        };
        let _ = self.cfg.get(sec, "tachometer_pin");
        let idx = self.obj.fans.len();
        self.obj.fans.push(FanCfg {
            motion: 0,
            pwm: pwms[0],
            more_pwms: pwms[1..].to_vec(),
            max_power,
            kick_start_time,
            off_below,
            last_value: 0.,
            enable,
        });
        Ok(idx)
    }

    /// [fan]: the part fan (M106/M107).
    pub fn load_fan(&mut self, sec: &str) -> PResult<()> {
        let f = self.setup_fan_cfg(sec, 0.)?;
        self.part_fan = Some(f);
        self.register_command(
            "M106",
            |p, g| {
                let s = g.get_float(p, "S", Some(255.))?;
                let v = s.clamp(0., 255.) / 255.;
                p.fan_request(p.part_fan.unwrap(), v);
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "M107",
            |p, _| {
                p.fan_request(p.part_fan.unwrap(), 0.);
                Ok(())
            },
            false,
            None,
        )?;
        Ok(())
    }

    /// fan.set_speed_from_command(): at the end of the queued moves; the status shows the
    /// requested speed (last_req_value) at once.
    pub fn fan_request(&mut self, fan: usize, value: f64) {
        let f = &mut self.obj.fans[fan];
        let v = if value < f.off_below { 0. } else { value };
        f.last_value = (v * f.max_power).clamp(0., f.max_power);
        let m = f.motion;
        self.fan_at_last_move(m, value as f32);
    }

    /// [fan_generic NAME]: a fan set by SET_FAN_SPEED (fan_generic.py, mainline v0.14).
    pub fn load_fan_generic(&mut self, sec: &str) -> PResult<()> {
        let fan = self.setup_fan_cfg(sec, 0.)?;
        let fan_name = sec.split_whitespace().last().unwrap_or("").to_string();
        let i = self.obj.generic_fans.len();
        self.obj.generic_fans.push(GenericFan {
            name: sec.to_string(),
            fan,
        });
        self.register_mux_command(
            "SET_FAN_SPEED",
            "FAN",
            Some(&fan_name),
            cmd_set_fan_speed,
            i,
            Some("Sets the speed of a fan"),
        )
    }

    /// [heater_fan NAME]
    pub fn load_heater_fan(&mut self, sec: &str) -> PResult<()> {
        let fan = self.setup_fan_cfg(sec, 1.)?;
        let heaters: Vec<String> = self
            .cfg
            .get(sec, "heater")
            .unwrap_or("extruder")
            .split(',')
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        let heater_temp = self.cfg.get_f64(sec, "heater_temp", Some(50.))?;
        let fan_speed = self.cfg.get_f64(sec, "fan_speed", Some(1.))?;
        self.obj.heater_fans.push(HeaterFan {
            name: sec.to_string(),
            fan,
            heaters,
            heater_temp,
            fan_speed,
            last_speed: 0.,
        });
        Ok(())
    }

    /// [temperature_fan NAME]
    pub fn load_temperature_fan(&mut self, sec: &str) -> PResult<()> {
        let fan = self.setup_fan_cfg(sec, 0.)?;
        let min_temp = self.cfg.get_f64(sec, "min_temp", None)?;
        let max_temp = self.cfg.get_f64(sec, "max_temp", None)?;
        let idx = self.obj.temp_fans.len();
        let th = self.thermistor_from(sec)?;
        let kind = SensorKind::Thermistor(th);
        let pin = self.cfg.get_str(sec, "sensor_pin")?;
        let adc = self.sensor_adc(&pin, &kind, min_temp, max_temp, AdcOwner::TempFan(idx))?;
        let max_speed = self.cfg.get_f64(sec, "max_speed", Some(1.))?;
        let min_speed = self.cfg.get_f64(sec, "min_speed", Some(0.3))?;
        let target = self.cfg.get_f64(sec, "target_temp", Some(40.))?;
        let control = self.cfg.get(sec, "control").unwrap_or("").to_string();
        if control != "watermark" {
            return Err(format!("temperature_fan control '{control}' is not supported yet"));
        }
        let max_delta = self.cfg.get_f64(sec, "max_delta", Some(2.0))?;
        let _ = self.cfg.get(sec, "gcode_id");
        self.obj.sensor_order.push(sec.to_string());
        self.obj.temp_fans.push(TempFan {
            name: sec.to_string(),
            sensor: kind,
            adc,
            fan,
            min_temp,
            max_temp,
            target,
            target_conf: target,
            min_speed,
            max_speed,
            max_delta,
            heating: false,
            last_temp: 0.,
            last_temp_time: 0.,
            next_speed_time: 0.,
            last_speed_value: 0.,
        });
        let short = sec.split_whitespace().last().unwrap_or("").to_string();
        self.register_mux_command(
            "SET_TEMPERATURE_FAN_TARGET",
            "TEMPERATURE_FAN",
            Some(&short),
            cmd_set_temperature_fan_target,
            idx,
            Some("Sets a temperature fan target and fan speed limits"),
        )?;
        Ok(())
    }

    /// [output_pin NAME]
    pub fn load_output_pin(&mut self, sec: &str) -> PResult<()> {
        let is_pwm = self.cfg.get_bool(sec, "pwm", Some(false))?.unwrap_or(false);
        let pin = self.cfg.get_str(sec, "pin")?;
        let scale = if is_pwm {
            self.cfg.get_f64(sec, "scale", Some(1.))?
        } else {
            1.
        };
        let cycle_time = if is_pwm {
            self.cfg.get_f64(sec, "cycle_time", Some(0.100))?
        } else {
            0.100
        };
        let hardware = if is_pwm {
            self.cfg.get_bool(sec, "hardware_pwm", Some(false))?.unwrap_or(false)
        } else {
            false
        };
        if self.cfg.get(sec, "static_value").is_some() {
            return Err("output_pin static_value is not supported yet".into());
        }
        let _ = self.cfg.get(sec, "maximum_mcu_duration");
        let value = self.cfg.get_f64(sec, "value", Some(0.))? / scale;
        let shutdown_value = self.cfg.get_f64(sec, "shutdown_value", Some(0.))? / scale;
        let fan_index = self.obj.fans.len();
        let pwm = if is_pwm {
            let pwm = self.setup_pwm(&pin)?;
            let o = &mut self.pwms[pwm];
            o.cycle_time = cycle_time;
            o.hardware = hardware;
            o.max_duration = 0.;
            let (mut sv, mut shv) = (value, shutdown_value);
            if o.invert {
                sv = 1. - sv;
                shv = 1. - shv;
            }
            o.start_value = f64::clamp(sv, 0., 1.);
            o.shutdown_value = f64::clamp(shv, 0., 1.);
            o.motion_fan = true;
            pwm
        } else {
            // a digital pin, set through the same path (on_ticks 0 or 1)
            let pwm = self.setup_pwm(&pin)?;
            let o = &mut self.pwms[pwm];
            o.digital = true;
            o.max_duration = 0.;
            let inv = o.invert;
            o.start_value = if (value != 0.) != inv { 1. } else { 0. };
            o.shutdown_value = if (shutdown_value != 0.) != inv { 1. } else { 0. };
            o.motion_fan = true;
            pwm
        };
        self.obj.fans.push(FanCfg {
            motion: 0,
            pwm,
            more_pwms: Vec::new(),
            max_power: 1.,
            kick_start_time: 0.,
            off_below: 0.,
            last_value: value,
            enable: None,
        });
        let name = sec.split_whitespace().last().unwrap_or("").to_string();
        let idx = self.obj.output_pins.len();
        self.obj.output_pins.push(OutputPin {
            name: sec.to_string(),
            is_pwm,
            scale,
            last_value: value,
            fan: fan_index,
            cycle_time,
        });
        self.register_mux_command(
            "SET_PIN",
            "PIN",
            Some(&name),
            cmd_set_pin,
            idx,
            Some("Set the value of an output pin"),
        )?;
        Ok(())
    }

    /// [static_digital_output NAME]: pins set once at configuration.
    pub fn load_static_digital_output(&mut self, sec: &str) -> PResult<()> {
        let pins = self.cfg.get_str(sec, "pins")?;
        for p in pins.split(',').map(|s| s.trim()).filter(|s| !s.is_empty()) {
            let d = self.setup_digital_out(p, false)?;
            let inv = self.douts[d].invert;
            self.douts[d].start_value = !inv;
            self.douts[d].shutdown_value = !inv;
            self.douts[d].is_static = true;
        }
        Ok(())
    }

    /// [multi_pin NAME]
    pub fn load_multi_pin(&mut self, sec: &str) -> PResult<()> {
        let name = sec.split_whitespace().last().unwrap_or("").to_string();
        let pins = self.cfg.get_str(sec, "pins")?;
        // each pin as written: one without a chip name is on the main MCU
        // ("nozzle_mcu:PB5,PB2" is the nozzle board's PB5 and the main board's PB2)
        let list: Vec<String> = pins
            .split(',')
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        self.obj.multi_pins.push((name, list));
        Ok(())
    }

    /// [filament_switch_sensor NAME]
    pub fn load_filament_sensor(&mut self, sec: &str) -> PResult<()> {
        let pin = self.cfg.get_str(sec, "switch_pin")?;
        let p = mkl_config::pins::parse_pin(&pin, true, true)?;
        let mcu = self.mcu_of(&p.chip)?;
        let pause_on_runout = self.cfg.get_bool(sec, "pause_on_runout", Some(true))?.unwrap_or(true);
        let runout_gcode = match self.cfg.get(sec, "runout_gcode").map(|s| s.to_string()) {
            Some(t) => Some(self.add_template(&format!("{sec}:runout_gcode"), &t)?),
            None => None,
        };
        let insert_gcode = match self.cfg.get(sec, "insert_gcode").map(|s| s.to_string()) {
            Some(t) => Some(self.add_template(&format!("{sec}:insert_gcode"), &t)?),
            None => None,
        };
        let pause_delay = self.cfg.get_f64(sec, "pause_delay", Some(0.5))?;
        let event_delay = self.cfg.get_f64(sec, "event_delay", Some(3.))?;
        let idx = self.obj.filament.len();
        self.obj.filament.push(FilamentSensor {
            name: sec.to_string(),
            mcu,
            pin: p.pin,
            pullup: p.pullup,
            invert: p.invert,
            oid: None,
            ack_count: 0,
            last_button: 0,
            last_state: None,
            filament_present: false,
            enabled: true,
            pause_on_runout,
            runout_gcode,
            insert_gcode,
            pause_delay,
            event_delay,
            min_event_time: 0,
        });
        self.mcus[mcu].callbacks.push(Cb::Buttons(idx));
        let short = sec.split_whitespace().last().unwrap_or("").to_string();
        self.register_mux_command(
            "QUERY_FILAMENT_SENSOR",
            "SENSOR",
            Some(&short),
            cmd_query_filament_sensor,
            idx,
            Some("Query the status of the Filament Sensor"),
        )?;
        self.register_mux_command(
            "SET_FILAMENT_SENSOR",
            "SENSOR",
            Some(&short),
            cmd_set_filament_sensor,
            idx,
            Some("Sets the filament sensor on/off"),
        )?;
        Ok(())
    }

    /// MCU_buttons.handle_buttons_state(): acknowledge the new states, then each one.
    pub fn handle_buttons_state(&mut self, board: BoardId, msg: &mkl_proto::Msg) {
        let oid = msg.int("oid") as u8;
        let Some(i) = self
            .obj
            .filament
            .iter()
            .position(|f| f.oid == Some(oid) && self.mcus[f.mcu].board == board)
        else {
            return;
        };
        let ack_count = self.obj.filament[i].ack_count as i64;
        let mut ack_diff = (ack_count - msg.int("ack_count")) & 0xff;
        if ack_diff & 0x80 != 0 {
            ack_diff -= 0x100;
        }
        let msg_ack_count = ack_count - ack_diff;
        let buttons = msg.bytes("state").to_vec();
        let new_count = msg_ack_count + buttons.len() as i64 - ack_count;
        if new_count <= 0 {
            return;
        }
        let new_buttons = buttons[buttons.len() - new_count as usize..].to_vec();
        let mcu = self.obj.filament[i].mcu;
        let _ = self.send_text(mcu, &format!("buttons_ack oid={oid} count={new_count}"));
        self.obj.filament[i].ack_count = (ack_count + new_count) as u32;
        for b in new_buttons {
            // handle_button(): the inverted pins, then the callback on a change
            let button = (b as u32) ^ (self.obj.filament[i].invert as u32);
            let changed = button ^ self.obj.filament[i].last_button;
            self.obj.filament[i].last_button = button;
            if changed & 1 != 0 {
                self.filament_note(i, button & 1 != 0);
            }
        }
    }

    /// RunoutHelper.note_filament_present()
    fn filament_note(&mut self, i: usize, present: bool) {
        let f = &mut self.obj.filament[i];
        if Some(present) == f.last_state && f.filament_present == present {
            return;
        }
        f.last_state = Some(present);
        if present == f.filament_present {
            return;
        }
        f.filament_present = present;
        let t = now();
        let printing = if self.profile.creality {
            self.obj.print_stats.as_ref().is_some_and(|p| p.state == "printing")
        } else {
            self.obj.idle.as_ref().is_some_and(|x| x.state == "Printing")
        };
        let f = &self.obj.filament[i];
        if !self.kx.is_printer_ready || !f.enabled || t < f.min_event_time {
            return;
        }
        let name = f.name.split_whitespace().last().unwrap_or("").to_string();
        if present {
            if !printing {
                if let Some(tmpl) = f.insert_gcode {
                    self.obj.filament[i].min_event_time = NEVER;
                    klog!("Filament Sensor {name}: insert event detected");
                    let script = self.render_template_simple(tmpl).unwrap_or_default();
                    self.queue_script(script, None);
                    self.obj.filament[i].min_event_time = now() + mkl_time::secs(self.obj.filament[i].event_delay);
                }
            }
        } else if printing {
            klog!("Filament Sensor {name}: runout event detected");
            let mut script = String::new();
            if f.pause_on_runout {
                script.push_str("PAUSE\n");
            }
            if let Some(tmpl) = f.runout_gcode {
                script.push_str(&self.render_template_simple(tmpl).unwrap_or_default());
            }
            self.obj.filament[i].min_event_time = now() + mkl_time::secs(self.obj.filament[i].event_delay);
            if !script.is_empty() {
                self.queue_script(script, None);
            }
        }
    }

    // ---- readings

    /// temperature_host's _sample_pi_temperature(): the file's millidegrees, checked against the
    /// sensor's limits (a reading outside them shuts the printer down), as a reading of the sensor.
    pub fn host_temp_timer(p: &mut Printer, i: usize, t: u64) -> u64 {
        let SensorKind::Host { path } = &p.obj.sensors[i].kind else {
            return NEVER;
        };
        let temp = match std::fs::read_to_string(path).ok().and_then(|s| s.trim().parse::<f64>().ok()) {
            Some(v) => v / 1000.0,
            None => {
                klog!("temperature_host: Error reading data");
                p.obj.sensors[i].last_temp = 0.;
                return NEVER;
            }
        };
        let (min_t, max_t) = (p.obj.sensors[i].min_temp, p.obj.sensors[i].max_temp);
        if temp < min_t {
            p.invoke_shutdown(&format!(
                "HOST temperature {temp:.1} below minimum temperature of {min_t:.1}."
            ));
        }
        if temp > max_t {
            p.invoke_shutdown(&format!(
                "HOST temperature {temp:.1} above maximum temperature of {max_t:.1}."
            ));
        }
        p.adc_temperature(AdcOwner::Sensor(i), t, temp);
        t + HOST_REPORT_TIME
    }

    /// A temperature sensor or temperature fan's reading.
    pub fn adc_temperature(&mut self, owner: AdcOwner, read_time: u64, v: f64) {
        match owner {
            AdcOwner::Sensor(s) => {
                let x = &mut self.obj.sensors[s];
                let t = x.kind.calc_temp(v);
                x.last_temp = t;
                if t != 0. {
                    x.measured_min = x.measured_min.min(t);
                    x.measured_max = x.measured_max.max(t);
                }
            }
            AdcOwner::TempFan(f) => {
                let t = self.obj.temp_fans[f].sensor.calc_temp(v);
                self.temp_fan_callback(f, secs(read_time), t);
            }
            _ => {}
        }
    }

    /// temperature_fan: watermark control on each reading.
    fn temp_fan_callback(&mut self, f: usize, read_time: f64, temp: f64) {
        let x = &mut self.obj.temp_fans[f];
        x.last_temp = temp;
        x.last_temp_time = read_time;
        let target = x.target;
        // ControlBangBang (temperature_fan.py): cools above the target
        if x.heating && temp <= target - x.max_delta {
            x.heating = false;
        } else if !x.heating && temp >= target + x.max_delta {
            x.heating = true;
        }
        let value = if x.heating { x.max_speed } else { 0. };
        // set_speed()
        let mut value = if value <= 0. {
            0.
        } else if value < x.min_speed {
            x.min_speed
        } else {
            value
        };
        if x.target <= 0. {
            value = 0.;
        }
        if (read_time < x.next_speed_time || x.last_speed_value == 0.) && (value - x.last_speed_value).abs() < 0.05 {
            return;
        }
        let speed_time = read_time + REPORT_TIME;
        x.next_speed_time = speed_time + 0.75 * 10.;
        x.last_speed_value = value;
        let fan = x.fan;
        self.fan_set_speed(fan, mkl_time::secs(speed_time), value);
    }

    /// fan.set_speed(print_time, value) through the motion core.
    pub fn fan_set_speed(&mut self, fan: usize, print_time: u64, value: f64) {
        let f = &mut self.obj.fans[fan];
        let v = if value < f.off_below { 0. } else { value };
        f.last_value = (v * f.max_power).clamp(0., f.max_power);
        let m = f.motion;
        self.motion(ToMotion::FanSpeedAt {
            fan: m,
            print_time,
            value: value as f32,
        });
    }

    // ---- timers

    /// heater_fan's once-a-second check.
    pub fn heater_fans_timer(p: &mut Printer, _arg: usize, t: u64) -> u64 {
        for i in 0..p.obj.heater_fans.len() {
            let hf = &p.obj.heater_fans[i];
            let mut speed = 0.;
            for h in &hf.heaters {
                if let Ok(hi) = p.heater_index(h) {
                    let (cur, target) = p.heater_get_temp(hi);
                    if target != 0. || cur > hf.heater_temp {
                        speed = hf.fan_speed;
                    }
                }
            }
            if speed != p.obj.heater_fans[i].last_speed {
                p.obj.heater_fans[i].last_speed = speed;
                let pt = p.est_print_time(now()) + PIN_MIN_TIME;
                let fan = p.obj.heater_fans[i].fan;
                p.fan_set_speed(fan, pt, speed);
            }
        }
        t + HOST_HZ
    }

    /// idle_timeout's state: Printing while moves are queued, Ready after, Idle after the timeout.
    pub fn idle_timer(p: &mut Printer, _arg: usize, t: u64) -> u64 {
        let Some(idle) = &p.obj.idle else { return NEVER };
        let busy = p.kx.mutex_held > 0 || !p.th.lookahead.queue.is_empty();
        let est = p.est_print_time(t);
        let pt = p.shared.lock().unwrap().print_time;
        let moving = pt > est;
        let state = idle.state.clone();
        if busy || moving {
            if state != "Printing" {
                p.obj.idle.as_mut().unwrap().state = "Printing".into();
                p.obj.idle.as_mut().unwrap().last_print_start = t;
            }
            return t + ms(500);
        }
        if state == "Printing" {
            let i = p.obj.idle.as_mut().unwrap();
            i.state = "Ready".into();
            i.last_print_start = t;
            return t + ms(500);
        }
        if state == "Ready" {
            let i = p.obj.idle.as_ref().unwrap();
            if secs(t - i.last_print_start) >= i.timeout {
                if let Some(tmpl) = i.idle_gcode {
                    let script = p.render_template_simple(tmpl).unwrap_or_default();
                    p.queue_script(script, None);
                }
                p.obj.idle.as_mut().unwrap().state = "Idle".into();
            }
        }
        t + ms(500)
    }

    pub fn load_idle_timeout(&mut self, sec: &str) -> PResult<()> {
        let timeout = self.cfg.get_f64(sec, "timeout", Some(600.))?;
        let gcode = self.cfg.get(sec, "gcode").unwrap_or("\nTURN_OFF_HEATERS\nM84\n").to_string();
        let t = self.add_template(&format!("{sec}:gcode"), &gcode)?;
        self.obj.idle = Some(IdleTimeout {
            state: "Idle".into(),
            timeout,
            idle_gcode: Some(t),
            last_print_start: 0,
        });
        self.register_command(
            "SET_IDLE_TIMEOUT",
            |p, g| {
                let cur = p.obj.idle.as_ref().map(|i| i.timeout).unwrap_or(600.);
                let t = g.get_float_lim(p, "TIMEOUT", Some(cur), None, None, Some(0.), None)?;
                if let Some(i) = p.obj.idle.as_mut() {
                    i.timeout = t;
                }
                p.respond_info(&format!("idle_timeout: Timeout set to {t:.2} s"), true);
                Ok(())
            },
            false,
            Some("Set the idle timeout in seconds"),
        )?;
        Ok(())
    }

    // ---- status of these objects

    pub fn objects_status(&mut self, name: &str, eventtime: u64) -> Option<Value> {
        let r2 = |x: f64| (x * 100.).round() / 100.;
        if let Some(s) = self.obj.sensors.iter().find(|s| s.name == name) {
            let (mn, mx) = if s.measured_min.is_finite() {
                (s.measured_min, s.measured_max)
            } else {
                (0., 0.)
            };
            return Some(Value::dict(vec![
                ("temperature", Value::Float(r2(s.last_temp))),
                ("measured_min_temp", Value::Float(r2(mn))),
                ("measured_max_temp", Value::Float(r2(mx))),
            ]));
        }
        if let Some(f) = self.obj.temp_fans.iter().find(|f| f.name == name) {
            let speed = self.obj.fans[f.fan].last_value;
            return Some(Value::dict(vec![
                ("speed", Value::Float(speed)),
                ("rpm", Value::None),
                ("temperature", Value::Float(r2(f.last_temp))),
                ("target", Value::Float(f.target)),
            ]));
        }
        if name == "save_variables" {
            if let Some(v) = self.save_variables_status() {
                return Some(v);
            }
        }
        if let Some(f) = self.obj.generic_fans.iter().find(|f| f.name == name) {
            return Some(Value::dict(vec![
                ("speed", Value::Float(self.obj.fans[f.fan].last_value)),
                ("rpm", Value::None),
            ]));
        }
        if let Some(f) = self.obj.heater_fans.iter().find(|f| f.name == name) {
            return Some(Value::dict(vec![
                ("speed", Value::Float(self.obj.fans[f.fan].last_value)),
                ("rpm", Value::None),
            ]));
        }
        if name == "fan" {
            if let Some(f) = self.part_fan {
                return Some(Value::dict(vec![
                    ("speed", Value::Float(self.obj.fans[f].last_value)),
                    ("rpm", Value::None),
                ]));
            }
        }
        if let Some(o) = self.obj.output_pins.iter().find(|o| o.name == name) {
            return Some(Value::dict(vec![("value", Value::Float(o.last_value))]));
        }
        if let Some(f) = self.obj.filament.iter().find(|f| f.name == name) {
            return Some(Value::dict(vec![
                ("filament_detected", Value::Bool(f.filament_present)),
                ("enabled", Value::Bool(f.enabled)),
            ]));
        }
        match name {
            "idle_timeout" => self.obj.idle.as_ref().map(|i| {
                let pt = if i.state == "Printing" {
                    secs(eventtime.saturating_sub(i.last_print_start))
                } else {
                    0.
                };
                Value::dict(vec![
                    ("state", Value::from(i.state.as_str())),
                    ("printing_time", Value::Float(pt)),
                ])
            }),
            "print_stats" => self.print_stats_status(eventtime),
            "virtual_sdcard" => self.vsd_status(),
            "pause_resume" => self
                .obj
                .pause_resume
                .map(|p| Value::dict(vec![("is_paused", Value::Bool(p))])),
            "display_status" => {
                let mut progress = self.obj.display_status.as_ref()?.progress;
                let message = self.obj.display_status.as_ref()?.message.clone();
                if progress.is_some() && eventtime > self.obj.display_status.as_ref()?.expire_progress {
                    let printing = self.obj.idle.as_ref().is_some_and(|i| i.state == "Printing");
                    if !printing {
                        self.obj.display_status.as_mut()?.progress = None;
                        progress = None;
                    }
                }
                let progress = match progress {
                    Some(p) => p,
                    None => self.vsd_progress(),
                };
                Some(Value::dict(vec![
                    ("progress", Value::Float(progress)),
                    ("message", message.map(Value::from).unwrap_or(Value::None)),
                ]))
            }
            "exclude_object" if self.obj.has_exclude_object => self.exclude_object_status(),
            _ => None,
        }
    }

    pub fn objects_names(&self) -> Vec<String> {
        let mut v = Vec::new();
        for s in &self.obj.sensors {
            v.push(s.name.clone());
        }
        for f in &self.obj.temp_fans {
            v.push(f.name.clone());
        }
        for f in &self.obj.heater_fans {
            v.push(f.name.clone());
        }
        for f in &self.obj.generic_fans {
            v.push(f.name.clone());
        }
        if self.obj.save_variables.is_some() {
            v.push("save_variables".into());
        }
        for o in &self.obj.output_pins {
            v.push(o.name.clone());
        }
        for f in &self.obj.filament {
            v.push(f.name.clone());
        }
        if self.part_fan.is_some() {
            v.push("fan".into());
        }
        for (n, on) in [
            ("idle_timeout", self.obj.idle.is_some()),
            ("print_stats", self.obj.print_stats.is_some()),
            ("virtual_sdcard", self.obj.vsd_path.is_some()),
            ("pause_resume", self.obj.pause_resume.is_some()),
            ("display_status", self.obj.display_status.is_some()),
            ("exclude_object", self.obj.has_exclude_object),
        ] {
            if on {
                v.push(n.into());
            }
        }
        v
    }

    pub fn has_temperature_sensor(&self, name: &str) -> bool {
        self.heater_index(name).is_ok()
            || self.obj.sensors.iter().any(|s| s.name == name)
            || self.obj.temp_fans.iter().any(|s| s.name == name)
    }

    pub fn sensor_temperature(&self, name: &str) -> Option<f64> {
        if let Ok(h) = self.heater_index(name) {
            return Some(self.heater_get_temp(h).0);
        }
        if let Some(s) = self.obj.sensors.iter().find(|s| s.name == name) {
            return Some(s.last_temp);
        }
        self.obj.temp_fans.iter().find(|s| s.name == name).map(|s| s.last_temp)
    }
}

// ---- pause_resume (Copyright (C) 2019 Eric Callahan <arksine.code@gmail.com>, with
// Creality's keys and power-loss file in the creality-k1 profile)

impl Printer {
    pub fn load_pause_resume(&mut self, sec: &str) -> PResult<()> {
        let v = self.cfg.get_f64(sec, "recover_velocity", Some(50.))?;
        self.obj.pause_resume = Some(false);
        self.obj.recover_velocity = v;
        self.register_command("PAUSE", cmd_pause, false, Some("Pauses the current print"))?;
        self.register_command("RESUME", cmd_resume, false, Some("Resumes the print from a pause"))?;
        self.register_command(
            "CLEAR_PAUSE",
            |p, _| {
                p.obj.pause_resume = Some(false);
                p.obj.pause_command_sent = false;
                Ok(())
            },
            false,
            Some("Clears the current paused state without resuming the print"),
        )?;
        self.register_command("CANCEL_PRINT", cmd_cancel_print, false, Some("Cancel the current print"))?;
        Ok(())
    }

    /// send_pause_command(): the print from the virtual SD card pauses, else the host is told.
    pub fn send_pause_command(&mut self) {
        if !self.obj.pause_command_sent {
            if self.vsd_is_active() {
                self.obj.sd_paused = true;
                self.vsd_do_pause();
            } else {
                self.obj.sd_paused = false;
                self.respond_info("action:paused", true);
            }
            self.obj.pause_command_sent = true;
        }
    }

    /// send_resume_command()
    fn send_resume_command(&mut self) -> PResult<()> {
        if self.obj.sd_paused {
            if let Some(v) = self.vsd.as_mut() {
                v.do_resume_status = true;
            }
            self.vsd_do_resume()?;
            self.obj.sd_paused = false;
        } else {
            self.respond_info("action:resumed", true);
        }
        self.obj.pause_command_sent = false;
        Ok(())
    }
}

fn cmd_pause(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.obj.pause_resume == Some(true) {
        let m = p.cx_raw(
            r#"{"code":"key211", "msg": "Print already paused", "values": []}"#.into(),
            "Print already paused".into(),
        );
        p.respond_info(&m, true);
        return Ok(());
    }
    p.send_pause_command();
    p.run_script("SAVE_GCODE_STATE NAME=PAUSE_STATE")?;
    p.obj.pause_resume = Some(true);
    if p.profile.creality {
        crate::creality::report_information("key601");
    }
    Ok(())
}

fn cmd_resume(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if p.obj.pause_resume != Some(true) {
        let m = p.cx_raw(
            r#"{"code": "key16", "msg": "Print is not paused, resume aborted"}"#.into(),
            "Print is not paused, resume aborted".into(),
        );
        p.respond_info(&m, true);
        return Ok(());
    }
    let velocity = g.get_float(p, "VELOCITY", Some(p.obj.recover_velocity))?;
    p.run_script(&format!(
        "RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=1 MOVE_SPEED={velocity:.4}"
    ))?;
    p.send_resume_command()?;
    p.obj.pause_resume = Some(false);
    if p.profile.creality {
        let path = format!("{}/print_file_name.json", crate::creality::USERDATA);
        if let Some(mut j) = std::fs::read_to_string(&path)
            .ok()
            .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        {
            if let Some(o) = j.as_object_mut() {
                o.insert("variable_z_safe_pause".into(), serde_json::json!(0));
            }
            let _ = std::fs::write(&path, crate::klippy::py_json_dumps(&j));
        }
        crate::creality::report_information("key602");
    }
    Ok(())
}

fn cmd_cancel_print(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.vsd_is_active() || p.obj.sd_paused {
        p.vsd_do_cancel();
    } else {
        p.respond_info("action:cancel", true);
    }
    p.obj.pause_resume = Some(false);
    p.obj.pause_command_sent = false;
    if p.profile.creality {
        crate::creality::report_information("key603");
    }
    Ok(())
}

fn cmd_set_pin(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let i = g.arg;
    let (scale, is_pwm, fan) = (
        p.obj.output_pins[i].scale,
        p.obj.output_pins[i].is_pwm,
        p.obj.output_pins[i].fan,
    );
    let value = g.get_float_lim(p, "VALUE", None, Some(0.), Some(scale), None, None)? / scale;
    let _cycle = g.get_float_lim(
        p,
        "CYCLE_TIME",
        Some(p.obj.output_pins[i].cycle_time),
        None,
        Some(5.),
        Some(0.),
        None,
    )?;
    if !is_pwm && value != 0. && value != 1. {
        return Err("Invalid pin value".into());
    }
    p.obj.output_pins[i].last_value = value;
    p.obj.fans[fan].last_value = value;
    let m = p.obj.fans[fan].motion;
    p.fan_at_last_move(m, value as f32);
    Ok(())
}

/// SET_FAN_SPEED FAN= SPEED= (fan_generic). TEMPLATE needs display templates, not ported yet.
fn cmd_set_fan_speed(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let speed = g.get_raw("SPEED").is_some();
    let template = g.get_raw("TEMPLATE").is_some();
    if speed == template {
        return Err("SET_FAN_SPEED must specify SPEED or TEMPLATE".into());
    }
    if template {
        return Err("SET_FAN_SPEED TEMPLATE is not supported yet".into());
    }
    let value = g.get_float_lim(p, "SPEED", None, Some(0.), None, None, None)?;
    let fan = p.obj.generic_fans[g.arg].fan;
    p.fan_request(fan, value);
    Ok(())
}

fn cmd_set_temperature_fan_target(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let i = g.arg;
    let conf = p.obj.temp_fans[i].target_conf;
    let temp = g.get_float(p, "TARGET", Some(conf))?;
    let (mn, mx) = (p.obj.temp_fans[i].min_temp, p.obj.temp_fans[i].max_temp);
    if temp != 0. && (temp < mn || temp > mx) {
        let name = p.obj.temp_fans[i].name.split_whitespace().last().unwrap_or("").to_string();
        return Err(p.cx_raw(
            format!(
                r#"{{"code":"key339", "msg":"TemperatureFan {name} Requested temperature ({temp:.1}) out of range ({mn:.1}:{mx:.1})", "values":["{name}", {temp:.1}, {mn:.1}, {mx:.1}]}}"#
            ),
            format!("Requested temperature ({temp:.1}) out of range ({mn:.1}:{mx:.1})"),
        ));
    }
    let min_speed = g.get_float(p, "MIN_SPEED", Some(p.obj.temp_fans[i].min_speed))?;
    let max_speed = g.get_float(p, "MAX_SPEED", Some(p.obj.temp_fans[i].max_speed))?;
    if min_speed > max_speed {
        return Err(format!(
            "Requested min speed ({min_speed:.1}) is greater than max speed ({max_speed:.1})"
        ));
    }
    let f = &mut p.obj.temp_fans[i];
    f.target = temp;
    f.min_speed = min_speed.clamp(0., 1.);
    f.max_speed = max_speed.clamp(0., 1.);
    Ok(())
}

fn cmd_query_filament_sensor(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let f = &p.obj.filament[g.arg];
    let name = f.name.split_whitespace().last().unwrap_or("");
    let msg = if f.filament_present {
        format!("Filament Sensor {name}: filament detected")
    } else {
        format!("Filament Sensor {name}: filament not detected")
    };
    p.respond_info(&msg, true);
    Ok(())
}

fn cmd_set_filament_sensor(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let e = g.get_int(p, "ENABLE", Some(1))?;
    p.obj.filament[g.arg].enabled = e != 0;
    Ok(())
}

/// temperature_mcu's chips with factory calibration words: (address at 30 C, address at the upper point, that
/// point's temperature, the scale from the word to the ADC fraction), by the MCU's name as Klipper matches it.
fn stm32_cal(mcu_type: &str) -> Option<(u32, u32, f64, f64)> {
    let t = mcu_type;
    if t.starts_with("stm32f4") {
        Some((0x1FFF7A2C, 0x1FFF7A2E, 110., 1. / 4095.))
    } else if t.starts_with("stm32f042") || t.starts_with("stm32f072") {
        Some((0x1FFFF7B8, 0x1FFFF7C2, 110., 1. / 4095.))
    } else if t.starts_with("stm32g0") || t.starts_with("stm32g4") || t.starts_with("stm32l4") {
        Some((0x1FFF75A8, 0x1FFF75CA, 130., 3.0 / (3.3 * 4095.)))
    } else if t.starts_with("stm32h723") {
        Some((0x1FF1E820, 0x1FF1E840, 130., 1. / 4095.))
    } else if t.starts_with("stm32h7") {
        Some((0x1FF1E820, 0x1FF1E840, 110., 1. / 65535.))
    } else {
        None
    }
}
