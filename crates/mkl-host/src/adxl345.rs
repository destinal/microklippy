// The ADXL345 accelerometer on an SPI bus of a board: its set-up, the bulk
// readings the board streams (adxl345_data), the chip-to-board clock
// regression that dates each sample, and the clients that collect samples
// (the resonance tests, ACCELEROMETER_QUERY, Creality's getAdxl345Status).
//
// Follows Klipper's klippy/extras/adxl345.py, bus.py (MCU_SPI) and
// motion_report.py (APIDumpHelper) (Copyright (C) 2018-2021 Kevin O'Connor
// <kevin@koconnor.net>), GPLv3, as Creality ship them in the K1 firmware
// 1.3.3.46: their error keys, and the getAdxl345Status endpoint the screen's
// self-check asks whether the chip answers with.

use crate::clock::now;
use crate::gcode::GCmd;
use crate::klippy::NEVER;
use crate::msgs::Queue;
use crate::printer::{PResult, Printer};
use mkl_time::{ms, HOST_HZ};

const REG_DEVID: u8 = 0x00;
const REG_BW_RATE: u8 = 0x2C;
const REG_POWER_CTL: u8 = 0x2D;
const REG_DATA_FORMAT: u8 = 0x31;
const REG_FIFO_CTL: u8 = 0x38;
const REG_MOD_READ: u8 = 0x80;
const ADXL345_DEV_ID: u8 = 0xe5;
const SET_FIFO_CTL: u8 = 0x90;
const FREEFALL_ACCEL: f64 = 9.80665 * 1000.;
const SCALE_XY: f64 = 0.003774 * FREEFALL_ACCEL;
const SCALE_Z: f64 = 0.003906 * FREEFALL_ACCEL;
const MIN_MSG_TIME: f64 = 0.100;
const BYTES_PER_SAMPLE: usize = 5;
const SAMPLES_PER_BLOCK: i64 = 10;
/// the chip's APIDumpHelper update interval
const UPDATE_INTERVAL: u64 = ms(100);

fn query_rate_code(rate: i64) -> Option<u8> {
    Some(match rate {
        25 => 0x8,
        50 => 0x9,
        100 => 0xa,
        200 => 0xb,
        400 => 0xc,
        800 => 0xd,
        1600 => 0xe,
        3200 => 0xf,
        _ => return None,
    })
}

pub fn hexbytes(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

/// A board's SPI device (bus.MCU_SPI): config_spi when created, the bus set-up in the
/// config callbacks.
pub struct Spi {
    pub mcu: usize,
    pub oid: u8,
    pub queue: Queue,
    /// spi_set_software_bus / spi_set_bus, sent from the config callbacks
    pub bus_cmd: String,
    /// software SPI: spi_set_sw_bus with pulse_ticks where the board has it (config_fmt_ticks)
    pub sw_ticks_cmd: Option<String>,
    pub speed: i64,
}

/// ClockSyncRegression: the board's clock as a linear function of the chip's sample count.
#[derive(Default, Clone, Copy)]
pub struct ClockSyncRegression {
    chip_clock_smooth: f64,
    decay: f64,
    last_chip_clock: f64,
    last_exp_mcu_clock: f64,
    mcu_clock_avg: f64,
    mcu_clock_variance: f64,
    chip_clock_avg: f64,
    chip_clock_covariance: f64,
}

impl ClockSyncRegression {
    pub fn new(chip_clock_smooth: f64) -> Self {
        ClockSyncRegression {
            chip_clock_smooth,
            decay: 1. / 20.,
            ..Default::default()
        }
    }
    pub fn reset(&mut self, mcu_clock: f64, chip_clock: f64) {
        self.mcu_clock_avg = mcu_clock;
        self.chip_clock_avg = chip_clock;
        self.mcu_clock_variance = 0.;
        self.chip_clock_covariance = 0.;
        self.last_chip_clock = 0.;
        self.last_exp_mcu_clock = 0.;
    }
    pub fn update(&mut self, mcu_clock: f64, chip_clock: f64) {
        let decay = self.decay;
        let diff_mcu = mcu_clock - self.mcu_clock_avg;
        self.mcu_clock_avg += decay * diff_mcu;
        self.mcu_clock_variance = (1. - decay) * (self.mcu_clock_variance + diff_mcu * diff_mcu * decay);
        let diff_chip = chip_clock - self.chip_clock_avg;
        self.chip_clock_avg += decay * diff_chip;
        self.chip_clock_covariance = (1. - decay) * (self.chip_clock_covariance + diff_mcu * diff_chip * decay);
    }
    pub fn set_last_chip_clock(&mut self, chip_clock: f64) {
        let (base_mcu, base_chip, inv_cfreq) = self.get_clock_translation();
        self.last_chip_clock = chip_clock;
        self.last_exp_mcu_clock = base_mcu + (chip_clock - base_chip) * inv_cfreq;
    }
    pub fn get_clock_translation(&self) -> (f64, f64, f64) {
        let inv_chip_freq = self.mcu_clock_variance / self.chip_clock_covariance;
        if self.last_chip_clock == 0. {
            return (self.mcu_clock_avg, self.chip_clock_avg, inv_chip_freq);
        }
        let s_chip_clock = self.last_chip_clock + self.chip_clock_smooth;
        let scdiff = s_chip_clock - self.chip_clock_avg;
        let s_mcu_clock = self.mcu_clock_avg + scdiff * inv_chip_freq;
        let mdiff = s_mcu_clock - self.last_exp_mcu_clock;
        let s_inv_chip_freq = mdiff / self.chip_clock_smooth;
        (self.last_exp_mcu_clock, self.last_chip_clock, s_inv_chip_freq)
    }
}

/// An internal client of the chip's dump helper (InternalDumpClient): the sample batches it got.
#[derive(Default)]
pub struct DumpClient {
    pub msgs: Vec<Vec<[f64; 4]>>,
    pub done: bool,
}

pub struct Adxl345 {
    pub name: String,
    pub base_name: String,
    pub spi: usize,
    pub oid: u8,
    pub axes_map: [(usize, f64); 3],
    pub data_rate: i64,
    pub query_rate: i64,
    raw: Vec<(i64, Vec<u8>)>,
    last_sequence: i64,
    max_query_duration: i64,
    last_limit_count: i64,
    last_error_count: i64,
    sync: ClockSyncRegression,
    /// the dump helper: its clients (indices into Accel::clients), timer, state
    clients: Vec<usize>,
    is_started: bool,
    timer: usize,
    /// ACCELEROMETER_MEASURE's running client
    bg_client: Option<QueryHelper>,
}

/// All accelerometers and their clients (the printer's `accel`).
#[derive(Default)]
pub struct Accel {
    pub spis: Vec<Spi>,
    pub chips: Vec<Adxl345>,
    pub clients: Vec<Option<DumpClient>>,
    pub tester: Option<crate::resonance::ResonanceTester>,
    /// [resonance_tester] on the mainline profile (Klipper v0.14's)
    pub tester14: Option<crate::resonance_v014::Tester>,
    /// input_shaper.disable_shaping() is in force (resonance tests)
    pub shaping_disabled: bool,
}

/// AccelQueryHelper: one measurement between two print times.
pub struct QueryHelper {
    pub client: usize,
    pub request_start_time: f64,
    pub request_end_time: f64,
    pub chip_name: String,
}

fn secs(t: u64) -> f64 {
    t as f64 / HOST_HZ as f64
}

impl Printer {
    pub fn accel_chip(&self, name: &str) -> Option<usize> {
        self.accel
            .chips
            .iter()
            .position(|c| c.name == name || format!("{} {}", c.base_name, c.name) == name)
    }

    /// bus.MCU_SPI_from_config(config, 3, default_speed=5000000)
    fn load_spi(&mut self, sec: &str, mode: i64, default_speed: i64) -> PResult<usize> {
        let cs = self.cfg.get_str(sec, "cs_pin")?;
        let p = mkl_config::pins::parse_pin(&cs, false, false)?;
        let mcu = self.mcu_of(&p.chip)?;
        let speed = self.cfg.get_i64(sec, "spi_speed", Some(default_speed))?;
        if speed < 100000 {
            return Err(format!("Option 'spi_speed' in section '{sec}' must have minimum of 100000"));
        }
        let sw = if self.cfg.get(sec, "spi_software_sclk_pin").is_some() {
            let mut pins = Vec::new();
            for n in ["miso", "mosi", "sclk"] {
                let d = self.cfg.get_str(sec, &format!("spi_software_{n}_pin"))?;
                let sp = mkl_config::pins::parse_pin(&d, false, false)?;
                if self.mcu_of(&sp.chip)? != mcu {
                    return Err(self.cx("key231", &format!("{sec} spi pins must be on same mcu"), &[sec], None));
                }
                pins.push(self.mcus[mcu].resolve_pin(&sp.pin)?);
            }
            Some(pins)
        } else {
            None
        };
        let bus = if sw.is_none() {
            self.cfg.get(sec, "spi_bus").map(|s| s.to_string())
        } else {
            None
        };
        let oid = self.mcus[mcu].create_oid_pub();
        let pin = self.mcus[mcu].resolve_pin(&p.pin)?;
        if pin == "None" {
            self.mcus[mcu].config_cmds.push(format!("config_spi_without_cs oid={oid}"));
        } else {
            self.mcus[mcu]
                .config_cmds
                .push(format!("config_spi oid={oid} pin={pin} cs_active_high=0"));
        }
        let sw_ticks_cmd = sw.as_ref().map(|p| {
            format!(
                "spi_set_sw_bus oid={oid} miso_pin={} mosi_pin={} sclk_pin={} mode={mode} pulse_ticks=",
                p[0], p[1], p[2]
            )
        });
        let bus_cmd = match sw {
            Some(p) => format!(
                "spi_set_software_bus oid={oid} miso_pin={} mosi_pin={} sclk_pin={} mode={mode} rate={speed}",
                p[0], p[1], p[2]
            ),
            // resolve_bus_name(): a board without bus enumerations takes the number given, or 0
            None => format!(
                "spi_set_bus oid={oid} spi_bus={} mode={mode} rate={speed}",
                bus.unwrap_or_else(|| "0".into())
            ),
        };
        let queue = self.alloc_queue_pub(mcu);
        self.accel.spis.push(Spi {
            mcu,
            oid,
            queue,
            bus_cmd,
            sw_ticks_cmd,
            speed,
        });
        let i = self.accel.spis.len() - 1;
        self.mcus[mcu].callbacks.push(crate::printer::Cb::Spi(i));
        Ok(i)
    }

    /// The SPI bus set-up from the board's config callbacks (MCU_SPI.build_config()).
    /// Software SPI: Klipper's (and Kalico's) firmware since 2024 has spi_set_sw_bus with the
    /// clock's half period in ticks; older builds (Creality's) only spi_set_software_bus.
    pub fn spi_build_config(&mut self, i: usize) {
        let s = &self.accel.spis[i];
        let (mcu, mut cmd) = (s.mcu, s.bus_cmd.clone());
        if let Some(t) = &s.sw_ticks_cmd {
            let m = &self.mcus[mcu];
            let fmt = "spi_set_sw_bus oid=%c miso_pin=%u mosi_pin=%u sclk_pin=%u mode=%u pulse_ticks=%u";
            if m.dict.lookup_command(fmt).is_ok() {
                let pulse_ticks = m.seconds_to_clock(1. / s.speed as f64);
                cmd = format!("{t}{pulse_ticks}");
            }
        }
        self.mcus[mcu].config_cmds.push(cmd);
    }

    fn spi_transfer(&mut self, spi: usize, data: &[u8]) -> PResult<Vec<u8>> {
        let s = &self.accel.spis[spi];
        let (mcu, oid, q) = (s.mcu, s.oid, s.queue);
        let d = self.mcus[mcu]
            .dict
            .encode_text(&format!("spi_transfer oid={oid} data={}", hexbytes(data)))
            .map_err(|e| e.to_string())?;
        let m = self.query(mcu, d, "spi_transfer_response", Some(oid as i64), q, 0, 0)?;
        Ok(m.bytes("response").to_vec())
    }

    fn spi_send(&mut self, spi: usize, data: &[u8], min_clock: u64) -> PResult<()> {
        let s = &self.accel.spis[spi];
        let (mcu, oid, q) = (s.mcu, s.oid, s.queue);
        let d = self.mcus[mcu]
            .dict
            .encode_text(&format!("spi_send oid={oid} data={}", hexbytes(data)))
            .map_err(|e| e.to_string())?;
        self.send(mcu, d, min_clock, 0, q);
        Ok(())
    }

    /// [adxl345] / [adxl345 NAME]
    pub fn load_adxl345(&mut self, sec: &str) -> PResult<()> {
        let parts: Vec<&str> = sec.split_whitespace().collect();
        let base_name = parts[0].to_string();
        let name = parts[parts.len() - 1].to_string();
        let idx = self.accel.chips.len();
        // AccelCommandHelper's commands (the bare ones for [adxl345] itself)
        let mut names = vec![Some(name.clone())];
        if parts.len() == 1 && (name == "adxl345" || !self.cfg.has_section("adxl345")) {
            names.push(None);
        }
        for n in names {
            let n = n.as_deref();
            self.register_mux_command(
                "ACCELEROMETER_MEASURE",
                "CHIP",
                n,
                cmd_accelerometer_measure,
                idx,
                Some("Start/stop accelerometer"),
            )?;
            self.register_mux_command(
                "ACCELEROMETER_QUERY",
                "CHIP",
                n,
                cmd_accelerometer_query,
                idx,
                Some("Query accelerometer for the current values"),
            )?;
            self.register_mux_command(
                "ACCELEROMETER_DEBUG_READ",
                "CHIP",
                n,
                cmd_accelerometer_debug_read,
                idx,
                Some("Query register (for debugging)"),
            )?;
            self.register_mux_command(
                "ACCELEROMETER_DEBUG_WRITE",
                "CHIP",
                n,
                cmd_accelerometer_debug_write,
                idx,
                Some("Set register (for debugging)"),
            )?;
        }
        let axes = self.cfg.get(sec, "axes_map").unwrap_or("x,y,z").to_string();
        let list: Vec<String> = axes.split(',').map(|a| a.trim().to_string()).collect();
        if list.len() != 3 {
            return Err(format!("Option 'axes_map' in section '{sec}' must have 3 elements"));
        }
        let mut axes_map = [(0usize, 0f64); 3];
        for (i, a) in list.iter().enumerate() {
            axes_map[i] = match a.as_str() {
                "x" => (0, SCALE_XY),
                "y" => (1, SCALE_XY),
                "z" => (2, SCALE_Z),
                "-x" => (0, -SCALE_XY),
                "-y" => (1, -SCALE_XY),
                "-z" => (2, -SCALE_Z),
                _ => return Err(r#"{"code": "key9", "msg": "Invalid adxl345 axes_map parameter"}"#.into()),
            };
        }
        let data_rate = self.cfg.get_i64(sec, "rate", Some(3200))?;
        if query_rate_code(data_rate).is_none() {
            return Err(self.cx(
                "key245",
                &format!("Invalid rate parameter: {data_rate}"),
                &[&data_rate.to_string()],
                None,
            ));
        }
        let spi = self.load_spi(sec, 3, 5000000)?;
        let mcu = self.accel.spis[spi].mcu;
        let spi_oid = self.accel.spis[spi].oid;
        let oid = self.mcus[mcu].create_oid_pub();
        self.mcus[mcu]
            .config_cmds
            .push(format!("config_adxl345 oid={oid} spi_oid={spi_oid}"));
        self.mcus[mcu]
            .restart_cmds
            .push(format!("query_adxl345 oid={oid} clock=0 rest_ticks=0"));
        let timer = self.register_timer(adxl345_update_timer, idx, NEVER);
        self.accel.chips.push(Adxl345 {
            name,
            base_name,
            spi,
            oid,
            axes_map,
            data_rate,
            query_rate: 0,
            raw: Vec::new(),
            last_sequence: 0,
            max_query_duration: 0,
            last_limit_count: 0,
            last_error_count: 0,
            sync: ClockSyncRegression::new(640.),
            clients: Vec::new(),
            is_started: false,
            timer,
            bg_client: None,
        });
        Ok(())
    }

    /// adxl345_data from a board.
    pub fn adxl345_data(&mut self, board: crate::msgs::BoardId, msg: &mkl_proto::Msg) {
        let oid = msg.int("oid");
        for c in self.accel.chips.iter_mut() {
            let mcu = self.accel.spis[c.spi].mcu;
            if self.mcus[mcu].board == board && c.oid as i64 == oid {
                c.raw.push((msg.int("sequence"), msg.bytes("data").to_vec()));
                return;
            }
        }
    }

    fn adxl_read_reg(&mut self, c: usize, reg: u8) -> PResult<u8> {
        let spi = self.accel.chips[c].spi;
        let r = self.spi_transfer(spi, &[reg | REG_MOD_READ, 0x00])?;
        Ok(r.get(1).copied().unwrap_or(0))
    }

    fn adxl_set_reg(&mut self, c: usize, reg: u8, val: u8) -> PResult<()> {
        let spi = self.accel.chips[c].spi;
        self.spi_send(spi, &[reg, val], 0)?;
        let stored = self.adxl_read_reg(c, reg)?;
        if stored != val {
            return Err(self.cx(
                "key65",
                &format!(
                    "Failed to set ADXL345 register [0x{reg:x}] to 0x{val:x}: got 0x{stored:x}. \nThis is generally indicative of connection problems\n(e.g. faulty wiring)\nor a faulty adxl345 chip."
                ),
                &[&format!("{reg:x}"), &format!("{val:x}"), &format!("{stored:x}")],
                None,
            ));
        }
        Ok(())
    }

    /// _extract_samples(): the raw blocks to (time, x, y, z), dated by the clock regression.
    fn adxl_extract_samples(&mut self, c: usize, raw: &[(i64, Vec<u8>)]) -> Vec<[f64; 4]> {
        let ch = &self.accel.chips[c];
        let mcu = self.accel.spis[ch.spi].mcu;
        let [(xp, xs), (yp, ys), (zp, zs)] = ch.axes_map;
        let last_sequence = ch.last_sequence;
        // get_time_translation(): the board's clock to print time is linear between syncs
        let (base_mcu, base_chip, inv_cfreq) = ch.sync.get_clock_translation();
        let base_clock = base_mcu.max(0.).floor();
        let t0 = secs(self.clock_to_print_time(mcu, base_clock as u64));
        let span = 1_000_000u64;
        let slope = (secs(self.clock_to_print_time(mcu, base_clock as u64 + span)) - t0) / span as f64;
        let time_base = t0 + (base_mcu - base_clock) * slope;
        let inv_freq = inv_cfreq * slope;
        let chip_base = base_chip;
        let mut samples = Vec::with_capacity(raw.len() * SAMPLES_PER_BLOCK as usize);
        let mut seq = 0i64;
        let mut errors = 0;
        let mut last_i = 0i64;
        for (sequence, d) in raw {
            let mut seq_diff = (last_sequence - sequence) & 0xffff;
            seq_diff -= (seq_diff & 0x8000) << 1;
            seq = last_sequence - seq_diff;
            let msg_cdiff = (seq * SAMPLES_PER_BLOCK) as f64 - chip_base;
            for i in 0..d.len() / BYTES_PER_SAMPLE {
                last_i = i as i64;
                let b = &d[i * BYTES_PER_SAMPLE..(i + 1) * BYTES_PER_SAMPLE];
                let (xlow, ylow, zlow, xzhigh, yzhigh) = (b[0] as i64, b[1] as i64, b[2] as i64, b[3] as i64, b[4] as i64);
                if yzhigh & 0x80 != 0 {
                    errors += 1;
                    continue;
                }
                let rx = (xlow | ((xzhigh & 0x1f) << 8)) - ((xzhigh & 0x10) << 9);
                let ry = (ylow | ((yzhigh & 0x1f) << 8)) - ((yzhigh & 0x10) << 9);
                let rz = (zlow | ((xzhigh & 0xe0) << 3) | ((yzhigh & 0xe0) << 6)) - ((yzhigh & 0x40) << 7);
                let r = [rx as f64, ry as f64, rz as f64];
                let x = round6(r[xp] * xs);
                let y = round6(r[yp] * ys);
                let z = round6(r[zp] * zs);
                let ptime = round6(time_base + (msg_cdiff + i as f64) * inv_freq);
                samples.push([ptime, x, y, z]);
            }
        }
        let ch = &mut self.accel.chips[c];
        ch.last_error_count += errors;
        ch.sync.set_last_chip_clock((seq * SAMPLES_PER_BLOCK + last_i) as f64);
        samples
    }

    /// Whether the chip's board has Klipper v0.14's bulk sensor protocol (query_adxl345 without a
    /// clock, sensor_bulk_data and sensor_bulk_status) rather than the older adxl345_data / adxl345_status.
    fn adxl_bulk(&self, c: usize) -> bool {
        let mcu = self.accel.spis[self.accel.chips[c].spi].mcu;
        self.mcus[mcu]
            .dict
            .commands
            .get("query_adxl345")
            .is_some_and(|cmd| !cmd.params.iter().any(|p| p.name == "clock"))
    }

    /// bulk_sensor.FixedFreqReader._update_clock() (Klipper v0.14): sensor_bulk_status's sequence and
    /// buffered bytes (the chip's FIFO included) give the chip's sample count at the board's clock.
    fn adxl_update_clock_bulk(&mut self, c: usize, is_reset: bool) -> PResult<()> {
        let (mcu, oid, q) = {
            let ch = &self.accel.chips[c];
            let s = &self.accel.spis[ch.spi];
            (s.mcu, ch.oid, s.queue)
        };
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("query_adxl345_status oid={oid}"))
            .map_err(|e| e.to_string())?;
        let p = self.query(mcu, data, "sensor_bulk_status", Some(oid as i64), q, 0, 0)?;
        let mcu_clock = self.clock32_to_clock64(mcu, p.int("clock") as u32) as i64;
        let ch = &mut self.accel.chips[c];
        let seq_diff = (p.int("next_sequence") - ch.last_sequence) & 0xffff;
        ch.last_sequence += seq_diff;
        let buffered = p.int("buffered");
        let po_diff = (p.int("possible_overflows") - ch.last_limit_count) & 0xffff;
        ch.last_limit_count += po_diff;
        let duration = p.int("query_ticks");
        if duration > ch.max_query_duration {
            // a slow query would skew the clock tracking: skip it
            let five_us = self.mcus[mcu].seconds_to_clock(0.000005);
            let ch = &mut self.accel.chips[c];
            ch.max_query_duration = (2 * ch.max_query_duration).max(five_us);
            return Ok(());
        }
        ch.max_query_duration = 2 * duration;
        let msg_count = ch.last_sequence * SAMPLES_PER_BLOCK + buffered / BYTES_PER_SAMPLE as i64;
        // the message counter plus .5 for the reply's inaccuracy and .5 for the chip's own delay
        let chip_clock = msg_count + 1;
        let avg = (mcu_clock + duration / 2) as f64;
        if is_reset {
            ch.sync.reset(avg, chip_clock as f64);
        } else {
            ch.sync.update(avg, chip_clock as f64);
        }
        Ok(())
    }

    /// _update_clock()
    fn adxl_update_clock(&mut self, c: usize, minclock: u64) -> PResult<()> {
        if self.adxl_bulk(c) {
            return self.adxl_update_clock_bulk(c, false);
        }
        let (mcu, oid, q) = {
            let ch = &self.accel.chips[c];
            let s = &self.accel.spis[ch.spi];
            (s.mcu, ch.oid, s.queue)
        };
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("query_adxl345_status oid={oid}"))
            .map_err(|e| e.to_string())?;
        let mut found = None;
        for _ in 0..5 {
            let p = self.query(mcu, data.clone(), "adxl345_status", Some(oid as i64), q, minclock, 0)?;
            let fifo = p.int("fifo") & 0x7f;
            if fifo <= 32 {
                found = Some((p, fifo));
                break;
            }
        }
        let Some((p, fifo)) = found else {
            return Err(self.cx("key118", "Unable to query adxl345 fifo", &[], None));
        };
        let mcu_clock = self.clock32_to_clock64(mcu, p.int("clock") as u32) as i64;
        let ch = &mut self.accel.chips[c];
        let mut sequence = (ch.last_sequence & !0xffff) | p.int("next_sequence");
        if sequence < ch.last_sequence {
            sequence += 0x10000;
        }
        ch.last_sequence = sequence;
        let buffered = p.int("buffered");
        let mut limit_count = (ch.last_limit_count & !0xffff) | p.int("limit_count");
        if limit_count < ch.last_limit_count {
            limit_count += 0x10000;
        }
        ch.last_limit_count = limit_count;
        let duration = p.int("query_ticks");
        if duration > ch.max_query_duration {
            // a slow query would skew the clock tracking: skip it
            let five_us = self.mcus[mcu].seconds_to_clock(0.000005);
            let ch = &mut self.accel.chips[c];
            ch.max_query_duration = (2 * ch.max_query_duration).max(five_us);
            return Ok(());
        }
        ch.max_query_duration = 2 * duration;
        let msg_count = sequence * SAMPLES_PER_BLOCK + buffered / BYTES_PER_SAMPLE as i64 + fifo;
        // the message counter plus .5 for the reply's inaccuracy and .5 for the chip's own delay
        let chip_clock = msg_count + 1;
        ch.sync.update((mcu_clock + duration / 2) as f64, chip_clock as f64);
        Ok(())
    }

    /// _start_measurements()
    fn adxl_start(&mut self, c: usize) -> PResult<()> {
        if self.accel.chips[c].query_rate > 0 {
            return Ok(());
        }
        let dev_id = self.adxl_read_reg(c, REG_DEVID)?;
        if dev_id != ADXL345_DEV_ID {
            return Err(self.cx(
                "key119",
                &format!("Invalid adxl345 id (got {dev_id:x} vs {ADXL345_DEV_ID:x}).This is generally indicative of connection problems(e.g. faulty wiring) or a faulty adxl345 chip."),
                &[&format!("{dev_id:x}"), &format!("{ADXL345_DEV_ID:x}")],
                None,
            ));
        }
        let rate = self.accel.chips[c].data_rate;
        self.adxl_set_reg(c, REG_POWER_CTL, 0x00)?;
        self.adxl_set_reg(c, REG_DATA_FORMAT, 0x0B)?;
        self.adxl_set_reg(c, REG_FIFO_CTL, 0x00)?;
        self.adxl_set_reg(c, REG_BW_RATE, query_rate_code(rate).unwrap_or(0xf))?;
        self.adxl_set_reg(c, REG_FIFO_CTL, SET_FIFO_CTL)?;
        self.accel.chips[c].raw.clear();
        if self.adxl_bulk(c) {
            // Klipper v0.14: the bulk reading started at once, then the chip set to measure, then
            // the clock tracking (adxl345._start_measurements(), FixedFreqReader.note_start())
            let (mcu, oid, q) = {
                let ch = &self.accel.chips[c];
                let s = &self.accel.spis[ch.spi];
                (s.mcu, ch.oid, s.queue)
            };
            let rest_ticks = self.mcus[mcu].seconds_to_clock(4. / rate as f64);
            let data = self.mcus[mcu]
                .dict
                .encode_text(&format!("query_adxl345 oid={oid} rest_ticks={rest_ticks}"))
                .map_err(|e| e.to_string())?;
            self.send(mcu, data, 0, 0, q);
            self.adxl_set_reg(c, REG_POWER_CTL, 0x08)?;
            let name = self.accel.chips[c].name.clone();
            crate::klog!("ADXL345 starting '{name}' measurements");
            let ch = &mut self.accel.chips[c];
            ch.query_rate = rate;
            ch.last_sequence = 0;
            ch.last_limit_count = 0;
            ch.last_error_count = 0;
            ch.raw.clear();
            ch.max_query_duration = 1 << 31;
            self.adxl_update_clock_bulk(c, true)?;
            self.accel.chips[c].max_query_duration = 1 << 31;
            return Ok(());
        }
        let (mcu, oid, q) = {
            let ch = &self.accel.chips[c];
            let s = &self.accel.spis[ch.spi];
            (s.mcu, ch.oid, s.queue)
        };
        // the nozzle board's estimated print time, as the main board's clock sync has it
        let print_time = secs(self.est_print_time(now())) + MIN_MSG_TIME;
        let reqclock = self.print_time_to_clock(mcu, mkl_time::secs(print_time));
        let rest_ticks = self.mcus[mcu].seconds_to_clock(4. / rate as f64);
        self.accel.chips[c].query_rate = rate;
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!(
                "query_adxl345 oid={oid} clock={} rest_ticks={rest_ticks}",
                reqclock as u32
            ))
            .map_err(|e| e.to_string())?;
        self.send(mcu, data, 0, reqclock, q);
        let name = self.accel.chips[c].name.clone();
        crate::klog!("ADXL345 starting '{name}' measurements");
        let ch = &mut self.accel.chips[c];
        ch.last_sequence = 0;
        ch.last_limit_count = 0;
        ch.last_error_count = 0;
        ch.sync.reset(reqclock as f64, 0.);
        ch.max_query_duration = 1 << 31;
        self.adxl_update_clock(c, reqclock)?;
        self.accel.chips[c].max_query_duration = 1 << 31;
        Ok(())
    }

    /// _finish_measurements()
    fn adxl_finish(&mut self, c: usize) -> PResult<()> {
        if self.accel.chips[c].query_rate <= 0 {
            return Ok(());
        }
        let (mcu, oid, q) = {
            let ch = &self.accel.chips[c];
            let s = &self.accel.spis[ch.spi];
            (s.mcu, ch.oid, s.queue)
        };
        if self.adxl_bulk(c) {
            // Klipper v0.14: the chip out of measuring, the bulk reading halted (acknowledged)
            let r1 = self.adxl_set_reg(c, REG_POWER_CTL, 0x00);
            let data = self.mcus[mcu]
                .dict
                .encode_text(&format!("query_adxl345 oid={oid} rest_ticks=0"))
                .map_err(|e| e.to_string())?;
            let r2 = self.send_acked(mcu, data, q, 2 * HOST_HZ);
            self.accel.chips[c].query_rate = 0;
            self.accel.chips[c].raw.clear();
            let name = self.accel.chips[c].name.clone();
            crate::klog!("ADXL345 finished '{name}' measurements");
            return r1.and(r2);
        }
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("query_adxl345 oid={oid} clock=0 rest_ticks=0"))
            .map_err(|e| e.to_string())?;
        let r = self.query(mcu, data, "adxl345_status", Some(oid as i64), q, 0, 0);
        self.accel.chips[c].query_rate = 0;
        self.accel.chips[c].raw.clear();
        let name = self.accel.chips[c].name.clone();
        crate::klog!("ADXL345 finished '{name}' measurements");
        r.map(|_| ())
    }

    /// _api_update(): the samples since the last update (empty: nothing new).
    fn adxl_api_update(&mut self, c: usize) -> PResult<Vec<[f64; 4]>> {
        self.adxl_update_clock(c, 0)?;
        let raw = std::mem::take(&mut self.accel.chips[c].raw);
        if raw.is_empty() {
            return Ok(Vec::new());
        }
        Ok(self.adxl_extract_samples(c, &raw))
    }

    // ---- the dump helper (APIDumpHelper with internal clients)

    /// _stop(): the clients are let go (their samples stay with their QueryHelpers).
    fn dump_stop(&mut self, c: usize) -> u64 {
        self.accel.chips[c].clients.clear();
        let timer = self.accel.chips[c].timer;
        self.update_timer(timer, NEVER);
        if !self.accel.chips[c].is_started {
            return NEVER;
        }
        if let Err(e) = self.adxl_finish(c) {
            crate::klog!("API Dump Helper stop callback error: {e}");
        }
        self.accel.chips[c].is_started = false;
        NEVER
    }

    fn dump_start(&mut self, c: usize) -> PResult<()> {
        if self.accel.chips[c].is_started {
            return Ok(());
        }
        self.accel.chips[c].is_started = true;
        if let Err(e) = self.adxl_start(c) {
            crate::klog!("API Dump Helper start callback error: {e}");
            self.accel.chips[c].is_started = false;
            self.accel.chips[c].clients.clear();
            return Err(e);
        }
        let timer = self.accel.chips[c].timer;
        self.update_timer(timer, now() + UPDATE_INTERVAL);
        Ok(())
    }

    /// start_internal_client(): an AccelQueryHelper from the toolhead's last move time on.
    pub fn accel_start_client(&mut self, c: usize) -> PResult<QueryHelper> {
        let id = match self.accel.clients.iter().position(|x| x.is_none()) {
            Some(i) => i,
            None => {
                self.accel.clients.push(None);
                self.accel.clients.len() - 1
            }
        };
        self.accel.clients[id] = Some(DumpClient::default());
        self.accel.chips[c].clients.push(id);
        if let Err(e) = self.dump_start(c) {
            self.accel.clients[id] = None;
            return Err(e);
        }
        let pt = secs(self.get_last_move_time());
        Ok(QueryHelper {
            client: id,
            request_start_time: pt,
            request_end_time: pt,
            chip_name: self.accel.chips[c].name.clone(),
        })
    }

    /// AccelQueryHelper.finish_measurements()
    pub fn accel_finish(&mut self, h: &mut QueryHelper) {
        h.request_end_time = secs(self.get_last_move_time());
        self.wait_moves();
        if let Some(Some(cl)) = self.accel.clients.get_mut(h.client) {
            cl.done = true;
        }
    }

    fn client_msgs(&self, h: &QueryHelper) -> &[Vec<[f64; 4]>] {
        match self.accel.clients.get(h.client) {
            Some(Some(c)) => &c.msgs,
            _ => &[],
        }
    }

    /// has_valid_samples()
    pub fn accel_has_valid_samples(&self, h: &QueryHelper) -> bool {
        self.client_msgs(h)
            .iter()
            .any(|m| !(m.is_empty() || m[0][0] > h.request_end_time || m[m.len() - 1][0] < h.request_start_time))
    }

    /// get_samples(): the samples between the request's start and end.
    pub fn accel_get_samples(&self, h: &QueryHelper) -> Vec<[f64; 4]> {
        let mut out = Vec::new();
        for m in self.client_msgs(h) {
            for s in m {
                if s[0] < h.request_start_time {
                    continue;
                }
                if s[0] > h.request_end_time {
                    break;
                }
                out.push(*s);
            }
        }
        out
    }

    /// Lets a client and its samples go (Python drops them with the helper object).
    pub fn accel_release(&mut self, h: &QueryHelper) {
        if let Some(slot) = self.accel.clients.get_mut(h.client) {
            *slot = None;
        }
        for ch in self.accel.chips.iter_mut() {
            ch.clients.retain(|&x| x != h.client);
        }
    }

    /// write_to_file(): the samples as CSV (written in the background on stock).
    pub fn accel_write_to_file(&self, h: &QueryHelper, filename: &str) {
        let samples = self.accel_get_samples(h);
        let fname = filename.to_string();
        std::thread::spawn(move || {
            let mut s = String::from("#time,accel_x,accel_y,accel_z\n");
            for [t, x, y, z] in samples {
                s.push_str(&format!("{t:.6},{x:.6},{y:.6},{z:.6}\n"));
            }
            let _ = std::fs::write(&fname, s);
        });
    }

    /// Creality's getAdxl345Status: does the chip answer with samples over a second?
    pub fn adxl345_status_endpoint(&mut self) -> mkl_jinja::Value {
        let exists = match self.accel.chips.first().map(|_| 0) {
            Some(c) => match self.accel_start_client(c) {
                Ok(mut h) => {
                    self.dwell(HOST_HZ);
                    self.accel_finish(&mut h);
                    let n = self.accel_get_samples(&h).len();
                    self.accel_release(&h);
                    n > 0
                }
                Err(e) => {
                    crate::klog!("{e}");
                    false
                }
            },
            None => false,
        };
        crate::api::dict(vec![("adxl345_is_exist", mkl_jinja::Value::Bool(exists))])
    }
}

/// Python's round(x, 6)
fn round6(x: f64) -> f64 {
    (x * 1e6).round() / 1e6
}

/// APIDumpHelper._update(): every 0.1 s while measuring.
fn adxl345_update_timer(p: &mut Printer, c: usize, t: u64) -> u64 {
    // every client was let go (accel_release): the measurements end, as APIDumpHelper
    // stops once its last client has closed
    if p.accel.chips[c].clients.is_empty() {
        return p.dump_stop(c);
    }
    let samples = match p.adxl_api_update(c) {
        Ok(s) => s,
        Err(e) => {
            crate::klog!("API Dump Helper data callback error: {e}");
            return p.dump_stop(c);
        }
    };
    if samples.is_empty() {
        return t + UPDATE_INTERVAL;
    }
    let ids = p.accel.chips[c].clients.clone();
    for id in ids {
        let closed = p.accel.clients[id].as_ref().is_none_or(|cl| cl.done);
        if closed {
            p.accel.chips[c].clients.retain(|&x| x != id);
            if p.accel.chips[c].clients.is_empty() {
                return p.dump_stop(c);
            }
            continue;
        }
        if let Some(Some(cl)) = p.accel.clients.get_mut(id) {
            cl.msgs.push(samples.clone());
            // InternalDumpClient: no more than 10000 batches
            if cl.msgs.len() >= 10000 {
                cl.done = true;
            }
        }
    }
    t + UPDATE_INTERVAL
}

fn cmd_accelerometer_measure(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let c = g.arg;
    if p.accel.chips[c].bg_client.is_none() {
        let h = p.accel_start_client(c)?;
        p.accel.chips[c].bg_client = Some(h);
        p.respond_info("accelerometer measurements started", true);
        return Ok(());
    }
    let stamp = crate::resonance::time_stamp();
    let name = g.get(p, "NAME", Some(&stamp))?;
    if !crate::resonance::is_valid_name_suffix(&name) {
        return Err(p.cx("key64", "Invalid adxl345 NAME parameter", &[], None));
    }
    let Some(mut h) = p.accel.chips[c].bg_client.take() else {
        return Ok(());
    };
    p.accel_finish(&mut h);
    let (base, nm) = (p.accel.chips[c].base_name.clone(), p.accel.chips[c].name.clone());
    let filename = if base == nm {
        format!("/tmp/{base}-{name}.csv")
    } else {
        format!("/tmp/{base}-{nm}-{name}.csv")
    };
    p.accel_write_to_file(&h, &filename);
    p.accel_release(&h);
    p.respond_info(&format!("Writing raw accelerometer data to {filename} file"), true);
    Ok(())
}

fn cmd_accelerometer_query(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let mut h = p.accel_start_client(g.arg)?;
    p.dwell(HOST_HZ);
    p.accel_finish(&mut h);
    let values = p.accel_get_samples(&h);
    p.accel_release(&h);
    let Some(last) = values.last() else {
        return Err(p.cx("key232", "No adxl345 measurements found", &[], None));
    };
    p.respond_info(
        &format!(
            "accelerometer values (x, y, z): {:.6}, {:.6}, {:.6}",
            last[1], last[2], last[3]
        ),
        true,
    );
    Ok(())
}

fn parse_int0(s: &str) -> Option<i64> {
    let t = s.trim();
    if let Some(h) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        i64::from_str_radix(h, 16).ok()
    } else {
        t.parse().ok()
    }
}

fn get_reg_param(p: &Printer, g: &GCmd, name: &str, max: i64) -> PResult<i64> {
    let raw = g.get(p, name, None)?;
    let v = parse_int0(&raw).ok_or_else(|| format!("Error on '{}': unable to parse {raw}", g.commandline))?;
    if v < 0 {
        return Err(format!("Error on '{}': {name} must have minimum of 0", g.commandline));
    }
    if v > max {
        return Err(format!("Error on '{}': {name} must have maximum of {max}", g.commandline));
    }
    Ok(v)
}

fn cmd_accelerometer_debug_read(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let reg = get_reg_param(p, g, "REG", 126)? as u8;
    let val = p.adxl_read_reg(g.arg, reg)?;
    p.respond_info(&format!("Accelerometer REG[0x{reg:x}] = 0x{val:x}"), true);
    Ok(())
}

fn cmd_accelerometer_debug_write(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let reg = get_reg_param(p, g, "REG", 126)? as u8;
    let val = get_reg_param(p, g, "VAL", 255)? as u8;
    p.adxl_set_reg(g.arg, reg, val)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clock_regression_follows_a_steady_chip() {
        // a chip counting 3200 samples a second on a 48 MHz board clock: 15000 ticks a sample
        let mut r = ClockSyncRegression::new(640.);
        r.reset(1_000_000., 0.);
        for k in 1..200 {
            let chip = k as f64 * 320.;
            r.update(1_000_000. + chip * 15000., chip);
        }
        let (_, _, inv) = r.get_clock_translation();
        assert!((inv - 15000.).abs() < 1e-6, "{inv}");
    }

    #[test]
    #[allow(clippy::identity_op)] // the bit fields written out
    fn sample_decoding_matches_the_python() {
        // one sample: x = -1 (0x1fff 13-bit), y = 256, z = -256 with the z high bits split
        let xlow = 0xffu8;
        let xzhigh = 0x1f | (0x0 << 5);
        let ylow = 0x00u8;
        let yzhigh = 0x01 | (0x7 << 5) & 0x60;
        let b = [xlow as i64, ylow as i64, 0i64, xzhigh as i64, yzhigh as i64];
        let rx = (b[0] | ((b[3] & 0x1f) << 8)) - ((b[3] & 0x10) << 9);
        let ry = (b[1] | ((b[4] & 0x1f) << 8)) - ((b[4] & 0x10) << 9);
        assert_eq!(rx, -1);
        assert_eq!(ry, 256);
        assert_eq!(round6(1.23456789), 1.234568);
    }
}
