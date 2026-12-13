// The creality-k1 vendor profile: how it is chosen, Creality's JSON error
// objects, the file contract with master-server, their webhooks endpoints,
// and Creality's open modules of stage 1: custom_macro, fan_feedback and
// bl24c16f (the power-loss EEPROM on the Linux host MCU's I2C).
//
// Ported from Creality's Klipper for the K1 series (firmware 1.3.3.x:
// klippy/extras/custom_macro.py, fan_feedback.py, bl24c16f.py, tool.py,
// pause_resume.py and the error texts of their klippy/), which is Klipper
// (Copyright (C) 2016-2022 Kevin O'Connor <kevin@koconnor.net> and
// contributors; bl24c16f.py after Eric Callahan's I2C sensor code, Copyright
// (C) 2020; custom_macro.py's header names Alan Lord, Copyright (C) 2020)
// changed by Creality; GPLv3.

use crate::api::dict;
use crate::clock::now;
use crate::gcode::GCmd;
use crate::klog;
use crate::msgs::Queue;
use crate::printer::{PResult, Printer};
use mkl_jinja::Value;
use mkl_time::HOST_HZ;

/// Where Creality's programs and Klippy exchange files.
pub const USERDATA: &str = "/usr/data/creality/userdata/config";

#[derive(Debug, Clone, Default)]
pub struct Profile {
    pub id: String,
    /// Creality's patch set (errors as JSON objects, their endpoints and files).
    pub creality: bool,
    /// Creality's Nebula Pad line (firmware 1.1.0.x: the Ender-3 V3 KE, the CR-10 SE, the Nebula kit): the
    /// K1 patch set with its own differences (no prtouch hand-over in homing and probing, a CR-Touch probe,
    /// fewer error keys).
    pub nebula: bool,
    /// What `info` reports as klipper_path.
    pub klipper_path: String,
    /// Why this profile was chosen.
    pub reason: String,
}

impl Profile {
    /// --profile ID, then the firmware's identity (/etc/ota_info), then printer.cfg's vendor sections.
    pub fn choose(arg: Option<&str>, cfg_text: &str) -> Profile {
        let mk = |id: &str, reason: String| Profile {
            id: id.to_string(),
            creality: id.starts_with("creality"),
            nebula: id.starts_with("creality-nebula"),
            klipper_path: if id.starts_with("creality") {
                "/usr/share/klipper".into()
            } else {
                String::new()
            },
            reason,
        };
        if let Some(a) = arg {
            return mk(a, "--profile".into());
        }
        if let Ok(ota) = std::fs::read_to_string("/etc/ota_info") {
            let get = |k: &str| {
                ota.lines()
                    .find_map(|l| l.trim().strip_prefix(k).and_then(|r| r.strip_prefix('=')))
                    .map(|v| v.trim().to_string())
            };
            let board = get("ota_board_name").unwrap_or_default();
            let ver = get("ota_version").unwrap_or_default();
            if board.starts_with("CR4CU220812S1") && ver.starts_with("1.3.") {
                return mk("creality-k1/1.3.3", format!("/etc/ota_info: {board} {ver}"));
            }
            if matches!(board.as_str(), "F005" | "F003" | "NEBULA") && ver.starts_with("1.1.") {
                return mk("creality-nebula/1.1.0", format!("/etc/ota_info: {board} {ver}"));
            }
        }
        if cfg_text.contains("[prtouch_v2]") && (cfg_text.contains("[z_compensate]") || cfg_text.contains("[bltouch]")) {
            return mk(
                "creality-nebula/1.1.0",
                "printer.cfg has [prtouch_v2] with [z_compensate] or [bltouch]".into(),
            );
        }
        if cfg_text.contains("[prtouch_v2]") {
            return mk("creality-k1/1.3.3", "printer.cfg has [prtouch_v2]".into());
        }
        mk("mainline", "no vendor identity found".into())
    }
}

#[derive(Default)]
pub struct CustomMacro {
    pub default_extruder_temp: f64,
    pub default_bed_temp: f64,
    pub g28_ext_temp: f64,
    pub extruder_temp: Option<f64>,
    pub bed_temp: Option<f64>,
    pub leveling_calibration: i64,
    pub qmode_flag: i64,
    /// the Nebula line's custom_macro: temp_diff and calibration_zoffset_flags
    pub temp_diff: f64,
    pub calibration_zoffset_flags: i64,
}

impl CustomMacro {
    /// The print's temperatures as CX_ROUGH_G28 set them. Before any CX_ROUGH_G28 since the start
    /// (a print started after PRINT_PREPARED set by hand), stock formats None: a TypeError, an internal
    /// error (key60) and a shutdown. microklippy uses the configured defaults instead (owner's decision,
    /// modules.md §3.4).
    pub fn print_temps(&self) -> (f64, f64) {
        (
            self.extruder_temp.unwrap_or(self.default_extruder_temp),
            self.bed_temp.unwrap_or(self.default_bed_temp),
        )
    }
}

pub struct FanCheck {
    pub mcu: usize,
    pub oid: u8,
    pub slot: usize,
}

#[derive(Default)]
pub struct FanFeedback {
    pub print_delay_time: f64,
    pub current_delay_time: f64,
    pub checks: Vec<FanCheck>,
    pub which_fan: i64,
    /// fan0_speed .. fan4_speed, once a reply came
    pub status: Option<[i64; 5]>,
}

#[allow(dead_code)] // name, bus and speed: kept as configured
pub struct Eeprom {
    pub name: String,
    pub mcu: usize,
    /// one I2C device per 256-byte block (addresses 0x50..0x57)
    pub oids: Vec<u8>,
    pub queue: Queue,
    pub bus: String,
    pub speed: i64,
}

#[derive(Default)]
pub struct Creality {
    pub custom_macro: Option<CustomMacro>,
    pub fan_feedback: Option<FanFeedback>,
    pub eeprom: Option<Eeprom>,
    /// heaters: can_break_flag (0 idle, 1 waiting, 2 broken, 3 done) and the wait flags
    pub can_break_flag: i64,
    pub extruder_temperature_wait: bool,
    pub bed_temperature_wait: bool,
}

impl Printer {
    /// Creality's K1 line hands G28's Z, each probe and the travel between mesh points to prtouch
    /// (homing.py and probe.py of firmware 1.3.3.46); the Nebula Pad line does not, though its
    /// printer.cfg has a [prtouch_v2] too.
    pub fn prtouch_handover(&self) -> bool {
        self.profile.creality && !self.profile.nebula && self.cfg.has_section("prtouch_v2")
    }

    // ---- errors

    /// An error text: Creality's JSON object in this profile, the upstream text otherwise.
    pub fn cx(&self, key: &str, msg: &str, values: &[&str], upstream: Option<String>) -> String {
        if self.profile.creality {
            let vals: Vec<String> = values.iter().map(|v| format!("\"{v}\"")).collect();
            format!(r#"{{"code":"{key}", "msg": "{msg}", "values": [{}]}}"#, vals.join(", "))
        } else {
            upstream.unwrap_or_else(|| msg.to_string())
        }
    }

    /// The text Creality's code writes out in full (its spelling kept), or the upstream text.
    pub fn cx_raw(&self, creality: String, upstream: String) -> String {
        if self.profile.creality {
            creality
        } else {
            upstream
        }
    }

    /// gcode._respond_error()'s report: errors with a key go to pipe.json for Creality's cloud.
    pub fn creality_report_error(&mut self, msg: &str) {
        if let Some(k) = find_key(msg) {
            report_information(&format!("key{k}"));
        }
    }

    // ---- the file contract

    /// gcode.py's set_temperature(): M104/M109/M140/M190 targets kept for the power-loss resume.
    pub fn creality_note_temperature(&mut self, key: &str, line: &str) {
        let Some(v) = line
            .trim_end_matches('\n')
            .rsplit('S')
            .next()
            .and_then(|s| s.trim().parse::<f64>().ok())
        else {
            return;
        };
        if key == "extruder" && v < 170. {
            return;
        }
        let path = format!("{USERDATA}/temperature_info.json");
        let mut obj: serde_json::Map<String, serde_json::Value> = std::fs::read_to_string(&path)
            .ok()
            .filter(|s| !s.trim().is_empty())
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_default();
        obj.insert(key.to_string(), serde_json::json!(v));
        if let Err(e) = std::fs::write(&path, crate::klippy::py_json_dumps(&serde_json::Value::Object(obj))) {
            klog!("set_temperature error: {e}");
        }
    }

    /// SET_GCODE_VARIABLE of z_safe_pause: kept in print_file_name.json if it exists.
    pub fn creality_save_z_safe_pause(&mut self, v: &Value) {
        let path = format!("{USERDATA}/print_file_name.json");
        let Ok(text) = std::fs::read_to_string(&path) else { return };
        let Ok(mut j) = serde_json::from_str::<serde_json::Value>(&text) else {
            return;
        };
        if let Some(o) = j.as_object_mut() {
            let val = match v {
                Value::Int(i) => serde_json::json!(i),
                Value::Float(f) => serde_json::json!(f),
                other => serde_json::json!(other.to_py_str()),
            };
            o.insert("variable_z_safe_pause".into(), val);
            let _ = std::fs::write(&path, crate::klippy::py_json_dumps(&j));
        }
    }

    // ---- endpoints

    pub fn vendor_endpoint_names(&self) -> Vec<String> {
        let mut v = Vec::new();
        if self.profile.creality {
            v.push("shakehands".to_string());
            v.push("breakheater".to_string());
            if self.obj.pause_resume.is_some() {
                for e in [
                    "pause_resume/cancel_continue_print",
                    "pause_resume/check_continue_print_state",
                    "pause_resume/set_print_first_layer",
                    "pause_resume/cancel",
                    "pause_resume/pause",
                    "pause_resume/resume",
                    "getBootLoaderVersion",
                ] {
                    v.push(e.to_string());
                }
            }
            if self.cr.fan_feedback.is_some() {
                v.push("get_cx_fan_status".to_string());
            }
            if self.bed_mesh.is_some() {
                v.push("get_mesh".to_string());
                v.push("update_mesh".to_string());
            }
            if !self.accel.chips.is_empty() {
                v.push("getAdxl345Status".to_string());
            }
        }
        v
    }

    pub fn vendor_endpoint(&mut self, client: u64, id: &Value, method: &str, params: &Value) -> PResult<Option<Value>> {
        if !self.profile.creality {
            return Ok(None);
        }
        let pr = self.obj.pause_resume.is_some();
        Ok(Some(match method {
            "breakheater" => {
                // heaters._handle_breakheater(): a waiting heater stops waiting
                let mut any = false;
                for h in 0..self.heaters.len() {
                    if self.heater_check_busy(h) {
                        any = true;
                    }
                }
                if any {
                    self.kx.break_heater = true;
                }
                dict(vec![])
            }
            "get_cx_fan_status" if self.cr.fan_feedback.is_some() => self.fan_feedback_status(),
            // adxl345.py's (Creality's): does the accelerometer give samples?
            "getAdxl345Status" if !self.accel.chips.is_empty() => self.adxl345_status_endpoint(),
            // bed_mesh's endpoints (1.3.3.46)
            "get_mesh" if self.bed_mesh.is_some() => self.bed_mesh_get_mesh(),
            "update_mesh" if self.bed_mesh.is_some() => self.bed_mesh_update_mesh(params)?,
            "getBootLoaderVersion" if pr => {
                let v = self
                    .mcus
                    .first()
                    .and_then(|m| m.dict.constants.get("software_version").cloned())
                    .unwrap_or_default();
                dict(vec![("software_version", Value::from(v.trim_matches('"')))])
            }
            "pause_resume/set_print_first_layer" if pr => {
                if let Some(v) = self.vsd.as_mut() {
                    v.first_layer_stop = false;
                    v.print_first_layer = false;
                }
                dict(vec![("state", Value::from("success"))])
            }
            "pause_resume/check_continue_print_state" if pr => self.check_continue_print_state(),
            "pause_resume/cancel_continue_print" if pr => {
                let _ = std::fs::remove_file(format!("{USERDATA}/print_file_name.json"));
                let _ = std::fs::remove_file(format!("{USERDATA}/exclude_object_info.json"));
                let _ = std::process::Command::new("sync").status();
                if power_loss_switch() && self.cr.eeprom.is_some() {
                    let _ = self.eeprom_write(1, &[255]);
                    self.respond_info("cancel_continue_print:success", true);
                }
                if let Some(ps) = self.obj.print_stats.as_mut() {
                    ps.power_loss = 0;
                }
                dict(vec![])
            }
            "pause_resume/cancel" | "pause_resume/pause" | "pause_resume/resume" if pr => {
                let cmd = match method {
                    "pause_resume/cancel" => "CANCEL_PRINT",
                    "pause_resume/pause" => "PAUSE",
                    _ => "RESUME",
                };
                self.queue_script(cmd.into(), Some((client, id.clone())));
                return Ok(Some(Value::Undefined));
            }
            _ => return Ok(None),
        }))
    }

    fn check_continue_print_state(&mut self) -> Value {
        let path = format!("{USERDATA}/print_file_name.json");
        let mut file_state = false;
        let mut eeprom_state = false;
        if std::path::Path::new(&path).exists() {
            match std::fs::read_to_string(&path)
                .ok()
                .and_then(|s| serde_json::from_str::<serde_json::Value>(&s).ok())
            {
                Some(j) => file_state = is_truthy(&j),
                None => {
                    let _ = std::fs::remove_file(&path);
                    if self.cr.eeprom.is_some() {
                        let _ = self.eeprom_write(1, &[255]);
                    }
                }
            }
        }
        let eeprom_first = if power_loss_switch() && self.cr.eeprom.is_some() {
            self.eeprom_read(1, 1).map(|v| v.first() == Some(&255)).unwrap_or(true)
        } else {
            true
        };
        if !eeprom_first {
            eeprom_state = true;
        }
        let state = self.obj.print_stats.as_ref().map(|p| p.state.clone());
        if file_state && eeprom_state && state.as_deref() == Some("standby") {
            if let Some(ps) = self.obj.print_stats.as_mut() {
                ps.power_loss = 1;
            }
        }
        if state.as_deref().is_some_and(|s| s != "standby") {
            file_state = false;
            eeprom_state = false;
        }
        let eo = format!("{USERDATA}/exclude_object_info.json");
        if std::path::Path::new(&eo).exists() && (!file_state || !eeprom_state) {
            let _ = std::fs::remove_file(&eo);
        }
        dict(vec![
            ("file_state", Value::Bool(file_state)),
            ("eeprom_state", Value::Bool(eeprom_state)),
        ])
    }

    // ---- custom_macro

    pub fn load_custom_macro(&mut self, sec: &str) -> PResult<()> {
        let cm = CustomMacro {
            default_extruder_temp: self.cfg.get_f64(sec, "default_extruder_temp", Some(240.))?,
            default_bed_temp: self.cfg.get_f64(sec, "default_bed_temp", Some(50.))?,
            g28_ext_temp: self.cfg.get_f64(sec, "g28_ext_temp", Some(140.))?,
            extruder_temp: None,
            bed_temp: None,
            leveling_calibration: 0,
            qmode_flag: 0,
            temp_diff: 0.,
            calibration_zoffset_flags: 0,
        };
        let _ = self.cfg.get_bool(sec, "nozzle_clear", Some(true))?;
        let _ = self.cfg.get_i64(sec, "calibration", Some(0))?;
        if self.profile.nebula {
            return self.load_custom_macro_nebula(sec, cm);
        }
        self.cr.custom_macro = Some(cm);
        self.register_command(
            "CX_PRINT_LEVELING_CALIBRATION",
            |p, _| p.run_script("CHECK_BED_MESH AUTO_G29=1"),
            false,
            Some("Start Print function,three parameter:EXTRUDER_TEMP(180-300),BED_TEMP(0-100),CALIBRATION(0 or 1)"),
        )?;
        self.register_command(
            "CX_CLEAN_CALIBRATION_FLAGS",
            |p, _| {
                if let Some(c) = p.cr.custom_macro.as_mut() {
                    c.leveling_calibration = 0;
                }
                Ok(())
            },
            false,
            Some("Clean calibration flags"),
        )?;
        self.register_command(
            "CX_PRINT_DRAW_ONE_LINE",
            cmd_cx_print_draw_one_line,
            false,
            Some("Draw one line before printing"),
        )?;
        self.register_command("CX_ROUGH_G28", cmd_cx_rough_g28, false, Some("rough G28"))?;
        self.register_command(
            "CX_NOZZLE_CLEAR",
            |p, _| {
                let (et, bt) = p.cr.custom_macro.as_ref().unwrap().print_temps();
                let g28 = p.cr.custom_macro.as_ref().unwrap().g28_ext_temp;
                let s = format!(
                    "NOZZLE_CLEAR HOT_MIN_TEMP={} HOT_MAX_TEMP={} BED_MAX_TEMP={}",
                    g28 as i64,
                    (et - 20.) as i64,
                    bt as i64
                );
                p.run_script(&s)
            },
            false,
            Some("nozzle clear with temperature"),
        )?;
        self.register_command(
            "SET_QMODE_FLAG",
            |p, g| {
                let f = g.get_int_lim(p, "FLAG", Some(1), Some(0), Some(1))?;
                p.cr.custom_macro.as_mut().unwrap().qmode_flag = f;
                p.respond_info(&format!("[cmd_SET_QMODE_FLAG] self.qmode_flag={f}"), true);
                Ok(())
            },
            false,
            Some("set qmode flag"),
        )?;
        Ok(())
    }

    /// The Nebula line's custom_macro.py (firmware 1.1.0.12 of the KE): three commands.
    fn load_custom_macro_nebula(&mut self, sec: &str, mut cm: CustomMacro) -> PResult<()> {
        cm.temp_diff = self.cfg.get_f64(sec, "temp_diff", Some(70.))?;
        cm.calibration_zoffset_flags = self.cfg.get_i64(sec, "calibration_zoffset_flags", Some(0))?;
        self.cr.custom_macro = Some(cm);
        self.register_command(
            "CX_PRINT_LEVELING_CALIBRATION",
            cmd_cx_print_leveling_calibration_nebula,
            false,
            Some("Start Print function,three parameter:EXTRUDER_TEMP(180-300),BED_TEMP(30-100),CALIBRATION(0 or 1)"),
        )?;
        self.register_command(
            "CX_CLEAN_CALIBRATION_FLAGS",
            |p, _| {
                if let Some(c) = p.cr.custom_macro.as_mut() {
                    c.leveling_calibration = 0;
                }
                Ok(())
            },
            false,
            Some("Clean calibration flags"),
        )?;
        self.register_command(
            "CX_PRINT_DRAW_ONE_LINE",
            cmd_cx_print_draw_one_line_nebula,
            false,
            Some("Draw one line before printing"),
        )?;
        Ok(())
    }

    pub fn custom_macro_status(&self) -> Option<Value> {
        let c = self.cr.custom_macro.as_ref()?;
        if self.profile.nebula {
            return Some(dict(vec![
                ("leveling_calibration", Value::Int(c.leveling_calibration)),
                ("default_extruder_temp", Value::Float(c.default_extruder_temp)),
                ("default_bed_temp", Value::Float(c.default_bed_temp)),
                ("g28_ext_temp", Value::Float(c.g28_ext_temp)),
            ]));
        }
        Some(dict(vec![
            ("leveling_calibration", Value::Int(c.leveling_calibration)),
            ("default_extruder_temp", Value::Float(c.default_extruder_temp)),
            ("default_bed_temp", Value::Float(c.default_bed_temp)),
            ("g28_ext_temp", Value::Float(c.g28_ext_temp)),
            ("qmode_flag", Value::Int(c.qmode_flag)),
        ]))
    }

    // ---- fan_feedback

    pub fn load_fan_feedback(&mut self, sec: &str) -> PResult<()> {
        let mut ff = FanFeedback {
            print_delay_time: self.cfg.get_f64(sec, "print_delay_time", Some(5.))?,
            current_delay_time: self.cfg.get_f64(sec, "current_delay_time", Some(2.))?,
            ..Default::default()
        };
        let mut fan_num = 0;
        for i in 0..5 {
            let Some(pin) = self.cfg.get(sec, &format!("fan{i}_pin")).map(|s| s.to_string()) else {
                continue;
            };
            let p = mkl_config::pins::parse_pin(&pin, false, true)?;
            let mcu = self.mcu_of(&p.chip)?;
            let oid = self.mcus[mcu].create_oid_pub();
            let name = self.mcus[mcu].resolve_pin(&p.pin)?;
            let pu = p.pullup;
            let cmd = format!(
                "config_fancheck oid={oid} fan_num=5 fan0_pin={name} pull_up0={pu} fan1_pin={name} pull_up1={pu} fan2_pin={name} pull_up2={pu} fan3_pin={name} pull_up3={pu} fan4_pin={name} pull_up4={pu}"
            );
            self.mcus[mcu].config_cmds.push(cmd);
            ff.checks.push(FanCheck { mcu, oid, slot: fan_num });
            fan_num += 1;
        }
        ff.which_fan = (1 << fan_num) - 1;
        self.cr.fan_feedback = Some(ff);
        self.register_command(
            "QUERY_FAN_CHECK",
            |p, _| {
                let s = p.fan_feedback_status();
                let text = s.repr();
                p.respond_info(&text, true);
                Ok(())
            },
            false,
            Some("Check CXSW Special Fan Status"),
        )?;
        Ok(())
    }

    pub fn fan_feedback_status(&self) -> Value {
        match self.cr.fan_feedback.as_ref().and_then(|f| f.status) {
            Some(s) => dict(
                (0..5)
                    .map(|i| {
                        (
                            ["fan0_speed", "fan1_speed", "fan2_speed", "fan3_speed", "fan4_speed"][i],
                            Value::Int(s[i]),
                        )
                    })
                    .collect(),
            ),
            None => dict(vec![]),
        }
    }

    /// The timer: every 2 s (5 s while printing), each fan check is asked.
    pub fn fan_feedback_timer(p: &mut Printer, _arg: usize, t: u64) -> u64 {
        let Some(ff) = &p.cr.fan_feedback else {
            return crate::klippy::NEVER;
        };
        let printing = p.obj.print_stats.as_ref().is_some_and(|s| s.state == "printing");
        let next = t + mkl_time::secs(if printing {
            ff.print_delay_time
        } else {
            ff.current_delay_time
        });
        let which = ff.which_fan;
        let checks: Vec<(usize, u8)> = ff.checks.iter().map(|c| (c.mcu, c.oid)).collect();
        for (mcu, oid) in checks {
            let _ = p.send_text(mcu, &format!("query_fancheck oid={oid} which_fan={which}"));
        }
        next
    }

    pub fn handle_fan_status(&mut self, board: usize, msg: &mkl_proto::Msg) {
        let oid = msg.int("oid") as u8;
        let mcus = &self.mcus;
        let Some(ff) = self.cr.fan_feedback.as_mut() else { return };
        let Some(c) = ff.checks.iter().find(|c| c.oid == oid && mcus[c.mcu].board == board) else {
            return;
        };
        let mut st = ff.status.unwrap_or([0; 5]);
        match c.slot {
            0 => st[0] = msg.int("fan0_speed"),
            1 => st[1] = msg.int("fan1_speed"),
            _ => return,
        }
        ff.status = Some(st);
    }

    // ---- bl24c16f

    pub fn load_bl24c16f(&mut self, sec: &str) -> PResult<()> {
        let name = sec.split_whitespace().last().unwrap_or("").to_string();
        let mcu_name = self.cfg.get(sec, "i2c_mcu").unwrap_or("mcu").to_string();
        let bus = self.cfg.get(sec, "i2c_bus").unwrap_or("").to_string();
        let speed = self.cfg.get_i64(sec, "i2c_speed", Some(400000))?;
        let _ = self.cfg.get(sec, "i2c_address");
        let mcu = self.mcu_of(&mcu_name)?;
        let mut oids = Vec::new();
        for _ in 0..8 {
            oids.push(self.mcus[mcu].create_oid_pub());
        }
        let queue = self.alloc_queue_pub(mcu);
        for (i, oid) in oids.iter().enumerate() {
            let busarg = if bus.is_empty() {
                String::new()
            } else {
                format!(" i2c_bus={bus}")
            };
            self.mcus[mcu]
                .config_cmds
                .push(format!("config_i2c oid={oid}{busarg} rate={speed} address={}", 0x50 + i));
        }
        self.cr.eeprom = Some(Eeprom {
            name: name.clone(),
            mcu,
            oids,
            queue,
            bus,
            speed,
        });
        for n in [Some(name.as_str()), None] {
            if n.is_none() && name != "bl24c16f" && self.cfg.has_section("bl24c16f") {
                continue;
            }
            let reg = |p: &mut Printer, c: &str, h: crate::gcode::Handler, help: Option<&str>| {
                p.register_mux_command(c, "CHIP", n, h, 0, help)
            };
            reg(
                self,
                "EEPROM_DEBUG_READ",
                cmd_eeprom_debug_read,
                Some("Read data bytes from eeprom"),
            )?;
            reg(
                self,
                "EEPROM_DEBUG_WRITE_BYTE",
                cmd_eeprom_write_byte,
                Some("Write byte data to eeprom"),
            )?;
            reg(
                self,
                "EEPROM_DEBUG_WRITE_INT",
                cmd_eeprom_write_int,
                Some("Write int (4 byte) data to eeprom"),
            )?;
            reg(
                self,
                "EEPROM_DEBUG_WRITE_FLOAT",
                cmd_eeprom_write_float,
                Some("Write float (4 byte) data to eeprom"),
            )?;
            reg(self, "EEPROM_READ", cmd_eeprom_read, Some("Read data bytes from eeprom"))?;
            reg(
                self,
                "EEPROM_WRITE_BYTE",
                cmd_eeprom_write_byte,
                Some("Write byte data to eeprom"),
            )?;
            reg(
                self,
                "EEPROM_WRITE_INT",
                cmd_eeprom_write_int,
                Some("Write int (4 byte) data to eeprom"),
            )?;
            reg(
                self,
                "EEPROM_WRITE_FLOAT",
                cmd_eeprom_write_float,
                Some("Write float (4 byte) data to eeprom"),
            )?;
            reg(self, "EEPROM_IS_FIRST_USED", cmd_eeprom_is_first_used, None)?;
            reg(self, "EEPROM_POS", cmd_eeprom_pos, None)?;
            reg(self, "EEPROM_PRINTER_INFO", cmd_eeprom_printer_info, None)?;
        }
        Ok(())
    }

    /// read_reg(): one I2C read on the block's device.
    pub fn eeprom_read(&mut self, addr: usize, len: usize) -> PResult<Vec<u8>> {
        let e = self.cr.eeprom.as_ref().ok_or("no EEPROM")?;
        let (mcu, oid, q) = (e.mcu, e.oids[(addr / 256).min(7)], e.queue);
        let off = (addr % 256) as u8;
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("i2c_read oid={oid} reg={} read_len={len}", hexbytes(&[off])))
            .map_err(|e| e.to_string())?;
        let m = self.query(mcu, data, "i2c_read_response", Some(oid as i64), q, 0, 0)?;
        Ok(m.bytes("response").to_vec())
    }

    pub fn eeprom_write(&mut self, addr: usize, bytes: &[u8]) -> PResult<()> {
        let e = self.cr.eeprom.as_ref().ok_or("no EEPROM")?;
        let (mcu, oid, q) = (e.mcu, e.oids[(addr / 256).min(7)], e.queue);
        let mut d = vec![(addr % 256) as u8];
        d.extend_from_slice(bytes);
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("i2c_write oid={oid} data={}", hexbytes(&d)))
            .map_err(|e| e.to_string())?;
        self.send(mcu, data, 0, 0, q);
        Ok(())
    }

    /// custom_macro's prtouch.change_hot_min_temp().
    pub fn probe_change_hot_min_temp(&mut self, t: f64) -> PResult<()> {
        if self.prtouch.is_none() {
            return Err(self.cx("key122", "Unknown config object 'prtouch'", &["prtouch"], None));
        }
        self.prtouch_change_hot_min_temp(t);
        Ok(())
    }

    // ---- heaters (Creality's waits)

    pub fn heaters_status(&self) -> Value {
        let mut items = vec![
            (
                "available_heaters",
                Value::from(self.heaters.iter().map(|h| Value::from(h.name.as_str())).collect::<Vec<_>>()),
            ),
            (
                "available_sensors",
                Value::from(
                    self.obj
                        .sensor_order
                        .iter()
                        .map(|s| Value::from(s.as_str()))
                        .collect::<Vec<_>>(),
                ),
            ),
        ];
        if self.profile.creality {
            items.push(("extruder_temperature_wait", Value::Bool(self.cr.extruder_temperature_wait)));
            items.push(("bed_temperature_wait", Value::Bool(self.cr.bed_temperature_wait)));
        }
        dict(items)
    }
}

fn hexbytes(b: &[u8]) -> String {
    // the text form of a byte string parameter: the bytes in hex, as mkl-proto reads it
    b.iter().map(|x| format!("{x:02x}")).collect()
}

pub fn is_truthy(j: &serde_json::Value) -> bool {
    match j {
        serde_json::Value::Null => false,
        serde_json::Value::Bool(b) => *b,
        serde_json::Value::Number(n) => n.as_f64().unwrap_or(0.) != 0.,
        serde_json::Value::String(s) => !s.is_empty(),
        serde_json::Value::Array(a) => !a.is_empty(),
        serde_json::Value::Object(o) => !o.is_empty(),
    }
}

/// user_print_refer.json's power_loss.switch (written by the screen side).
fn power_loss_switch() -> bool {
    std::fs::read_to_string(format!("{USERDATA}/user_print_refer.json"))
        .ok()
        .and_then(|s| serde_json::from_str::<serde_json::Value>(&s).ok())
        .and_then(|j| j.get("power_loss").and_then(|p| p.get("switch")).and_then(|s| s.as_bool()))
        .unwrap_or(false)
}

/// The first "keyNNN" in a message.
pub fn find_key(msg: &str) -> Option<String> {
    let b = msg.as_bytes();
    let mut i = 0;
    while let Some(k) = msg[i..].find("key") {
        let s = i + k + 3;
        let n = b[s..].iter().take_while(|c| c.is_ascii_digit()).count();
        if n > 0 {
            return Some(msg[s..s + n].to_string());
        }
        i = s;
    }
    None
}

/// tool.reportInformation(): pipe.json for Creality's cloud program, in a thread, only when
/// Creality's cloud answers a ping (as their tool.py does).
pub fn report_information(code: &str) {
    report_information_data(code, serde_json::json!({}));
}

/// reportInformation(msg, data): the same, with the data Creality's cloud program gets.
pub fn report_information_data(code: &str, data: serde_json::Value) {
    let code = code.to_string();
    let _ = std::thread::Builder::new().name("report".into()).spawn(move || {
        let path = format!("{USERDATA}/pipe.json");
        if !std::path::Path::new(&path).exists() && std::fs::write(&path, "").is_err() {
            return;
        }
        let online = std::process::Command::new("ping")
            .args(["-c", "2", "-w", "2", "api.crealitycloud.com"])
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
            .map(|s| s.success())
            .unwrap_or(false);
        if !online {
            return;
        }
        let size = std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
        if size > 0 {
            std::thread::sleep(std::time::Duration::from_millis(100 + (now() % 900_000_000) / 1_000_000));
        }
        if std::fs::metadata(&path).map(|m| m.len()).unwrap_or(1) == 0 {
            let ms = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_millis())
                .unwrap_or(0);
            let body = crate::klippy::py_json_dumps(&serde_json::json!({
                "reqId": ms.to_string(), "dn": "00000000000000", "code": code, "data": data
            }));
            let _ = std::fs::write(&path, body);
        }
    });
}

fn cmd_cx_rough_g28(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let def_e = p.cr.custom_macro.as_ref().unwrap().default_extruder_temp;
    let def_b = p.cr.custom_macro.as_ref().unwrap().default_bed_temp;
    let et = g.get_float_lim(p, "EXTRUDER_TEMP", Some(def_e), Some(180.), Some(320.), None, None)?;
    let g28 = (et - 90.).min(180.);
    {
        let c = p.cr.custom_macro.as_mut().unwrap();
        c.extruder_temp = Some(et);
        c.g28_ext_temp = g28;
    }
    // prtouch.change_hot_min_temp()
    p.probe_change_hot_min_temp(g28)?;
    let bt = g.get_float_lim(p, "BED_TEMP", Some(def_b), Some(0.), Some(130.), None, None)?;
    let lc = g.get_int_lim(p, "LEVELING_CALIBRATION", Some(1), Some(0), Some(1))?;
    {
        let c = p.cr.custom_macro.as_mut().unwrap();
        c.bed_temp = Some(bt);
        c.leveling_calibration = lc;
    }
    p.run_script(&format!("M104 S{}", g28 as i64))?;
    p.run_script(&format!("M140 S{}", bt as i64))?;
    p.run_script("M204 S500")?;
    p.run_script("G28")
}

fn cmd_cx_print_draw_one_line(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    for l in ["G28 X Y", "M83", "G1 X10 Y10 Z2 F6000", "G1 Z0.1 F600"] {
        p.run_script(l)?;
    }
    let flag = p.cr.can_break_flag;
    p.respond_info(&format!("can_break_flag = {flag}"), true);
    let (et, bt) = p.cr.custom_macro.as_ref().unwrap().print_temps();
    p.run_script(&format!("M104 S{}", et as i64))?;
    p.run_script(&format!("M140 S{}", bt as i64))?;
    let h = p.heater_index("extruder")?;
    p.set_temperature(h, et, true)?;
    let flag = p.cr.can_break_flag;
    p.respond_info(&format!("can_break_flag = {flag}"), true);
    while p.cr.can_break_flag == 1 {
        p.pause(HOST_HZ);
    }
    let flag = p.cr.can_break_flag;
    p.respond_info(&format!("can_break_flag = {flag}"), true);
    if p.cr.can_break_flag == 3 {
        p.cr.can_break_flag = 0;
        p.respond_info("can_break_flag is 3", true);
        for l in [
            "G21",
            "G1 F2400 E-0.5",
            "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=5",
            "M204 S12000",
            "G21",
            "SET_VELOCITY_LIMIT ACCEL_TO_DECEL=6000",
            "M220 S100",
            "M221 S100",
            "G1 Z2.0 F1200",
            "G1 X0.1 Y20 Z0.3 F6000.0",
            "G1 X0.1 Y180.0 Z0.3 F3000.0 E10.0",
            "G1 X0.4 Y180.0 Z0.3 F3000.0",
            "G1 X0.4 Y20.0 Z0.3 F3000.0 E10.0",
            "G1 Y10.0 F3000.0",
            "G1 Z2.0 F600.0",
            "G1 Z0.3 F600.0",
            "G1 Z2.0 F600.0",
            "M82",
            "G92 E0",
            "G1 F12000",
            "G21",
        ] {
            p.run_script(l)?;
        }
    }
    Ok(())
}

/// CX_PRINT_LEVELING_CALIBRATION, the Nebula line's: home, then (unless calibration_zoffset_flags)
/// nozzle cleaning and the automatic Z offset through z_compensate, then a mesh, saved.
fn cmd_cx_print_leveling_calibration_nebula(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let (def_e, def_b, diff, flags) = {
        let c = p.cr.custom_macro.as_ref().unwrap();
        (
            c.default_extruder_temp,
            c.default_bed_temp,
            c.temp_diff,
            c.calibration_zoffset_flags,
        )
    };
    let mut et = g.get_float_lim(p, "EXTRUDER_TEMP", Some(def_e), Some(180.), Some(320.), None, None)?;
    if et < 220. {
        et = 220.;
    }
    let g28 = (et - diff).min(200.);
    // the probe object: prtouch_v2, else prtouch
    if !p.cfg.has_section("prtouch_v2") && p.prtouch.is_none() {
        return Err(p.cx("key122", "Unknown config object 'prtouch'", &["prtouch"], None));
    }
    let bt = g.get_float_lim(p, "BED_TEMP", Some(def_b), Some(30.), Some(130.), None, None)?;
    let lc = g.get_int_lim(p, "LEVELING_CALIBRATION", Some(1), Some(0), Some(1))?;
    {
        let c = p.cr.custom_macro.as_mut().unwrap();
        c.extruder_temp = Some(et);
        c.g28_ext_temp = g28;
        c.bed_temp = Some(bt);
        c.leveling_calibration = lc;
    }
    p.run_script("G28")?;
    if flags == 0 {
        p.run_script(&format!("M104 S{}", g28 as i64))?;
        p.run_script(&format!("M140 S{}", bt as i64))?;
        p.run_script(&format!(
            "CRTENSE_NOZZLE_CLEAR HOT_START_TEMP={} HOT_RUB_TEMP={} BED_ADDTEMP={}",
            g28 as i64,
            (et - 20.) as i64,
            bt as i64
        ))?;
    }
    if lc == 1 {
        if flags == 0 {
            for l in ["Z_OFFSET_CALIBRATION", "M104S0", "M107", "G28 Z"] {
                p.run_script(l)?;
            }
        } else {
            p.run_script("M104S0")?;
            p.run_script("M107")?;
            p.run_script(&format!("M190 S{}", bt as i64))?;
        }
        p.run_script("BED_MESH_CALIBRATE")?;
        p.run_script("CXSAVE_CONFIG")?;
    }
    Ok(())
}

/// CX_PRINT_DRAW_ONE_LINE, the Nebula line's. Before any CX_PRINT_LEVELING_CALIBRATION stock formats
/// None (an internal error); the configured defaults are used instead, as on the K1 line.
fn cmd_cx_print_draw_one_line_nebula(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    for l in ["G92 E0", "G1 X10 Y10 Z2 F6000", "G1 Z0.2 F300"] {
        p.run_script(l)?;
    }
    let flag = p.cr.can_break_flag;
    p.respond_info(&format!("can_break_flag = {flag}"), true);
    let (et, bt) = p.cr.custom_macro.as_ref().unwrap().print_temps();
    p.run_script(&format!("M104 S{}", et as i64))?;
    p.run_script(&format!("M140 S{}", bt as i64))?;
    let h = p.heater_index("extruder")?;
    p.set_temperature(h, et, true)?;
    let flag = p.cr.can_break_flag;
    p.respond_info(&format!("can_break_flag = {flag}"), true);
    while p.cr.can_break_flag == 1 {
        p.pause(HOST_HZ);
    }
    let flag = p.cr.can_break_flag;
    p.respond_info(&format!("can_break_flag = {flag}"), true);
    if p.cr.can_break_flag == 3 {
        p.cr.can_break_flag = 0;
        p.respond_info("can_break_flag is 3", true);
        for l in [
            "G21",
            "G92 E0",
            "G1 F2400 E-0.5",
            "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=5",
            "M204 S12000",
            "G21",
            "SET_VELOCITY_LIMIT ACCEL_TO_DECEL=6000",
            "SET_PRESSURE_ADVANCE ADVANCE=0.04",
            "SET_PRESSURE_ADVANCE SMOOTH_TIME=0.04",
            "M220 S100",
            "M221 S100",
            "G1 Z2.0 F1200",
            "G1 X0.1 Y20 Z0.3 F6000.0",
            "G1 X0.1 Y180.0 Z0.3 F3000.0 E15",
            "G1 X0.4 Y180.0 Z0.3 F3000.0",
            "G1 X0.4 Y20 Z0.3 F3000.0 E30",
            "G92 E0",
            "G1 Z2.0 F1200",
            "G1 F12000",
            "G21",
        ] {
            p.run_script(l)?;
        }
    }
    Ok(())
}

/// ADDR and the like: Python's int(x, 0) (decimal, 0x hex, 0o octal, 0b binary).
fn int0(p: &Printer, g: &GCmd, name: &str, minval: i64, maxval: i64) -> PResult<i64> {
    let s = g.get(p, name, None)?;
    let t = s.trim().to_lowercase();
    let v = if let Some(h) = t.strip_prefix("0x") {
        i64::from_str_radix(h, 16)
    } else if let Some(o) = t.strip_prefix("0o") {
        i64::from_str_radix(o, 8)
    } else if let Some(b) = t.strip_prefix("0b") {
        i64::from_str_radix(b, 2)
    } else {
        t.parse::<i64>()
    }
    .map_err(|_| format!("Error on '{}': unable to parse {}", g.commandline, s))?;
    if v < minval {
        return Err(format!("Error on '{}': {name} must have minimum of {minval}", g.commandline));
    }
    if v > maxval {
        return Err(format!("Error on '{}': {name} must have maximum of {maxval}", g.commandline));
    }
    Ok(v)
}

fn reg_vals(vals: &[u8]) -> String {
    let mut s = String::from("read vals: ");
    for (i, v) in vals.iter().enumerate() {
        if i % 16 == 0 {
            s.push('\n');
        }
        s.push_str(&format!("0x{v:x} "));
    }
    s
}

fn cmd_eeprom_debug_read(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let addr = int0(p, g, "ADDR", 0, 2047)? as usize;
    let size = int0(p, g, "SIZE", 0, 56)? as usize;
    let vals = p.eeprom_read(addr, size)?;
    p.respond_info(&format!("EEPROM_DEBUG_READ size: 0x{size:x}"), true);
    p.respond_info(&reg_vals(&vals), true);
    Ok(())
}

fn cmd_eeprom_read(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let addr = int0(p, g, "ADDR", 0, 2047)? as usize;
    let size = int0(p, g, "SIZE", 0, 56)? as usize;
    let _ = p.eeprom_read(addr, size)?;
    Ok(())
}

fn cmd_eeprom_write_byte(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let addr = int0(p, g, "ADDR", 0, 2047)? as usize;
    let val = int0(p, g, "VAL", 0, 255)? as u8;
    if g.command.starts_with("EEPROM_DEBUG") {
        p.respond_info(&format!("EEPROM_DEBUG_WRITE_BYTE : ADDR[0x{addr:x}] = 0x{val:x}"), true);
    }
    p.eeprom_write(addr, &[val])
}

fn cmd_eeprom_write_int(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let debug = g.command.starts_with("EEPROM_DEBUG");
    if debug {
        let pos = p.eeprom_read(0, 1)?;
        p.respond_info(&format!("EEPROM_POS int_pos:{}", pos.first().copied().unwrap_or(0)), true);
    }
    let addr = int0(p, g, "ADDR", 0, 2047)? as usize;
    let val = int0(p, g, "VAL", 0, 4294967296)? as u64;
    let vals = [
        (val & 0xff) as u8,
        ((val >> 8) & 0xff) as u8,
        ((val >> 16) & 0xff) as u8,
        ((val >> 24) & 0xff) as u8,
    ];
    if debug {
        p.respond_info(&format!("EEPROM_DEBUG_WRITE_INT : val = {val}"), true);
        p.respond_info(
            &format!(
                "EEPROM_DEBUG_WRITE_INT : ADDR[0x{addr:x}] = 0x{:02x} 0x{:02x} 0x{:02x} 0x{:02x}",
                vals[0], vals[1], vals[2], vals[3]
            ),
            true,
        );
    }
    p.eeprom_write(addr, &vals)
}

fn cmd_eeprom_write_float(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let addr = int0(p, g, "ADDR", 0, 2047)? as usize;
    let val = g.get_float(p, "VAL", Some(0.))?;
    let b = (val as f32).to_le_bytes();
    if g.command.starts_with("EEPROM_DEBUG") {
        p.respond_info(&format!("EEPROM_DEBUG_WRITE_FLOAT : val = {val:.6}"), true);
        p.respond_info(
            &format!(
                "EEPROM_DEBUG_WRITE_FLOAT : ADDR[0x{addr:x}] = 0x{:02x} 0x{:02x} 0x{:02x} 0x{:02x}",
                b[0], b[1], b[2], b[3]
            ),
            true,
        );
    }
    p.eeprom_write(addr, &b)
}

fn cmd_eeprom_is_first_used(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let v = p.eeprom_read(1, 1)?.first().copied().unwrap_or(0);
    let state = if v != 255 { "False" } else { "True" };
    p.respond_info(&format!("EEPROM_IS_USED val:{v} state:{state}"), true);
    Ok(())
}

fn cmd_eeprom_pos(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let v = p.eeprom_read(0, 1)?;
    let b = v.first().copied().unwrap_or(0);
    p.respond_info(&format!("EEPROM_POS int_pos:{b}, pos:bytearray(b'\\x{b:02x}')"), true);
    Ok(())
}

fn cmd_eeprom_printer_info(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let pos = p.eeprom_read(0, 1)?.first().copied().unwrap_or(0) as usize;
    let fp = p.eeprom_read(pos * 8, 4)?;
    let be = p.eeprom_read(pos * 8 + 4, 4)?;
    let fpi = u32::from_le_bytes([fp[0], fp[1], fp[2], fp[3]]);
    let bef = f32::from_le_bytes([be[0], be[1], be[2], be[3]]) as f64;
    let msg = format!(
        "EEPROM_PRINTER_INFO ret:{{'file_position': {fpi}, 'base_position_e': {}}}",
        mkl_jinja::pyfmt::float_repr(bef)
    );
    p.respond_info(&msg, true);
    Ok(())
}
