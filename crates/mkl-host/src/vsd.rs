// virtual_sdcard and print_stats: printing a G-code file from the host, as
// Creality's firmware 1.3.3.46 does it on the K1 family.
//
// Follows klippy/extras/virtual_sdcard.py (Copyright (C) 2018 Kevin O'Connor
// <kevin@koconnor.net>) and klippy/extras/print_stats.py (Copyright (C) 2020
// Eric Callahan <arksine.code@gmail.com>), GPLv3, as Creality changed them in
// the K1 firmware (layer counting, the first-layer pause, the power-loss
// state in the EEPROM and print_file_name.json, the print history reported
// to their cloud program, timelapse frames, the slow restart after a power
// loss), with gcode_move's recordPrintFileName() and
// cmd_CX_RESTORE_GCODE_STATE() from Creality's gcode_move.py. Creality's
// code is GPLv3 as well; their changes are credited to them.
//
// Klippy runs the file from a reactor timer that holds the G-code mutex one
// line at a time. Here the main loop runs the file between waiting scripts
// (`sd_work`), which gives the same order: a script that is waiting runs
// before the next line of the file.

use crate::clock::now;
use crate::creality::USERDATA;
use crate::gcode::GCmd;
use crate::klog;
use crate::printer::{PResult, Printer};
use mkl_jinja::Value;
use mkl_motion::trapq::mm64_to_pos;
use mkl_time::{ms, HOST_HZ};
use serde_json::json;
use std::io::{Read, Seek, SeekFrom};

const VALID_GCODE_EXTS: [&str; 3] = ["gcode", "g", "gco"];
const LAYER_KEYS: [&str; 7] = [
    "; layer #",
    ";LAYER:",
    "; layer:",
    "; LAYER:",
    ";AFTER_LAYER_CHANGE",
    ";LAYER_CHANGE",
    "; CHANGE_LAYER",
];
/// The Nebula line's virtual_sdcard (firmware 1.1.0.12): fewer keys, and every key line counts a layer
/// (the K1 line's counts only lines with the first key seen in the file).
const LAYER_KEYS_NEBULA: [&str; 5] = [";LAYER:", "; layer:", "; LAYER:", ";AFTER_LAYER_CHANGE", ";LAYER_CHANGE"];

fn path_of(name: &str) -> String {
    format!("{USERDATA}/{name}")
}

fn exists(p: &str) -> bool {
    std::path::Path::new(p).exists()
}

fn secs(t: u64) -> f64 {
    t as f64 / HOST_HZ as f64
}

fn wall_time() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.)
}

fn read_json(path: &str) -> Option<serde_json::Value> {
    std::fs::read_to_string(path).ok().and_then(|s| serde_json::from_str(&s).ok())
}

fn write_json(path: &str, v: &serde_json::Value) {
    if let Err(e) = std::fs::write(path, crate::klippy::py_json_dumps(v)) {
        klog!("{path}: {e}");
    }
}

/// Python's repr() of a float, for the numbers this module puts into G-code lines
/// ("M140 S60.0", "G1 X10.5 Y3.0 F3000").
pub fn py_float(v: f64) -> String {
    Value::Float(v).to_py_str()
}

/// The settings the screen side keeps in user_print_refer.json.
struct PrintRefer {
    delay_switch: bool,
    location: i64,
    frame: f64,
    interval: i64,
    power_loss_switch: bool,
}

fn print_refer() -> PrintRefer {
    let d = PrintRefer {
        delay_switch: true,
        location: 0,
        frame: 15.,
        interval: 1,
        power_loss_switch: false,
    };
    let Some(j) = read_json(&path_of("user_print_refer.json")) else {
        return d;
    };
    let di = j.get("delay_image");
    let num = |v: Option<&serde_json::Value>, def: f64| {
        v.and_then(|x| x.as_f64().or_else(|| x.as_bool().map(|b| b as i64 as f64)))
            .unwrap_or(def)
    };
    PrintRefer {
        delay_switch: num(di.and_then(|d| d.get("switch")), 1.) != 0.,
        location: num(di.and_then(|d| d.get("location")), 0.) as i64,
        frame: num(di.and_then(|d| d.get("frame")), 15.),
        interval: num(di.and_then(|d| d.get("interval")), 1.) as i64,
        power_loss_switch: j
            .get("power_loss")
            .and_then(|p| p.get("switch"))
            .map(crate::creality::is_truthy)
            .unwrap_or(false),
    }
}

/// One run of the work handler: what it read when it started, and its counters.
#[derive(Default)]
struct WorkRun {
    started: bool,
    eeprom: bool,
    eeprom_state: bool,
    delay_switch: bool,
    location: i64,
    frame: f64,
    interval: i64,
    lines: Vec<String>,
    partial: Vec<u8>,
    error_message: Option<String>,
    last_e: f64,
    cam_layer_count: i64,
    start_time: u64,
    interval_start_time: u64,
}

#[derive(Default)]
pub struct VirtualSd {
    pub dirname: String,
    file: Option<std::fs::File>,
    /// current_file.name: the full path
    pub file_name: String,
    pub file_position: u64,
    pub file_size: u64,
    /// work_timer is not None
    pub work_active: bool,
    pub must_pause_work: bool,
    pub cmd_from_sd: bool,
    pub next_file_position: u64,
    on_error_gcode: Option<usize>,
    run: WorkRun,
    count_g1: i64,
    count_line: i64,
    pub do_resume_status: bool,
    eeprom_write_count: i64,
    /// M106 lines by kind ("M106 S", "M106 P0" ...), in the order first seen
    fan_state: Vec<(String, String)>,
    pub print_first_layer: bool,
    pub first_layer_stop: bool,
    pub count_m204: i64,
    pub layer: i64,
    pub layer_count: i64,
    is_continue_print: bool,
    slow_print: bool,
    slow_count: i64,
    speed_factor: f64,
    pub run_dis: f64,
    pub print_id: String,
    pub cur_print_data: Option<serde_json::Value>,
    layer_key: String,
}

impl Printer {
    pub fn load_virtual_sdcard(&mut self, sec: &str) -> PResult<()> {
        let path = self.cfg.get_str(sec, "path")?;
        let home = std::env::var("HOME").unwrap_or_default();
        let expanded = if let Some(rest) = path.strip_prefix("~/") {
            format!("{home}/{rest}")
        } else {
            path.clone()
        };
        let dirname = normpath(&expanded);
        let on_error = self.cfg.get(sec, "on_error_gcode").unwrap_or("").to_string();
        let on_error_gcode = if on_error.trim().is_empty() {
            None
        } else {
            Some(self.add_template(&format!("{sec}:on_error_gcode"), &on_error)?)
        };
        self.obj.vsd_path = Some(path);
        self.load_print_stats()?;
        self.vsd = Some(Box::new(VirtualSd {
            dirname,
            on_error_gcode,
            eeprom_write_count: 1,
            speed_factor: 1. / 60.,
            ..Default::default()
        }));
        for c in ["M20", "M21", "M23", "M24", "M25", "M26", "M27"] {
            let h: crate::gcode::Handler = match c {
                "M20" => cmd_m20,
                "M21" => |p, _| {
                    p.gcode_respond_raw("SD card ok");
                    Ok(())
                },
                "M23" => cmd_m23,
                "M24" => |p, _| p.vsd_do_resume(),
                "M25" => |p, _| {
                    p.vsd_do_pause();
                    Ok(())
                },
                "M26" => cmd_m26,
                _ => cmd_m27,
            };
            self.register_command(c, h, false, None)?;
        }
        for c in ["M28", "M29", "M30"] {
            self.register_command(c, |_, _| Err("SD write not supported".into()), false, None)?;
        }
        self.register_command(
            "SDCARD_RESET_FILE",
            cmd_sdcard_reset_file,
            false,
            Some("Clears a loaded SD File. Stops the print if necessary"),
        )?;
        self.register_command(
            "SDCARD_PRINT_FILE",
            cmd_sdcard_print_file,
            false,
            Some("Loads a SD file and starts the print.  May include files in subdirectories."),
        )?;
        Ok(())
    }

    /// print_stats (loaded by virtual_sdcard and others).
    pub fn load_print_stats(&mut self) -> PResult<()> {
        if self.obj.print_stats.is_none() {
            let mut ps = crate::objects::PrintStats::default();
            ps.reset();
            if self.profile.creality {
                ps.z_pos = Value::Int(0);
                if let Some(z) = read_json(&path_of("z_pos.json")).and_then(|j| j.get("z_pos").and_then(|v| v.as_f64())) {
                    ps.z_pos = Value::Float(z);
                }
            }
            self.obj.print_stats = Some(ps);
            self.register_command(
                "SET_PRINT_STATS_INFO",
                cmd_set_print_stats_info,
                false,
                Some("Pass slicer info like layer act and total to klipper"),
            )?;
        }
        Ok(())
    }

    // ---- print_stats

    fn gm_epos(&self) -> (f64, f64) {
        (crate::toolhead::pos_mm(self.gm.last_position[3]), self.gm.extrude_factor)
    }

    fn ps_update_filament_usage(&mut self) {
        let (e, f) = self.gm_epos();
        if let Some(ps) = self.obj.print_stats.as_mut() {
            ps.filament_used += (e - ps.last_epos) / f;
            ps.last_epos = e;
        }
    }

    pub fn ps_note_start(&mut self, info_path: Option<&str>) {
        let curtime = now();
        let (e, _) = self.gm_epos();
        let info = info_path.filter(|p| exists(p)).and_then(read_json);
        let Some(ps) = self.obj.print_stats.as_mut() else { return };
        if let Some(j) = &info {
            ps.filament_used = j.get("filament_used").and_then(|v| v.as_f64()).unwrap_or(0.);
        }
        if ps.print_start_time.is_none() {
            let last = info
                .as_ref()
                .and_then(|j| j.get("last_print_duration"))
                .and_then(|v| v.as_f64())
                .filter(|v| *v != 0.);
            ps.print_start_time = Some(match last {
                Some(d) => curtime as f64 / HOST_HZ as f64 - d.trunc(),
                None => secs(curtime),
            });
        } else if let Some(lp) = ps.last_pause_time.take() {
            ps.prev_pause_duration += secs(curtime) - lp;
        }
        ps.last_epos = e;
        ps.state = "printing".into();
        ps.message.clear();
    }

    pub fn ps_note_pause(&mut self) {
        let need_update = self.obj.print_stats.as_ref().is_some_and(|ps| ps.last_pause_time.is_none());
        if need_update {
            if let Some(ps) = self.obj.print_stats.as_mut() {
                ps.last_pause_time = Some(secs(now()));
            }
            self.ps_update_filament_usage();
        }
        if let Some(ps) = self.obj.print_stats.as_mut() {
            if ps.state != "error" {
                ps.state = "paused".into();
            }
        }
    }

    pub fn ps_note_finish(&mut self, state: &str, msg: &str) {
        let Some(ps) = self.obj.print_stats.as_mut() else { return };
        let Some(start) = ps.print_start_time else { return };
        ps.state = state.into();
        ps.message = msg.into();
        ps.total_duration = secs(now()) - start;
        if ps.filament_used < 0.0000001 {
            ps.init_duration = ps.total_duration - ps.prev_pause_duration;
        }
        ps.print_start_time = None;
    }

    fn ps_set_current_file(&mut self, filename: &str) {
        if let Some(ps) = self.obj.print_stats.as_mut() {
            ps.reset();
            ps.filename = filename.into();
        }
    }

    pub fn print_stats_status(&mut self, eventtime: u64) -> Option<Value> {
        let et = secs(eventtime);
        let (running, paused) = {
            let ps = self.obj.print_stats.as_ref()?;
            (ps.print_start_time.is_some(), ps.last_pause_time.is_some())
        };
        if running && !paused {
            self.ps_update_filament_usage();
        }
        let creality = self.profile.creality;
        let ps = self.obj.print_stats.as_mut()?;
        let mut time_paused = ps.prev_pause_duration;
        if let Some(start) = ps.print_start_time {
            if let Some(lp) = ps.last_pause_time {
                time_paused += et - lp;
            }
            ps.total_duration = et - start;
            if ps.filament_used < 0.0000001 {
                ps.init_duration = ps.total_duration - time_paused;
            }
        }
        let print_duration = ps.total_duration - ps.init_duration - time_paused;
        ps.print_duration = print_duration;
        let opt = |v: Option<i64>| v.map(Value::Int).unwrap_or(Value::None);
        let mut items = vec![
            ("filename", Value::from(ps.filename.as_str())),
            ("total_duration", Value::Float(ps.total_duration)),
            ("print_duration", Value::Float(print_duration)),
            ("filament_used", Value::Float(ps.filament_used)),
            ("state", Value::from(ps.state.as_str())),
            ("message", Value::from(ps.message.as_str())),
            (
                "info",
                Value::dict(vec![
                    ("total_layer", opt(ps.info_total_layer)),
                    ("current_layer", opt(ps.info_current_layer)),
                ]),
            ),
        ];
        if creality {
            items.push(("power_loss", Value::Int(ps.power_loss)));
            items.push((
                "z_pos",
                if ps.z_pos.is_undefined() {
                    Value::Int(0)
                } else {
                    ps.z_pos.clone()
                },
            ));
        }
        Some(Value::dict(items))
    }

    /// toolhead.record_z_pos() (Creality): z_pos.json follows Z once it moved more than 5 mm.
    pub fn record_z_pos(&mut self, z: f64) {
        if !self.profile.creality || self.th.limits[2].0 > self.th.limits[2].1 {
            return;
        }
        let Some(ps) = self.obj.print_stats.as_mut() else { return };
        let cur = match &ps.z_pos {
            Value::Int(i) => *i as f64,
            Value::Float(f) => *f,
            _ => 0.,
        };
        if (z - cur).abs() > 5. {
            ps.z_pos = Value::Float(z);
            write_json(&path_of("z_pos.json"), &json!({ "z_pos": z }));
            klog!("record_z_pos:{}", py_float(z));
        }
    }

    // ---- virtual_sdcard status and state

    pub fn vsd_status(&self) -> Option<Value> {
        let v = self.vsd.as_ref()?;
        let progress = if v.file_size != 0 {
            v.file_position as f64 / v.file_size as f64
        } else {
            0.
        };
        let mut items = vec![
            (
                "file_path",
                if v.file.is_some() {
                    Value::from(v.file_name.as_str())
                } else {
                    Value::None
                },
            ),
            ("progress", Value::Float(progress)),
            ("is_active", Value::Bool(v.work_active)),
            ("file_position", Value::Int(v.file_position as i64)),
            ("file_size", Value::Int(v.file_size as i64)),
        ];
        if self.profile.creality {
            items.push(("first_layer_stop", Value::Bool(v.first_layer_stop)));
            items.push(("layer", Value::Int(v.layer)));
            items.push(("layer_count", Value::Int(v.layer_count)));
            items.push(("run_dis", Value::Float(v.run_dis)));
        }
        Some(Value::dict(items))
    }

    pub fn vsd_progress(&self) -> f64 {
        match self.vsd.as_ref() {
            Some(v) if v.file_size != 0 => v.file_position as f64 / v.file_size as f64,
            _ => 0.,
        }
    }

    pub fn vsd_is_active(&self) -> bool {
        self.vsd.as_ref().is_some_and(|v| v.work_active)
    }

    pub fn vsd_cmd_from_sd(&self) -> bool {
        self.vsd.as_ref().is_some_and(|v| v.cmd_from_sd)
    }

    pub fn vsd_handle_shutdown(&mut self) {
        let Some(v) = self.vsd.as_mut() else { return };
        if v.work_active {
            v.must_pause_work = true;
            if let Some(f) = v.file.as_mut() {
                let readpos = v.file_position.saturating_sub(1024);
                let readcount = (v.file_position - readpos) as usize;
                let mut buf = vec![0u8; readcount + 128];
                let n = f.seek(SeekFrom::Start(readpos)).and_then(|_| f.read(&mut buf)).unwrap_or(0);
                buf.truncate(n);
                let split = readcount.min(buf.len());
                klog!(
                    "Virtual sdcard ({}): {:?}\nUpcoming ({}): {:?}",
                    readpos,
                    String::from_utf8_lossy(&buf[..split]),
                    v.file_position,
                    String::from_utf8_lossy(&buf[split..])
                );
            }
        }
        v.print_first_layer = false;
        v.first_layer_stop = false;
        v.count_m204 = 0;
        v.fan_state.clear();
        if let Some(ps) = self.obj.print_stats.as_mut() {
            ps.power_loss = 0;
        }
    }

    /// do_pause(): the file stops after the line it is on.
    pub fn vsd_do_pause(&mut self) {
        let Some(v) = self.vsd.as_mut() else { return };
        if v.work_active {
            v.must_pause_work = true;
            // Klippy waits here for the work handler to end; between lines it ends at once
            if !v.cmd_from_sd {
                self.sd_work_exit();
            }
        }
    }

    /// do_resume(): the work handler starts at the next turn of the main loop.
    pub fn vsd_do_resume(&mut self) -> PResult<()> {
        let Some(v) = self.vsd.as_mut() else { return Ok(()) };
        if v.work_active {
            return Err("SD busy".into());
        }
        v.must_pause_work = false;
        v.work_active = true;
        v.run = WorkRun::default();
        Ok(())
    }

    fn remove_power_loss_files(&mut self) {
        let _ = std::fs::remove_file(path_of("print_file_name.json"));
        let _ = std::fs::remove_file(path_of("exclude_object_info.json"));
    }

    pub fn vsd_do_cancel(&mut self) {
        if let Some(ps) = self.obj.print_stats.as_mut() {
            ps.power_loss = 0;
        }
        {
            let v = self.vsd.as_mut().unwrap();
            v.first_layer_stop = false;
            v.print_first_layer = false;
            v.count_m204 = 0;
            v.layer = 0;
            v.layer_count = 0;
            v.fan_state.clear();
        }
        self.resume_print_speed();
        if self.vsd.as_ref().unwrap().file.is_some() {
            self.vsd_do_pause();
            let v = self.vsd.as_mut().unwrap();
            v.file = None;
            self.ps_note_finish("cancelled", "");
        }
        {
            let v = self.vsd.as_mut().unwrap();
            v.file_position = 0;
            v.file_size = 0;
        }
        self.remove_power_loss_files();
        let _ = std::process::Command::new("sync").status();
        if print_refer().power_loss_switch && self.cr.eeprom.is_some() {
            let _ = self.eeprom_write(1, &[255]);
        }
        self.update_print_history_info(true, "cancelled", None);
        self.report_print_history();
    }

    fn report_print_history(&mut self) {
        let v = self.vsd.as_mut().unwrap();
        if !v.print_id.is_empty() {
            if let Some(d) = v.cur_print_data.take() {
                crate::creality::report_information_data("key701", d);
            }
            v.print_id.clear();
        }
        v.cur_print_data = None;
    }

    fn vsd_reset_file(&mut self) {
        if self.vsd.as_ref().unwrap().file.is_some() {
            self.vsd_do_pause();
            self.vsd.as_mut().unwrap().file = None;
        }
        let v = self.vsd.as_mut().unwrap();
        v.file_position = 0;
        v.file_size = 0;
        if let Some(ps) = self.obj.print_stats.as_mut() {
            ps.reset();
        }
        // virtual_sdcard:reset_file
        self.exclude_object_reset_file();
    }

    fn get_file_list(&self, check_subdirs: bool) -> PResult<Vec<(String, u64)>> {
        let dname = self.vsd.as_ref().unwrap().dirname.clone();
        if check_subdirs {
            let mut out = Vec::new();
            walk(&dname, &dname, &mut out);
            out.sort_by_key(|(n, _)| n.to_lowercase());
            return Ok(out);
        }
        let rd = std::fs::read_dir(&dname).map_err(|e| {
            klog!("virtual_sdcard get_file_list: {e}");
            "Unable to get file list".to_string()
        })?;
        let mut names: Vec<String> = rd
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        names.sort_by_key(|n| n.to_lowercase());
        Ok(names
            .into_iter()
            .filter(|n| !n.starts_with('.'))
            .filter_map(|n| {
                let p = format!("{dname}/{n}");
                let m = std::fs::metadata(&p).ok()?;
                m.is_file().then_some((n, m.len()))
            })
            .collect())
    }

    fn vsd_load_file(&mut self, filename: &str, check_subdirs: bool) -> PResult<()> {
        let files = self.get_file_list(check_subdirs)?;
        let dname = self.vsd.as_ref().unwrap().dirname.clone();
        let opened = (|| {
            let fname = if files.iter().any(|(n, _)| n == filename) {
                filename.to_string()
            } else {
                // files_by_lower: the last of equal lower-case names wins, as a dict does
                files
                    .iter()
                    .rev()
                    .find(|(n, _)| n.to_lowercase() == filename.to_lowercase())
                    .map(|(n, _)| n.clone())?
            };
            let full = format!("{dname}/{fname}");
            let mut f = std::fs::File::open(&full).ok()?;
            let size = f.seek(SeekFrom::End(0)).ok()?;
            f.seek(SeekFrom::Start(0)).ok()?;
            Some((f, normpath_keep(&full), size))
        })();
        let Some((f, full, size)) = opened else {
            klog!("virtual_sdcard file open: {filename}");
            return Err(self.cx_raw(
                r#"{"code":"key121", "msg": "Unable to open file", "values": []}"#.into(),
                "Unable to open file".into(),
            ));
        };
        self.gcode_respond_raw(&format!("File opened:{filename} Size:{size}"));
        self.gcode_respond_raw("File selected");
        let v = self.vsd.as_mut().unwrap();
        v.file = Some(f);
        v.file_name = full;
        v.file_position = 0;
        v.file_size = size;
        self.ps_set_current_file(filename);
        Ok(())
    }

    // ---- the print history and the metadata

    /// get_print_file_metadata(): Creality's metadata.py, run as their Klippy runs it.
    fn get_print_file_metadata(&mut self, filename: &str, filepath: &str) -> serde_json::Value {
        let cmd = format!(
            "/usr/share/klippy-env/bin/python3 /usr/share/klipper/klippy/extras/metadata.py -f '{filename}' -p {filepath}"
        );
        let (tx, rx) = std::sync::mpsc::channel();
        let _ = std::thread::Builder::new().name("metadata".into()).spawn(move || {
            let out = std::process::Command::new("sh").arg("-c").arg(&cmd).output();
            let _ = tx.send(out);
        });
        // the main loop keeps serving the boards while the helper runs (Klippy blocks here)
        let out = loop {
            match rx.try_recv() {
                Ok(o) => break o.ok(),
                Err(std::sync::mpsc::TryRecvError::Empty) => self.pause(ms(20)),
                Err(_) => break None,
            }
        };
        match out.and_then(|o| serde_json::from_slice::<serde_json::Value>(&o.stdout).ok()) {
            Some(v) => v,
            None => {
                klog!("get_print_file_metadata: no result for {filename}");
                json!({})
            }
        }
    }

    fn get_file_layer_count(metadata: &serde_json::Value) -> i64 {
        let Some(m) = metadata.get("metadata") else { return 0 };
        let f = |k: &str| m.get(k).and_then(|v| v.as_f64()).unwrap_or(0.);
        let mut lc = f("layer_count") as i64;
        let (flh, oh, lh) = (f("first_layer_height"), f("object_height"), f("layer_height"));
        if lc == 0 && oh > 0. && lh > 0. {
            lc = ((oh - flh) / lh + 1.).ceil() as i64;
        }
        lc
    }

    fn record_print_history(&mut self) {
        let full = self.vsd.as_ref().unwrap().file_name.clone();
        if !exists(&full) {
            return;
        }
        let p = std::path::Path::new(&full);
        let dir = p.parent().map(|d| d.display().to_string()).unwrap_or_default();
        let name = p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let meta = self.get_print_file_metadata(&name, &dir);
        let layer_count = Self::get_file_layer_count(&meta);
        let start = wall_time();
        let data = json!({
            "end_time": start,
            "filament_used": 0,
            "filename": name,
            "metadata": meta.get("metadata").cloned().unwrap_or(json!({})),
            "print_duration": 0,
            "start_time": start,
            "status": "in_progress",
            "total_duration": 0,
        });
        let v = self.vsd.as_mut().unwrap();
        v.layer_count = layer_count;
        v.print_id = py_float(start);
        v.cur_print_data = Some(json!({ "count": 1, "jobs": [data] }));
    }

    pub fn update_print_history_info(&mut self, only_status: bool, state: &str, error_msg: Option<serde_json::Value>) {
        let (fu, pd, td) = {
            let ps = self.obj.print_stats.as_ref();
            (
                ps.map(|p| p.filament_used).unwrap_or(0.),
                ps.map(|p| p.print_duration).unwrap_or(0.),
                ps.map(|p| p.total_duration).unwrap_or(0.),
            )
        };
        let camera = exists("/tmp/camera_main");
        let v = self.vsd.as_mut().unwrap();
        if v.print_id.is_empty() {
            return;
        }
        let pid = v.print_id.clone();
        let Some(jobs) = v
            .cur_print_data
            .as_mut()
            .and_then(|d| d.get_mut("jobs"))
            .and_then(|j| j.as_array_mut())
        else {
            return;
        };
        let mut report = false;
        for obj in jobs.iter_mut() {
            let st = obj.get("start_time").and_then(|s| s.as_f64()).map(py_float);
            if st.as_deref() != Some(pid.as_str()) {
                continue;
            }
            if !only_status {
                obj["filament_used"] = json!(fu);
                obj["print_duration"] = json!(pd);
                obj["total_duration"] = json!(td);
            }
            obj["end_time"] = json!(wall_time());
            let state = if state.is_empty() { "in_progress" } else { state };
            if let Some(e) = &error_msg {
                obj["error_msg"] = e.clone();
            }
            obj["status"] = json!(state);
            if only_status && (state == "error" || state == "completed") && camera {
                obj["jpg_filename"] = json!(format!("{pid}.jpg"));
                report = true;
            }
        }
        if report {
            self.pause(ms(500));
            crate::creality::report_information_data("key608", json!({ "print_id": pid }));
        }
    }

    /// gcode.py's _respond_error(): an error with a key ends the print's history entry.
    pub fn vsd_note_error_response(&mut self, msg: &str) {
        let Some(v) = self.vsd.as_ref() else { return };
        if v.print_id.is_empty() || v.cur_print_data.is_none() || crate::creality::find_key(msg).is_none() {
            return;
        }
        let err = serde_json::from_str::<serde_json::Value>(msg).unwrap_or_else(|_| json!(msg));
        self.update_print_history_info(true, "error", Some(err));
        self.report_print_history();
    }

    // ---- the power-loss state

    /// gcode_move.recordPrintFileName()
    pub fn record_print_file_name(
        &mut self,
        fan_state: Option<&[(String, String)]>,
        filament_used: f64,
        last_print_duration: f64,
        pressure_advance: &str,
    ) {
        let path = path_of("print_file_name.json");
        let file_name = self.vsd.as_ref().map(|v| v.file_name.clone()).unwrap_or_default();
        let mut fan = serde_json::Map::new();
        let (mut m204, mut old_fu, mut old_lpd, mut sgo, mut old_pa) = (json!(""), json!(0), json!(0), json!(-5), json!(""));
        let (mut last_speed_factor, mut last_speed) = (json!(0.0166666), json!(25));
        if exists(&path) {
            if let Some(r) = read_json(&path) {
                if let Some(f) = r.get("fan_state").and_then(|f| f.as_object()) {
                    fan = f.clone();
                }
                m204 = r.get("M204").cloned().unwrap_or(json!(""));
                old_fu = r.get("filament_used").cloned().unwrap_or(json!(0));
                old_lpd = r.get("last_print_duration").cloned().unwrap_or(json!(0));
                sgo = r.get("SET_GCODE_OFFSET").cloned().unwrap_or(json!(-5));
                old_pa = r.get("pressure_advance").cloned().unwrap_or(json!(""));
                last_speed_factor = r.get("speed_factor").cloned().unwrap_or(json!(0.0166666));
                last_speed = r.get("speed").cloned().unwrap_or(json!(25));
            }
        }
        if let Some(fs) = fan_state {
            let get = |k: &str| fs.iter().find(|(x, _)| x == k).map(|(_, v)| v.clone());
            for k in ["M106 S", "M106 P0", "M106 P1", "M106 P2"] {
                if let Some(v) = get(k) {
                    if fan.get(k).and_then(|x| x.as_str()) != Some(v.as_str()) {
                        fan.insert(k.into(), json!(v));
                        break;
                    }
                }
            }
        }
        let fu = if filament_used != 0. && json!(filament_used) != old_fu {
            json!(filament_used)
        } else {
            old_fu
        };
        let lpd = if last_print_duration != 0. && json!(last_print_duration) != old_lpd {
            json!(last_print_duration)
        } else {
            old_lpd
        };
        let pa = if !pressure_advance.is_empty() && json!(pressure_advance) != old_pa {
            json!(pressure_advance)
        } else {
            old_pa
        };
        let mut data = serde_json::Map::new();
        data.insert("file_path".into(), json!(file_name));
        data.insert("absolute_coord".into(), json!(self.gm.absolute_coord));
        data.insert("absolute_extrude".into(), json!(self.gm.absolute_extrude));
        data.insert("fan_state".into(), serde_json::Value::Object(fan));
        data.insert("M204".into(), m204);
        data.insert("filament_used".into(), fu);
        data.insert("last_print_duration".into(), lpd);
        data.insert("pressure_advance".into(), pa);
        if self.profile.nebula {
            // the Nebula line's recordPrintFileName(): the speeds for the resume (the slow print's
            // first layer keeps the ones from before it), and no G-code offset record
            let slow = self.vsd.as_ref().is_some_and(|v| v.slow_print);
            data.insert("extrude_factor".into(), json!(self.gm.extrude_factor));
            let (sf, sp) = if slow {
                (last_speed_factor, last_speed)
            } else {
                (json!(self.gm.speed_factor), json!(self.gm.speed))
            };
            data.insert("speed_factor".into(), sf);
            data.insert("speed".into(), sp);
        } else {
            data.insert("SET_GCODE_OFFSET".into(), sgo);
        }
        write_json(&path, &serde_json::Value::Object(data));
    }

    /// Writes one key of print_file_name.json while printing (the M204 and SET_GCODE_OFFSET records).
    pub fn print_file_name_set(&mut self, key: &str, val: serde_json::Value) {
        let path = path_of("print_file_name.json");
        if let Some(mut r) = read_json(&path) {
            if let Some(o) = r.as_object_mut() {
                o.insert(key.into(), val);
            }
            write_json(&path, &r);
        }
    }

    pub fn is_printing(&self) -> bool {
        self.obj.print_stats.as_ref().is_some_and(|p| p.state == "printing")
    }

    /// toolhead's M204 (Creality): the first three M204s of a print are kept for a power-loss resume.
    pub fn vsd_note_m204(&mut self, cmd: &str) {
        if !self.profile.creality || !self.is_printing() || !exists(&path_of("print_file_name.json")) {
            return;
        }
        let Some(v) = self.vsd.as_mut() else { return };
        if v.count_m204 >= 3 {
            return;
        }
        v.count_m204 += 1;
        self.print_file_name_set("M204", json!(cmd));
        klog!("Record cmd_M204");
    }

    /// extruder's SET_PRESSURE_ADVANCE (Creality): kept for a power-loss resume.
    pub fn vsd_note_pressure_advance(&mut self, pa: f64, smooth: f64) {
        if !self.profile.creality || !exists(&path_of("print_file_name.json")) {
            return;
        }
        if self.vsd.as_ref().is_some_and(|v| v.file.is_some()) {
            let line = format!(
                "SET_PRESSURE_ADVANCE ADVANCE={} SMOOTH_TIME={}",
                py_float(pa),
                py_float(smooth)
            );
            self.record_print_file_name(None, 0., 0., &line);
        }
    }

    fn get_layer(&self) -> i64 {
        let p = path_of("gcode_layer.json");
        if !exists(&p) {
            return 0;
        }
        match read_json(&p).and_then(|j| {
            j.get("layer")
                .and_then(|l| l.as_i64().or_else(|| l.as_f64().map(|f| f as i64)))
        }) {
            Some(l) => l,
            None => {
                let _ = std::fs::remove_file(&p);
                0
            }
        }
    }

    fn get_print_temperature(&self) -> (f64, f64) {
        let mut bed = 0.;
        let mut ext = 202.;
        if let Some(j) = read_json(&path_of("temperature_info.json")) {
            let num = |k: &str, d: f64| {
                j.get(k)
                    .and_then(|v| v.as_f64().or_else(|| v.as_str().and_then(|s| s.parse().ok())))
                    .unwrap_or(d)
            };
            bed = num("bed", 0.);
            ext = num("extruder", 201.);
        }
        klog!(
            "power_loss get_print_temperature: bed:{}, extruder:{}",
            py_float(bed),
            py_float(ext)
        );
        (bed, ext)
    }

    fn resume_print_speed(&mut self) {
        let Some(v) = self.vsd.as_mut() else { return };
        if !v.slow_print {
            return;
        }
        v.slow_print = false;
        v.slow_count = 0;
        if let Some(r) = read_json(&path_of("speed_mode.json")) {
            let mode = r.get("speed_mode").and_then(|x| x.as_i64()).unwrap_or(-1);
            let value = r.get("value").cloned().unwrap_or(json!(-1));
            let cmd = if mode == 1 && value != json!(-1) {
                format!("M220 S{}", json_py(&value))
            } else if mode == 2 {
                "Qmode".into()
            } else {
                String::new()
            };
            if !cmd.is_empty() {
                let _ = self.run_script(&cmd);
                let _ = self.run_script("M400");
                klog!("power_loss slow_print speed_mode:{cmd} Resume");
            }
        }
        if let Some(r) = read_json(&path_of("flow_rate.json")) {
            let value = r.get("value").cloned().unwrap_or(json!(-1));
            if value != json!(-1) {
                let cmd = format!("M221 S{}", json_py(&value));
                let _ = self.run_script(&cmd);
                let _ = self.run_script("M400");
                klog!("power_loss slow_print resume_flow_rate:{cmd} Resume");
            }
        }
    }

    /// getXYZE(): the last X, Y, Z and E of the G1/G0 lines before `pos`.
    fn get_xyze(&mut self, path: &str, pos: u64) -> PResult<[f64; 4]> {
        let mut r = [0f64; 4];
        let Ok(data) = std::fs::read(path) else { return Ok(r) };
        let mut cur = pos.min(data.len() as u64) as i64;
        // tail_read(): from the current position backwards to the start of a G1/G0 line
        let tail_read = |cur: &mut i64| -> Vec<u8> {
            let mut buf: Vec<u8> = Vec::new();
            loop {
                let b = if (*cur as usize) < data.len() {
                    vec![data[*cur as usize]]
                } else {
                    vec![]
                };
                let mut nb = b.clone();
                nb.extend_from_slice(&buf);
                buf = nb;
                *cur -= 1;
                if *cur < 0 {
                    break;
                }
                if b.first().is_some_and(|c| *c == b'\n' || *c == b'\r') {
                    buf = b"\n".to_vec();
                }
                if (buf.starts_with(b"G1") || buf.starts_with(b"G0")) && buf.ends_with(b"\n") {
                    if let Some(k) = buf.iter().position(|c| *c == b';') {
                        buf.truncate(k);
                        buf.push(b'\n');
                    }
                    break;
                }
            }
            buf
        };
        let parse = |s: &str| -> Option<f64> { s.trim().parse::<f64>().ok() };
        while cur > 0 {
            let raw = tail_read(&mut cur);
            let Ok(line) = String::from_utf8(raw) else {
                let m = r#"{"code": "key572", "msg": "File UnicodeDecodeError"}"#;
                self.respond_info(m, true);
                return Err(m.into());
            };
            let parts: Vec<&str> = line.split(' ').collect();
            let mut bad = false;
            if r[3] == 0. && line.contains('E') {
                for o in parts.iter().filter(|o| o.starts_with('E')) {
                    let v = o[1..].split('\r').next().unwrap_or("").split('\n').next().unwrap_or("");
                    let v = if v.starts_with('.') {
                        format!("0{}", v.trim_matches(' '))
                    } else {
                        v.trim_matches(' ').to_string()
                    };
                    match parse(&v) {
                        Some(x) => r[3] = x,
                        None => bad = true,
                    }
                }
            }
            if !bad && r[0] == 0. && r[1] == 0. {
                for o in parts.iter() {
                    let i = if o.starts_with('X') {
                        0
                    } else if o.starts_with('Y') {
                        1
                    } else {
                        continue;
                    };
                    klog!("power_loss getXYZE {}:{o}", if i == 0 { "X" } else { "Y" });
                    match parse(&o.split('\r').next().unwrap_or("")[1..]) {
                        Some(x) => r[i] = x,
                        None => bad = true,
                    }
                }
            }
            if !bad && r[2] == 0. && line.contains('Z') {
                for o in parts.iter().filter(|o| o.starts_with('Z')) {
                    klog!("power_loss getXYZE Z:{o}");
                    match parse(&o.split('\r').next().unwrap_or("")[1..]) {
                        Some(x) => r[2] = x,
                        None => bad = true,
                    }
                }
            }
            if bad {
                klog!("power_loss getXYZE: a number that does not parse");
                break;
            }
            if r.iter().all(|v| *v != 0.) {
                klog!("power_loss get XYZE:{}", xyze_str(&r));
                break;
            }
        }
        Ok(r)
    }

    /// gcode_move.cmd_CX_RESTORE_GCODE_STATE(): back to where the print was when the power went.
    fn cx_restore_gcode_state(&mut self, file_position: i64, base_e: f64, xyze: [f64; 4]) -> PResult<()> {
        let info = read_json(&path_of("print_file_name.json")).unwrap_or(json!({}));
        let g = |k: &str| info.get(k).cloned();
        let absolute_extrude = g("absolute_extrude").map(|v| crate::creality::is_truthy(&v)).unwrap_or(true);
        let absolute_coord = g("absolute_coord").map(|v| crate::creality::is_truthy(&v)).unwrap_or(true);
        let fan_state: Vec<String> = g("fan_state")
            .and_then(|f| {
                f.as_object()
                    .map(|o| o.values().filter_map(|v| v.as_str().map(String::from)).collect())
            })
            .unwrap_or_default();
        let z_safe_pause = g("variable_z_safe_pause").and_then(|v| v.as_f64()).unwrap_or(0.);
        let m204 = g("M204").and_then(|v| v.as_str().map(String::from)).unwrap_or_default();
        let sgo = g("SET_GCODE_OFFSET").and_then(|v| v.as_f64()).unwrap_or(-5.);
        // the Nebula line's version restores the print's speed and Z moved by a timelapse, adds
        // 1 mm of E (the K1's: -0.7 + 5.0), wraps G28 X Y in SOFT_CHECK_ERROR and sets M221
        let ke = self.profile.nebula;
        let file_speed = g("speed").and_then(|v| v.as_f64()).unwrap_or(25.);
        let file_speed_factor = g("speed_factor").and_then(|v| v.as_f64()).unwrap_or(0.016666666);
        let z_toolhead_moved = g("z_toolhead_moved").and_then(|v| v.as_f64()).unwrap_or(0.);
        let pa = g("pressure_advance")
            .and_then(|v| v.as_str().map(String::from))
            .unwrap_or_default();
        let state_last = [xyze[0], xyze[1], xyze[2], xyze[3] + base_e];
        klog!(
            "power_loss cmd_CX_RESTORE_GCODE_STATE file_position:{file_position} last_position:{} base_position_e:{}",
            xyze_str(&state_last),
            py_float(base_e)
        );
        self.gm.absolute_coord = absolute_coord;
        self.gm.base_position = [0, 0, 0, mm64_to_pos(base_e)];
        self.gm.homing_position = [0; 4];
        if ke {
            self.gm.speed = file_speed;
            self.gm.speed_factor = file_speed_factor;
        } else {
            self.gm.speed = 25.;
            self.gm.speed_factor = 0.016;
        }
        self.gm.extrude_factor = 1.;
        let e_extra = if ke { 1.0 } else { -0.7 + 5.0 };
        let e_diff = crate::toolhead::pos_mm(self.gm.last_position[3]) - state_last[3] + e_extra;
        self.gm.base_position[3] += mm64_to_pos(e_diff);
        for line in &fan_state {
            klog!("power_loss cmd_CX_RESTORE_GCODE_STATE fan set fan:{line}#");
            self.run_script(line)?;
        }
        if ke {
            self.run_script("SOFT_CHECK_ERROR FLAG=1")?;
        }
        self.run_script("G28 X Y")?;
        if ke {
            self.run_script("SOFT_CHECK_ERROR FLAG=0")?;
        }
        self.run_script("BED_MESH_PROFILE LOAD=\"default\"")?;
        let safe_z = self
            .cfg
            .get_f64("gcode_macro PRINTER_PARAM", "variable_z_safe_g28", Some(0.))
            .unwrap_or(0.);
        let x = self.gm.last_position[0];
        let y = self.gm.last_position[1];
        // Stock sets the raw Z to the saved G-code Z plus the lifts, without the mesh. While
        // printing, the raw Z was the G-code Z plus the mesh's correction, so the move back down
        // (through the mesh) added the correction a second time: the print went on higher (or,
        // with a negative mesh, lower) by the mesh's height there. Here the raw Z includes the
        // correction at the saved X/Y and the layer's Z, so the move down lands on the layer.
        let mesh_z = self.bed_mesh_z_adjust(state_last[0], state_last[1], state_last[2]);
        let z = state_last[2] + mesh_z + safe_z + z_safe_pause + if ke { z_toolhead_moved } else { 0. };
        let e = self.gm.last_position[3];
        klog!(
            "power_loss cmd_CX_RESTORE_GCODE_STATE toolhead.set_position z:{} (mesh {})",
            py_float(z),
            py_float(mesh_z)
        );
        self.set_position([x, y, mm64_to_pos(z), e], &[2]);
        self.reset_last_position();
        let speed = self.gm.speed;
        for (l, &s) in self.gm.last_position.iter_mut().zip(state_last.iter()).take(3) {
            *l = mm64_to_pos(s);
        }
        let xy = format!("G1 X{} Y{} F3000", py_float(state_last[0]), py_float(state_last[1]));
        if ke {
            self.run_script(&format!("G1 X{} Y{} F2400", py_float(state_last[0]), py_float(state_last[1])))?;
        } else {
            self.run_script(&xy)?;
        }
        let pos = self.gm.last_position;
        self.gm_move_with_transform(pos, speed)?;
        self.run_script(&xy)?;
        if ke {
            let f = (file_speed / file_speed_factor) as i64;
            self.run_script(&format!("G1 X{} Y{} F{f}", py_float(state_last[0]), py_float(state_last[1])))?;
            klog!("power_loss RESTORE F{f}");
        }
        self.run_script("M400")?;
        if !m204.is_empty() {
            self.run_script(&m204)?;
        }
        if ke && !pa.is_empty() {
            self.run_script(&pa)?;
        }
        self.gm.absolute_extrude = absolute_extrude;
        if ke {
            self.run_script("M221 S100")?;
        }
        if let Some(eo) = read_json(&path_of("exclude_object_info.json")) {
            let lines = |k: &str| -> Vec<String> {
                eo.get(k)
                    .and_then(|a| a.as_array())
                    .map(|a| a.iter().filter_map(|l| l.as_str().map(String::from)).collect())
                    .unwrap_or_default()
            };
            let mut all = lines("EXCLUDE_OBJECT_DEFINE");
            all.extend(lines("EXCLUDE_OBJECT"));
            for l in all {
                if let Err(e) = self.run_script(&l) {
                    klog!("RESTORE EXCLUDE_OBJECT err:{e}");
                }
            }
            let _ = self.run_script("M400");
        }
        if !ke && sgo != -5. {
            let params = if sgo > 0. {
                format!("-{sgo:.3}")
            } else if sgo < 0. {
                format!("{:.3}", sgo.abs())
            } else {
                "0".into()
            };
            let r = self
                .run_script(&format!("SET_GCODE_OFFSET Z_ADJUST={params} MOVE=0"))
                .and_then(|_| self.run_script("Z_OFFSET_APPLY_PROBE"))
                .and_then(|_| self.run_script("M400"));
            if let Err(e) = r {
                klog!("RESTORE SET_GCODE_OFFSET err:{e}");
            }
        }
        if !ke && !pa.is_empty() {
            self.run_script("M400")?;
            self.run_script(&pa)?;
        }
        klog!("power_loss cmd_CX_RESTORE_GCODE_STATE done");
        Ok(())
    }

    /// The part of work_handler before its loop: a print continued after a power loss.
    fn sd_work_begin(&mut self) {
        let name = self.vsd.as_ref().unwrap().file_name.clone();
        klog!("work_handler start print, filename:{name}");
        let refer = print_refer();
        {
            let v = self.vsd.as_mut().unwrap();
            v.count_line = 0;
            v.count_g1 = 0;
            v.eeprom_write_count = 1;
        }
        klog!(
            "delay_photography status: delay_photography_switch:{}, location:{}, frame:{}, interval:{}",
            if refer.delay_switch { "1" } else { "0" },
            refer.location,
            py_float(refer.frame),
            refer.interval
        );
        let eeprom = refer.power_loss_switch && self.cr.eeprom.is_some();
        let mut eeprom_state = true;
        let pfn = path_of("print_file_name.json");
        let (is_continue, do_resume_status) = {
            let v = self.vsd.as_ref().unwrap();
            (v.is_continue_print, v.do_resume_status)
        };
        let mut same = false;
        if is_continue && exists(&pfn) {
            match read_json(&pfn) {
                Some(r) if r.get("file_path").and_then(|p| p.as_str()) == Some(name.as_str()) => same = true,
                _ => {
                    self.remove_power_loss_files();
                    if eeprom {
                        let _ = self.eeprom_write(1, &[255]);
                    }
                }
            }
        }
        if refer.power_loss_switch && is_continue && !do_resume_status && same && eeprom {
            eeprom_state = self.eeprom_read(1, 1).map(|v| v.first() == Some(&255)).unwrap_or(true);
            if !eeprom_state {
                if let Err(e) = self.power_loss_resume(&name) {
                    if let Some(ps) = self.obj.print_stats.as_mut() {
                        ps.power_loss = 0;
                    }
                    klog!("{e}");
                }
            } else {
                let _ = self.run_script("G90");
            }
        } else {
            let _ = self.run_script("G90");
        }
        if eeprom && self.vsd.as_ref().unwrap().file.is_some() {
            self.record_print_file_name(None, 0., 0., "");
        }
        let pos = self.vsd.as_ref().unwrap().file_position;
        klog!("Starting SD card print (position {pos})");
        let ok = {
            let v = self.vsd.as_mut().unwrap();
            match v.file.as_mut() {
                Some(f) => f.seek(SeekFrom::Start(pos)).is_ok(),
                None => false,
            }
        };
        if !ok {
            klog!("virtual_sdcard seek");
            self.vsd.as_mut().unwrap().work_active = false;
            return;
        }
        self.ps_note_start(None);
        let t = now();
        let v = self.vsd.as_mut().unwrap();
        v.run.started = true;
        v.run.eeprom = eeprom;
        v.run.eeprom_state = eeprom_state;
        v.run.delay_switch = refer.delay_switch;
        v.run.location = refer.location;
        v.run.frame = refer.frame;
        v.run.interval = refer.interval;
        v.run.start_time = t;
        v.run.interval_start_time = t;
    }

    fn power_loss_resume(&mut self, name: &str) -> PResult<()> {
        let pfn = path_of("print_file_name.json");
        self.ps_note_start(Some(&pfn));
        self.vsd.as_mut().unwrap().is_continue_print = false;
        klog!("power_loss start do_resume...");
        klog!("power_loss start print, filename:{name}");
        let pos = self.eeprom_read(0, 1)?.first().copied().unwrap_or(0) as usize;
        klog!("power_loss pos:{pos}");
        let fp = self.eeprom_read(pos * 8, 4)?;
        let be = self.eeprom_read(pos * 8 + 4, 4)?;
        let file_position = u32::from_le_bytes([fp[0], fp[1], fp[2], fp[3]]) as i64;
        let base_e = f32::from_le_bytes([be[0], be[1], be[2], be[3]]) as f64;
        klog!(
            "power_loss print_info:{{'file_position': {file_position}, 'base_position_e': {}}}",
            py_float(base_e)
        );
        self.vsd.as_mut().unwrap().file_position = file_position as u64;
        let layer = self.get_layer();
        self.vsd.as_mut().unwrap().layer = layer;
        let (bed, ext) = self.get_print_temperature();
        self.run_script(&format!("M140 S{}", py_float(bed)))?;
        self.run_script(&format!("M109 S{}", py_float(ext)))?;
        let xyze = self.get_xyze(name, file_position as u64)?;
        klog!("power_loss XYZE:{}, file_position:{file_position}  ", xyze_str(&xyze));
        if xyze[2] == 0. {
            klog!("power_loss gcode Z == 0 err");
            self.remove_power_loss_files();
            let _ = std::process::Command::new("sync").status();
            if print_refer().power_loss_switch && self.cr.eeprom.is_some() {
                let _ = self.eeprom_write(1, &[255]);
            }
            self.ps_note_finish("error", "power_loss gcode Z == 0, stop print");
            return Err("power_loss gcode Z == 0, stop print".into());
        }
        if let Err(e) = self.cx_restore_gcode_state(file_position, base_e, xyze) {
            klog!("cmd_CX_RESTORE_GCODE_STATE err:{e}");
            return Err(e);
        }
        klog!("power_loss end do_resume success");
        if let Some(ps) = self.obj.print_stats.as_mut() {
            ps.power_loss = 0;
        }
        if layer > 1 {
            let sf = self.gm.speed_factor;
            let v = self.vsd.as_mut().unwrap();
            v.slow_print = true;
            v.slow_count = layer + 1;
            v.speed_factor = sf;
            self.run_script("M220 S20")?;
            klog!("power_loss slow_print M220 S20 SET");
        }
        Ok(())
    }

    /// Klippy's reactor.pause(NOW): what has come in is handled, the timers that are due run.
    pub fn pause_now(&mut self) {
        self.pause(1);
    }

    /// The main loop's turn for the file being printed: lines until a script waits, the file
    /// ends, a pause is asked for, or a block has been read. True if it did anything.
    pub fn sd_work(&mut self) -> bool {
        if !self.vsd.as_ref().is_some_and(|v| v.work_active) {
            return false;
        }
        if !self.vsd.as_ref().unwrap().run.started {
            self.sd_work_begin();
            return true;
        }
        loop {
            if !self.vsd.as_ref().unwrap().work_active {
                return true;
            }
            if self.vsd.as_ref().unwrap().must_pause_work {
                self.sd_work_exit();
                return true;
            }
            if self.vsd.as_ref().unwrap().run.lines.is_empty() {
                let mut buf = vec![0u8; 8192];
                let n = {
                    let v = self.vsd.as_mut().unwrap();
                    match v.file.as_mut().map(|f| f.read(&mut buf)) {
                        Some(Ok(n)) => n,
                        _ => {
                            klog!("virtual_sdcard read");
                            self.sd_work_exit();
                            return true;
                        }
                    }
                };
                if n == 0 {
                    self.sd_end_of_file();
                    self.sd_work_exit();
                    return true;
                }
                buf.truncate(n);
                let v = self.vsd.as_mut().unwrap();
                let mut data = std::mem::take(&mut v.run.partial);
                data.extend_from_slice(&buf);
                let mut parts: Vec<&[u8]> = data.split(|c| *c == b'\n').collect();
                let partial = parts.pop().unwrap_or(&[]).to_vec();
                let mut lines = Vec::with_capacity(parts.len());
                let mut bad = false;
                for p in parts {
                    match std::str::from_utf8(p) {
                        Ok(s) => lines.push(s.to_string()),
                        Err(_) => {
                            bad = true;
                            break;
                        }
                    }
                }
                if bad {
                    let m = r#"{"code": "key571", "msg": "File UnicodeDecodeError"}"#;
                    self.respond_info(m, true);
                    let v = self.vsd.as_mut().unwrap();
                    v.run.error_message = Some(m.into());
                    self.sd_work_exit();
                    return true;
                }
                lines.reverse();
                v.run.lines = lines;
                v.run.partial = partial;
                self.pause_now();
                return true;
            }
            // a script waits for the G-code mutex: it goes first
            if !self.kx.pending.is_empty() {
                return true;
            }
            let line = {
                let v = self.vsd.as_mut().unwrap();
                v.cmd_from_sd = true;
                let line = v.run.lines.pop().unwrap();
                v.next_file_position = v.file_position + line.len() as u64 + 1;
                line
            };
            let next = self.vsd.as_ref().unwrap().next_file_position;
            self.kx.mutex_held += 1;
            let r = self.sd_run_line(&line);
            self.kx.mutex_held -= 1;
            if let Err(e) = r {
                let on_error = self.vsd.as_ref().unwrap().on_error_gcode;
                self.vsd.as_mut().unwrap().run.error_message = Some(e);
                if let Some(t) = on_error {
                    match self.render_template_simple(t) {
                        Ok(s) => {
                            if let Err(e) = self.run_script(&s) {
                                klog!("virtual_sdcard on_error: {e}");
                            }
                        }
                        Err(e) => klog!("virtual_sdcard on_error: {e}"),
                    }
                }
                let v = self.vsd.as_mut().unwrap();
                v.layer = 0;
                v.layer_count = 0;
                self.resume_print_speed();
                self.sd_work_exit();
                return true;
            }
            let v = self.vsd.as_mut().unwrap();
            v.cmd_from_sd = false;
            v.file_position = v.next_file_position;
            if v.next_file_position != next {
                // M26 or a resume moved the position: read from there
                let pos = v.file_position;
                if v.file.as_mut().map(|f| f.seek(SeekFrom::Start(pos)).is_ok()) != Some(true) {
                    klog!("virtual_sdcard seek");
                    v.work_active = false;
                    return true;
                }
                v.run.lines.clear();
                v.run.partial.clear();
            }
        }
    }

    fn sd_end_of_file(&mut self) {
        let eeprom = self.vsd.as_ref().unwrap().run.eeprom;
        self.vsd.as_mut().unwrap().file = None;
        klog!("Finished SD card print");
        self.gcode_respond_raw("Done printing file");
        self.remove_power_loss_files();
        if eeprom {
            let _ = self.run_script("EEPROM_WRITE_BYTE ADDR=1 VAL=255");
        }
        {
            let v = self.vsd.as_mut().unwrap();
            v.first_layer_stop = false;
            v.print_first_layer = false;
            v.count_m204 = 0;
            v.layer = 0;
            v.layer_count = 0;
            v.fan_state.clear();
        }
        self.update_print_history_info(true, "completed", None);
        self.pause(ms(300));
        if let Some(d) = self.vsd.as_mut().unwrap().cur_print_data.take() {
            crate::creality::report_information_data("key701", d);
        }
        self.vsd.as_mut().unwrap().print_id.clear();
    }

    /// The end of work_handler: the print is paused, complete or failed.
    fn sd_work_exit(&mut self) {
        let (pos, err, has_file) = {
            let v = self.vsd.as_mut().unwrap();
            if !v.work_active {
                return;
            }
            v.count_line = 0;
            v.count_g1 = 0;
            v.do_resume_status = false;
            v.eeprom_write_count = 1;
            v.work_active = false;
            v.cmd_from_sd = false;
            v.run.lines.clear();
            v.run.partial.clear();
            (v.file_position, v.run.error_message.take(), v.file.is_some())
        };
        klog!("Exiting SD card print (position {pos})");
        if let Some(e) = err {
            self.ps_note_finish("error", &e);
        } else if has_file {
            self.ps_note_pause();
        } else {
            self.ps_note_finish("complete", "");
        }
    }

    /// One line of the file, with Creality's bookkeeping around it.
    fn sd_run_line(&mut self, line: &str) -> PResult<()> {
        let t = now();
        let (eeprom, file_position, layer, count_g1, count_line) = {
            let v = self.vsd.as_ref().unwrap();
            (v.run.eeprom, v.file_position, v.layer, v.count_g1, v.count_line)
        };
        if count_line % 4999 == 0 {
            self.update_print_history_info(false, "", None);
        }
        let z = crate::toolhead::pos_mm(self.gm.last_position[2]);
        // the power-loss record in the EEPROM, every 5 s once the print is under way
        let since = secs(t.saturating_sub(self.vsd.as_ref().unwrap().run.start_time));
        if eeprom && (layer > 2 || (count_g1 > 18 && z > 0.6)) && since > 5. && file_position > 0 {
            if let Err(e) = self.power_loss_record(file_position) {
                klog!("EEPROM_WRITE ERROR:{e}");
            }
        }
        if eeprom && count_g1 == 19 {
            let (fs, fu, pd) = self.ps_record_args();
            self.record_print_file_name(Some(&fs), fu, pd, "");
        }
        let since_i = secs(t.saturating_sub(self.vsd.as_ref().unwrap().run.interval_start_time));
        if eeprom && (layer > 2 || z > 3.) && self.vsd.as_ref().unwrap().file.is_some() && since_i > 30. {
            self.vsd.as_mut().unwrap().run.interval_start_time = t;
            let (fs, fu, pd) = self.ps_record_args();
            self.record_print_file_name(Some(&fs), fu, pd, "");
        }
        if line.starts_with("G1") && line.contains('E') {
            if let Some(e) = line.split(' ').next_back().filter(|s| s.starts_with('E')) {
                if let Ok(v) = e.trim_matches(['\r', '\n']).get(1..).unwrap_or("").parse::<f64>() {
                    self.vsd.as_mut().unwrap().run.last_e = v;
                }
            }
        } else if line.starts_with("M106") {
            let l = line.trim_matches(['\r', '\n']).to_string();
            let key = ["M106 S", "M106 P0", "M106 P1", "M106 P2"]
                .into_iter()
                .find(|k| l.starts_with(k));
            if let Some(k) = key {
                let fs = &mut self.vsd.as_mut().unwrap().fan_state;
                match fs.iter_mut().find(|(x, _)| x == k) {
                    Some(slot) => slot.1 = l,
                    None => fs.push((k.to_string(), l)),
                }
            }
        } else if line.starts_with("END_PRINT") {
            self.remove_power_loss_files();
            if eeprom {
                self.run_script("EEPROM_WRITE_BYTE ADDR=1 VAL=255")?;
            }
        }
        // layers
        let nebula = self.profile.nebula;
        let keys: &[&str] = if nebula { &LAYER_KEYS_NEBULA } else { &LAYER_KEYS };
        if let Some(k) = keys.iter().find(|k| line.starts_with(*k)) {
            let v = self.vsd.as_mut().unwrap();
            if v.layer_key.is_empty() {
                v.layer_key = k.to_string();
            }
            if nebula || line.starts_with(v.layer_key.as_str()) {
                v.layer += 1;
                let l = v.layer;
                if let Err(e) = std::fs::write(
                    path_of("gcode_layer.json"),
                    crate::klippy::py_json_dumps(&json!({ "layer": l })),
                ) {
                    klog!("record_layer: {e}");
                }
            }
        }
        let (first_layer, cg1) = {
            let v = self.vsd.as_ref().unwrap();
            (v.print_first_layer, v.count_g1)
        };
        if first_layer && cg1 >= 20 && keys.iter().any(|k| line.starts_with(*k)) {
            klog!("print_first_layer layer_key:{line}");
            self.run_script("FIRST_FLOOR_PAUSE")?;
            self.vsd.as_mut().unwrap().first_layer_stop = true;
        }
        // timelapse frames
        let delay = self.vsd.as_ref().unwrap().run.delay_switch;
        if delay && keys.iter().any(|k| line.starts_with(*k)) && exists("/tmp/camera_main") {
            self.timelapse_frame()?;
            self.vsd.as_mut().unwrap().run.cam_layer_count += 1;
        }
        let (slow, slow_count, layer) = {
            let v = self.vsd.as_ref().unwrap();
            (v.slow_print, v.slow_count, v.layer)
        };
        if slow && layer > 0 && slow_count < layer {
            self.resume_print_speed();
        }
        if line.starts_with("END_PRINT") && delay && exists("/tmp/camera_main") {
            self.run_script("END_PRINT_POINT_WITHOUT_LIFTING")?;
            self.run_script("M400")?;
            let frame = self.vsd.as_ref().unwrap().run.frame;
            let interval = 1.0 / frame;
            let mut left = 1.0f64;
            while left > 0. {
                capture();
                self.pause((interval * HOST_HZ as f64) as u64);
                left -= interval;
            }
        }
        self.run_script(line)?;
        let v = self.vsd.as_mut().unwrap();
        v.count_line += 1;
        if v.count_g1 < 20 && line.starts_with("G1") {
            v.count_g1 += 1;
        }
        Ok(())
    }

    fn ps_record_args(&self) -> (Vec<(String, String)>, f64, f64) {
        let ps = self.obj.print_stats.as_ref();
        (
            self.vsd.as_ref().unwrap().fan_state.clone(),
            ps.map(|p| p.filament_used).unwrap_or(0.),
            ps.map(|p| p.print_duration).unwrap_or(0.),
        )
    }

    fn power_loss_record(&mut self, file_position: u64) -> PResult<()> {
        self.vsd.as_mut().unwrap().run.start_time = now();
        let base_e = (crate::toolhead::pos_mm(self.gm.base_position[3]) * 100.).round() / 100.;
        let mut pos = self.eeprom_read(0, 1)?.first().copied().unwrap_or(0) as i64;
        let first = self.vsd.as_ref().unwrap().run.eeprom_state;
        let fp = file_position as i64;
        if first {
            self.run_script("EEPROM_WRITE_BYTE ADDR=1 VAL=1")?;
            self.run_script(&format!("EEPROM_WRITE_INT ADDR={} VAL={fp}", pos * 8))?;
            self.run_script(&format!("EEPROM_WRITE_FLOAT ADDR={} VAL={}", pos * 8 + 4, py_float(base_e)))?;
            self.run_script(&format!("EEPROM_WRITE_BYTE ADDR=0 VAL={pos}"))?;
            self.vsd.as_mut().unwrap().run.eeprom_state = false;
        } else if self.vsd.as_ref().unwrap().eeprom_write_count < 256 {
            self.run_script(&format!("EEPROM_WRITE_INT ADDR={} VAL={fp}", pos * 8))?;
            self.run_script(&format!("EEPROM_WRITE_FLOAT ADDR={} VAL={}", pos * 8 + 4, py_float(base_e)))?;
        } else {
            self.vsd.as_mut().unwrap().eeprom_write_count = 1;
            pos += 1;
            if pos == 256 {
                pos = 1;
            }
            self.run_script(&format!("EEPROM_WRITE_INT ADDR={} VAL={fp}", pos * 8))?;
            self.run_script(&format!("EEPROM_WRITE_FLOAT ADDR={} VAL={}", pos * 8 + 4, py_float(base_e)))?;
            self.run_script(&format!("EEPROM_WRITE_BYTE ADDR=0 VAL={pos}"))?;
        }
        self.vsd.as_mut().unwrap().eeprom_write_count += 1;
        Ok(())
    }

    /// A timelapse frame at a layer change (Creality's camera program takes it).
    fn timelapse_frame(&mut self) -> PResult<()> {
        let (count, interval, location, count_g1, last_e) = {
            let v = self.vsd.as_ref().unwrap();
            (
                v.run.cam_layer_count,
                v.run.interval.max(1),
                v.run.location,
                v.count_g1,
                v.run.last_e,
            )
        };
        if count % interval != 0 {
            return Ok(());
        }
        if location == 0 {
            capture();
            return Ok(());
        }
        if count_g1 < 20 {
            return Ok(());
        }
        let pos = self.th.commanded_pos;
        let (x, y, z) = (
            crate::toolhead::pos_mm(pos[0]),
            crate::toolhead::pos_mm(pos[1]),
            crate::toolhead::pos_mm(pos[2]),
        );
        self.run_script(&format!("G1 F2400 E{}", py_float(last_e - 3.)))?;
        self.run_script("M400")?;
        self.pause(ms(100));
        self.run_script(&format!("G1 F3000 Z{}", py_float(z + 2.)))?;
        self.run_script("M400")?;
        self.pause(ms(100));
        self.run_script("G0 X5 Y150 F15000")?;
        self.run_script("M400")?;
        capture();
        self.pause(ms(100));
        self.run_script(&format!("G0 X{} Y{} F15000", py_float(x), py_float(y)))?;
        self.run_script("M400")?;
        self.pause(ms(200));
        self.run_script(&format!("G1 F3000 Z{}", py_float(z)))?;
        self.run_script("M400")?;
        self.pause(ms(100));
        self.run_script(&format!("G1 F2400 E{}", py_float(last_e)))?;
        Ok(())
    }

    fn rm_power_loss_info(&mut self) {
        let pfn = path_of("print_file_name.json");
        if self.vsd.as_ref().unwrap().is_continue_print || !exists(&pfn) {
            return;
        }
        if print_refer().power_loss_switch && self.cr.eeprom.is_some() {
            self.remove_power_loss_files();
            match self.run_script("EEPROM_WRITE_BYTE ADDR=1 VAL=255") {
                Ok(()) => klog!("rm power_loss info success"),
                Err(e) => klog!("rm power_loss info fail, err:{e}"),
            }
        }
    }
}

fn capture() {
    klog!("capture 0");
    match std::process::Command::new("sh").arg("-c").arg("capture 0").output() {
        Ok(o) => klog!("capture 0 return:#{}#", String::from_utf8_lossy(&o.stdout)),
        Err(e) => klog!("{e}"),
    }
}

fn xyze_str(r: &[f64; 4]) -> String {
    format!(
        "{{'X': {}, 'Y': {}, 'Z': {}, 'E': {}}}",
        py_float(r[0]),
        py_float(r[1]),
        py_float(r[2]),
        py_float(r[3])
    )
}

/// A JSON number as Python prints it in an f-string ("100", "95.5").
fn json_py(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::Number(n) if n.is_i64() => n.to_string(),
        serde_json::Value::Number(n) => py_float(n.as_f64().unwrap_or(0.)),
        serde_json::Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}

/// os.path.normpath() for the paths this module sees.
fn normpath(p: &str) -> String {
    let abs = p.starts_with('/');
    let mut out: Vec<&str> = Vec::new();
    for c in p.split('/') {
        match c {
            "" | "." => {}
            ".." => {
                if out.last().is_some_and(|l| *l != "..") {
                    out.pop();
                } else if !abs {
                    out.push("..");
                }
            }
            c => out.push(c),
        }
    }
    let s = out.join("/");
    if abs {
        format!("/{s}")
    } else if s.is_empty() {
        ".".into()
    } else {
        s
    }
}

/// os.path.join(dirname, fname) as Python names the open file (no normalising of the name).
fn normpath_keep(p: &str) -> String {
    p.to_string()
}

fn walk(root: &str, dir: &str, out: &mut Vec<(String, u64)>) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.filter_map(|e| e.ok()) {
        let path = e.path();
        // os.walk(followlinks=True)
        let Ok(m) = std::fs::metadata(&path) else { continue };
        let name = e.file_name().to_string_lossy().into_owned();
        if m.is_dir() {
            walk(root, &path.display().to_string(), out);
        } else {
            let ext = name.rsplit('.').next().unwrap_or("");
            let ext = if name.contains('.') { ext } else { name.as_str() };
            if !VALID_GCODE_EXTS.contains(&ext) {
                continue;
            }
            let full = path.display().to_string();
            let r = full.get(root.len() + 1..).unwrap_or(&full).to_string();
            out.push((r, m.len()));
        }
    }
}

// ---- G-code commands

fn cmd_m20(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let files = p.get_file_list(false)?;
    p.gcode_respond_raw("Begin file list");
    for (n, s) in files {
        p.gcode_respond_raw(&format!("{n} {s}"));
    }
    p.gcode_respond_raw("End file list");
    Ok(())
}

fn cmd_m23(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if p.vsd_is_active() {
        return Err("SD busy".into());
    }
    p.vsd_reset_file();
    let raw = g.raw_params();
    let mut f = raw.trim();
    if let Some(s) = f.strip_prefix('/') {
        f = s;
    }
    let f = f.to_string();
    p.vsd_load_file(&f, false)
}

fn cmd_m26(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if p.vsd_is_active() {
        return Err("SD busy".into());
    }
    let pos = g.get_int_lim(p, "S", None, Some(0), None)?;
    p.vsd.as_mut().unwrap().file_position = pos as u64;
    Ok(())
}

fn cmd_m27(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let v = p.vsd.as_ref().unwrap();
    if v.file.is_none() {
        p.gcode_respond_raw("Not SD printing.");
        return Ok(());
    }
    let m = format!("SD printing byte {}/{}", v.file_position, v.file_size);
    p.gcode_respond_raw(&m);
    Ok(())
}

fn cmd_sdcard_reset_file(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.vsd_cmd_from_sd() {
        return Err("SDCARD_RESET_FILE cannot be run from the sdcard".into());
    }
    p.vsd_reset_file();
    Ok(())
}

fn cmd_sdcard_print_file(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    {
        let v = p.vsd.as_mut().unwrap();
        v.print_id.clear();
        v.layer_key.clear();
    }
    if p.vsd_is_active() {
        return Err("SD busy".into());
    }
    p.vsd_reset_file();
    let filename = g.get(p, "FILENAME", None)?;
    // gcmd.get("ISCONTINUEPRINT", False): any value given counts, even "0"
    let cont = g.get_raw("ISCONTINUEPRINT").is_some_and(|s| !s.is_empty());
    p.vsd.as_mut().unwrap().is_continue_print = cont;
    p.rm_power_loss_info();
    let first_floor = g.get_raw("FIRST_FLOOR_PRINT").is_some();
    p.vsd.as_mut().unwrap().print_first_layer = first_floor;
    let f = filename.strip_prefix('/').unwrap_or(&filename).to_string();
    p.vsd_load_file(&f, true)?;
    p.record_print_history();
    p.vsd_do_resume()
}

fn cmd_set_print_stats_info(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let (tl0, cl0) = {
        let ps = p.obj.print_stats.as_ref().unwrap();
        (ps.info_total_layer, ps.info_current_layer)
    };
    let total = match g.get_raw("TOTAL_LAYER") {
        Some(_) => Some(g.get_int_lim(p, "TOTAL_LAYER", None, Some(0), None)?),
        None => tl0,
    };
    let current = match g.get_raw("CURRENT_LAYER") {
        Some(_) => Some(g.get_int_lim(p, "CURRENT_LAYER", None, Some(0), None)?),
        None => cl0,
    };
    let ps = p.obj.print_stats.as_mut().unwrap();
    if total == Some(0) {
        ps.info_total_layer = None;
        ps.info_current_layer = None;
    } else if total != ps.info_total_layer {
        ps.info_total_layer = total;
        ps.info_current_layer = Some(0);
    }
    if let (Some(t), Some(c)) = (ps.info_total_layer, current) {
        if Some(c) != ps.info_current_layer {
            ps.info_current_layer = Some(c.min(t));
        }
    }
    Ok(())
}

impl crate::objects::PrintStats {
    pub fn reset(&mut self) {
        self.filename.clear();
        self.message.clear();
        self.state = "standby".into();
        self.prev_pause_duration = 0.;
        self.last_epos = 0.;
        self.filament_used = 0.;
        self.total_duration = 0.;
        self.print_start_time = None;
        self.last_pause_time = None;
        self.init_duration = 0.;
        self.info_total_layer = None;
        self.info_current_layer = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normpath_like_python() {
        assert_eq!(normpath("/usr/data/printer_data/gcodes/"), "/usr/data/printer_data/gcodes");
        assert_eq!(normpath("/a/./b/../c"), "/a/c");
    }

    #[test]
    fn layer_count_from_heights() {
        let m = json!({"metadata": {"layer_count": 0, "first_layer_height": 0.2, "object_height": 10.0, "layer_height": 0.2}});
        assert_eq!(Printer::get_file_layer_count(&m), 50);
    }
}
