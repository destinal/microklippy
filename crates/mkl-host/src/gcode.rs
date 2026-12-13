// G-code: Klippy's dispatcher (parsing, commands and mux commands, the
// extended NAME=VALUE form, the error texts screen programs match), and the
// core commands of gcode.py, gcode_move.py, toolhead.py and heaters.py.
//
// Follows Klipper's klippy/gcode.py, klippy/extras/gcode_move.py and
// klippy/extras/gcode_arcs.py (Copyright (C) 2016-2024 Kevin O'Connor
// <kevin@koconnor.net>; gcode_arcs.py Copyright (C) 2019 Aleksej
// Vasiljkovic, its planArc() from Marlin), GPLv3, with Creality's changes
// (JSON error keys, the temperature file) in the creality-k1 profile.

use crate::klippy::ExitReason;
use crate::klog;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_jinja::pyfmt::float_repr;
use mkl_motion::trapq::{mm64_to_pos, Pos};
use std::collections::HashMap;

pub type Handler = fn(&mut Printer, &mut GCmd) -> PResult<()>;

#[derive(Clone, Copy)]
pub enum Cmd {
    Fn(Handler),
    /// A gcode_macro (index into the macros).
    Macro(usize),
    /// A mux command (index into the mux table).
    Mux(usize),
}

#[derive(Clone)]
pub struct CmdEntry {
    pub cmd: Cmd,
    pub when_not_ready: bool,
    #[allow(dead_code)] // as registered; HELP lists its own texts
    pub help: Option<String>,
    /// Takes NAME=VALUE parameters (not a letter-and-number command).
    pub extended: bool,
}

pub struct MuxEntry {
    pub key: String,
    /// value (None: the key may be left out) -> handler and its argument
    pub values: Vec<(Option<String>, Handler, usize)>,
}

#[derive(Default)]
pub struct Gcode {
    pub cmds: HashMap<String, CmdEntry>,
    pub mux: Vec<(String, MuxEntry)>,
    pub help: HashMap<String, String>,
}

/// GCodeCommand: a command, its line and its parameters.
#[derive(Debug, Clone)]
pub struct GCmd {
    pub command: String,
    pub commandline: String,
    /// Upper-case names, values as given (extended) or trimmed (traditional).
    pub params: Vec<(String, String)>,
    /// The argument a mux command was registered with (a heater, a pin, ...).
    pub arg: usize,
}

/// Klippy's args_r split: runs of [A-Z_], or one of '*' '/', with the text between.
fn args_split(line: &str) -> Vec<String> {
    let mut parts = vec![String::new()];
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        if c.is_ascii_uppercase() || c == '_' {
            let mut tok = String::from(c);
            while let Some(&n) = chars.peek() {
                if n.is_ascii_uppercase() || n == '_' {
                    tok.push(n);
                    chars.next();
                } else {
                    break;
                }
            }
            parts.push(tok);
            parts.push(String::new());
        } else if c == '*' || c == '/' {
            parts.push(c.to_string());
            parts.push(String::new());
        } else {
            parts.last_mut().unwrap().push(c);
        }
    }
    if parts.last().is_some_and(|p| p.is_empty()) && parts.len() > 1 {
        // re.split keeps a trailing empty string: so do we
    }
    parts
}

/// shlex.split() (POSIX mode) for the extended form's arguments.
fn shlex_split(s: &str) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut have = false;
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            c if c.is_whitespace() => {
                if have {
                    out.push(std::mem::take(&mut cur));
                    have = false;
                }
            }
            '\'' => {
                have = true;
                loop {
                    match chars.next() {
                        Some('\'') => break,
                        Some(x) => cur.push(x),
                        None => return Err("No closing quotation".into()),
                    }
                }
            }
            '"' => {
                have = true;
                loop {
                    match chars.next() {
                        Some('"') => break,
                        Some('\\') => match chars.peek() {
                            Some(&n) if n == '"' || n == '\\' || n == '$' || n == '`' => {
                                cur.push(n);
                                chars.next();
                            }
                            _ => cur.push('\\'),
                        },
                        Some(x) => cur.push(x),
                        None => return Err("No closing quotation".into()),
                    }
                }
            }
            '\\' => {
                have = true;
                match chars.next() {
                    Some(n) => cur.push(n),
                    None => return Err("No escaped character".into()),
                }
            }
            c => {
                have = true;
                cur.push(c);
            }
        }
    }
    if have {
        out.push(cur);
    }
    Ok(out)
}

/// A letter followed by a number ("G1", "M104"): gcode.is_traditional_gcode().
pub fn is_traditional(cmd: &str) -> bool {
    let first = cmd.to_uppercase();
    let first = first.split_whitespace().next().unwrap_or("");
    let mut ch = first.chars();
    match (ch.next(), ch.next()) {
        (Some(a), Some(b)) => a.is_ascii_uppercase() && b.is_ascii_digit() && first[1..].parse::<f64>().is_ok(),
        _ => false,
    }
}

impl GCmd {
    pub fn get_raw(&self, name: &str) -> Option<&str> {
        self.params.iter().find(|(k, _)| k == name).map(|(_, v)| v.as_str())
    }

    pub fn has(&self, name: &str) -> bool {
        self.get_raw(name).is_some()
    }

    /// get(): the value, or the default, or Klippy's "missing" error.
    pub fn get(&self, p: &Printer, name: &str, default: Option<&str>) -> PResult<String> {
        match self.get_raw(name) {
            Some(v) => Ok(v.to_string()),
            None => match default {
                Some(d) => Ok(d.to_string()),
                None => Err(p.cx_raw(
                    format!(
                        r#"{{"code":"key251", "msg":"Error on '{0}': missing {1}", "values":["{0}",{1}"]}}"#,
                        self.commandline, name
                    ),
                    format!("Error on '{}': missing {}", self.commandline, name),
                )),
            },
        }
    }

    fn parse_err(&self, p: &Printer, value: &str) -> String {
        p.cx_raw(
            format!(
                r#"{{"code":"key171", "msg": "Unable to parse '{0}' as a  {1}", "values": ["{0}", "{1}"]}}"#,
                self.commandline, value
            ),
            format!("Error on '{}': unable to parse {}", self.commandline, value),
        )
    }

    /// get_float() with Klippy's limits.
    #[allow(clippy::too_many_arguments)]
    pub fn get_float_lim(
        &self,
        p: &Printer,
        name: &str,
        default: Option<f64>,
        minval: Option<f64>,
        maxval: Option<f64>,
        above: Option<f64>,
        below: Option<f64>,
    ) -> PResult<f64> {
        let v = match self.get_raw(name) {
            None => {
                return match default {
                    Some(d) => Ok(d),
                    None => Err(self.get(p, name, None).unwrap_err()),
                }
            }
            Some(s) => s.trim().parse::<f64>().map_err(|_| self.parse_err(p, s))?,
        };
        self.check_limits(p, name, v, minval, maxval, above, below)?;
        Ok(v)
    }

    #[allow(clippy::too_many_arguments)]
    fn check_limits(
        &self,
        p: &Printer,
        name: &str,
        v: f64,
        minval: Option<f64>,
        maxval: Option<f64>,
        above: Option<f64>,
        below: Option<f64>,
    ) -> PResult<()> {
        let c = &self.commandline;
        let lim = |key: &str, cxw: &str, upw: &str, l: f64| {
            let l = float_repr(l);
            p.cx_raw(
                format!(r#"{{"code":"{key}","msg":"Error on '{c}': {name} {cxw} {l}","values":["{c}","{name}","{l}"]}}"#),
                format!("Error on '{c}': {name} {upw} {l}"),
            )
        };
        if let Some(m) = minval {
            if v < m {
                return Err(lim("key252", "must have minimum of", "must have minimum of", m));
            }
        }
        if let Some(m) = maxval {
            if v > m {
                return Err(lim("key253", "must have maximumof", "must have maximum of", m));
            }
        }
        if let Some(m) = above {
            if v <= m {
                return Err(lim("key254", "must be above", "must be above", m));
            }
        }
        if let Some(m) = below {
            if v >= m {
                return Err(lim("key255", "must be below", "must be below", m));
            }
        }
        Ok(())
    }

    pub fn get_float(&self, p: &Printer, name: &str, default: Option<f64>) -> PResult<f64> {
        self.get_float_lim(p, name, default, None, None, None, None)
    }

    pub fn get_opt_float(&self, p: &Printer, name: &str) -> PResult<Option<f64>> {
        if self.has(name) {
            Ok(Some(self.get_float(p, name, None)?))
        } else {
            Ok(None)
        }
    }

    pub fn get_int_lim(
        &self,
        p: &Printer,
        name: &str,
        default: Option<i64>,
        minval: Option<i64>,
        maxval: Option<i64>,
    ) -> PResult<i64> {
        let v = match self.get_raw(name) {
            None => {
                return match default {
                    Some(d) => Ok(d),
                    None => Err(self.get(p, name, None).unwrap_err()),
                }
            }
            Some(s) => s.trim().parse::<i64>().map_err(|_| self.parse_err(p, s))?,
        };
        self.check_limits(
            p,
            name,
            v as f64,
            minval.map(|x| x as f64),
            maxval.map(|x| x as f64),
            None,
            None,
        )?;
        Ok(v)
    }

    pub fn get_int(&self, p: &Printer, name: &str, default: Option<i64>) -> PResult<i64> {
        self.get_int_lim(p, name, default, None, None)
    }

    /// get_raw_command_parameters()
    pub fn raw_params(&self) -> String {
        let mut command = self.command.clone();
        if command.starts_with("M117 ") || command.starts_with("M118 ") {
            command.truncate(4);
        }
        let mut raw = self.commandline.clone();
        let upper = raw.to_uppercase();
        if !upper.starts_with(&command) {
            if let Some(k) = upper.find(&command) {
                raw = raw[k..].to_string();
            }
            if let Some(end) = raw.rfind('*') {
                raw.truncate(end);
            }
        }
        let mut r = raw.get(command.len()..).unwrap_or("").to_string();
        if r.starts_with(' ') {
            r.remove(0);
        }
        r
    }
}

impl Printer {
    // ---- registration

    pub fn register_command(&mut self, name: &str, h: Handler, when_not_ready: bool, help: Option<&str>) -> PResult<()> {
        self.register_cmd(name, Cmd::Fn(h), when_not_ready, help)
    }

    pub fn register_cmd(&mut self, name: &str, cmd: Cmd, when_not_ready: bool, help: Option<&str>) -> PResult<()> {
        if self.gcode.cmds.contains_key(name) {
            return Err(self.cx("key57", &format!("gcode command {name} already registered"), &[name], None));
        }
        self.gcode.cmds.insert(
            name.to_string(),
            CmdEntry {
                cmd,
                when_not_ready,
                help: help.map(|h| h.to_string()),
                extended: !is_traditional(name),
            },
        );
        if let Some(h) = help {
            self.gcode.help.insert(name.to_string(), h.to_string());
        }
        Ok(())
    }

    /// register_command(cmd, None): removes it, returning what it was.
    pub fn unregister_command(&mut self, name: &str) -> Option<CmdEntry> {
        self.gcode.help.remove(name);
        self.gcode.cmds.remove(name)
    }

    pub fn register_mux_command(
        &mut self,
        cmd: &str,
        key: &str,
        value: Option<&str>,
        h: Handler,
        arg: usize,
        help: Option<&str>,
    ) -> PResult<()> {
        if let Some(i) = self.gcode.mux.iter().position(|(c, _)| c == cmd) {
            let prev_key = self.gcode.mux[i].1.key.clone();
            if prev_key != key {
                return Err(self.cx(
                    "key58",
                    &format!(
                        "mux command {cmd} {key} {} may have only one key ({prev_key})",
                        value.unwrap_or("None")
                    ),
                    &[cmd, key, value.unwrap_or("None"), &prev_key],
                    None,
                ));
            }
            if self.gcode.mux[i].1.values.iter().any(|(v, _, _)| v.as_deref() == value) {
                return Err(self.cx(
                    "key59",
                    &format!("mux command {cmd} {key} {} already registered", value.unwrap_or("None")),
                    &[cmd, key, value.unwrap_or("None"), ""],
                    None,
                ));
            }
            self.gcode.mux[i].1.values.push((value.map(|v| v.to_string()), h, arg));
            return Ok(());
        }
        self.gcode.mux.push((
            cmd.to_string(),
            MuxEntry {
                key: key.to_string(),
                values: vec![(value.map(|v| v.to_string()), h, arg)],
            },
        ));
        let idx = self.gcode.mux.len() - 1;
        self.register_cmd(cmd, Cmd::Mux(idx), false, help)
    }

    pub fn gcode_help_value(&self) -> mkl_jinja::Value {
        let mut items: Vec<(&String, &String)> = self.gcode.help.iter().collect();
        items.sort();
        mkl_jinja::Value::dict(
            items
                .into_iter()
                .map(|(k, v)| (k.as_str(), mkl_jinja::Value::from(v.as_str())))
                .collect(),
        )
    }

    // ---- running G-code

    /// run_script_from_command(): runs inline (the caller holds the mutex).
    pub fn run_script(&mut self, script: &str) -> PResult<()> {
        let lines: Vec<String> = script.split('\n').map(|s| s.to_string()).collect();
        self.process_commands(&lines)
    }

    /// _process_commands() with need_ack=False: an error is reported and ends the script.
    pub fn process_commands(&mut self, lines: &[String]) -> PResult<()> {
        for origline in lines {
            let origline = origline.trim();
            let mut line = origline;
            if let Some(c) = line.find(';') {
                line = &line[..c];
            }
            let parts = args_split(&line.to_uppercase());
            let n = parts.len();
            let mut cmd = String::new();
            if n >= 3 && parts[1] != "N" {
                cmd = format!("{}{}", parts[1], parts[2].trim());
            } else if n >= 5 && parts[1] == "N" {
                cmd = format!("{}{}", parts[3], parts[4].trim());
            }
            let mut params = Vec::new();
            let mut i = 1;
            while i + 1 < n {
                let k = parts[i].clone();
                let v = parts[i + 1].trim().to_string();
                if let Some(slot) = params.iter_mut().find(|(x, _): &&mut (String, String)| *x == k) {
                    slot.1 = v;
                } else {
                    params.push((k, v));
                }
                i += 2;
            }
            let mut g = GCmd {
                command: cmd,
                commandline: origline.to_string(),
                params,
                arg: 0,
            };
            let r = self.dispatch(&mut g);
            if self.profile.creality
                && r.is_ok()
                && (line.starts_with("EXCLUDE_OBJECT_DEFINE") || line.starts_with("EXCLUDE_OBJECT NAME"))
            {
                crate::exclude_object::record_exclude_object_info(line);
            }
            if let Err(e) = r {
                self.respond_error(&e);
                // gcode:command_error's handlers: gcode_move's, then the probe's
                self.reset_last_position();
                self.probe_handle_command_error();
                return Err(e);
            }
        }
        Ok(())
    }

    fn dispatch(&mut self, g: &mut GCmd) -> PResult<()> {
        let entry = self.gcode.cmds.get(&g.command).cloned();
        let entry = match entry {
            Some(e) if e.when_not_ready || self.kx.is_printer_ready => e,
            _ => return self.cmd_default(g),
        };
        if entry.extended {
            self.extended_params(g)?;
        }
        if !g.command.is_empty() && g.command != "M105" {
            self.note(&format!("gcode: {}", g.commandline));
        }
        match entry.cmd {
            Cmd::Fn(h) => h(self, g),
            Cmd::Macro(i) => self.run_macro(i, g),
            Cmd::Mux(i) => {
                let (key, values) = {
                    let m = &self.gcode.mux[i].1;
                    (m.key.clone(), m.values.clone())
                };
                let key_param = if values.iter().any(|(v, _, _)| v.is_none()) {
                    g.get_raw(&key).map(|s| s.to_string())
                } else {
                    Some(g.get(self, &key, None)?)
                };
                match values.iter().find(|(v, _, _)| *v == key_param) {
                    Some((_, h, arg)) => {
                        g.arg = *arg;
                        h(self, g)
                    }
                    None => {
                        let kp = key_param.unwrap_or_else(|| "None".into());
                        Err(self.cx(
                            "key69",
                            &format!("The value '{kp}' is not valid for {key}"),
                            &[&kp, &key],
                            None,
                        ))
                    }
                }
            }
        }
    }

    /// _get_extended_params(): NAME=VALUE pairs, the names in upper case.
    fn extended_params(&self, g: &mut GCmd) -> PResult<()> {
        let line = g.commandline.trim_start();
        // optional line number, then the command
        let mut rest = line;
        if rest.starts_with('N') || rest.starts_with('n') {
            let digits = rest[1..].chars().take_while(|c| c.is_ascii_digit()).count();
            if digits > 0 {
                rest = rest[1 + digits..].trim_start();
            }
        }
        let cmd_len = rest
            .char_indices()
            .take_while(|(i, c)| {
                if *i == 0 {
                    c.is_ascii_alphabetic() || *c == '_'
                } else {
                    c.is_ascii_alphanumeric() || *c == '_'
                }
            })
            .count();
        let malformed = || {
            self.cx(
                "key513",
                &format!("Malformed command '{}'", g.commandline),
                &[&g.commandline],
                None,
            )
        };
        if cmd_len < 2 {
            return Err(malformed());
        }
        let after = &rest[cmd_len..];
        if !(after.is_empty() || after.starts_with(char::is_whitespace)) {
            return Err(malformed());
        }
        // the arguments end at a comment: '#', '*', ';' (Creality: '|' or '*' for SDCARD_PRINT_FILE)
        let sdcard = self.profile.creality && g.commandline.starts_with("SDCARD_PRINT_FILE");
        let stop = |c: char| {
            if sdcard {
                c == '|' || c == '*'
            } else {
                c == '#' || c == '*' || c == ';'
            }
        };
        let args = match after.find(stop) {
            Some(k) => &after[..k],
            None => after,
        };
        let toks = shlex_split(args.trim()).map_err(|e| {
            self.cx(
                "key514",
                &format!("Malformed command args '{}'", g.commandline),
                &[&e],
                Some(format!("Malformed command args '{}'", g.commandline)),
            )
        })?;
        let mut params: Vec<(String, String)> = Vec::new();
        for t in toks {
            let Some((k, v)) = t.split_once('=') else {
                return Err(self.cx(
                    "key514",
                    &format!("Malformed command args '{}'", g.commandline),
                    &["not enough values to unpack (expected 2, got 1)"],
                    Some(format!("Malformed command args '{}'", g.commandline)),
                ));
            };
            let k = k.to_uppercase();
            if let Some(slot) = params.iter_mut().find(|(x, _)| *x == k) {
                slot.1 = v.to_string();
            } else {
                params.push((k, v.to_string()));
            }
        }
        g.params = params;
        Ok(())
    }

    /// cmd_default(): a command nobody registered.
    fn cmd_default(&mut self, g: &mut GCmd) -> PResult<()> {
        let cmd = g.command.clone();
        if cmd == "M105" {
            self.respond_raw_ack("T:0");
            return Ok(());
        }
        if cmd == "M21" {
            return Ok(());
        }
        if !self.kx.is_printer_ready {
            return Err(self.state_message().0);
        }
        if cmd.is_empty() {
            if !g.commandline.is_empty() {
                klog!("{}", g.commandline);
            }
            return Ok(());
        }
        if (cmd == "M140" || cmd == "M104") && g.get_float(self, "S", Some(0.))? == 0. {
            return Ok(());
        }
        if cmd == "M107" || (cmd == "M106" && g.get_float(self, "S", Some(1.))? == 0.) {
            return Ok(());
        }
        if self.profile.creality {
            self.respond_info(
                &format!(r#"{{"code":"key61, "msg":"Unknown command:{cmd}", "values": ["{cmd}"]}}"#),
                true,
            );
        } else {
            self.respond_info(&format!("Unknown command:\"{cmd}\""), true);
        }
        Ok(())
    }

    /// _respond_error(): the first line with "!! ", the rest as information.
    pub fn respond_error(&mut self, msg: &str) {
        klog!("{msg}");
        if self.profile.creality {
            self.vsd_note_error_response(msg);
            self.creality_report_error(msg);
        }
        let lines: Vec<&str> = msg.trim().split('\n').collect();
        if lines.len() > 1 {
            self.respond_info(&lines.join("\n"), false);
        }
        self.gcode_respond_raw(&format!("!! {}", lines[0].trim()));
    }

    /// An answer that would go with "ok" on a serial line; here, output.
    pub fn respond_raw_ack(&mut self, msg: &str) {
        self.gcode_respond_raw(msg);
    }

    // ---- the commands registered before the configuration is read

    pub fn register_base_commands(&mut self) -> PResult<()> {
        self.register_command("M110", |_, _| Ok(()), true, None)?;
        self.register_command("M112", cmd_m112, true, Some("Emergency stop"))?;
        self.register_command("M115", cmd_m115, true, None)?;
        self.register_command(
            "RESTART",
            cmd_restart,
            true,
            Some("Reload config file and restart host software"),
        )?;
        self.register_command(
            "FIRMWARE_RESTART",
            cmd_firmware_restart,
            true,
            Some("Restart firmware, host, and reload config"),
        )?;
        self.register_command("ECHO", cmd_echo, true, None)?;
        self.register_command("STATUS", cmd_status, true, Some("Report the printer status"))?;
        self.register_command(
            "HELP",
            cmd_help,
            true,
            Some("Report the list of available extended G-Code commands"),
        )?;
        Ok(())
    }

    /// gcode_move, toolhead and the other core objects' commands.
    pub fn register_core_commands(&mut self) -> PResult<()> {
        for c in ["G1", "G0"] {
            self.register_command(c, cmd_g1, false, None)?;
        }
        self.register_command(
            "G20",
            |p, _| Err(p.cx("key275", "Machine does not support G20 (inches) command", &[], None)),
            false,
            None,
        )?;
        self.register_command("G21", |_, _| Ok(()), false, None)?;
        self.register_command(
            "M82",
            |p, _| {
                p.gm.absolute_extrude = true;
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "M83",
            |p, _| {
                p.gm.absolute_extrude = false;
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "G90",
            |p, _| {
                p.gm.absolute_coord = true;
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "G91",
            |p, _| {
                p.gm.absolute_coord = false;
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command("G92", cmd_g92, false, None)?;
        self.register_command("M220", cmd_m220, false, None)?;
        self.register_command("M221", cmd_m221, false, None)?;
        self.register_command("M114", cmd_m114, true, None)?;
        self.register_command(
            "SET_GCODE_OFFSET",
            cmd_set_gcode_offset,
            false,
            Some("Set a virtual offset to g-code positions"),
        )?;
        self.register_command(
            "SAVE_GCODE_STATE",
            cmd_save_gcode_state,
            false,
            Some("Save G-Code coordinate state"),
        )?;
        self.register_command(
            "RESTORE_GCODE_STATE",
            cmd_restore_gcode_state,
            false,
            Some("Restore a previously saved G-Code state"),
        )?;
        self.register_command(
            "GET_POSITION",
            cmd_get_position,
            false,
            Some("Return information on the current location of the toolhead"),
        )?;
        if self.profile.creality {
            self.register_command(
                "SET_POSITION",
                cmd_set_position,
                true,
                Some("SET_POSITION information on the current location of the toolhead"),
            )?;
        }
        // homing: rails with endstops of their own (sensorless and probe homing come in stage 2)
        if self.rails.len() == 3 && (self.rails.iter().all(|r| !r.endstops.is_empty()) || self.prtouch_handover()) {
            self.register_command("G28", crate::homing::cmd_g28, false, None)?;
        }
        // query_endstops (loaded with the rails, on every profile: the same in v0.11 and v0.14)
        if self.rails.len() == 3 {
            self.register_command(
                "QUERY_ENDSTOPS",
                crate::query_endstops::cmd_query_endstops,
                false,
                Some("Report on the status of each endstop"),
            )?;
            self.register_command("M119", crate::query_endstops::cmd_query_endstops, false, None)?;
        }
        // toolhead
        self.register_command("G4", cmd_g4, false, None)?;
        self.register_command(
            "M400",
            |p, _| {
                p.wait_moves();
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "SET_VELOCITY_LIMIT",
            cmd_set_velocity_limit,
            false,
            Some("Set printer velocity limits"),
        )?;
        self.register_command("M204", cmd_m204, false, None)?;
        // stepper_enable
        self.register_command(
            "M18",
            |p, _| {
                p.motor_off();
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "M84",
            |p, _| {
                p.motor_off();
                Ok(())
            },
            false,
            None,
        )?;
        if self.arc_resolution.is_some() {
            self.register_command("G2", |p, g| p.cmd_arc(g, true), false, None)?;
            self.register_command("G3", |p, g| p.cmd_arc(g, false), false, None)?;
            for (i, c) in ["G17", "G18", "G19"].iter().enumerate() {
                let h: Handler = match i {
                    0 => |p, _| {
                        p.gm.arc_plane = 0;
                        Ok(())
                    },
                    1 => |p, _| {
                        p.gm.arc_plane = 1;
                        Ok(())
                    },
                    _ => |p, _| {
                        p.gm.arc_plane = 2;
                        Ok(())
                    },
                };
                self.register_command(c, h, false, None)?;
            }
        }
        if self.ext.is_some() {
            self.register_command(
                "SET_PRESSURE_ADVANCE",
                cmd_set_pressure_advance,
                false,
                Some("Set pressure advance parameters"),
            )?;
        }
        if self.shapers.is_some() {
            self.register_command(
                "SET_INPUT_SHAPER",
                cmd_set_input_shaper,
                false,
                Some("Set cartesian parameters for input shaper"),
            )?;
        }
        Ok(())
    }

    // ---- gcode_move

    /// gcode_move.reset_last_position() (only once the printer is ready, as in Klippy).
    pub fn reset_last_position(&mut self) {
        if self.kx.is_printer_ready {
            self.gm.last_position = self.gm_position_from_toolhead();
        }
    }

    /// position_with_transform(): bed_mesh's get_position when it set the move transform.
    fn gm_position_from_toolhead(&mut self) -> [Pos; 4] {
        let p = self.gm_below_tuning_position();
        if self.tuning.active {
            self.tuning_set_last_position(p);
        }
        p
    }

    /// The position of the chain below tuning_tower: exclude_object's when it is in the chain.
    pub fn gm_below_tuning_position(&mut self) -> [Pos; 4] {
        if let Some(p) = self.exclude_get_position() {
            return p;
        }
        self.gm_next_position()
    }

    /// The position of the transform below exclude_object: bed_mesh's, else the toolhead's.
    pub fn gm_next_position(&mut self) -> [Pos; 4] {
        if self.bed_mesh.is_some() {
            return self.bed_mesh_get_position();
        }
        self.th.commanded_pos
    }

    /// move_with_transform(): bed_mesh's move when it set the move transform, else the toolhead's.
    pub fn gm_move_with_transform(&mut self, pos: [Pos; 4], speed: f64) -> PResult<()> {
        self.tuning_move(pos)?;
        let pos = match self.exclude_move(pos) {
            Some(Some(p)) => p,
            // inside an excluded object: the move is left out
            Some(None) => return Ok(()),
            None => pos,
        };
        if self.bed_mesh.is_some() {
            return self.bed_mesh_move(pos, speed);
        }
        self.move_to(pos, speed)
    }

    pub fn gm_reset_after_homing(&mut self) {
        self.reset_last_position();
    }

    /// gcode_move.cmd_G1()
    fn g1(&mut self, xyz: [Option<f64>; 3], e: Option<f64>, f: Option<f64>) -> PResult<()> {
        for (i, v) in xyz.iter().enumerate() {
            if let Some(v) = v {
                let p = mm64_to_pos(*v);
                if self.gm.absolute_coord {
                    self.gm.last_position[i] = p + self.gm.base_position[i];
                } else {
                    self.gm.last_position[i] += p;
                }
            }
        }
        if let Some(v) = e {
            let p = mm64_to_pos(v * self.gm.extrude_factor);
            if self.gm.absolute_extrude && self.gm.absolute_coord {
                self.gm.last_position[3] = p + self.gm.base_position[3];
            } else {
                self.gm.last_position[3] += p;
            }
        }
        if let Some(f) = f {
            if f <= 0. {
                return Err(String::new());
            }
            self.gm.speed = f * self.gm.speed_factor;
        }
        let pos = self.gm.last_position;
        let speed = self.gm.speed;
        self.gm_move_with_transform(pos, speed)
    }

    fn cmd_arc(&mut self, g: &mut GCmd, clockwise: bool) -> PResult<()> {
        if !self.gm.absolute_coord {
            return Err("G2/G3 does not support relative move mode".into());
        }
        if g.has("R") {
            return Err("G2/G3 does not support R moves".into());
        }
        let gm = &self.gm;
        let cur: Vec<f64> = (0..4).map(|i| pos_mm(gm.last_position[i] - gm.base_position[i])).collect();
        let target = [
            g.get_float(self, "X", Some(cur[0]))?,
            g.get_float(self, "Y", Some(cur[1]))?,
            g.get_float(self, "Z", Some(cur[2]))?,
        ];
        let (names, axes) = match self.gm.arc_plane {
            1 => (["I", "K"], [0, 2, 1]),
            2 => (["J", "K"], [1, 2, 0]),
            _ => (["I", "J"], [0, 1, 2]),
        };
        let off = [g.get_float(self, names[0], Some(0.))?, g.get_float(self, names[1], Some(0.))?];
        if off[0] == 0. && off[1] == 0. {
            return Err("G2/G3 requires IJ, IK or JK parameters".into());
        }
        let res = self.arc_resolution.unwrap_or(1.);
        let (a, b, h) = (axes[0], axes[1], axes[2]);
        let (r_p, r_q) = (-off[0], -off[1]);
        let (center_p, center_q) = (cur[a] - r_p, cur[b] - r_q);
        let (rt_a, rt_b) = (target[a] - center_p, target[b] - center_q);
        let mut angular = (r_p * rt_b - r_q * rt_a).atan2(r_p * rt_a + r_q * rt_b);
        if angular < 0. {
            angular += 2. * std::f64::consts::PI;
        }
        if clockwise {
            angular -= 2. * std::f64::consts::PI;
        }
        if angular == 0. && cur[a] == target[a] && cur[b] == target[b] {
            angular = 2. * std::f64::consts::PI;
        }
        let linear = target[h] - cur[h];
        let flat = r_p.hypot(r_q) * angular;
        let travel = if linear != 0. { flat.hypot(linear) } else { flat.abs() };
        let segments = (travel / res).floor().max(1.);
        let (theta, lin) = (angular / segments, linear / segments);
        let mut coords = Vec::new();
        for i in 1..segments as usize {
            let (sin, cos) = (i as f64 * theta).sin_cos();
            let rp = -off[0] * cos + off[1] * sin;
            let rq = -off[0] * sin - off[1] * cos;
            let mut c = [0.; 3];
            c[a] = center_p + rp;
            c[b] = center_q + rq;
            c[h] = cur[h] + i as f64 * lin;
            coords.push(c);
        }
        coords.push(target);
        let e = g.get_opt_float(self, "E")?;
        let f = g.get_opt_float(self, "F")?;
        let (mut e_base, mut e_per_move) = (0., 0.);
        if let Some(e) = e {
            if self.gm.absolute_extrude {
                e_base = cur[3];
            }
            e_per_move = (e - e_base) / coords.len() as f64;
        }
        for c in coords {
            let e = if e_per_move != 0. {
                let v = e_base + e_per_move;
                if self.gm.absolute_extrude {
                    e_base += e_per_move;
                }
                Some(v)
            } else {
                None
            };
            self.g1([Some(c[0]), Some(c[1]), Some(c[2])], e, f).map_err(|e| {
                if e.is_empty() {
                    "Invalid speed".to_string()
                } else {
                    e
                }
            })?;
        }
        Ok(())
    }

    /// The temperature file of Creality's gcode.py (for the power-loss resume).
    fn note_temperature_command(&mut self, line: &str) {
        if !self.profile.creality {
            return;
        }
        // gcode.py hands it the line with its comment cut off: "M140 S55 ;Set bed temp" would
        // otherwise end at the "S" of "Set" and not parse (the bed's record stayed at 0)
        let line = line.split(';').next().unwrap_or("").trim();
        let key = if line.starts_with("M104") || line.starts_with("M109") {
            "extruder"
        } else if line.starts_with("M140") || line.starts_with("M190") {
            "bed"
        } else {
            return;
        };
        self.creality_note_temperature(key, line);
    }
}

// ---- command handlers

fn cmd_m112(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let m = p.cx("key70", "Shutdown due to M112 command", &[], None);
    p.invoke_shutdown(&m);
    Ok(())
}

fn cmd_m115(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let v = p.kx.args.software_version.clone();
    p.respond_raw_ack(&format!("FIRMWARE_NAME:Klipper FIRMWARE_VERSION:{v}"));
    Ok(())
}

fn cmd_restart(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.kx.is_printer_ready {
        p.wait_moves();
    }
    p.request_exit(ExitReason::Restart);
    Ok(())
}

fn cmd_firmware_restart(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.kx.is_printer_ready {
        p.wait_moves();
    }
    p.request_exit(ExitReason::FirmwareRestart);
    Ok(())
}

fn cmd_echo(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let line = g.commandline.clone();
    p.respond_info(&line, true);
    Ok(())
}

fn cmd_status(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.kx.is_printer_ready {
        p.respond_info("Klipper state: Ready", false);
        return Ok(());
    }
    let (msg, _) = p.state_message();
    let msg = format!("{}\nKlipper state: Not ready", msg.trim_end());
    Err(msg)
}

fn cmd_help(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let mut out = Vec::new();
    if !p.kx.is_printer_ready {
        if p.profile.creality {
            out.push("{\"code\":\"key72\", \"msg\": \"Printer is not ready - not all commands available.\n".to_string());
        } else {
            out.push("Printer is not ready - not all commands available.".to_string());
        }
    }
    out.push("Available extended commands:".to_string());
    let mut names: Vec<&String> = p.gcode.cmds.keys().filter(|k| p.gcode.help.contains_key(*k)).collect();
    names.sort();
    for n in names {
        out.push(format!("{:<10}: {}", n, p.gcode.help[n]));
    }
    let text = out.join("\n");
    p.respond_info(&text, false);
    Ok(())
}

fn cmd_g1(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let num = |p: &Printer, k: &str| -> PResult<Option<f64>> {
        match g.get_raw(k) {
            None => Ok(None),
            Some(v) => v.trim().parse::<f64>().map(Some).map_err(|_| {
                p.cx_raw(
                    format!(
                        r#"{{"code":"key273": "msg":"Unable to parse move '{0}'", "values":["{0}"]}}"#,
                        g.commandline
                    ),
                    format!("Unable to parse move '{}'", g.commandline),
                )
            }),
        }
    };
    let xyz = [num(p, "X")?, num(p, "Y")?, num(p, "Z")?];
    let e = num(p, "E")?;
    let f = num(p, "F")?;
    p.g1(xyz, e, f).map_err(|e| {
        if e.is_empty() {
            p.cx_raw(
                format!(
                    r#"{{"code":"key272": "msg":"Invalid speed in '{0}'", "values":["{0}"]}}"#,
                    g.commandline
                ),
                format!("Invalid speed in '{}'", g.commandline),
            )
        } else {
            e
        }
    })
}

fn cmd_g92(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let mut any = false;
    for (i, c) in ["X", "Y", "Z", "E"].iter().enumerate() {
        if let Some(v) = g.get_opt_float(p, c)? {
            let v = if i == 3 { v * p.gm.extrude_factor } else { v };
            p.gm.base_position[i] = p.gm.last_position[i] - mm64_to_pos(v);
            any = true;
        }
    }
    if !any {
        p.gm.base_position = p.gm.last_position;
    }
    Ok(())
}

fn cmd_m220(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let v = g.get_float_lim(p, "S", Some(100.), None, None, Some(0.), None)? / (60. * 100.);
    p.gm.speed = p.gm.speed / p.gm.speed_factor * v;
    p.gm.speed_factor = v;
    // Creality: SAVE=1 keeps the speed for the print after a power loss
    if p.profile.creality && p.vsd.is_some() {
        let r = (|| -> PResult<()> {
            let save = g.get(p, "SAVE", Some("0"))?.parse::<i64>().map_err(|e| e.to_string())?;
            let s = g.get_float_lim(p, "S", Some(100.), None, None, Some(0.), None)? as i64;
            if save == 1 {
                let j = serde_json::json!({"speed_mode": 1, "value": s});
                std::fs::write(
                    format!("{}/speed_mode.json", crate::creality::USERDATA),
                    crate::klippy::py_json_dumps(&j),
                )
                .map_err(|e| e.to_string())?;
            }
            Ok(())
        })();
        if let Err(e) = r {
            klog!("cmd_M220 err {e}");
        }
    }
    Ok(())
}

fn cmd_m221(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let new = g.get_float_lim(p, "S", Some(100.), None, None, Some(0.), None)? / 100.;
    let last_e = p.gm.last_position[3];
    let e_value = (last_e - p.gm.base_position[3]) as f64 / p.gm.extrude_factor;
    p.gm.base_position[3] = last_e - (e_value * new) as Pos;
    p.gm.extrude_factor = new;
    if p.profile.creality && p.vsd.is_some() {
        let r = (|| -> PResult<()> {
            let save = g.get(p, "SAVE", Some("0"))?.parse::<i64>().map_err(|e| e.to_string())?;
            let s = g.get_float_lim(p, "S", Some(100.), None, None, Some(0.), None)? as i64;
            if save == 1 {
                let j = serde_json::json!({"value": s});
                std::fs::write(
                    format!("{}/flow_rate.json", crate::creality::USERDATA),
                    crate::klippy::py_json_dumps(&j),
                )
                .map_err(|e| e.to_string())?;
            }
            Ok(())
        })();
        if let Err(e) = r {
            klog!("cmd_M221 err {e}");
        }
    }
    Ok(())
}

fn cmd_m114(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let pos = p.gm.last_position;
    let b = p.gm.base_position;
    let msg = format!(
        "X:{:.3} Y:{:.3} Z:{:.3} E:{:.3}",
        pos_mm(pos[0] - b[0]),
        pos_mm(pos[1] - b[1]),
        pos_mm(pos[2] - b[2]),
        pos_mm(pos[3] - b[3])
    );
    p.respond_raw_ack(&msg);
    Ok(())
}

fn cmd_set_gcode_offset(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let mut move_delta = [0i64; 4];
    for (i, c) in ["X", "Y", "Z", "E"].iter().enumerate() {
        let mut offset = g.get_opt_float(p, c)?;
        if offset.is_none() {
            if let Some(adj) = g.get_opt_float(p, &format!("{c}_ADJUST"))? {
                offset = Some(adj + pos_mm(p.gm.homing_position[i]));
            }
        }
        let Some(off) = offset else { continue };
        let off = mm64_to_pos(off);
        let delta = off - p.gm.homing_position[i];
        move_delta[i] = delta;
        p.gm.base_position[i] += delta;
        p.gm.homing_position[i] = off;
    }
    if g.get_int(p, "MOVE", Some(0))? != 0 {
        let speed = g.get_float_lim(
            p,
            "MOVE_SPEED",
            Some(p.gm.speed / p.gm.speed_factor / 60. * 60.),
            None,
            None,
            Some(0.),
            None,
        )?;
        for (l, d) in p.gm.last_position.iter_mut().zip(move_delta) {
            *l += d;
        }
        let pos = p.gm.last_position;
        p.gm_move_with_transform(pos, speed)?;
    }
    Ok(())
}

fn cmd_save_gcode_state(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let name = g.get(p, "NAME", Some("default"))?;
    let st = p.gm.clone();
    p.gm_saved.insert(name, st);
    Ok(())
}

fn cmd_restore_gcode_state(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let name = g.get(p, "NAME", Some("default"))?;
    let Some(st) = p.gm_saved.get(&name).cloned() else {
        return Err(p.cx("key274", &format!("Unknown g-code state: {name}"), &[&name], None));
    };
    p.gm.absolute_coord = st.absolute_coord;
    p.gm.absolute_extrude = st.absolute_extrude;
    p.gm.base_position = st.base_position;
    p.gm.homing_position = st.homing_position;
    p.gm.speed = st.speed;
    p.gm.speed_factor = st.speed_factor;
    p.gm.extrude_factor = st.extrude_factor;
    // the extruder's position stays where it is
    let e_diff = p.gm.last_position[3] - st.last_position[3];
    p.gm.base_position[3] += e_diff;
    if g.get_int(p, "MOVE", Some(0))? != 0 {
        let speed = g.get_float_lim(p, "MOVE_SPEED", Some(p.gm.speed), None, None, Some(0.), None)?;
        let mut pos = st.last_position;
        pos[3] = p.gm.last_position[3];
        p.gm.last_position = pos;
        p.gm_move_with_transform(pos, speed)?;
    }
    Ok(())
}

/// Creality's SET_POSITION: the toolhead's position set, Z counted as homed.
fn cmd_set_position(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let pos = p.th.commanded_pos;
    let mut new = pos;
    for (i, a) in ["X", "Y", "Z", "E"].iter().enumerate() {
        let v = g.get_float(p, a, Some(crate::toolhead::pos_mm(pos[i])))?;
        new[i] = mm64_to_pos(v);
    }
    p.set_position(new, &[2]);
    p.reset_last_position();
    let q = p.th.commanded_pos;
    let f = |i: usize| crate::vsd::py_float(crate::toolhead::pos_mm(q[i]));
    let msg = format!("toolhead get_position X:{}, Y:{}, Z:{}, E:{}", f(0), f(1), f(2), f(3));
    p.respond_info(&msg, true);
    Ok(())
}

fn cmd_get_position(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.wait_moves();
    let mut mcu = Vec::new();
    let mut stp = Vec::new();
    // kin.get_steppers(): the kinematic steppers only (not the extruder's)
    for s in 0..p.steppers.len() {
        if Some(s) == p.extruder_stepper {
            continue;
        }
        let st = p.sync(Some((p.steppers[s].motion, 0)));
        let name = p.steppers[s].name.clone();
        mcu.push(format!("{name}:{}", st.mcu_pos));
        stp.push(format!("{name}:{:.6}", pos_mm(st.commanded_pos)));
    }
    let c = p.th.commanded_pos;
    let gp = p.gm.last_position;
    let b = p.gm.base_position;
    let xyze = |v: [Pos; 4]| {
        format!(
            "X:{:.6} Y:{:.6} Z:{:.6} E:{:.6}",
            pos_mm(v[0]),
            pos_mm(v[1]),
            pos_mm(v[2]),
            pos_mm(v[3])
        )
    };
    let xyz = |v: [Pos; 4]| format!("X:{:.6} Y:{:.6} Z:{:.6}", pos_mm(v[0]), pos_mm(v[1]), pos_mm(v[2]));
    let msg = format!(
        "mcu: {}\nstepper: {}\nkinematic: {}\ntoolhead: {}\ngcode: {}\ngcode base: {}\ngcode homing: {}",
        mcu.join(" "),
        stp.join(" "),
        xyz(c),
        xyze(c),
        xyze(gp),
        xyze(b),
        xyz(p.gm.homing_position)
    );
    p.respond_info(&msg, true);
    Ok(())
}

fn cmd_g4(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let delay = g.get_float_lim(p, "P", Some(0.), Some(0.), None, None, None)? / 1000.;
    p.dwell(mkl_time::secs(delay));
    Ok(())
}

/// SET_VELOCITY_LIMIT as Klipper v0.14 has it (the mainline profile): MINIMUM_CRUISE_RATIO.
fn cmd_set_velocity_limit_v014(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let mv = g.get_float_lim(p, "VELOCITY", Some(p.th.max_velocity), None, None, Some(0.), None)?;
    let ma = g.get_float_lim(p, "ACCEL", Some(p.th.max_accel), None, None, Some(0.), None)?;
    let scv = g.get_float_lim(
        p,
        "SQUARE_CORNER_VELOCITY",
        Some(p.th.square_corner_velocity),
        Some(0.),
        None,
        None,
        None,
    )?;
    let mcr = g.get_float_lim(
        p,
        "MINIMUM_CRUISE_RATIO",
        Some(p.th.min_cruise_ratio),
        Some(0.),
        None,
        None,
        Some(1.),
    )?;
    let any = ["VELOCITY", "ACCEL", "SQUARE_CORNER_VELOCITY", "MINIMUM_CRUISE_RATIO"]
        .iter()
        .any(|k| g.has(k));
    p.set_velocity_limit(mv, ma, scv, mcr);
    let msg =
        format!("max_velocity: {mv:.6}\nmax_accel: {ma:.6}\nminimum_cruise_ratio: {mcr:.6}\nsquare_corner_velocity: {scv:.6}");
    if !any {
        p.respond_info(&msg, false);
    }
    Ok(())
}

fn cmd_set_velocity_limit(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if !p.profile.creality {
        return cmd_set_velocity_limit_v014(p, g);
    }
    let mut lim = (
        p.th.max_velocity,
        p.th.max_accel,
        p.th.square_corner_velocity,
        p.th.min_cruise_ratio,
    );
    let v = g.get_float_lim(p, "VELOCITY", Some(lim.0), None, None, Some(0.), None)?;
    let a = g.get_float_lim(p, "ACCEL", Some(lim.1), None, None, Some(0.), None)?;
    let scv = g.get_float_lim(p, "SQUARE_CORNER_VELOCITY", Some(lim.2), Some(0.), None, None, None)?;
    let a2d = g.get_opt_float(p, "ACCEL_TO_DECEL")?;
    let any = g.has("VELOCITY") || g.has("ACCEL") || g.has("SQUARE_CORNER_VELOCITY") || a2d.is_some();
    lim.0 = v;
    lim.1 = a;
    lim.2 = scv.min(p.th.max_scv);
    if let Some(a2d) = a2d {
        if a2d <= 0. {
            return Err(format!("Error on '{}': ACCEL_TO_DECEL must be above 0.0", g.commandline));
        }
        p.th.max_accel_to_decel = a2d;
        lim.3 = 1. - (a2d / lim.1).min(1.);
    } else {
        lim.3 = 1. - (p.th.max_accel_to_decel / lim.1).min(1.);
    }
    p.set_velocity_limit(lim.0, lim.1, lim.2, lim.3);
    let msg = format!(
        "max_velocity: {:.6}\nmax_accel: {:.6}\nmax_accel_to_decel: {:.6}\nsquare_corner_velocity: {:.6}",
        lim.0,
        lim.1,
        p.th.max_accel_to_decel.min(lim.1),
        lim.2
    );
    if !any {
        p.respond_info(&msg, false);
    }
    Ok(())
}

fn cmd_m204(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let accel = match g.get_opt_float(p, "S")? {
        Some(s) => s,
        None => {
            let pp = g.get_opt_float(p, "P")?;
            let t = g.get_opt_float(p, "T")?;
            match (pp, t) {
                (Some(a), Some(b)) => a.min(b),
                _ => {
                    let line = g.commandline.clone();
                    p.respond_info(&format!("Invalid M204 command \"{line}\""), true);
                    return Ok(());
                }
            }
        }
    };
    if accel <= 0. {
        return Err(format!("Error on '{}': S must be above 0.0", g.commandline));
    }
    let l = (p.th.max_velocity, accel, p.th.square_corner_velocity);
    // v0.14 keeps the cruise ratio; v0.11 keeps max_accel_to_decel (capped at the new accel)
    let mcr = if p.profile.creality {
        1. - (p.th.max_accel_to_decel / accel).min(1.)
    } else {
        p.th.min_cruise_ratio
    };
    p.set_velocity_limit(l.0, l.1, l.2, mcr);
    let cmd = match g.get_opt_float(p, "S")? {
        Some(_) => format!("M204 S{}", crate::vsd::py_float(accel)),
        None => format!(
            "M204 P{} T{}",
            crate::vsd::py_float(g.get_opt_float(p, "P")?.unwrap_or(0.)),
            crate::vsd::py_float(g.get_opt_float(p, "T")?.unwrap_or(0.))
        ),
    };
    p.vsd_note_m204(&cmd);
    Ok(())
}

fn cmd_set_pressure_advance(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let Some(e) = &p.ext else {
        return Err("Active extruder does not have a stepper".into());
    };
    let (pa0, st0) = (e.pressure_advance, e.smooth_time);
    let pa = g.get_float_lim(p, "ADVANCE", Some(pa0), Some(0.), None, None, None)?;
    let st = g.get_float_lim(p, "SMOOTH_TIME", Some(st0), Some(0.), Some(0.200), None, None)?;
    p.set_pressure_advance(pa, st);
    let msg = format!("pressure_advance: {pa:.6}\npressure_advance_smooth_time: {st:.6}");
    p.respond_info(&msg, true);
    p.vsd_note_pressure_advance(pa, st);
    Ok(())
}

/// Klipper v0.14's SET_INPUT_SHAPER (the mainline profile): each axis's parameters checked
/// and kept in turn (an error on Y leaves X's new ones kept, not applied), the shaper type
/// lower-cased, the damping ratio up to the shaper's largest; each axis reported on its own.
fn cmd_set_input_shaper_v014(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    use mkl_motion::shaper_defs::v014;
    if p.shapers.is_none() {
        return Ok(());
    }
    if !g.params.is_empty() {
        for (i, a) in ["X", "Y"].iter().enumerate() {
            let cur = p.shapers.as_ref().map(|s| s[i].clone()).unwrap_or_default();
            let kind = g
                .get_raw("SHAPER_TYPE")
                .or_else(|| g.get_raw(&format!("SHAPER_TYPE_{a}")))
                .unwrap_or(&cur.kind)
                .to_string();
            let Some(scfg) = v014::get_shaper_cfg(&kind.to_lowercase()) else {
                return Err(format!("Unsupported shaper type: {kind}"));
            };
            let damping_ratio = g.get_float_lim(
                p,
                &format!("DAMPING_RATIO_{a}"),
                Some(cur.damping_ratio),
                Some(0.),
                None,
                None,
                None,
            )?;
            if damping_ratio > scfg.max_damping_ratio {
                return Err(format!(
                    "Too high value of damping_ratio={damping_ratio:.3} for shaper {kind} on axis {a}"
                ));
            }
            let freq = g.get_float_lim(p, &format!("SHAPER_FREQ_{a}"), Some(cur.freq), Some(0.), None, None, None)?;
            // get_shaper(): checked only while the axis was shaped, with the old frequency or damping
            // ratio in place of a zero
            if cur.freq != 0. {
                let f = if freq != 0. { freq } else { cur.freq };
                let dr = if damping_ratio != 0. {
                    damping_ratio
                } else {
                    cur.damping_ratio
                };
                if let Err(e) = v014::init_shaper(&kind.to_lowercase(), f, dr) {
                    return Err(format!("Failed to initialize shaper: {e}"));
                }
            }
            if let Some(sh) = p.shapers.as_mut() {
                sh[i] = crate::printer::ShaperAxis {
                    kind: kind.to_lowercase(),
                    freq,
                    damping_ratio,
                };
            }
        }
        let failed = p.update_input_shaping();
        if !failed.is_empty() {
            return Err(format!(
                "Failed to configure shaper(s) {} with given parameters",
                failed.join(", ")
            ));
        }
    }
    let sh = p.shapers.clone().unwrap_or_default();
    for (s, a) in sh.iter().zip(["x", "y"]) {
        let msg = format!(
            "shaper_type_{a}:{} shaper_freq_{a}:{:.3} damping_ratio_{a}:{:.6}",
            s.kind, s.freq, s.damping_ratio
        );
        p.respond_info(&msg, true);
    }
    Ok(())
}

pub(crate) fn cmd_set_input_shaper(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if !p.profile.creality {
        return cmd_set_input_shaper_v014(p, g);
    }
    let Some(mut sh) = p.shapers.clone() else { return Ok(()) };
    if !g.params.is_empty() {
        for (i, a) in ["X", "Y"].iter().enumerate() {
            sh[i].damping_ratio = g.get_float_lim(
                p,
                &format!("DAMPING_RATIO_{a}"),
                Some(sh[i].damping_ratio),
                Some(0.),
                Some(1.),
                None,
                None,
            )?;
            sh[i].freq = g.get_float_lim(p, &format!("SHAPER_FREQ_{a}"), Some(sh[i].freq), Some(0.), None, None, None)?;
            let kind = g
                .get_raw("SHAPER_TYPE")
                .or_else(|| g.get_raw(&format!("SHAPER_TYPE_{a}")))
                .map(|s| s.to_lowercase());
            if let Some(k) = kind {
                if mkl_motion::shaper_defs::v011::shaper(&k, 50.0, 0.1).is_none() {
                    return Err(format!("Unsupported shaper type: {k}"));
                }
                sh[i].kind = k;
            }
        }
        p.shapers = Some(sh.clone());
        let _ = p.update_input_shaping();
    }
    let msg = sh
        .iter()
        .zip(["x", "y"])
        .map(|(s, a)| {
            format!(
                "shaper_type_{a}:{} shaper_freq_{a}:{:.3} damping_ratio_{a}:{:.6}",
                s.kind, s.freq, s.damping_ratio
            )
        })
        .collect::<Vec<_>>()
        .join("\n");
    p.respond_info(&msg, true);
    Ok(())
}

// ---- heaters (heaters.py's commands)

pub fn cmd_m104_m109(p: &mut Printer, g: &mut GCmd, wait: bool) -> PResult<()> {
    let line = g.commandline.clone();
    p.note_temperature_command(&line);
    let temp = g.get_float(p, "S", Some(0.))?;
    let index = g.get_int(p, "T", Some(-1))?;
    let name = if index >= 0 {
        let n = if index == 0 {
            "extruder".to_string()
        } else {
            format!("extruder{index}")
        };
        if p.heater_index(&n).is_err() {
            if temp <= 0. {
                return Ok(());
            }
            return Err(p.cx("key113", "Extruder not configured", &[], None));
        }
        n
    } else {
        "extruder".to_string()
    };
    let Ok(h) = p.heater_index(&name) else {
        if temp <= 0. {
            return Ok(());
        }
        return Err(p.cx("key113", "Extruder not configured", &[], None));
    };
    p.set_temperature(h, temp, wait)
}

pub fn cmd_m140_m190(p: &mut Printer, g: &mut GCmd, wait: bool) -> PResult<()> {
    let line = g.commandline.clone();
    p.note_temperature_command(&line);
    let mut temp = g.get_float(p, "S", Some(0.))?;
    let h = p.heater_index("heater_bed")?;
    if p.profile.creality && !p.profile.nebula && temp > p.heaters[h].max_temp - 15. {
        temp = p.heaters[h].max_temp - 15.;
    }
    p.set_temperature(h, temp, wait)
}

/// M105: every sensor as "ID:TEMP /TARGET".
pub fn cmd_m105(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let msg = p.temperatures();
    p.respond_raw_ack(&msg);
    Ok(())
}

impl Printer {
    pub fn register_heater_commands(&mut self) -> PResult<()> {
        if self.heater_index("extruder").is_ok() {
            self.register_command("M104", |p, g| cmd_m104_m109(p, g, false), false, None)?;
            self.register_command("M109", |p, g| cmd_m104_m109(p, g, true), false, None)?;
        }
        if self.heater_index("heater_bed").is_ok() {
            self.register_command("M140", |p, g| cmd_m140_m190(p, g, false), false, None)?;
            self.register_command("M190", |p, g| cmd_m140_m190(p, g, true), false, None)?;
        }
        self.register_command("M105", cmd_m105, true, None)?;
        self.register_command(
            "TURN_OFF_HEATERS",
            |p, _| {
                for h in 0..p.heaters.len() {
                    p.set_temperature(h, 0., false)?;
                }
                Ok(())
            },
            false,
            Some("Turn off all heaters"),
        )?;
        self.register_command(
            "TEMPERATURE_WAIT",
            cmd_temperature_wait,
            false,
            Some("Wait for a temperature on a sensor"),
        )?;
        for h in 0..self.heaters.len() {
            let name = self.heaters[h].name.clone();
            self.register_mux_command(
                "SET_HEATER_TEMPERATURE",
                "HEATER",
                Some(&name),
                |p, g| {
                    let t = g.get_float(p, "TARGET", Some(0.))?;
                    p.set_temperature(g.arg, t, false)
                },
                h,
                Some("Sets a heater temperature"),
            )?;
        }
        Ok(())
    }
}

fn cmd_temperature_wait(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let sensor = g.get(p, "SENSOR", None)?;
    if !g.has("MINIMUM") && !g.has("MAXIMUM") {
        return Err(p.cx(
            "key217",
            "Error on 'TEMPERATURE_WAIT': missing MINIMUM or MAXIMUM.",
            &[],
            Some("Error on 'TEMPERATURE_WAIT': missing MINIMUM or MAXIMUM.".into()),
        ));
    }
    let min_temp = g.get_float(p, "MINIMUM", Some(f64::NEG_INFINITY))?;
    let max_temp = g.get_float(p, "MAXIMUM", Some(f64::INFINITY))?;
    if min_temp > max_temp {
        return Err(format!(
            "Error on '{}': MINIMUM must be less than or equal to MAXIMUM",
            g.commandline
        ));
    }
    if !p.has_temperature_sensor(&sensor) {
        return Err(p.cx("key218", &format!("Unknown sensor '{sensor}'"), &[&sensor], None));
    }
    p.kx.break_heater = false;
    loop {
        if p.kx.break_heater {
            p.kx.break_heater = false;
            return Ok(());
        }
        if let Some(s) = &p.shutdown {
            return Err(format!("Printer is shut down: {s}"));
        }
        let t = p.sensor_temperature(&sensor).unwrap_or(0.);
        if t >= min_temp && t <= max_temp {
            return Ok(());
        }
        let _ = p.get_last_move_time();
        let msg = p.temperatures();
        p.respond_raw_ack(&msg);
        p.pause(mkl_time::HOST_HZ);
    }
}
