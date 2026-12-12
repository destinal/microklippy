// [respond]: the RESPOND and M118 commands, which send a message to the
// clients. Follows klippy/extras/respond.py (Copyright (C) 2018 Alec Plumb
// <alec@etherwalker.com>, GPLv3). Mainsail's and Fluidd's client macros
// (mainsail.cfg, fluidd.cfg) have the section.

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};

/// respond_types, then respond_types_no_space
const RESPOND_TYPES: [(&str, &str); 3] = [("echo", "echo:"), ("command", "//"), ("error", "!!")];
const RESPOND_TYPES_NO_SPACE: [(&str, &str); 1] = [("echo_no_space", "echo:")];

impl Printer {
    pub fn load_respond(&mut self, sec: &str) -> PResult<()> {
        let default_type = self.cfg.get(sec, "default_type").unwrap_or("echo").to_string();
        let Some(&(_, prefix)) = RESPOND_TYPES.iter().find(|(k, _)| *k == default_type) else {
            return Err(format!(
                "Choice '{default_type}' for option 'default_type' in section '{sec}' is not a valid choice"
            ));
        };
        let prefix = self.cfg.get(sec, "default_prefix").unwrap_or(prefix).to_string();
        self.obj.respond_prefix = Some(prefix);
        self.register_command("M118", cmd_m118, true, None)?;
        self.register_command("RESPOND", cmd_respond, true, Some("Echo the message prepended with a prefix"))?;
        Ok(())
    }

    fn respond_default_prefix(&self) -> String {
        self.obj.respond_prefix.clone().unwrap_or_else(|| "echo:".into())
    }
}

fn cmd_m118(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let msg = g.raw_params();
    let prefix = p.respond_default_prefix();
    p.gcode_respond_raw(&format!("{prefix} {msg}"));
    Ok(())
}

fn cmd_respond(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let mut no_space = false;
    let mut prefix = p.respond_default_prefix();
    if let Some(t) = g.get_raw("TYPE") {
        let t = t.to_lowercase();
        if let Some(&(_, pre)) = RESPOND_TYPES.iter().find(|(k, _)| *k == t) {
            prefix = pre.to_string();
        } else if let Some(&(_, pre)) = RESPOND_TYPES_NO_SPACE.iter().find(|(k, _)| *k == t) {
            prefix = pre.to_string();
            no_space = true;
        } else {
            return Err(format!(
                "RESPOND TYPE '{t}' is invalid. Must be one of 'echo', 'command', or 'error'"
            ));
        }
    }
    let prefix = g.get(p, "PREFIX", Some(&prefix))?;
    let msg = g.get(p, "MSG", Some(""))?;
    if no_space {
        p.gcode_respond_raw(&format!("{prefix}{msg}"));
    } else {
        p.gcode_respond_raw(&format!("{prefix} {msg}"));
    }
    Ok(())
}
