// [save_variables]: SAVE_VARIABLE keeps values in a file across restarts; the
// `save_variables` status has them. Follows Klipper's
// klippy/extras/save_variables.py, mainline v0.14 (Copyright (C) 2020
// Dushyant Ahuja <dusht.ahuja@gmail.com>, Copyright (C) 2016-2020 Kevin
// O'Connor <kevin@koconnor.net>, GPLv3).
//
// The file is Python's configparser format, as Klipper writes it: a
// [Variables] section, one "name = repr(value)" line per variable in sorted
// order, read back with ast.literal_eval.

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use mkl_jinja::Value;

pub struct SaveVariables {
    pub filename: String,
    /// sorted by name, as the file has them
    pub variables: Vec<(String, Value)>,
}

/// os.path.expanduser()
fn expand_user(path: &str) -> String {
    if let Some(rest) = path.strip_prefix('~') {
        if rest.is_empty() || rest.starts_with('/') {
            if let Ok(home) = std::env::var("HOME") {
                return format!("{home}{rest}");
            }
        }
    }
    path.to_string()
}

/// configparser's read of the [Variables] section (names lower-cased), each value through
/// ast.literal_eval.
fn parse_variables(text: &str) -> Option<Vec<(String, Value)>> {
    let mut out: Vec<(String, Value)> = Vec::new();
    let mut in_section = false;
    for line in text.lines() {
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') || t.starts_with(';') {
            continue;
        }
        if t.starts_with('[') && t.ends_with(']') {
            in_section = &t[1..t.len() - 1] == "Variables";
            continue;
        }
        if !in_section {
            continue;
        }
        let i = t.find(['=', ':'])?;
        let name = t[..i].trim().to_lowercase();
        let val = mkl_jinja::literal_eval(t[i + 1..].trim())?;
        match out.iter_mut().find(|(n, _)| *n == name) {
            Some(slot) => slot.1 = val,
            None => out.push((name, val)),
        }
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    Some(out)
}

impl Printer {
    pub fn load_save_variables(&mut self, sec: &str) -> PResult<()> {
        let filename = expand_user(self.cfg.get_str(sec, "filename")?.as_str());
        if std::fs::metadata(&filename).is_err() {
            std::fs::write(&filename, "").map_err(|e| format!("Unable to create {filename}: {e}"))?;
        }
        self.obj.save_variables = Some(SaveVariables {
            filename,
            variables: Vec::new(),
        });
        self.load_variables()?;
        self.register_command(
            "SAVE_VARIABLE",
            cmd_save_variable,
            false,
            Some("Save arbitrary variables to disk"),
        )
    }

    /// loadVariables()
    fn load_variables(&mut self) -> PResult<()> {
        let sv = self.obj.save_variables.as_mut().expect("save_variables");
        let text = std::fs::read_to_string(&sv.filename).unwrap_or_default();
        match parse_variables(&text) {
            Some(v) => {
                sv.variables = v;
                Ok(())
            }
            None => {
                let msg = "Unable to parse existing variable file";
                crate::klog!("{msg}");
                Err(msg.into())
            }
        }
    }

    pub fn save_variables_status(&self) -> Option<Value> {
        let sv = self.obj.save_variables.as_ref()?;
        let vars: Vec<(&str, Value)> = sv.variables.iter().map(|(n, v)| (n.as_str(), v.clone())).collect();
        Some(Value::dict(vec![("variables", Value::dict(vars))]))
    }
}

/// SAVE_VARIABLE VARIABLE= VALUE=
fn cmd_save_variable(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let varname = g.get(p, "VARIABLE", None)?;
    if varname.to_lowercase() != varname {
        return Err("VARIABLE must not contain upper case".into());
    }
    let value = g.get(p, "VALUE", None)?;
    let Some(value) = mkl_jinja::literal_eval(&value) else {
        return Err(format!("Unable to parse '{value}' as a literal"));
    };
    let sv = p.obj.save_variables.as_ref().expect("save_variables");
    let mut newvars = sv.variables.clone();
    match newvars.iter_mut().find(|(n, _)| *n == varname) {
        Some(slot) => slot.1 = value,
        None => newvars.push((varname, value)),
    }
    newvars.sort_by(|a, b| a.0.cmp(&b.0));
    // Write file (configparser.write(): the section, its options, a blank line)
    let mut text = String::from("[Variables]\n");
    for (name, val) in &newvars {
        text.push_str(&format!("{name} = {}\n", val.repr()));
    }
    text.push('\n');
    if let Err(e) = std::fs::write(&sv.filename, text) {
        crate::klog!("Unable to save variable: {e}");
        return Err("Unable to save variable".into());
    }
    p.load_variables()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_what_it_writes() {
        let v = parse_variables("[Variables]\nb = 'x'\na = [1, 2.5, True]\nc = {'k': None}\n\n").unwrap();
        let names: Vec<&str> = v.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, ["a", "b", "c"]);
        assert_eq!(v[0].1.repr(), "[1, 2.5, True]");
        assert_eq!(v[1].1.repr(), "'x'");
        assert_eq!(v[2].1.repr(), "{'k': None}");
        assert!(parse_variables("[Variables]\nx = nope\n").is_none());
        assert!(parse_variables("").unwrap().is_empty());
    }
}
