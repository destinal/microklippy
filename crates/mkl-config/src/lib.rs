// printer.cfg as Klipper reads it, Klipper's pin names, and thermistors.
//
// Follows Klipper's klippy/configfile.py, klippy/pins.py and
// klippy/extras/thermistor.py (Copyright (C) 2016-2024 Kevin O'Connor
// <kevin@koconnor.net>), GPLv3.
#![no_std]
extern crate alloc;

pub mod pins;
pub mod thermistor;

use alloc::borrow::ToOwned;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::cell::RefCell;

#[derive(Debug, Clone)]
pub struct Section {
    pub name: String,
    /// Options in file order: (lower-case key, value).
    pub options: Vec<(String, String)>,
}

/// An option's value as the part that read it parsed it (configfile's status "settings").
#[derive(Debug, Clone, PartialEq)]
pub enum Typed {
    Str(String),
    Float(f64),
    Int(i64),
    Bool(bool),
}

/// A parsed printer.cfg (with its includes and the SAVE_CONFIG block merged).
#[derive(Debug, Default)]
pub struct Config {
    pub sections: Vec<Section>,
    /// Options read so far, to report ones nobody used.
    used: RefCell<Vec<(String, String)>>,
    /// What each read returned, defaults included (configfile's access tracking).
    access: RefCell<Vec<((String, String), Typed)>>,
}

/// A file an `[include]` brought in: its name as Klipper reports it, the key that tells two
/// names of the same file apart (its absolute path), and its text.
pub struct IncludedFile {
    pub name: String,
    pub key: String,
    pub text: String,
}

/// Resolves `[include SPEC]` met in the file FROM: (from, spec) -> the files, in order.
pub type IncludeFn<'a> = dyn FnMut(&str, &str) -> Result<Vec<IncludedFile>, String> + 'a;

/// glob.has_magic()
pub fn has_magic(s: &str) -> bool {
    s.contains(['*', '?', '['])
}

/// fnmatch.fnmatchcase(): `*`, `?`, `[seq]` and `[!seq]` (a `[` without its `]` is itself).
pub fn fnmatch(name: &str, pat: &str) -> bool {
    let n: Vec<char> = name.chars().collect();
    let p: Vec<char> = pat.chars().collect();
    /// (index after ']', negated, ranges)
    type Class = (usize, bool, Vec<(char, char)>);
    fn class(p: &[char], i: usize) -> Option<Class> {
        // p[i] == '['; returns (index after ']', negated, ranges)
        let mut j = i + 1;
        let neg = j < p.len() && p[j] == '!';
        if neg {
            j += 1;
        }
        let start = j;
        let mut ranges = Vec::new();
        while j < p.len() && (p[j] != ']' || j == start) {
            if j + 2 < p.len() && p[j + 1] == '-' && p[j + 2] != ']' {
                ranges.push((p[j], p[j + 2]));
                j += 3;
            } else {
                ranges.push((p[j], p[j]));
                j += 1;
            }
        }
        if j >= p.len() {
            return None;
        }
        Some((j + 1, neg, ranges))
    }
    fn go(n: &[char], p: &[char]) -> bool {
        if p.is_empty() {
            return n.is_empty();
        }
        match p[0] {
            '*' => (0..=n.len()).any(|k| go(&n[k..], &p[1..])),
            '?' => !n.is_empty() && go(&n[1..], &p[1..]),
            '[' => match class(p, 0) {
                Some((end, neg, ranges)) => {
                    !n.is_empty() && (ranges.iter().any(|&(a, b)| a <= n[0] && n[0] <= b) != neg) && go(&n[1..], &p[end..])
                }
                None => !n.is_empty() && n[0] == '[' && go(&n[1..], &p[1..]),
            },
            c => !n.is_empty() && n[0] == c && go(&n[1..], &p[1..]),
        }
    }
    go(&n, &p)
}

fn strip_comment(line: &str) -> &str {
    // configfile._parse_config(): everything from the first '#' goes, wherever it is; then
    // configparser's inline comments: ';' after whitespace, or at the line's start
    let line = match line.find('#') {
        Some(p) => &line[..p],
        None => line,
    };
    let b = line.as_bytes();
    for i in 0..b.len() {
        if b[i] == b';' && (i == 0 || b[i - 1] == b' ' || b[i - 1] == b'\t') {
            return &line[..i];
        }
    }
    line
}

impl Config {
    /// Parses `text`; `include(path)` returns the text of an [include] file (one file, the
    /// path as written).
    pub fn parse(text: &str, include: &mut dyn FnMut(&str) -> Result<String, String>) -> Result<Self, String> {
        Self::parse_file(text, "", &mut |_, spec: &str| {
            Ok(alloc::vec![IncludedFile {
                name: spec.to_owned(),
                key: spec.to_owned(),
                text: include(spec)?,
            }])
        })
    }

    /// Parses `text`, the file `filename`, as configfile._parse_config() does: `include(from,
    /// spec)` resolves an `[include spec]` met in the file `from` (Klipper: the pattern taken
    /// from that file's folder, its matches sorted, an error for a missing file that isn't a
    /// pattern) and returns the files, each parsed where the include stands.
    pub fn parse_file(text: &str, filename: &str, include: &mut IncludeFn) -> Result<Self, String> {
        let mut cfg = Config::default();
        // the SAVE_CONFIG block: "#*# " lines at the end
        let mut main = String::new();
        let mut auto = String::new();
        let mut in_auto = false;
        for line in text.lines() {
            if line.starts_with("#*# <---------------------- SAVE_CONFIG") {
                in_auto = true;
                continue;
            }
            if in_auto {
                // the rest of configfile's AUTOSAVE_HEADER is not content
                if line.starts_with("#*# DO NOT EDIT THIS BLOCK OR BELOW") || (auto.is_empty() && line.trim_end() == "#*#") {
                    continue;
                }
                if let Some(rest) = line.strip_prefix("#*#") {
                    auto.push_str(rest.strip_prefix(' ').unwrap_or(rest));
                    auto.push('\n');
                }
                continue;
            }
            main.push_str(line);
            main.push('\n');
        }
        let mut visited = Vec::new();
        cfg.parse_into(&main, filename, filename, include, &mut visited)?;
        if !auto.is_empty() {
            cfg.parse_into(&auto, filename, filename, include, &mut visited)?;
        }
        Ok(cfg)
    }

    fn section_mut(&mut self, name: &str) -> &mut Section {
        if let Some(i) = self.sections.iter().position(|s| s.name == name) {
            return &mut self.sections[i];
        }
        self.sections.push(Section {
            name: name.to_owned(),
            options: Vec::new(),
        });
        self.sections.last_mut().unwrap()
    }

    fn parse_into(
        &mut self,
        text: &str,
        filename: &str,
        key: &str,
        include: &mut IncludeFn,
        visited: &mut Vec<String>,
    ) -> Result<(), String> {
        if visited.iter().any(|v| v == key) {
            return Err(format!("Recursive include of config file '{filename}'"));
        }
        visited.push(key.to_owned());
        let mut section: Option<String> = None;
        let mut last_key: Option<String> = None;
        // blank lines inside a multi-line value belong to it if the value goes on after them
        // (configparser's empty_lines_in_values; trailing ones are dropped)
        let mut blanks = 0usize;
        for raw in text.lines() {
            let continued = raw.starts_with(' ') || raw.starts_with('\t');
            let line = strip_comment(raw);
            if line.trim().is_empty() {
                if raw.trim().is_empty() && last_key.is_some() {
                    blanks += 1;
                }
                continue;
            }
            if continued {
                if let (Some(sec), Some(key)) = (&section, &last_key) {
                    let (sec, key) = (sec.clone(), key.clone());
                    let s = self.section_mut(&sec);
                    if let Some(o) = s.options.iter_mut().rev().find(|o| o.0 == key) {
                        for _ in 0..blanks {
                            o.1.push('\n');
                        }
                        o.1.push('\n');
                        o.1.push_str(line.trim());
                    }
                    blanks = 0;
                    continue;
                }
            }
            blanks = 0;
            let t = line.trim();
            if t.starts_with('[') {
                let name = t.trim_start_matches('[').trim_end_matches(']').trim().to_owned();
                if let Some(spec) = name.strip_prefix("include ") {
                    for f in include(filename, spec.trim())? {
                        self.parse_into(&f.text, &f.name, &f.key, include, visited)?;
                    }
                    section = None;
                    last_key = None;
                    continue;
                }
                self.section_mut(&name);
                section = Some(name);
                last_key = None;
                continue;
            }
            let Some(sec) = section.clone() else {
                return Err(format!("Option outside a section: {t}"));
            };
            let split = t.find([':', '=']).ok_or_else(|| format!("Unable to parse line: {t}"))?;
            let key = t[..split].trim().to_lowercase();
            let value = t[split + 1..].trim().to_owned();
            let s = self.section_mut(&sec);
            if let Some(o) = s.options.iter_mut().find(|o| o.0 == key) {
                o.1 = value;
            } else {
                s.options.push((key.clone(), value));
            }
            last_key = Some(key);
        }
        visited.retain(|v| v != key);
        Ok(())
    }

    pub fn has_section(&self, name: &str) -> bool {
        self.sections.iter().any(|s| s.name == name)
    }

    /// Sections in file order whose name starts with `prefix`.
    pub fn prefix_sections<'a>(&'a self, prefix: &'a str) -> impl Iterator<Item = &'a Section> + 'a {
        self.sections.iter().filter(move |s| s.name.starts_with(prefix))
    }

    pub fn get(&self, section: &str, key: &str) -> Option<&str> {
        let s = self.sections.iter().find(|s| s.name == section)?;
        let v = s.options.iter().find(|o| o.0 == key).map(|o| o.1.as_str())?;
        self.used.borrow_mut().push((section.to_owned(), key.to_owned()));
        self.record(section, key, Typed::Str(v.to_owned()));
        Some(v)
    }

    /// Notes what a read returned (the last read of an option wins).
    pub fn record(&self, section: &str, key: &str, v: Typed) {
        let mut a = self.access.borrow_mut();
        let k = (section.to_lowercase(), key.to_lowercase());
        if let Some(slot) = a.iter_mut().find(|(x, _)| *x == k) {
            slot.1 = v;
        } else {
            a.push((k, v));
        }
    }

    /// How many options have been read (changes when a new one is).
    pub fn accessed_count(&self) -> usize {
        self.access.borrow().len()
    }

    /// The values read, by section in reading order.
    pub fn accessed(&self) -> Vec<((String, String), Typed)> {
        self.access.borrow().clone()
    }

    pub fn get_str(&self, section: &str, key: &str) -> Result<String, String> {
        self.get(section, key)
            .map(|s| s.to_string())
            .ok_or_else(|| format!("Option '{key}' in section '{section}' must be specified"))
    }

    pub fn get_f64(&self, section: &str, key: &str, default: Option<f64>) -> Result<f64, String> {
        let v = match self.get(section, key) {
            Some(v) => v
                .trim()
                .parse::<f64>()
                .map_err(|_| format!("Unable to parse option '{key}' in section '{section}'"))?,
            None => default.ok_or_else(|| format!("Option '{key}' in section '{section}' must be specified"))?,
        };
        if self.has_section(section) {
            self.record(section, key, Typed::Float(v));
        }
        Ok(v)
    }

    pub fn get_opt_f64(&self, section: &str, key: &str) -> Result<Option<f64>, String> {
        match self.get(section, key) {
            Some(v) => v
                .trim()
                .parse::<f64>()
                .map(Some)
                .map_err(|_| format!("Unable to parse option '{key}' in section '{section}'")),
            None => Ok(None),
        }
    }

    pub fn get_i64(&self, section: &str, key: &str, default: Option<i64>) -> Result<i64, String> {
        let v = match self.get(section, key) {
            Some(v) => v
                .trim()
                .parse::<i64>()
                .map_err(|_| format!("Unable to parse option '{key}' in section '{section}'"))?,
            None => default.ok_or_else(|| format!("Option '{key}' in section '{section}' must be specified"))?,
        };
        if self.has_section(section) {
            self.record(section, key, Typed::Int(v));
        }
        Ok(v)
    }

    pub fn get_bool(&self, section: &str, key: &str, default: Option<bool>) -> Result<Option<bool>, String> {
        let v = match self.get(section, key) {
            Some(v) => match v.trim().to_lowercase().as_str() {
                "1" | "yes" | "true" | "on" => Some(true),
                "0" | "no" | "false" | "off" => Some(false),
                _ => return Err(format!("Unable to parse option '{key}' in section '{section}'")),
            },
            None => default,
        };
        if let (Some(b), true) = (v, self.has_section(section)) {
            self.record(section, key, Typed::Bool(b));
        }
        Ok(v)
    }

    /// Options that no part read (Klipper refuses them; microklippy lists them).
    pub fn unused(&self) -> Vec<(String, String)> {
        let used = self.used.borrow();
        let mut out = Vec::new();
        for s in &self.sections {
            for (k, _) in &s.options {
                if !used.iter().any(|(us, uk)| us == &s.name && uk == k) {
                    out.push((s.name.clone(), k.clone()));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_sections_and_multiline() {
        let text = "[mcu]\nserial: /dev/x # the board\n\n[board_pins]\naliases:\n    # EXP1\n    EXP1_1=PE8, EXP1_2=PE7,\n    EXP1_3=PE9\n[stepper_x]\nstep_pin = PF13\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# [stepper_x]\n#*# position_endstop = 1.5\n";
        let c = Config::parse(text, &mut |_| Err("no".into())).unwrap();
        assert_eq!(c.get("mcu", "serial"), Some("/dev/x"));
        assert_eq!(c.get("board_pins", "aliases"), Some("\nEXP1_1=PE8, EXP1_2=PE7,\nEXP1_3=PE9"));
        assert_eq!(c.get("stepper_x", "step_pin"), Some("PF13"));
        assert_eq!(c.get_f64("stepper_x", "position_endstop", None).unwrap(), 1.5);
    }

    #[test]
    fn reads_the_block_save_config_writes() {
        let text = "[bed_mesh]\nspeed: 150\n\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n#*# [bed_mesh default]\n#*# version = 1\n#*# points =\n#*# \t  0.1, 0.2\n#*# \t  0.3, 0.4\n#*# x_count = 2\n";
        let c = Config::parse(text, &mut |_| Err("no".into())).unwrap();
        assert_eq!(c.get("bed_mesh default", "points"), Some("\n0.1, 0.2\n0.3, 0.4"));
        assert_eq!(c.get("bed_mesh default", "x_count"), Some("2"));
    }
}
