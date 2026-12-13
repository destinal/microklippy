// configfile's SAVE_CONFIG and Creality's CXSAVE_CONFIG: the options staged by
// modules (configfile.set / remove_section) written into printer.cfg's
// auto-generated block, byte for byte as Klippy writes it.
//
// Follows Klipper's klippy/configfile.py (Copyright (C) 2016-2021 Kevin
// O'Connor <kevin@koconnor.net>), GPLv3, with Creality's CXSAVE_CONFIG of
// firmware 1.3.3.46 (the same write without the restart).

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};

const AUTOSAVE_HEADER: &str = "\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n";

// ---- reading printer.cfg with its includes (configfile._resolve_include(), as of v0.14)

/// os.path.join(a, b) for '/' paths.
fn path_join(a: &str, b: &str) -> String {
    if b.starts_with('/') || a.is_empty() {
        b.to_string()
    } else if a.ends_with('/') {
        format!("{a}{b}")
    } else {
        format!("{a}/{b}")
    }
}

/// os.path.split()'s head and tail (the head without its trailing '/', unless it is all '/').
fn path_split(p: &str) -> (&str, &str) {
    match p.rfind('/') {
        None => ("", p),
        Some(i) => {
            let head = &p[..i + 1];
            let trimmed = head.trim_end_matches('/');
            (if trimmed.is_empty() { head } else { trimmed }, &p[i + 1..])
        }
    }
}

/// os.path.abspath(): absolute and normalised (".." and "." folded), links left as they are.
pub fn abspath(p: &str) -> String {
    let full = if p.starts_with('/') {
        p.to_string()
    } else {
        let cwd = std::env::current_dir()
            .map(|d| d.to_string_lossy().into_owned())
            .unwrap_or_default();
        path_join(&cwd, p)
    };
    let mut parts: Vec<&str> = Vec::new();
    for c in full.split('/') {
        match c {
            "" | "." => {}
            ".." => {
                parts.pop();
            }
            c => parts.push(c),
        }
    }
    format!("/{}", parts.join("/"))
}

/// glob.glob() (not recursive): the matches of a pattern, in directory order. A wildcard
/// matches no name starting with '.' unless its own pattern starts with one.
pub fn glob(pattern: &str) -> Vec<String> {
    let exists = |p: &str| std::fs::symlink_metadata(if p.is_empty() { "." } else { p }).is_ok();
    if !mkl_config::has_magic(pattern) {
        return if exists(pattern) {
            vec![pattern.to_string()]
        } else {
            Vec::new()
        };
    }
    let (dirname, basename) = path_split(pattern);
    let dirs = if dirname.is_empty() {
        vec![String::new()]
    } else if dirname != pattern && mkl_config::has_magic(dirname) {
        glob(dirname)
    } else {
        vec![dirname.to_string()]
    };
    let mut out = Vec::new();
    for d in dirs {
        if mkl_config::has_magic(basename) {
            let Ok(rd) = std::fs::read_dir(if d.is_empty() { "." } else { d.as_str() }) else {
                continue;
            };
            for e in rd.flatten() {
                let name = e.file_name().to_string_lossy().into_owned();
                if name.starts_with('.') && !basename.starts_with('.') {
                    continue;
                }
                if mkl_config::fnmatch(&name, basename) {
                    out.push(path_join(&d, &name));
                }
            }
        } else {
            let p = path_join(&d, basename);
            if (basename.is_empty() && std::path::Path::new(&d).is_dir()) || (!basename.is_empty() && exists(&p)) {
                out.push(p);
            }
        }
    }
    out
}

/// configfile._resolve_include(): SPEC from FROM's folder; a pattern's matches sorted, no
/// match fine for a pattern only.
pub fn resolve_include(from: &str, spec: &str) -> Result<Vec<mkl_config::IncludedFile>, String> {
    let (dirname, _) = path_split(from);
    let include_glob = path_join(dirname, spec.trim());
    let mut names = glob(&include_glob);
    if names.is_empty() && !mkl_config::has_magic(&include_glob) {
        return Err(format!("Include file '{include_glob}' does not exist"));
    }
    names.sort();
    let mut out = Vec::new();
    for name in names {
        let text = std::fs::read_to_string(&name).map_err(|e| format!("Unable to open config file {name}: {e}"))?;
        out.push(mkl_config::IncludedFile {
            key: abspath(&name),
            name,
            text,
        });
    }
    Ok(out)
}

/// printer.cfg's text parsed with its includes, as Klippy reads it.
pub fn parse_with_includes(text: &str, path: &str) -> Result<mkl_config::Config, String> {
    mkl_config::Config::parse_file(text, path, &mut resolve_include)
}

/// An ordered INI (RawConfigParser's sections and options, keys lower-case).
type Ini = Vec<(String, Vec<(String, String)>)>;

/// configparser's reading of the auto-generated block: "key: value" or "key = value",
/// continuation lines joined with "\n", inline comments after ';' or '#'.
fn parse_ini(text: &str) -> Ini {
    let mut ini: Ini = Vec::new();
    let mut cur: Option<usize> = None;
    let mut last: Option<(usize, usize)> = None;
    for raw in text.split('\n') {
        let line = strip_inline_comment(raw);
        if line.trim().is_empty() {
            continue;
        }
        if raw.starts_with([' ', '\t']) {
            if let Some((s, o)) = last {
                let v = &mut ini[s].1[o].1;
                v.push('\n');
                v.push_str(line.trim());
            }
            continue;
        }
        let t = line.trim();
        if let Some(name) = t.strip_prefix('[').and_then(|x| x.strip_suffix(']')) {
            let i = match ini.iter().position(|(n, _)| n == name) {
                Some(i) => i,
                None => {
                    ini.push((name.to_string(), Vec::new()));
                    ini.len() - 1
                }
            };
            cur = Some(i);
            last = None;
            continue;
        }
        let (Some(s), Some(p)) = (cur, t.find([':', '='])) else {
            continue;
        };
        let (k, v) = (t[..p].trim().to_lowercase(), t[p + 1..].trim().to_string());
        let opts = &mut ini[s].1;
        let o = match opts.iter().position(|(x, _)| *x == k) {
            Some(o) => {
                opts[o].1 = v;
                o
            }
            None => {
                opts.push((k, v));
                opts.len() - 1
            }
        };
        last = Some((s, o));
    }
    ini
}

fn strip_inline_comment(line: &str) -> &str {
    let b = line.as_bytes();
    for i in 0..b.len() {
        if (b[i] == b';' || b[i] == b'#') && (i == 0 || b[i - 1].is_ascii_whitespace()) {
            return &line[..i];
        }
    }
    line
}

/// _find_autosave_data(): the regular part and the block's text without the prefixes.
fn find_autosave_data(data: &str) -> (String, String) {
    let Some(pos) = data.find(AUTOSAVE_HEADER) else {
        return (data.to_string(), String::new());
    };
    let regular = &data[..pos];
    let autosave = data[pos + AUTOSAVE_HEADER.len()..].trim();
    if regular.contains("\n#*# ") {
        crate::klog!("Can't read autosave from config file - autosave state corrupted");
        return (data.to_string(), String::new());
    }
    let mut out = vec![String::new()];
    for line in autosave.split('\n') {
        if (!line.starts_with("#*#") || (line.len() >= 4 && !line.starts_with("#*# "))) && !autosave.is_empty() {
            crate::klog!("Can't read autosave from config file - modifications after header");
            return (data.to_string(), String::new());
        }
        out.push(line.get(4..).unwrap_or("").to_string());
    }
    out.push(String::new());
    (regular.to_string(), out.join("\n"))
}

/// RawConfigParser.write(), stripped.
fn ini_string(ini: &Ini) -> String {
    let mut s = String::new();
    for (name, opts) in ini {
        s.push_str(&format!("[{name}]\n"));
        for (k, v) in opts {
            s.push_str(&format!("{k} = {}\n", v.replace('\n', "\n\t")));
        }
        s.push('\n');
    }
    s.trim().to_string()
}

/// _strip_duplicates(): options of the regular part that the block also sets are commented out.
fn strip_duplicates(data: &str, ini: &Ini) -> String {
    let mut lines: Vec<String> = data.split('\n').map(|l| l.to_string()).collect();
    let mut section: Option<String> = None;
    let mut is_dup = false;
    for line in lines.iter_mut() {
        let pruned = match line.find(['#', ';']) {
            Some(p) => line[..p].trim_end().to_string(),
            None => line.trim_end().to_string(),
        };
        if pruned.is_empty() {
            continue;
        }
        if pruned.starts_with(char::is_whitespace) {
            if is_dup {
                line.insert(0, '#');
            }
            continue;
        }
        is_dup = false;
        if pruned.starts_with('[') {
            section = Some(pruned.get(1..pruned.len() - 1).unwrap_or("").trim().to_string());
            continue;
        }
        let field: String = pruned
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        let has = section
            .as_ref()
            .and_then(|s| ini.iter().find(|(n, _)| n == s))
            .is_some_and(|(_, o)| o.iter().any(|(k, _)| *k == field.to_lowercase()));
        if has {
            is_dup = true;
            line.insert(0, '#');
        }
    }
    lines.join("\n")
}

impl Printer {
    /// The block as it would be saved now: the file's block with the staged changes.
    fn autosave_now(&self, old: &str) -> Ini {
        let mut ini = parse_ini(old);
        for s in &self.cfg_remove_sections {
            ini.retain(|(n, _)| n != s);
        }
        for (sec, opts) in &self.cfg_pending {
            let i = match ini.iter().position(|(n, _)| n == sec) {
                Some(i) => i,
                None => {
                    ini.push((sec.clone(), Vec::new()));
                    ini.len() - 1
                }
            };
            for (k, v) in opts {
                let k = k.to_lowercase();
                match ini[i].1.iter_mut().find(|(x, _)| *x == k) {
                    Some(o) => o.1 = v.clone(),
                    None => ini[i].1.push((k, v.clone())),
                }
            }
        }
        ini
    }

    /// cmd_SAVE_CONFIG() / cmd_CXSAVE_CONFIG(): true when the file was written.
    fn save_config(&mut self) -> PResult<bool> {
        let cfgname = self.kx.args.config_file.clone();
        let data = std::fs::read_to_string(&cfgname)
            .map_err(|_| "Unable to parse existing config on SAVE_CONFIG".to_string())?
            .replace("\r\n", "\n");
        let (regular, old) = find_autosave_data(&data);
        let ini = self.autosave_now(&old);
        if ini.is_empty() {
            return Ok(false);
        }
        let mut lines: Vec<String> = ini_string(&ini)
            .split('\n')
            .map(|l| format!("#*# {l}").trim().to_string())
            .collect();
        lines.insert(0, format!("\n{}", AUTOSAVE_HEADER.trim_end()));
        lines.push(String::new());
        let autosave = lines.join("\n");
        let regular = strip_duplicates(&regular, &ini);
        // _disallow_include_conflicts(): an included file may not set what the block sets
        let inc =
            parse_with_includes(&regular, &cfgname).map_err(|_| "Unable to parse existing config on SAVE_CONFIG".to_string())?;
        for (sec, opts) in &ini {
            if let Some(s) = inc.sections.iter().find(|s| s.name == *sec) {
                for (k, _) in opts {
                    if s.options.iter().any(|(x, _)| x == k) {
                        return Err(format!(
                            "SAVE_CONFIG section '{sec}' option '{k}' conflicts with included value"
                        ));
                    }
                }
            }
        }
        let data = format!("{}{autosave}", regular.trim_end());
        let datestr = crate::prtouch::local_stamp();
        let (backup, temp) = match cfgname.strip_suffix(".cfg") {
            Some(base) => (format!("{base}-{datestr}.cfg"), format!("{base}_autosave.cfg")),
            None => (format!("{cfgname}-{datestr}"), format!("{cfgname}_autosave")),
        };
        crate::klog!("SAVE_CONFIG to '{cfgname}' (backup in '{backup}')");
        let w = std::fs::write(&temp, &data)
            .and_then(|_| std::fs::rename(&cfgname, &backup))
            .and_then(|_| std::fs::rename(&temp, &cfgname));
        if w.is_err() {
            return Err("Unable to write config file during SAVE_CONFIG".into());
        }
        Ok(true)
    }

    pub fn register_configfile_commands(&mut self) -> PResult<()> {
        self.register_command(
            "SAVE_CONFIG",
            cmd_save_config,
            false,
            Some("Overwrite config file and restart"),
        )?;
        if self.profile.creality {
            self.register_command(
                "CXSAVE_CONFIG",
                cmd_cxsave_config,
                false,
                Some("Overwrite config file by cx "),
            )?;
        }
        Ok(())
    }
}

fn cmd_save_config(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if p.save_config()? {
        p.request_exit(crate::klippy::ExitReason::Restart);
    }
    Ok(())
}

fn cmd_cxsave_config(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.save_config().map(|_| ())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_round_trip() {
        let file = "[printer]\nkinematics: corexy\n\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n#*# [bed_mesh default]\n#*# version = 1\n#*# points =\n#*# \t  0.1, 0.2\n#*# \t  0.3, 0.4\n";
        let (reg, old) = find_autosave_data(file);
        assert_eq!(reg, "[printer]\nkinematics: corexy\n");
        let ini = parse_ini(&old);
        assert_eq!(ini[0].0, "bed_mesh default");
        assert_eq!(ini[0].1[1].1, "\n0.1, 0.2\n0.3, 0.4");
        let s = ini_string(&ini);
        assert_eq!(s, "[bed_mesh default]\nversion = 1\npoints = \n\t0.1, 0.2\n\t0.3, 0.4");
        let dup = strip_duplicates("[bed_mesh default]\nversion: 1\nother: 2\n", &ini);
        assert_eq!(dup, "[bed_mesh default]\n#version: 1\nother: 2\n");
    }

    #[test]
    fn glob_patterns() {
        use mkl_config::fnmatch;
        assert!(fnmatch("a.cfg", "*.cfg") && fnmatch("ab.cfg", "a?.cfg") && fnmatch("b.cfg", "[a-c].cfg"));
        assert!(!fnmatch("d.cfg", "[a-c].cfg") && fnmatch("d.cfg", "[!a-c].cfg") && fnmatch("[x", "[x"));
        assert!(!fnmatch("a.cfg.bak", "*.cfg"));
    }

    /// Includes as Klipper v0.14 resolves them: from the including file's folder, patterns
    /// sorted, an empty pattern fine, a missing file and a loop refused.
    #[test]
    fn includes_as_klipper() {
        let root = std::env::temp_dir().join(format!("mkl-include-test-{}", std::process::id()));
        let d = root.to_string_lossy().into_owned();
        let _ = std::fs::remove_dir_all(&root);
        for sub in ["sub", "extra"] {
            std::fs::create_dir_all(root.join(sub)).unwrap();
        }
        let w = |f: &str, t: &str| std::fs::write(root.join(f), t).unwrap();
        w("sub/b.cfg", "[fan]\npin: PB\n");
        w("sub/a.cfg", "[fan]\npin: PA\n[include ../extra/x.cfg]\n");
        w("sub/.hidden.cfg", "[fan]\npin: HIDDEN\n");
        w("extra/x.cfg", "[x]\nv: 1\n");
        w("loop.cfg", "[include loop.cfg]\n");
        let main = format!("{d}/printer.cfg");
        let cfg = parse_with_includes("[printer]\nk: 1\n[include sub/*.cfg]\n[include none/*.cfg]\n", &main).unwrap();
        // a.cfg, then b.cfg (sorted): b's pin wins; a's include from sub's folder
        assert_eq!(cfg.get("fan", "pin"), Some("PB"));
        assert_eq!(cfg.get("x", "v"), Some("1"));
        assert_eq!(
            parse_with_includes("[include missing.cfg]\n", &main).unwrap_err(),
            format!("Include file '{d}/missing.cfg' does not exist")
        );
        assert_eq!(
            parse_with_includes("[include loop.cfg]\n", &main).unwrap_err(),
            format!("Recursive include of config file '{d}/loop.cfg'")
        );
        // the same file twice, not inside itself, is fine
        assert!(parse_with_includes("[include extra/x.cfg]\n[include extra/x.cfg]\n", &main).is_ok());
        let _ = std::fs::remove_dir_all(&root);
    }
}
