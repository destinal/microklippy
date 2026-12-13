// G-code templates: gcode_macro (with rename_existing, variables and
// SET_GCODE_VARIABLE), delayed_gcode, and the template context macros see
// (printer, params, rawparams, action_*).
//
// Follows Klipper's klippy/extras/gcode_macro.py (Copyright (C) 2018-2021
// Kevin O'Connor <kevin@koconnor.net>) and delayed_gcode.py (Copyright (C)
// 2019 Eric Callahan <arksine.code@gmail.com>), GPLv3, with Creality's error
// keys in the creality-k1 profile; the templates run on mkl-jinja.

use crate::gcode::{is_traditional, Cmd, GCmd};
use crate::klippy::NEVER;
use crate::klog;
use crate::printer::{PResult, Printer};
use mkl_jinja::{Env, Error, Template, Value};
use std::collections::BTreeMap;

pub struct TemplateObj {
    pub name: String,
    pub template: Template,
}

pub struct Macro {
    pub name: String,
    pub alias: String,
    pub template: usize,
    pub rename_existing: Option<String>,
    pub desc: String,
    pub variables: Vec<(String, Value)>,
    pub in_script: bool,
}

pub struct Delayed {
    #[allow(dead_code)] // the section's name, as configured
    pub name: String,
    pub template: usize,
    pub duration: f64,
    pub timer: Option<usize>,
    pub inside_timer: bool,
    pub repeat: bool,
}

#[derive(Default)]
pub struct Macros {
    pub templates: Vec<TemplateObj>,
    pub macros: Vec<Macro>,
    pub delayed: Vec<Delayed>,
}

/// What a template asks the printer for while it renders.
struct PrinterEnv<'a> {
    p: &'a mut Printer,
}

impl Env for PrinterEnv<'_> {
    fn status(&mut self, name: &str) -> Option<Value> {
        let t = crate::clock::now();
        self.p.status(name, t)
    }

    fn call(&mut self, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> Option<Result<Value, Error>> {
        let arg0 = || args.first().map(|v| v.to_py_str());
        Some(match name {
            "action_respond_info" => {
                let m = arg0().unwrap_or_default();
                self.p.respond_info(&m, true);
                Ok(Value::from(""))
            }
            "action_raise_error" => Err(Error::new(self.p.command_error_class(), arg0().unwrap_or_default())),
            "action_emergency_stop" => {
                let m = arg0().unwrap_or_else(|| "action_emergency_stop".into());
                let msg = self.p.cx("key170", &format!("Shutdown due to {m}"), &[&m], None);
                self.p.invoke_shutdown(&msg);
                Ok(Value::from(""))
            }
            "action_call_remote_method" => {
                let method = arg0().unwrap_or_default();
                let kw = Value::dict(kwargs.iter().map(|(k, v)| (k.as_str(), v.clone())).collect());
                if let Err(e) = self.p.call_remote_method(&method, kw) {
                    klog!("Remote Call Error, method: {method}, error: {e}");
                }
                Ok(Value::from(""))
            }
            _ => return None,
        })
    }
}

impl Printer {
    /// The class name Klippy's command errors show in "Error evaluating" messages.
    pub fn command_error_class(&self) -> &'static str {
        "gcode.CommandError"
    }

    /// Parses a template (load_template()).
    pub fn add_template(&mut self, name: &str, src: &str) -> PResult<usize> {
        match Template::new(src) {
            Ok(t) => {
                self.macros.templates.push(TemplateObj {
                    name: name.to_string(),
                    template: t,
                });
                Ok(self.macros.templates.len() - 1)
            }
            Err(e) => {
                let detail = format!("jinja2.exceptions.TemplateSyntaxError: {}\n", e.msg);
                Err(self.cx(
                    "key164",
                    &format!("Error loading template '{name}': {detail}"),
                    &[name, &detail],
                    None,
                ))
            }
        }
    }

    /// Renders a template with the given names (and printer, action_*).
    pub fn render_template(&mut self, t: usize, mut names: BTreeMap<String, Value>) -> PResult<String> {
        names.insert("printer".into(), Value::Printer);
        let template = self.macros.templates[t].template.clone();
        let name = self.macros.templates[t].name.clone();
        let r = template.render(&names, &mut PrinterEnv { p: self });
        r.map_err(|e| {
            let detail = format!("{}: {}\n", e.class, e.msg);
            let m = self.cx(
                "key165",
                &format!("Error evaluating '{name}': {detail}"),
                &[&name, &detail],
                None,
            );
            klog!("{m}");
            m
        })
    }

    pub fn render_template_simple(&mut self, t: usize) -> PResult<String> {
        self.render_template(t, BTreeMap::new())
    }

    // ---- gcode_macro

    pub fn load_gcode_macro(&mut self, sec: &str) -> PResult<()> {
        let parts: Vec<&str> = sec.split_whitespace().collect();
        if parts.len() > 2 {
            return Err(self.cx(
                "key166",
                &format!("Name of section '{sec}' contains illegal whitespace"),
                &[sec],
                None,
            ));
        }
        let name = parts.get(1).copied().unwrap_or("").to_string();
        let alias = name.to_uppercase();
        let src = self.cfg.get_str(sec, "gcode")?;
        let template = self.add_template(&format!("{sec}:gcode"), &src)?;
        let rename_existing = self.cfg.get(sec, "rename_existing").map(|s| s.to_string());
        let desc = self.cfg.get(sec, "description").unwrap_or("G-Code macro").to_string();
        if let Some(r) = &rename_existing {
            if is_traditional(&alias) != is_traditional(r) {
                return Err(self.cx(
                    "key167",
                    &format!("G-Code macro rename of different types ('{alias}' vs '{r}')"),
                    &[&alias, r],
                    None,
                ));
            }
        }
        let mut variables = Vec::new();
        let opts: Vec<(String, String)> = self
            .cfg
            .sections
            .iter()
            .find(|s| s.name == sec)
            .map(|s| s.options.clone())
            .unwrap_or_default();
        for (k, v) in opts {
            if let Some(var) = k.strip_prefix("variable_") {
                let _ = self.cfg.get(sec, &k);
                match mkl_jinja::literal_eval(&v) {
                    Some(val) => variables.push((var.to_string(), val)),
                    None => return Err(format!("Option '{k}' in section '{sec}' is not a valid literal")),
                }
            }
        }
        let idx = self.macros.macros.len();
        self.macros.macros.push(Macro {
            name: name.clone(),
            alias: alias.clone(),
            template,
            rename_existing: rename_existing.clone(),
            desc: desc.clone(),
            variables,
            in_script: false,
        });
        if rename_existing.is_none() {
            self.register_cmd(&alias, Cmd::Macro(idx), false, Some(&desc))?;
        }
        self.register_mux_command(
            "SET_GCODE_VARIABLE",
            "MACRO",
            Some(&name),
            cmd_set_gcode_variable,
            idx,
            Some("Set the value of a G-Code macro variable"),
        )?;
        Ok(())
    }

    /// klippy:connect for macros with rename_existing.
    pub fn macros_connect(&mut self) -> PResult<()> {
        for i in 0..self.macros.macros.len() {
            let Some(r) = self.macros.macros[i].rename_existing.clone() else {
                continue;
            };
            let alias = self.macros.macros[i].alias.clone();
            let Some(prev) = self.unregister_command(&alias) else {
                return Err(self.cx(
                    "key169",
                    &format!("Existing command '{alias}' not found in gcode_macro rename"),
                    &[&alias],
                    None,
                ));
            };
            let pdesc = format!("Renamed builtin of '{alias}'");
            self.register_cmd(&r, prev.cmd, prev.when_not_ready, Some(&pdesc))?;
            let desc = self.macros.macros[i].desc.clone();
            self.register_cmd(&alias, Cmd::Macro(i), false, Some(&desc))?;
        }
        Ok(())
    }

    pub fn run_macro(&mut self, i: usize, g: &mut GCmd) -> PResult<()> {
        if self.macros.macros[i].in_script {
            let a = self.macros.macros[i].alias.clone();
            return Err(self.cx("key172", &format!("Macro {a} called recursively"), &[&a], None));
        }
        let mut names: BTreeMap<String, Value> = BTreeMap::new();
        for (k, v) in &self.macros.macros[i].variables {
            names.insert(k.clone(), v.clone());
        }
        names.insert(
            "params".into(),
            Value::dict(g.params.iter().map(|(k, v)| (k.as_str(), Value::from(v.as_str()))).collect()),
        );
        names.insert("rawparams".into(), Value::from(g.raw_params()));
        let t = self.macros.macros[i].template;
        self.macros.macros[i].in_script = true;
        let r = self.render_template(t, names).and_then(|script| self.run_script(&script));
        self.macros.macros[i].in_script = false;
        r
    }

    pub fn macro_status(&self, name: &str) -> Option<Value> {
        let n = name.strip_prefix("gcode_macro ")?;
        let m = self.macros.macros.iter().find(|m| m.name == n)?;
        Some(Value::dict(
            m.variables.iter().map(|(k, v)| (k.as_str(), v.clone())).collect(),
        ))
    }

    pub fn macro_names(&self) -> Vec<String> {
        self.macros.macros.iter().map(|m| format!("gcode_macro {}", m.name)).collect()
    }

    // ---- delayed_gcode

    pub fn load_delayed_gcode(&mut self, sec: &str) -> PResult<()> {
        let name = sec.split_whitespace().nth(1).unwrap_or("").to_string();
        let src = self.cfg.get_str(sec, "gcode")?;
        let template = self.add_template(&format!("{sec}:gcode"), &src)?;
        let duration = self.cfg.get_f64(sec, "initial_duration", Some(0.))?;
        let idx = self.macros.delayed.len();
        self.macros.delayed.push(Delayed {
            name: name.clone(),
            template,
            duration,
            timer: None,
            inside_timer: false,
            repeat: false,
        });
        self.register_mux_command(
            "UPDATE_DELAYED_GCODE",
            "ID",
            Some(&name),
            cmd_update_delayed_gcode,
            idx,
            Some("Update the duration of a delayed_gcode"),
        )?;
        Ok(())
    }

    /// klippy:ready: each delayed_gcode's timer.
    pub fn delayed_ready(&mut self) {
        for i in 0..self.macros.delayed.len() {
            let d = self.macros.delayed[i].duration;
            let wake = if d > 0. {
                crate::clock::now() + mkl_time::secs(d)
            } else {
                NEVER
            };
            let t = self.register_timer(delayed_timer, i, wake);
            self.macros.delayed[i].timer = Some(t);
        }
    }

    /// After a delayed_gcode's script has run: again if it asked to repeat.
    pub fn delayed_done(&mut self, i: usize) {
        let d = &mut self.macros.delayed[i];
        let repeat = d.repeat;
        d.inside_timer = false;
        d.repeat = false;
        if repeat {
            let wake = crate::clock::now() + mkl_time::secs(d.duration);
            if let Some(t) = d.timer {
                self.update_timer(t, wake);
            }
        }
    }
}

fn delayed_timer(p: &mut Printer, i: usize, _t: u64) -> u64 {
    let tmpl = p.macros.delayed[i].template;
    p.macros.delayed[i].inside_timer = true;
    match p.render_template_simple(tmpl) {
        Ok(script) => p.queue_delayed(script, i),
        Err(e) => {
            klog!("Script running error: {e}");
            p.macros.delayed[i].inside_timer = false;
        }
    }
    NEVER
}

fn cmd_update_delayed_gcode(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let i = g.arg;
    let d = g.get_float_lim(p, "DURATION", None, Some(0.), None, None, None)?;
    p.macros.delayed[i].duration = d;
    if p.macros.delayed[i].inside_timer {
        p.macros.delayed[i].repeat = d != 0.;
    } else {
        let wake = if d != 0. {
            crate::clock::now() + mkl_time::secs(d)
        } else {
            NEVER
        };
        if let Some(t) = p.macros.delayed[i].timer {
            p.update_timer(t, wake);
        }
    }
    Ok(())
}

fn cmd_set_gcode_variable(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let i = g.arg;
    let variable = g.get(p, "VARIABLE", None)?;
    let value = g.get(p, "VALUE", None)?;
    if !p.macros.macros[i].variables.iter().any(|(k, _)| *k == variable) {
        return Err(format!("Unknown gcode_macro variable '{variable}'"));
    }
    let Some(lit) = mkl_jinja::literal_eval(&value) else {
        return Err(format!("Unable to parse '{value}' as a literal"));
    };
    if let Some(slot) = p.macros.macros[i].variables.iter_mut().find(|(k, _)| *k == variable) {
        slot.1 = lit.clone();
    }
    if p.profile.creality && variable.contains("z_safe_pause") {
        p.creality_save_z_safe_pause(&lit);
    }
    Ok(())
}
