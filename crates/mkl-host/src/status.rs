// The printer objects' status, as their get_status() methods return it: what
// objects/query, objects/subscribe and the macros' `printer` see.
//
// The fields follow Klipper's klippy (toolhead.py, gcode_move.py,
// webhooks.py, configfile.py, mcu.py, extras/heaters.py, motion_report.py,
// system_stats.py, query_endstops.py; Copyright (C) 2016-2024 Kevin
// O'Connor <kevin@koconnor.net> and contributors), GPLv3, with the fields
// Creality adds in the creality-k1 profile.

use crate::api::dict;
use crate::printer::Printer;
use crate::toolhead::pos_mm;
use mkl_config::Typed;
use mkl_jinja::value::Object;
use mkl_jinja::Value;
use mkl_motion::trapq::Pos;
use std::rc::Rc;

/// Klippy's Coord named tuple: x, y, z, e; a list in JSON.
pub struct Coord(pub [f64; 4]);

impl Object for Coord {
    fn get_attr(&self, name: &str) -> Option<Value> {
        let i = ["x", "y", "z", "e"].iter().position(|n| *n == name)?;
        Some(Value::Float(self.0[i]))
    }
    fn get_item(&self, key: &Value) -> Option<Value> {
        match key {
            Value::Str(s) => self.get_attr(s),
            _ => {
                let i = key.as_int()?;
                let i = if i < 0 { i + 4 } else { i };
                self.0.get(i as usize).map(|v| Value::Float(*v))
            }
        }
    }
    fn repr(&self) -> String {
        let f = mkl_jinja::pyfmt::float_repr;
        format!(
            "Coord(x={}, y={}, z={}, e={})",
            f(self.0[0]),
            f(self.0[1]),
            f(self.0[2]),
            f(self.0[3])
        )
    }
    fn items(&self) -> Option<Vec<Value>> {
        Some(self.0.iter().map(|v| Value::Float(*v)).collect())
    }
}

pub fn coord(v: [f64; 4]) -> Value {
    Value::Obj(Rc::new(Coord(v)))
}

pub fn coord_pos(p: [Pos; 4]) -> Value {
    coord([pos_mm(p[0]), pos_mm(p[1]), pos_mm(p[2]), pos_mm(p[3])])
}

fn typed(v: &Typed) -> Value {
    match v {
        Typed::Str(s) => Value::from(s.as_str()),
        Typed::Float(f) => Value::Float(*f),
        Typed::Int(i) => Value::Int(*i),
        Typed::Bool(b) => Value::Bool(*b),
    }
}

impl Printer {
    /// The status of the object `name`, or None if there is no such object with a status.
    pub fn status(&mut self, name: &str, eventtime: u64) -> Option<Value> {
        let r2 = |x: f64| (x * 100.).round() / 100.;
        match name {
            "phase_correction" if self.pc.is_some() => return self.pc_status(),
            "webhooks" => {
                let (msg, st) = self.state_message();
                return Some(dict(vec![
                    ("state", Value::from(st.name())),
                    ("state_message", Value::from(msg)),
                ]));
            }
            "configfile" => {
                // the same value while no new option has been read (Klippy keeps it built)
                let n = self.cfg.accessed_count();
                if let Some((k, v)) = &self.cfg_status_cache {
                    if *k == n {
                        return Some(v.clone());
                    }
                }
                let v = self.configfile_status();
                self.cfg_status_cache = Some((n, v.clone()));
                return Some(v);
            }
            "toolhead" => {
                let homed: String = ['x', 'y', 'z']
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| self.th.limits[*i].0 <= self.th.limits[*i].1)
                    .map(|(_, c)| *c)
                    .collect();
                let mn: Vec<f64> = self.rails.iter().map(|r| r.position_min).collect();
                let mx: Vec<f64> = self.rails.iter().map(|r| r.position_max).collect();
                let g = |v: &Vec<f64>, i: usize| v.get(i).copied().unwrap_or(0.);
                let s = *self.shared.lock().unwrap();
                let est = self.est_print_time(eventtime);
                return Some(dict(
                    vec![
                        ("homed_axes", Value::from(homed)),
                        ("axis_minimum", coord([g(&mn, 0), g(&mn, 1), g(&mn, 2), 0.])),
                        ("axis_maximum", coord([g(&mx, 0), g(&mx, 1), g(&mx, 2), 0.])),
                        ("print_time", Value::Float(s.print_time as f64 / 1e9)),
                        ("stalls", Value::Int(self.th.print_stall as i64)),
                        ("estimated_print_time", Value::Float(est as f64 / 1e9)),
                        ("extruder", Value::from(if self.ext.is_some() { "extruder" } else { "" })),
                        ("position", coord_pos(self.th.commanded_pos)),
                        ("max_velocity", Value::Float(self.th.max_velocity)),
                        ("max_accel", Value::Float(self.th.max_accel)),
                        if self.profile.creality {
                            ("max_accel_to_decel", Value::Float(self.th.max_accel_to_decel))
                        } else {
                            ("minimum_cruise_ratio", Value::Float(self.th.min_cruise_ratio))
                        },
                        ("square_corner_velocity", Value::Float(self.th.square_corner_velocity)),
                    ]
                    .into_iter()
                    .chain(
                        // v0.14: the extra axes by name, the extruder's index in the position
                        (!self.profile.creality).then(|| {
                            let ea = if self.ext.is_some() {
                                vec![("extruder", Value::Int(3))]
                            } else {
                                vec![]
                            };
                            ("extra_axes", dict(ea))
                        }),
                    )
                    .collect(),
                ));
            }
            "gcode_move" => {
                let gm = &self.gm;
                let gp: [i64; 4] = std::array::from_fn(|i| gm.last_position[i] - gm.base_position[i]);
                return Some(dict(vec![
                    ("speed_factor", Value::Float(gm.speed_factor * 60.)),
                    ("speed", Value::Float(gm.speed / gm.speed_factor)),
                    ("extrude_factor", Value::Float(gm.extrude_factor)),
                    ("absolute_coordinates", Value::Bool(gm.absolute_coord)),
                    ("absolute_extrude", Value::Bool(gm.absolute_extrude)),
                    ("homing_origin", coord_pos(gm.homing_position)),
                    ("position", coord_pos(gm.last_position)),
                    ("gcode_position", coord_pos(gp)),
                ]));
            }
            "heaters" => return Some(self.heaters_status()),
            "motion_report" => {
                let mut names: Vec<String> = self.steppers.iter().map(|s| s.name.clone()).collect();
                names.sort();
                let names: Vec<Value> = names.into_iter().map(Value::from).collect();
                return Some(dict(vec![
                    ("live_position", coord_pos(self.th.commanded_pos)),
                    ("live_velocity", Value::Float(0.)),
                    ("live_extruder_velocity", Value::Float(0.)),
                    ("steppers", Value::from(names)),
                    ("trapq", Value::from(vec![Value::from("extruder"), Value::from("toolhead")])),
                ]));
            }
            "system_stats" => {
                let load = std::fs::read_to_string("/proc/loadavg")
                    .ok()
                    .and_then(|s| s.split_whitespace().next().and_then(|x| x.parse::<f64>().ok()))
                    .unwrap_or(0.);
                let mem = std::fs::read_to_string("/proc/meminfo")
                    .ok()
                    .and_then(|s| {
                        s.lines()
                            .find(|l| l.starts_with("MemAvailable:"))
                            .and_then(|l| l.split_whitespace().nth(1).and_then(|x| x.parse::<i64>().ok()))
                    })
                    .unwrap_or(0);
                return Some(dict(vec![
                    ("sysload", Value::Float(r2(load))),
                    ("cputime", Value::Float(process_cputime())),
                    ("memavail", Value::Int(mem)),
                ]));
            }
            "query_endstops" => return Some(self.query_endstops_status()),
            "custom_macro" => return self.custom_macro_status(),
            "z_compensate" if self.z_compensate.is_some() => {
                let n = self.z_compensate_status().unwrap_or(0);
                return Some(dict(vec![("auto_alignment_status", Value::Int(n))]));
            }
            // the Nebula build has no get_status: an empty object
            "prtouch_v2" if self.prtouch.as_ref().is_some_and(|p| p.ke) => return Some(dict(vec![])),
            // until stage 3 ports them: the state of a printer that has not probed (as stock
            // Klippy reports it then)
            "probe" if self.probe.is_some() => return self.probe_status(),
            "probe" if (self.prtouch_handover() || self.cfg.has_section("probe") || self.cfg.has_section("bltouch")) => {
                return Some(dict(vec![
                    ("last_query", Value::Bool(false)),
                    ("last_z_result", Value::Float(0.)),
                    ("z_offset", Value::Float(0.)),
                ]))
            }
            "manual_probe" if self.manual_probe.is_some() => return self.manual_probe_status(),
            "manual_probe" if (self.prtouch_handover() || self.cfg.has_section("probe") || self.cfg.has_section("bltouch")) => {
                return Some(dict(vec![
                    ("is_active", Value::Bool(false)),
                    ("z_position", Value::None),
                    ("z_position_lower", Value::None),
                    ("z_position_upper", Value::None),
                ]))
            }
            // profile_name, mesh_min, mesh_max, probed_matrix, mesh_matrix, profiles
            "bed_mesh" if self.bed_mesh.is_some() => return self.bed_mesh_status(),
            "fan_feedback" if self.cr.fan_feedback.is_some() => return Some(self.fan_feedback_status()),
            _ => {}
        }
        if name == "mcu" || name.starts_with("mcu ") {
            let short = name.strip_prefix("mcu ").unwrap_or("mcu");
            let m = self.mcus.iter().find(|m| m.name == short)?;
            let consts: Vec<(&str, Value)> = m
                .dict
                .constants
                .iter()
                .map(|(k, v)| {
                    let val = v
                        .parse::<i64>()
                        .map(Value::Int)
                        .or_else(|_| v.parse::<f64>().map(Value::Float))
                        .unwrap_or_else(|_| Value::from(v.trim_matches('"')));
                    (k.as_str(), val)
                })
                .collect();
            return Some(dict(vec![
                ("mcu_version", Value::from(m.dict.version.as_str())),
                ("mcu_build_versions", Value::from(m.dict.build_versions.as_str())),
                ("mcu_constants", dict(consts)),
                ("last_stats", dict(vec![])),
            ]));
        }
        if let Some(h) = self.heaters.iter().position(|h| h.name == name) {
            let x = &self.heaters[h];
            let mut items = vec![
                ("temperature", Value::Float(r2(x.ctl.smoothed_temp))),
                ("target", Value::Float(x.target)),
                ("power", Value::Float(x.ctl.last_pwm_value)),
            ];
            if name == "extruder" {
                items.push(("can_extrude", Value::Bool(x.ctl.can_extrude)));
                if let Some(e) = &self.ext {
                    items.push(("pressure_advance", Value::Float(e.pressure_advance)));
                    items.push(("smooth_time", Value::Float(e.smooth_time)));
                }
            }
            return Some(dict(items));
        }
        if name.starts_with("tmc2209 ") || name.starts_with("tmc2208 ") {
            return self.tmc_status(name);
        }
        if name.starts_with("gcode_macro ") {
            return self.macro_status(name);
        }
        self.objects_status(name, eventtime)
    }

    /// The names objects/list shows (objects with a status), in a stable order.
    pub fn object_names(&self) -> Vec<String> {
        let mut v: Vec<String> = vec!["webhooks".into(), "configfile".into()];
        if self.pc.is_some() {
            v.push("phase_correction".into());
        }
        v.push("mcu".into());
        for m in self.mcus.iter().skip(1) {
            v.push(format!("mcu {}", m.name));
        }
        v.extend(self.macro_names());
        if self.cr.fan_feedback.is_some() {
            v.push("fan_feedback".into());
        }
        if self.cr.custom_macro.is_some() {
            v.push("custom_macro".into());
        }
        if self.prtouch.as_ref().is_some_and(|p| p.ke) {
            v.push("prtouch_v2".into());
        }
        if self.z_compensate.is_some() {
            v.push("z_compensate".into());
        }
        v.extend(self.objects_names());
        v.push("heaters".into());
        for h in &self.heaters {
            v.push(h.name.clone());
        }
        for n in ["gcode_move", "toolhead", "motion_report", "system_stats", "query_endstops"] {
            v.push(n.into());
        }
        if self.prtouch_handover() || self.cfg.has_section("probe") || self.cfg.has_section("bltouch") {
            v.push("probe".into());
            v.push("manual_probe".into());
        }
        if self.cfg.has_section("bed_mesh") {
            v.push("bed_mesh".into());
        }
        for d in &self.tmc.drivers {
            v.push(d.section.clone());
        }
        v
    }

    fn configfile_status(&self) -> Value {
        let mut raw: Vec<(Value, Value)> = Vec::new();
        for s in &self.cfg.sections {
            let opts: Vec<(Value, Value)> = s
                .options
                .iter()
                .map(|(k, v)| (Value::from(k.as_str()), Value::from(v.as_str())))
                .collect();
            raw.push((Value::from(s.name.as_str()), Value::Dict(Rc::new(opts))));
        }
        let mut settings: Vec<(Value, Value)> = Vec::new();
        for ((sec, key), v) in self.cfg.accessed() {
            let k = Value::from(sec.as_str());
            if !settings.iter().any(|(x, _)| mkl_jinja::value::py_eq(x, &k)) {
                settings.push((k.clone(), Value::Dict(Rc::new(Vec::new()))));
            }
            let slot = settings.iter_mut().find(|(x, _)| mkl_jinja::value::py_eq(x, &k)).unwrap();
            if let Value::Dict(d) = &mut slot.1 {
                Rc::make_mut(d).push((Value::from(key.as_str()), typed(&v)));
            }
        }
        dict(vec![
            ("config", Value::Dict(Rc::new(raw))),
            ("settings", Value::Dict(Rc::new(settings))),
            ("warnings", Value::from(Vec::<Value>::new())),
            ("save_config_pending", Value::Bool(self.cfg_save_pending())),
            (
                "save_config_pending_items",
                Value::Dict(Rc::new(
                    self.cfg_pending
                        .iter()
                        .map(|(s, o)| {
                            let opts = o
                                .iter()
                                .map(|(k, v)| (Value::from(k.as_str()), Value::from(v.as_str())))
                                .collect();
                            (Value::from(s.as_str()), Value::Dict(Rc::new(opts)))
                        })
                        .collect(),
                )),
            ),
        ])
    }
}

fn process_cputime() -> f64 {
    #[cfg(target_os = "linux")]
    {
        if let Ok(s) = std::fs::read_to_string("/proc/self/stat") {
            let f: Vec<&str> = s.rsplit(')').next().unwrap_or("").split_whitespace().collect();
            let ut: f64 = f.get(11).and_then(|x| x.parse().ok()).unwrap_or(0.);
            let st: f64 = f.get(12).and_then(|x| x.parse().ok()).unwrap_or(0.);
            return (ut + st) / 100.;
        }
    }
    0.
}
