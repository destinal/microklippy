// exclude_object: cancelling single objects of a print.
//
// Follows klippy/extras/exclude_object.py (Copyright (C) 2022 Troy Jacobson
// <troy.d.jacobson@gmail.com> and Eric Callahan <arksine.code@gmail.com>),
// GPLv3, as Creality's K1 firmware has it (EXCLUDE_OBJECT_RESET, and the
// current object cannot be excluded), with gcode.py's record of the
// definitions in exclude_object_info.json for a power-loss resume.
//
// The move transform sits between gcode_move and bed_mesh, as Klippy's chain
// has it once an object has been excluded.

use crate::creality::USERDATA;
use crate::gcode::GCmd;
use crate::klog;
use crate::printer::{PResult, Printer};
use mkl_jinja::Value;
use mkl_motion::trapq::Pos;

#[derive(Default)]
pub struct ExcludeObject {
    /// the definitions, sorted by name: (name, the other parameters in order)
    pub objects: Vec<ObjDef>,
    pub excluded: Vec<String>,
    pub current: Option<String>,
    in_excluded_region: bool,
    /// the transform is registered (next_transform is not None)
    pub active: bool,
    offsets: [Pos; 4],
    max_position_extruded: Pos,
    max_position_excluded: Pos,
    extruder_adj: Pos,
    initial_extrusion_moves: i64,
    last_position: [Pos; 4],
    last_position_extruded: [Pos; 4],
    last_position_excluded: [Pos; 4],
}

#[derive(Clone)]
pub struct ObjDef {
    pub name: String,
    pub params: Vec<(String, Value)>,
}

impl ObjDef {
    fn to_value(&self) -> Value {
        let mut items: Vec<(&str, Value)> = vec![("name", Value::from(self.name.as_str()))];
        for (k, v) in &self.params {
            items.push((k.as_str(), v.clone()));
        }
        Value::dict(items)
    }
}

impl Printer {
    pub fn load_exclude_object(&mut self) -> PResult<()> {
        self.exclude = Some(Box::default());
        self.obj.has_exclude_object = true;
        self.register_command(
            "EXCLUDE_OBJECT_START",
            cmd_start,
            false,
            Some("Marks the beginning the current object as labeled"),
        )?;
        self.register_command("EXCLUDE_OBJECT_END", cmd_end, false, Some("Marks the end the current object"))?;
        self.register_command(
            "EXCLUDE_OBJECT",
            cmd_exclude,
            false,
            Some("Cancel moves inside a specified objects"),
        )?;
        self.register_command(
            "EXCLUDE_OBJECT_DEFINE",
            cmd_define,
            false,
            Some("Provides a summary of an object"),
        )?;
        self.register_command(
            "EXCLUDE_OBJECT_RESET",
            |p, _| {
                if p.exclude.as_ref().is_some_and(|e| !e.objects.is_empty()) {
                    p.run_script("M400")?;
                    p.run_script("EXCLUDE_OBJECT_DEFINE RESET=1")?;
                    p.run_script("M400")?;
                }
                Ok(())
            },
            false,
            None,
        )?;
        Ok(())
    }

    pub fn exclude_object_status(&self) -> Option<Value> {
        let e = self.exclude.as_ref()?;
        Some(Value::dict(vec![
            (
                "objects",
                Value::from(e.objects.iter().map(|o| o.to_value()).collect::<Vec<_>>()),
            ),
            (
                "excluded_objects",
                Value::from(e.excluded.iter().map(|s| Value::from(s.as_str())).collect::<Vec<_>>()),
            ),
            ("current_object", e.current.as_deref().map(Value::from).unwrap_or(Value::None)),
        ]))
    }

    /// virtual_sdcard:reset_file
    pub fn exclude_object_reset_file(&mut self) {
        if self.exclude.is_none() {
            return;
        }
        {
            let e = self.exclude.as_mut().unwrap();
            e.objects.clear();
            e.excluded.clear();
            e.current = None;
            e.in_excluded_region = false;
        }
        self.exclude_unregister_transform();
    }

    fn exclude_register_transform(&mut self) {
        if self.exclude.as_ref().is_none_or(|e| e.active) {
            return;
        }
        if self.tuning.active {
            klog!("The ExcludeObject move transform is not being loaded due to Tuning tower being Active");
            return;
        }
        // the next transform's position (bed_mesh's or the toolhead's)
        let pos = self.gm_next_position();
        let e = self.exclude.as_mut().unwrap();
        e.active = true;
        e.offsets = [0; 4];
        e.max_position_extruded = 0;
        e.max_position_excluded = 0;
        e.extruder_adj = 0;
        e.initial_extrusion_moves = 5;
        e.last_position = pos;
        e.last_position_extruded = pos;
        e.last_position_excluded = pos;
    }

    fn exclude_unregister_transform(&mut self) {
        if self.exclude.as_ref().is_some_and(|e| e.active) {
            if self.tuning.active {
                klog!("The Exclude Object move transform was not unregistered because it is not at the head of the transform chain.");
                return;
            }
            self.exclude.as_mut().unwrap().active = false;
            self.reset_last_position();
        }
    }

    /// The transform's get_position(), when it is in the chain.
    pub fn exclude_get_position(&mut self) -> Option<[Pos; 4]> {
        if !self.exclude.as_ref().is_some_and(|e| e.active) {
            return None;
        }
        let pos = self.gm_next_position();
        let e = self.exclude.as_mut().unwrap();
        e.last_position = std::array::from_fn(|i| pos[i] + e.offsets[i]);
        Some(e.last_position)
    }

    /// The transform's move(), when it is in the chain: Some(the move to pass on) or None.
    pub fn exclude_move(&mut self, newpos: [Pos; 4]) -> Option<Option<[Pos; 4]>> {
        let e = self.exclude.as_mut()?;
        if !e.active {
            return None;
        }
        let in_excluded = e.current.as_ref().is_some_and(|c| e.excluded.contains(c)) && e.initial_extrusion_moves == 0;
        Some(if in_excluded {
            e.in_excluded_region = true;
            e.ignore_move(newpos);
            None
        } else {
            if e.in_excluded_region {
                e.in_excluded_region = false;
                e.extruder_adj = e.max_position_excluded
                    - e.last_position_excluded[3]
                    - (e.max_position_extruded - e.last_position_extruded[3]);
            }
            Some(e.normal_move(newpos))
        })
    }
}

impl ExcludeObject {
    fn normal_move(&mut self, newpos: [Pos; 4]) -> [Pos; 4] {
        if self.initial_extrusion_moves > 0 && self.last_position[3] != newpos[3] {
            self.initial_extrusion_moves -= 1;
        }
        self.last_position = newpos;
        self.last_position_extruded = newpos;
        self.max_position_extruded = self.max_position_extruded.max(newpos[3]);
        let o = &mut self.offsets;
        if (o[0] != 0 || o[1] != 0)
            && (newpos[0] != self.last_position_excluded[0] || newpos[1] != self.last_position_excluded[1])
        {
            o[0] = 0;
            o[1] = 0;
            o[2] = 0;
            o[3] += self.extruder_adj;
            self.extruder_adj = 0;
        }
        if o[2] != 0 && newpos[2] != self.last_position_excluded[2] {
            o[2] = 0;
        }
        if self.extruder_adj != 0 && newpos[3] != self.last_position_excluded[3] {
            o[3] += self.extruder_adj;
            self.extruder_adj = 0;
        }
        let mut tx = newpos;
        for i in 0..4 {
            tx[i] = newpos[i] - o[i];
        }
        tx
    }

    fn ignore_move(&mut self, newpos: [Pos; 4]) {
        for ((o, n), l) in self.offsets.iter_mut().zip(newpos).zip(self.last_position_extruded).take(3) {
            *o = n - l;
        }
        self.offsets[3] += newpos[3] - self.last_position[3];
        self.last_position = newpos;
        self.last_position_excluded = newpos;
        self.max_position_excluded = self.max_position_excluded.max(newpos[3]);
    }

    fn add(&mut self, def: ObjDef) {
        self.objects.push(def);
        // sorted(key=name): stable
        self.objects.sort_by(|a, b| a.name.cmp(&b.name));
    }
}

fn cmd_start(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let name = g.get(p, "NAME", None)?.to_uppercase();
    let e = p.exclude.as_mut().unwrap();
    if !e.objects.iter().any(|o| o.name == name) {
        e.add(ObjDef {
            name: name.clone(),
            params: Vec::new(),
        });
    }
    e.current = Some(name);
    Ok(())
}

fn cmd_end(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let (cur, active) = {
        let e = p.exclude.as_ref().unwrap();
        (e.current.clone(), e.active)
    };
    if cur.is_none() && active {
        p.respond_info("EXCLUDE_OBJECT_END called, but no object is currently active", true);
        return Ok(());
    }
    if let Some(name) = g.get_raw("NAME").map(|s| s.to_uppercase()) {
        if Some(&name) != cur.as_ref() {
            let m = format!(
                "EXCLUDE_OBJECT_END NAME={name} does not match the current object NAME={}",
                cur.as_deref().unwrap_or("None")
            );
            p.respond_info(&m, true);
        }
    }
    p.exclude.as_mut().unwrap().current = None;
    Ok(())
}

fn cmd_exclude(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let reset = g.get_raw("RESET").is_some();
    let current = g.get_raw("CURRENT").is_some();
    let name = g.get(p, "NAME", Some(""))?.to_uppercase();
    let cur = p.exclude.as_ref().unwrap().current.clone();
    if cur.as_deref() == Some(name.as_str()) {
        let m = format!(
            "Forbidden EXCLUDE_OBJECT current_print_object:{}",
            cur.as_deref().unwrap_or("None")
        );
        p.respond_info(&m, true);
        return Ok(());
    }
    if reset {
        if !name.is_empty() {
            p.respond_info(&format!("Unexcluding object {name}"), true);
            p.exclude.as_mut().unwrap().excluded.retain(|x| *x != name);
        } else {
            p.exclude.as_mut().unwrap().excluded.clear();
        }
    } else if !name.is_empty() {
        if !p.exclude.as_ref().unwrap().excluded.contains(&name) {
            exclude(p, &name);
        }
    } else if current {
        match cur {
            None => p.respond_error("There is no current object to cancel"),
            Some(c) => exclude(p, &c),
        }
    } else {
        let list = p.exclude.as_ref().unwrap().excluded.join(" ");
        p.respond_info(&format!("Excluded objects: {list}"), true);
    }
    Ok(())
}

fn exclude(p: &mut Printer, name: &str) {
    p.exclude_register_transform();
    p.respond_info(&format!("Excluding object {}", name.to_uppercase()), true);
    let e = p.exclude.as_mut().unwrap();
    if !e.excluded.iter().any(|x| x == name) {
        e.excluded.push(name.to_string());
        e.excluded.sort();
    }
}

fn cmd_define(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let reset = g.get_raw("RESET").is_some();
    let name = g.get(p, "NAME", Some(""))?.to_uppercase();
    if reset {
        p.exclude_object_reset_file();
    } else if !name.is_empty() {
        let mut params = Vec::new();
        let mut center = None;
        let mut polygon = None;
        for (k, v) in g.params.iter() {
            match k.as_str() {
                "NAME" => {}
                "CENTER" => center = Some(v.clone()),
                "POLYGON" => polygon = Some(v.clone()),
                _ => params.push((k.clone(), Value::from(v.as_str()))),
            }
        }
        if let Some(c) = center {
            params.push(("center".into(), json_value(&format!("[{c}]"))?));
        }
        if let Some(pg) = polygon {
            params.push(("polygon".into(), json_value(&pg)?));
        }
        p.exclude.as_mut().unwrap().add(ObjDef { name, params });
    } else if g.get_raw("JSON").is_some() {
        let list: Vec<Value> = p.exclude.as_ref().unwrap().objects.iter().map(|o| o.to_value()).collect();
        let s = crate::api::to_json(&Value::from(list));
        p.respond_info(&format!("Known objects: {s}"), true);
    } else {
        let list: Vec<String> = p.exclude.as_ref().unwrap().objects.iter().map(|o| o.name.clone()).collect();
        p.respond_info(&format!("Known objects: {}", list.join(" ")), true);
    }
    Ok(())
}

fn json_value(s: &str) -> PResult<Value> {
    serde_json::from_str::<serde_json::Value>(s)
        .map(|j| crate::api::from_serde(&j))
        .map_err(|e| {
            klog!("exclude_object: {e}");
            format!("Unable to parse '{s}'")
        })
}

/// gcode.py's record_exclude_object_info(): definitions and exclusions kept for a power-loss resume.
pub fn record_exclude_object_info(line: &str) {
    let path = format!("{USERDATA}/exclude_object_info.json");
    if !std::path::Path::new(&path).exists() {
        let _ = std::fs::write(&path, r#"{"EXCLUDE_OBJECT_DEFINE": [], "EXCLUDE_OBJECT": []}"#);
    }
    let Some(mut j) = std::fs::read_to_string(&path)
        .ok()
        .and_then(|s| serde_json::from_str::<serde_json::Value>(&s).ok())
    else {
        klog!("record_exclude_object_info error: unreadable {path}");
        return;
    };
    let key = if line.starts_with("EXCLUDE_OBJECT_DEFINE") {
        "EXCLUDE_OBJECT_DEFINE"
    } else {
        "EXCLUDE_OBJECT"
    };
    if let Some(a) = j.get_mut(key).and_then(|a| a.as_array_mut()) {
        let l = serde_json::Value::String(line.to_string());
        if !a.contains(&l) {
            a.push(l);
        }
    } else {
        klog!("record_exclude_object_info error: '{key}'");
        return;
    }
    let _ = std::fs::write(&path, crate::klippy::py_json_dumps(&j));
}
