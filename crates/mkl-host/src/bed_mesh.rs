// Mesh bed levelling: Klipper's klippy/extras/bed_mesh.py as Creality ships
// it in the K1 family's firmware 1.3.3.46.
//
// Copyright (C) 2018  Kevin O'Connor <kevin@koconnor.net>
// Copyright (C) 2018-2019 Eric Callahan <arksine.code@gmail.com>
// GPLv3. Creality's 1.3.3.46 file keeps that header and adds no copyright
// line of its own; its changes to upstream v0.11's bed_mesh.py, ported here:
// the JSON error text of key43, BED_MESH_SAVE and BED_MESH_RESTORE (a backup
// mesh), BED_MESH_SET_DISABLE and BED_MESH_SET_ENABLE (registered by the
// first ZMesh made, and acting on that mesh only, as in the Python), the
// webhooks endpoints get_mesh and update_mesh, and BED_MESH_PROFILE LOAD of
// an unknown profile answering instead of failing.
//
// Shape (modules.md 1.11): the state lives in `Printer::bed_mesh`; the
// functions take `&mut Printer` and borrow the state only between waits. A
// ZMesh is shared as Klippy shares the Python object (the current mesh, the
// backup, the move splitter and the SET_DISABLE command may all hold it).

use crate::api::dict;
use crate::gcode::GCmd;
use crate::klog;
use crate::printer::{PResult, Printer};
use crate::probe::ProbePointsHelper;
use crate::toolhead::pos_mm;
use mkl_config::{Config, Typed};
use mkl_jinja::pyfmt::{float_repr, parse_py_float, parse_py_int};
use mkl_jinja::Value;
use mkl_motion::trapq::{mm64_to_pos, Pos};
use std::cell::RefCell;
use std::rc::Rc;

pub const PROFILE_VERSION: i64 = 1;
/// PROFILE_OPTIONS, in Klippy's order: the option and its type (f, i, s).
const PROFILE_OPTIONS: [(&str, char); 10] = [
    ("min_x", 'f'),
    ("max_x", 'f'),
    ("min_y", 'f'),
    ("max_y", 'f'),
    ("x_count", 'i'),
    ("y_count", 'i'),
    ("mesh_x_pps", 'i'),
    ("mesh_y_pps", 'i'),
    ("algo", 's'),
    ("tension", 'f'),
];
const FADE_DISABLE: f64 = 0x7FFF_FFFF as f64;
const ALGOS: [&str; 2] = ["lagrange", "bicubic"];

// ---- Python's helpers

/// Python's max(a, b): a unless b is greater.
fn pymax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// Python's min(a, b): a unless b is smaller.
fn pymin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// PEP 485 isclose()
fn isclose(a: f64, b: f64, rel_tol: f64, abs_tol: f64) -> bool {
    (a - b).abs() <= pymax(rel_tol * pymax(a.abs(), b.abs()), abs_tol)
}

/// within(): true if a coordinate is within the region min_c..max_c.
fn within(coord: [f64; 2], min_c: [f64; 2], max_c: [f64; 2], tol: f64) -> bool {
    (max_c[0] + tol) >= coord[0] && coord[0] >= (min_c[0] - tol) && (max_c[1] + tol) >= coord[1] && coord[1] >= (min_c[1] - tol)
}

/// constrain() for floats
fn constrain(val: f64, min_val: f64, max_val: f64) -> f64 {
    pymin(max_val, pymax(min_val, val))
}

fn constrain_i(val: i64, min_val: i64, max_val: i64) -> i64 {
    val.max(min_val).min(max_val)
}

/// lerp(): linear interpolation between two values
fn lerp(t: f64, v0: f64, v1: f64) -> f64 {
    (1. - t) * v0 + t * v1
}

/// Python's round(x, n) for a float: the exact value rounded, halves to even.
pub fn py_round(x: f64, n: usize) -> f64 {
    if !x.is_finite() {
        return x;
    }
    format!("{x:.n$}").parse().unwrap_or(x)
}

/// Python's "%d" of a float: truncated.
fn pct_d(x: f64) -> i64 {
    x.trunc() as i64
}

/// A list's item by Python index (negative counts from the end).
fn pyget<T>(v: &[T], i: i64) -> Option<&T> {
    let i = if i < 0 { i + v.len() as i64 } else { i };
    if i < 0 {
        None
    } else {
        v.get(i as usize)
    }
}

/// v[a:b] (non-negative bounds), clamped as Python clamps a slice.
fn pyslice<T: Clone>(v: &[T], a: usize, b: Option<usize>) -> Vec<T> {
    let b = b.unwrap_or(v.len()).min(v.len());
    let a = a.min(b);
    v[a..b].to_vec()
}

fn index_err() -> String {
    "list index out of range".to_string()
}

fn matrix_value(m: &[Vec<f64>], tuples: bool) -> Value {
    let rows: Vec<Value> = m
        .iter()
        .map(|r| {
            let items: Vec<Value> = r.iter().map(|x| Value::Float(*x)).collect();
            if tuples {
                Value::Tuple(Rc::new(items))
            } else {
                Value::from(items)
            }
        })
        .collect();
    if tuples {
        Value::Tuple(Rc::new(rows))
    } else {
        Value::from(rows)
    }
}

fn pair_tuple(a: f64, b: f64) -> Value {
    Value::Tuple(Rc::new(vec![Value::Float(a), Value::Float(b)]))
}

/// Python's str() of a list of lists of floats.
fn matrix_repr(m: &[Vec<f64>]) -> String {
    matrix_value(m, false).repr()
}

/// json.dumps() with Python's default separators (", " and ": ").
fn json_dumps(v: &Value, out: &mut String) {
    match v {
        Value::List(l) | Value::Tuple(l) => {
            out.push('[');
            for (i, x) in l.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                json_dumps(x, out);
            }
            out.push(']');
        }
        Value::Dict(d) => {
            out.push('{');
            for (i, (k, x)) in d.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                json_dumps(k, out);
                out.push_str(": ");
                json_dumps(x, out);
            }
            out.push('}');
        }
        Value::Float(f) if f.is_nan() => out.push_str("NaN"),
        Value::Float(f) if f.is_infinite() => out.push_str(if *f > 0. { "Infinity" } else { "-Infinity" }),
        _ => crate::api::write_json(v, out),
    }
}

// ---- configfile's getters as bed_mesh and ProbePointsHelper use them

fn opt_parse_err(sec: &str, key: &str) -> String {
    format!("Unable to parse option '{key}' in section '{sec}'")
}

fn opt_limit(sec: &str, key: &str, v: f64, minval: Option<f64>, maxval: Option<f64>, above: Option<f64>) -> PResult<()> {
    if let Some(m) = minval {
        if v < m {
            return Err(format!(
                "Option '{key}' in section '{sec}' must have minimum of {}",
                float_repr(m)
            ));
        }
    }
    if let Some(m) = maxval {
        if v > m {
            return Err(format!(
                "Option '{key}' in section '{sec}' must have maximum of {}",
                float_repr(m)
            ));
        }
    }
    if let Some(m) = above {
        if v <= m {
            return Err(format!("Option '{key}' in section '{sec}' must be above {}", float_repr(m)));
        }
    }
    Ok(())
}

/// config.getfloat() with Klippy's limits (checked when the option is given).
pub fn cfg_float(
    cfg: &Config,
    sec: &str,
    key: &str,
    default: Option<f64>,
    minval: Option<f64>,
    maxval: Option<f64>,
    above: Option<f64>,
) -> PResult<f64> {
    let present = cfg.get(sec, key).is_some();
    let v = cfg.get_f64(sec, key, default)?;
    if present {
        opt_limit(sec, key, v, minval, maxval, above)?;
    }
    Ok(v)
}

/// config.getfloat(key, None, above=...)
fn cfg_opt_float(cfg: &Config, sec: &str, key: &str, above: Option<f64>) -> PResult<Option<f64>> {
    let v = cfg.get_opt_f64(sec, key)?;
    if let Some(v) = v {
        cfg.record(sec, key, Typed::Float(v));
        opt_limit(sec, key, v, None, None, above)?;
    }
    Ok(v)
}

/// config.getint(key, None)
fn cfg_opt_int(cfg: &Config, sec: &str, key: &str) -> PResult<Option<i64>> {
    match cfg.get(sec, key) {
        None => Ok(None),
        Some(s) => {
            let v = parse_py_int(s).ok_or_else(|| opt_parse_err(sec, key))?;
            cfg.record(sec, key, Typed::Int(v));
            Ok(Some(v))
        }
    }
}

/// config.getint(key, default, minval=...)
fn cfg_int(cfg: &Config, sec: &str, key: &str, default: Option<i64>, minval: Option<i64>) -> PResult<i64> {
    let present = cfg.get(sec, key).is_some();
    let v = match cfg_opt_int(cfg, sec, key)? {
        Some(v) => v,
        None => default.ok_or_else(|| format!("Option '{key}' in section '{sec}' must be specified"))?,
    };
    if present {
        if let Some(m) = minval {
            if v < m {
                return Err(format!("Option '{key}' in section '{sec}' must have minimum of {m}"));
            }
        }
    } else if cfg.has_section(sec) {
        cfg.record(sec, key, Typed::Int(v));
    }
    Ok(v)
}

/// One level of getlists()'s parser: split, strip, parse; an empty value is an empty list.
fn split_list<T>(v: &str, parse: fn(&str) -> Option<T>) -> Option<Vec<T>> {
    if v.trim().is_empty() {
        return Some(Vec::new());
    }
    v.split(',').map(|p| parse(p.trim())).collect()
}

fn check_count(sec: &str, key: &str, n: usize, count: Option<usize>) -> PResult<()> {
    match count {
        Some(c) if n != c => Err(format!("Option '{key}' in section '{sec}' must have {c} elements")),
        _ => Ok(()),
    }
}

/// config.getfloatlist(key, None, count=...)
pub fn cfg_floatlist(cfg: &Config, sec: &str, key: &str, count: Option<usize>) -> PResult<Option<Vec<f64>>> {
    let Some(raw) = cfg.get(sec, key) else { return Ok(None) };
    let v = split_list(raw, parse_py_float).ok_or_else(|| opt_parse_err(sec, key))?;
    check_count(sec, key, v.len(), count)?;
    Ok(Some(v))
}

/// config.getintlist(key, None)
fn cfg_intlist(cfg: &Config, sec: &str, key: &str) -> PResult<Option<Vec<i64>>> {
    let Some(raw) = cfg.get(sec, key) else { return Ok(None) };
    Ok(Some(split_list(raw, parse_py_int).ok_or_else(|| opt_parse_err(sec, key))?))
}

/// config.getlists(key, seps=(',', '\n'), parser=float, count=...): rows by line, items by comma.
pub fn cfg_lists_f64(cfg: &Config, sec: &str, key: &str, count: Option<usize>) -> PResult<Option<Vec<Vec<f64>>>> {
    let Some(raw) = cfg.get(sec, key) else { return Ok(None) };
    if raw.trim().is_empty() {
        return Ok(Some(Vec::new()));
    }
    let mut out = Vec::new();
    for part in raw.split('\n').map(|p| p.trim()).filter(|p| !p.is_empty()) {
        let row = split_list(part, parse_py_float).ok_or_else(|| opt_parse_err(sec, key))?;
        check_count(sec, key, row.len(), count)?;
        out.push(row);
    }
    Ok(Some(out))
}

/// parse_config_pair()
fn parse_config_pair(
    cfg: &Config,
    sec: &str,
    option: &str,
    default: i64,
    minval: Option<i64>,
    maxval: Option<i64>,
) -> PResult<(i64, i64)> {
    let pair = cfg_intlist(cfg, sec, option)?.unwrap_or_else(|| vec![default, default]);
    let pair = match pair.len() {
        2 => (pair[0], pair[1]),
        1 => (pair[0], pair[0]),
        _ => {
            return Err(format!(
                "bed_mesh: malformed '{option}' value: {}",
                cfg.get(sec, option).unwrap_or("")
            ));
        }
    };
    if let Some(m) = minval {
        if pair.0 < m || pair.1 < m {
            return Err(format!("Option '{option}' in section bed_mesh must have a minimum of {m}"));
        }
    }
    if let Some(m) = maxval {
        if pair.0 > m || pair.1 > m {
            return Err(format!("Option '{option}' in section bed_mesh must have a maximum of {m}"));
        }
    }
    Ok(pair)
}

/// parse_gcmd_pair()
fn parse_gcmd_pair(p: &Printer, g: &GCmd, name: &str, minval: Option<i64>) -> PResult<(i64, i64)> {
    let bad = || format!("Unable to parse parameter '{name}'");
    let raw = g.get(p, name, None).map_err(|_| bad())?;
    let pair: Vec<i64> = raw
        .split(',')
        .map(|v| parse_py_int(v.trim()))
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)?;
    let pair = match pair.len() {
        2 => (pair[0], pair[1]),
        1 => (pair[0], pair[0]),
        _ => return Err(bad()),
    };
    if let Some(m) = minval {
        if pair.0 < m || pair.1 < m {
            return Err(format!("Parameter '{name}' must have a minimum of {m}"));
        }
    }
    Ok(pair)
}

/// parse_gcmd_coord()
fn parse_gcmd_coord(p: &Printer, g: &GCmd, name: &str) -> PResult<[f64; 2]> {
    let bad = || format!("Unable to parse parameter '{name}'");
    let raw = g.get(p, name, None).map_err(|_| bad())?;
    let v: Vec<f64> = raw
        .split(',')
        .map(|v| parse_py_float(v.trim()))
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)?;
    if v.len() != 2 {
        return Err(bad());
    }
    Ok([v[0], v[1]])
}

// ---- mesh parameters: an ordered dict of ints, floats and strings

#[derive(Clone, Debug, PartialEq)]
pub enum PVal {
    Int(i64),
    Float(f64),
    Str(String),
}

impl PVal {
    /// Python's str(), as configfile.set() writes it.
    pub fn py_str(&self) -> String {
        match self {
            PVal::Int(i) => i.to_string(),
            PVal::Float(f) => float_repr(*f),
            PVal::Str(s) => s.clone(),
        }
    }

    fn value(&self) -> Value {
        match self {
            PVal::Int(i) => Value::Int(*i),
            PVal::Float(f) => Value::Float(*f),
            PVal::Str(s) => Value::from(s.as_str()),
        }
    }
}

pub type MeshParams = Vec<(String, PVal)>;

fn param<'a>(p: &'a MeshParams, key: &str) -> PResult<&'a PVal> {
    p.iter()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v)
        .ok_or_else(|| format!("'{key}'"))
}

fn param_f64(p: &MeshParams, key: &str) -> PResult<f64> {
    match param(p, key)? {
        PVal::Int(i) => Ok(*i as f64),
        PVal::Float(f) => Ok(*f),
        PVal::Str(_) => Err(format!("bed_mesh: mesh parameter '{key}' is not a number")),
    }
}

fn param_i64(p: &MeshParams, key: &str) -> PResult<i64> {
    match param(p, key)? {
        PVal::Int(i) => Ok(*i),
        _ => Err(format!("bed_mesh: mesh parameter '{key}' is not an integer")),
    }
}

/// params[key] = v (a key already there keeps its place).
fn param_set(p: &mut MeshParams, key: &str, v: PVal) {
    match p.iter_mut().find(|(k, _)| k == key) {
        Some(slot) => slot.1 = v,
        None => p.push((key.to_string(), v)),
    }
}

fn params_value(p: &MeshParams) -> Value {
    Value::Dict(Rc::new(p.iter().map(|(k, v)| (Value::from(k.as_str()), v.value())).collect()))
}

// ---- ZMesh

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Algo {
    Lagrange,
    Bicubic,
    Direct,
}

pub type MeshRef = Rc<RefCell<ZMesh>>;

pub struct ZMesh {
    pub isenable: bool,
    pub probed_matrix: Option<Vec<Vec<f64>>>,
    pub mesh_matrix: Option<Vec<Vec<f64>>>,
    pub mesh_params: MeshParams,
    pub avg_z: f64,
    pub mesh_offsets: [f64; 2],
    mesh_x_min: f64,
    /// kept as the Python keeps it (only its debug log reads it)
    #[allow(dead_code)]
    mesh_x_max: f64,
    mesh_y_min: f64,
    #[allow(dead_code)]
    mesh_y_max: f64,
    sample: Option<Algo>,
    pub mesh_x_count: i64,
    pub mesh_y_count: i64,
    x_mult: i64,
    y_mult: i64,
    mesh_x_dist: f64,
    mesh_y_dist: f64,
}

/// Row `r`, item `i` of a matrix by Python index.
fn mat(m: &[Vec<f64>], r: i64, i: i64) -> PResult<f64> {
    pyget(m, r).and_then(|row| pyget(row, i)).copied().ok_or_else(index_err)
}

impl ZMesh {
    /// ZMesh(params): the BED_MESH_SET_DISABLE/ENABLE registration is Printer::zmesh_new's.
    pub fn new(params: MeshParams) -> PResult<ZMesh> {
        let mesh_x_min = param_f64(&params, "min_x")?;
        let mesh_x_max = param_f64(&params, "max_x")?;
        let mesh_y_min = param_f64(&params, "min_y")?;
        let mesh_y_max = param_f64(&params, "max_y")?;
        let sample = match param(&params, "algo")? {
            PVal::Str(s) if s == "lagrange" => Some(Algo::Lagrange),
            PVal::Str(s) if s == "bicubic" => Some(Algo::Bicubic),
            PVal::Str(s) if s == "direct" => Some(Algo::Direct),
            _ => None,
        };
        let mesh_x_pps = param_i64(&params, "mesh_x_pps")?;
        let mesh_y_pps = param_i64(&params, "mesh_y_pps")?;
        let px_cnt = param_i64(&params, "x_count")?;
        let py_cnt = param_i64(&params, "y_count")?;
        let mesh_x_count = (px_cnt - 1) * mesh_x_pps + px_cnt;
        let mesh_y_count = (py_cnt - 1) * mesh_y_pps + py_cnt;
        if mesh_x_count == 1 || mesh_y_count == 1 {
            return Err("float division by zero".into());
        }
        Ok(ZMesh {
            isenable: true,
            probed_matrix: None,
            mesh_matrix: None,
            mesh_params: params,
            avg_z: 0.,
            mesh_offsets: [0., 0.],
            mesh_x_min,
            mesh_x_max,
            mesh_y_min,
            mesh_y_max,
            sample,
            mesh_x_count,
            mesh_y_count,
            x_mult: mesh_x_pps + 1,
            y_mult: mesh_y_pps + 1,
            mesh_x_dist: (mesh_x_max - mesh_x_min) / (mesh_x_count - 1) as f64,
            mesh_y_dist: (mesh_y_max - mesh_y_min) / (mesh_y_count - 1) as f64,
        })
    }

    fn rounded(m: &Option<Vec<Vec<f64>>>) -> Vec<Vec<f64>> {
        match m {
            Some(m) => m.iter().map(|l| l.iter().map(|z| py_round(*z, 6)).collect()).collect(),
            None => vec![vec![]],
        }
    }

    pub fn get_mesh_matrix(&self) -> Vec<Vec<f64>> {
        Self::rounded(&self.mesh_matrix)
    }

    pub fn get_probed_matrix(&self) -> Vec<Vec<f64>> {
        Self::rounded(&self.probed_matrix)
    }

    pub fn update_mesh_probed_matrix(&mut self, probed_matrix: Vec<Vec<f64>>) {
        if self.probed_matrix.is_some() {
            self.probed_matrix = Some(probed_matrix);
        }
    }

    /// print_probed_matrix(): the text handed to print_func.
    pub fn probed_matrix_text(&self) -> String {
        match &self.probed_matrix {
            Some(m) => {
                let mut msg = String::from("Mesh Leveling Probed Z positions:\n");
                for line in m {
                    for x in line {
                        msg.push_str(&format!(" {x:.6}"));
                    }
                    msg.push('\n');
                }
                msg
            }
            None => "bed_mesh: bed has not been probed".into(),
        }
    }

    /// print_mesh(): the text handed to print_func.
    pub fn mesh_text(&self, move_z: Option<f64>) -> PResult<String> {
        let matrix = self.get_mesh_matrix();
        let mut msg = format!("Mesh X,Y: {},{}\n", self.mesh_x_count, self.mesh_y_count);
        if let Some(z) = move_z {
            msg.push_str(&format!("Search Height: {}\n", pct_d(z)));
        }
        msg.push_str(&format!(
            "Mesh Offsets: X={:.4}, Y={:.4}\n",
            self.mesh_offsets[0], self.mesh_offsets[1]
        ));
        msg.push_str(&format!("Mesh Average: {:.2}\n", self.avg_z));
        let rng = self.get_z_range();
        msg.push_str(&format!("Mesh Range: min={:.4} max={:.4}\n", rng.0, rng.1));
        let algo = param(&self.mesh_params, "algo").map(|a| a.py_str()).unwrap_or_default();
        msg.push_str(&format!("Interpolation Algorithm: {algo}\n"));
        msg.push_str("Measured points:\n");
        for y_line in (0..self.mesh_y_count).rev() {
            for z in pyget(&matrix, y_line).ok_or_else(index_err)? {
                msg.push_str(&format!("  {z:.6}"));
            }
            msg.push('\n');
        }
        Ok(msg)
    }

    pub fn build_mesh(&mut self, z_matrix: Vec<Vec<f64>>) -> PResult<()> {
        self.probed_matrix = Some(z_matrix.clone());
        match self.sample {
            Some(Algo::Direct) => self.mesh_matrix = Some(z_matrix),
            Some(Algo::Lagrange) => self.sample_lagrange(&z_matrix)?,
            Some(Algo::Bicubic) => self.sample_bicubic(&z_matrix)?,
            None => return Err("'NoneType' object is not callable".into()),
        }
        let mm = self.mesh_matrix.as_ref().unwrap();
        let total = mm.iter().map(|x| x.iter().fold(0., |a, b| a + b)).fold(0., |a, b| a + b);
        let n: usize = mm.iter().map(|x| x.len()).sum();
        if n == 0 {
            return Err("float division by zero".into());
        }
        // Round average to the nearest 100th.  This should produce an offset that is divisible
        // by common z step distances
        self.avg_z = py_round(total / n as f64, 2);
        Ok(())
    }

    pub fn set_mesh_offsets(&mut self, offsets: [Option<f64>; 2]) {
        for (i, o) in offsets.iter().enumerate() {
            if let Some(o) = o {
                self.mesh_offsets[i] = *o;
            }
        }
    }

    fn get_x_coordinate(&self, index: i64) -> f64 {
        self.mesh_x_min + self.mesh_x_dist * index as f64
    }

    fn get_y_coordinate(&self, index: i64) -> f64 {
        self.mesh_y_min + self.mesh_y_dist * index as f64
    }

    pub fn calc_z(&self, x: f64, y: f64) -> f64 {
        if self.isenable {
            if let Some(tbl) = &self.mesh_matrix {
                let (tx, xidx) = self.get_linear_index(x + self.mesh_offsets[0], 0);
                let (ty, yidx) = self.get_linear_index(y + self.mesh_offsets[1], 1);
                let at = |r: i64, i: i64| mat(tbl, r, i).unwrap_or(0.);
                let z0 = lerp(tx, at(yidx, xidx), at(yidx, xidx + 1));
                let z1 = lerp(tx, at(yidx + 1, xidx), at(yidx + 1, xidx + 1));
                return lerp(ty, z0, z1);
            }
            // No mesh table generated, no z-adjustment
        }
        0.
    }

    pub fn get_z_range(&self) -> (f64, f64) {
        match &self.mesh_matrix {
            Some(m) => {
                let mins: Vec<f64> = m
                    .iter()
                    .map(|x| x.iter().copied().reduce(pymin).unwrap_or(f64::NAN))
                    .collect();
                let maxs: Vec<f64> = m
                    .iter()
                    .map(|x| x.iter().copied().reduce(pymax).unwrap_or(f64::NAN))
                    .collect();
                (
                    mins.into_iter().reduce(pymin).unwrap_or(0.),
                    maxs.into_iter().reduce(pymax).unwrap_or(0.),
                )
            }
            None => (0., 0.),
        }
    }

    fn get_linear_index(&self, coord: f64, axis: usize) -> (f64, i64) {
        let (mesh_min, mesh_cnt, mesh_dist) = if axis == 0 {
            (self.mesh_x_min, self.mesh_x_count, self.mesh_x_dist)
        } else {
            (self.mesh_y_min, self.mesh_y_count, self.mesh_y_dist)
        };
        let idx = ((coord - mesh_min) / mesh_dist).floor() as i64;
        let idx = constrain_i(idx, 0, mesh_cnt - 2);
        let c = if axis == 0 {
            self.get_x_coordinate(idx)
        } else {
            self.get_y_coordinate(idx)
        };
        let t = (coord - c) / mesh_dist;
        (constrain(t, 0., 1.), idx)
    }

    /// The matrix with the probed values at their places and 0. between them.
    fn seed_matrix(&self, z_matrix: &[Vec<f64>]) -> PResult<Vec<Vec<f64>>> {
        let mut m = Vec::with_capacity(self.mesh_y_count as usize);
        for j in 0..self.mesh_y_count {
            let mut row = Vec::with_capacity(self.mesh_x_count as usize);
            for i in 0..self.mesh_x_count {
                if i % self.x_mult != 0 || j % self.y_mult != 0 {
                    row.push(0.);
                } else {
                    row.push(mat(z_matrix, j / self.y_mult, i / self.x_mult)?);
                }
            }
            m.push(row);
        }
        Ok(m)
    }

    fn sample_lagrange(&mut self, z_matrix: &[Vec<f64>]) -> PResult<()> {
        let (x_mult, y_mult) = (self.x_mult, self.y_mult);
        let mut m = self.seed_matrix(z_matrix)?;
        let (xpts, ypts) = self.get_lagrange_coords()?;
        // Interpolate X coordinates
        for i in 0..self.mesh_y_count {
            // only interpolate X-rows that have probed coordinates
            if i % y_mult != 0 {
                continue;
            }
            for j in 0..self.mesh_x_count {
                if j % x_mult == 0 {
                    continue;
                }
                let x = self.get_x_coordinate(j);
                m[i as usize][j as usize] = self.calc_lagrange(&m, &xpts, x, i, 0)?;
            }
        }
        // Interpolate Y coordinates
        for i in 0..self.mesh_x_count {
            for j in 0..self.mesh_y_count {
                if j % y_mult == 0 {
                    continue;
                }
                let y = self.get_y_coordinate(j);
                m[j as usize][i as usize] = self.calc_lagrange(&m, &ypts, y, i, 1)?;
            }
        }
        self.mesh_matrix = Some(m);
        Ok(())
    }

    fn get_lagrange_coords(&self) -> PResult<(Vec<f64>, Vec<f64>)> {
        let xpts = (0..param_i64(&self.mesh_params, "x_count")?)
            .map(|i| self.get_x_coordinate(i * self.x_mult))
            .collect();
        let ypts = (0..param_i64(&self.mesh_params, "y_count")?)
            .map(|j| self.get_y_coordinate(j * self.y_mult))
            .collect();
        Ok((xpts, ypts))
    }

    fn calc_lagrange(&self, m: &[Vec<f64>], lpts: &[f64], c: f64, vec: i64, axis: usize) -> PResult<f64> {
        let pt_cnt = lpts.len();
        let mut total = 0.;
        for i in 0..pt_cnt {
            let mut n = 1.;
            let mut d = 1.;
            for j in 0..pt_cnt {
                if j == i {
                    continue;
                }
                n *= c - lpts[j];
                d *= lpts[i] - lpts[j];
            }
            let z = if axis == 0 {
                // Calc X-Axis
                mat(m, vec, i as i64 * self.x_mult)?
            } else {
                // Calc Y-Axis
                mat(m, i as i64 * self.y_mult, vec)?
            };
            total += z * n / d;
        }
        Ok(total)
    }

    fn sample_bicubic(&mut self, z_matrix: &[Vec<f64>]) -> PResult<()> {
        // should work for any number of probe points above 3x3
        let (x_mult, y_mult) = (self.x_mult, self.y_mult);
        let c = param_f64(&self.mesh_params, "tension")?;
        let mut m = self.seed_matrix(z_matrix)?;
        // Interpolate X values
        for y in 0..self.mesh_y_count {
            if y % y_mult != 0 {
                continue;
            }
            for x in 0..self.mesh_x_count {
                if x % x_mult == 0 {
                    continue;
                }
                let pts = self.get_x_ctl_pts(&m, x, y)?;
                m[y as usize][x as usize] = cardinal_spline(pts, c);
            }
        }
        // Interpolate Y values
        for x in 0..self.mesh_x_count {
            for y in 0..self.mesh_y_count {
                if y % y_mult == 0 {
                    continue;
                }
                let pts = self.get_y_ctl_pts(&m, x, y)?;
                m[y as usize][x as usize] = cardinal_spline(pts, c);
            }
        }
        self.mesh_matrix = Some(m);
        Ok(())
    }

    /// Control points and t for an X value in the mesh
    fn get_x_ctl_pts(&self, m: &[Vec<f64>], x: i64, y: i64) -> PResult<[f64; 5]> {
        let x_mult = self.x_mult;
        let r = |i: i64| mat(m, y, i);
        let last_pt = self.mesh_x_count - 1 - x_mult;
        if x < x_mult {
            let p = r(0)?;
            Ok([p, p, r(x_mult)?, r(2 * x_mult)?, x as f64 / x_mult as f64])
        } else if x > last_pt {
            let p = r(last_pt + x_mult)?;
            Ok([r(last_pt - x_mult)?, r(last_pt)?, p, p, (x - last_pt) as f64 / x_mult as f64])
        } else {
            let mut i = x_mult;
            while i < last_pt {
                if x > i && x < i + x_mult {
                    return Ok([
                        r(i - x_mult)?,
                        r(i)?,
                        r(i + x_mult)?,
                        r(i + 2 * x_mult)?,
                        (x - i) as f64 / x_mult as f64,
                    ]);
                }
                i += x_mult;
            }
            Err("bed_mesh: Error finding x control points".into())
        }
    }

    /// Control points and t for a Y value in the mesh
    fn get_y_ctl_pts(&self, m: &[Vec<f64>], x: i64, y: i64) -> PResult<[f64; 5]> {
        let y_mult = self.y_mult;
        let c = |j: i64| mat(m, j, x);
        let last_pt = self.mesh_y_count - 1 - y_mult;
        if y < y_mult {
            let p = c(0)?;
            Ok([p, p, c(y_mult)?, c(2 * y_mult)?, y as f64 / y_mult as f64])
        } else if y > last_pt {
            let p = c(last_pt + y_mult)?;
            Ok([c(last_pt - y_mult)?, c(last_pt)?, p, p, (y - last_pt) as f64 / y_mult as f64])
        } else {
            let mut i = y_mult;
            while i < last_pt {
                if y > i && y < i + y_mult {
                    return Ok([
                        c(i - y_mult)?,
                        c(i)?,
                        c(i + y_mult)?,
                        c(i + 2 * y_mult)?,
                        (y - i) as f64 / y_mult as f64,
                    ]);
                }
                i += y_mult;
            }
            Err("bed_mesh: Error finding y control points".into())
        }
    }
}

fn cardinal_spline(p: [f64; 5], tension: f64) -> f64 {
    let t = p[4];
    let t2 = t * t;
    let t3 = t2 * t;
    let m1 = tension * (p[2] - p[0]);
    let m2 = tension * (p[3] - p[1]);
    let a = p[1] * (2. * t3 - 3. * t2 + 1.);
    let b = p[2] * (-2. * t3 + 3. * t2);
    let c = m1 * (t3 - 2. * t2 + t);
    let d = m2 * (t3 - t2);
    a + b + c + d
}

// ---- MoveSplitter

pub struct MoveSplitter {
    split_delta_z: f64,
    move_check_distance: f64,
    z_mesh: Option<MeshRef>,
    fade_offset: f64,
    prev_pos: [f64; 4],
    next_pos: [f64; 4],
    current_pos: [f64; 4],
    z_factor: f64,
    z_offset: f64,
    pub traverse_complete: bool,
    distance_checked: f64,
    total_move_length: f64,
    axis_move: [bool; 4],
}

impl MoveSplitter {
    pub fn new(split_delta_z: f64, move_check_distance: f64) -> Self {
        MoveSplitter {
            split_delta_z,
            move_check_distance,
            z_mesh: None,
            fade_offset: 0.,
            prev_pos: [0.; 4],
            next_pos: [0.; 4],
            current_pos: [0.; 4],
            z_factor: 0.,
            z_offset: 0.,
            traverse_complete: false,
            distance_checked: 0.,
            total_move_length: 0.,
            axis_move: [false; 4],
        }
    }

    pub fn initialize(&mut self, mesh: Option<MeshRef>, fade_offset: f64) {
        self.z_mesh = mesh;
        self.fade_offset = fade_offset;
    }

    pub fn build_move(&mut self, prev_pos: [f64; 4], next_pos: [f64; 4], factor: f64) {
        self.prev_pos = prev_pos;
        self.next_pos = next_pos;
        self.current_pos = prev_pos;
        self.z_factor = factor;
        self.z_offset = self.calc_z_offset(prev_pos);
        self.traverse_complete = false;
        self.distance_checked = 0.;
        let mut axes_d = [0.; 4];
        for i in 0..4 {
            axes_d[i] = self.next_pos[i] - self.prev_pos[i];
        }
        self.total_move_length = (axes_d[0] * axes_d[0] + axes_d[1] * axes_d[1] + axes_d[2] * axes_d[2]).sqrt();
        self.axis_move = axes_d.map(|d| !isclose(d, 0., 1e-09, 1e-10));
    }

    fn calc_z_offset(&self, pos: [f64; 4]) -> f64 {
        let z = self.z_mesh.as_ref().map(|m| m.borrow().calc_z(pos[0], pos[1])).unwrap_or(0.);
        let offset = self.fade_offset;
        self.z_factor * (z - offset) + offset
    }

    fn set_next_move(&mut self, distance_from_prev: f64) -> PResult<()> {
        let t = distance_from_prev / self.total_move_length;
        if t > 1. || t < 0. {
            return Err("bed_mesh: Slice distance is negative or greater than entire move length".into());
        }
        for i in 0..4 {
            if self.axis_move[i] {
                self.current_pos[i] = lerp(t, self.prev_pos[i], self.next_pos[i]);
            }
        }
        Ok(())
    }

    pub fn split(&mut self) -> PResult<Option<[f64; 4]>> {
        if self.traverse_complete {
            // Traverse complete
            return Ok(None);
        }
        if self.axis_move[0] || self.axis_move[1] {
            // X and/or Y axis move, traverse if necessary
            while self.distance_checked + self.move_check_distance < self.total_move_length {
                self.distance_checked += self.move_check_distance;
                self.set_next_move(self.distance_checked)?;
                let next_z = self.calc_z_offset(self.current_pos);
                if (next_z - self.z_offset).abs() >= self.split_delta_z {
                    self.z_offset = next_z;
                    let c = self.current_pos;
                    return Ok(Some([c[0], c[1], c[2] + self.z_offset, c[3]]));
                }
            }
        }
        // end of move reached
        self.current_pos = self.next_pos;
        self.z_offset = self.calc_z_offset(self.current_pos);
        // Its okay to add Z-Offset to the final move, since it will not be used again.
        self.current_pos[2] += self.z_offset;
        self.traverse_complete = true;
        Ok(Some(self.current_pos))
    }
}

// ---- BedMeshCalibrate

#[derive(Clone, Debug)]
pub struct MeshConfig {
    pub x_count: i64,
    pub y_count: i64,
    pub mesh_x_pps: i64,
    pub mesh_y_pps: i64,
    pub algo: String,
    pub tension: f64,
}

impl MeshConfig {
    /// dict(self.mesh_config)
    fn params(&self) -> MeshParams {
        vec![
            ("x_count".into(), PVal::Int(self.x_count)),
            ("y_count".into(), PVal::Int(self.y_count)),
            ("mesh_x_pps".into(), PVal::Int(self.mesh_x_pps)),
            ("mesh_y_pps".into(), PVal::Int(self.mesh_y_pps)),
            ("algo".into(), PVal::Str(self.algo.clone())),
            ("tension".into(), PVal::Float(self.tension)),
        ]
    }
}

#[derive(Clone, Debug)]
pub struct OrigConfig {
    radius: Option<f64>,
    origin: Option<[f64; 2]>,
    rri: Option<i64>,
    mesh_min: [f64; 2],
    mesh_max: [f64; 2],
    mesh: MeshConfig,
}

/// _generate_points()'s errors: key43 takes the profile's JSON text.
pub enum GenError {
    TooClose,
    Other(String),
}

pub struct BedMeshCalibrate {
    orig_config: OrigConfig,
    pub radius: Option<f64>,
    pub origin: Option<[f64; 2]>,
    pub mesh_min: [f64; 2],
    pub mesh_max: [f64; 2],
    pub relative_reference_index: Option<i64>,
    pub faulty_regions: Vec<([f64; 2], [f64; 2])>,
    /// an OrderedDict: index -> substituted points
    pub substituted_indices: Vec<(usize, Vec<[f64; 2]>)>,
    pub mesh_config: MeshConfig,
    pub points: Vec<[f64; 2]>,
    orig_points: Vec<[f64; 2]>,
    profile_name: Option<String>,
    pub probe_helper: ProbePointsHelper,
}

/// Python's repr() of a list of points (tuples) or of corner pairs (lists).
fn repr_points(v: &[[f64; 2]], tuples: bool) -> String {
    let items: Vec<Value> = v
        .iter()
        .map(|p| {
            let xy = vec![Value::Float(p[0]), Value::Float(p[1])];
            if tuples {
                Value::Tuple(Rc::new(xy))
            } else {
                Value::from(xy)
            }
        })
        .collect();
    Value::from(items).repr()
}

impl BedMeshCalibrate {
    fn generate_points(&mut self) -> Result<(), GenError> {
        let x_cnt = self.mesh_config.x_count;
        let y_cnt = self.mesh_config.y_count;
        let [mut min_x, mut min_y] = self.mesh_min;
        let [mut max_x, mut max_y] = self.mesh_max;
        let x_dist = (max_x - min_x) / (x_cnt - 1) as f64;
        let y_dist = (max_y - min_y) / (y_cnt - 1) as f64;
        // floor distances down to next hundredth
        let x_dist = (x_dist * 100.).floor() / 100.;
        let mut y_dist = (y_dist * 100.).floor() / 100.;
        if x_dist < 1. || y_dist < 1. {
            return Err(GenError::TooClose);
        }
        if self.radius.is_some() {
            // round bed, min/max needs to be recalculated
            y_dist = x_dist;
            let new_r = (x_cnt / 2) as f64 * x_dist;
            min_x = -new_r;
            min_y = -new_r;
            max_x = new_r;
            max_y = new_r;
        } else {
            // rectangular bed, only re-calc max_x
            max_x = min_x + x_dist * (x_cnt - 1) as f64;
        }
        let mut pos_y = min_y;
        let mut points = Vec::new();
        for i in 0..y_cnt {
            for j in 0..x_cnt {
                let pos_x = if i % 2 == 0 {
                    // move in positive directon
                    min_x + j as f64 * x_dist
                } else {
                    // move in negative direction
                    max_x - j as f64 * x_dist
                };
                match (self.radius, self.origin) {
                    (None, _) => points.push([pos_x, pos_y]),
                    (Some(r), origin) => {
                        // round bed, check distance from origin
                        let dist_from_origin = (pos_x * pos_x + pos_y * pos_y).sqrt();
                        if dist_from_origin <= r {
                            let o = origin.unwrap_or([0., 0.]);
                            points.push([o[0] + pos_x, o[1] + pos_y]);
                        }
                    }
                }
            }
            pos_y += y_dist;
        }
        self.points = points;
        if self.faulty_regions.is_empty() {
            return Ok(());
        }
        // Check to see if any points fall within faulty regions
        let mut last_y = self.points[0][1];
        let mut is_reversed = false;
        for (i, coord) in self.points.iter().enumerate() {
            if !isclose(coord[1], last_y, 1e-09, 0.) {
                is_reversed = !is_reversed;
            }
            last_y = coord[1];
            let mut adj_coords: Vec<[f64; 2]> = Vec::new();
            for (min_c, max_c) in &self.faulty_regions {
                if within(*coord, *min_c, *max_c, 0.00001) {
                    // Point lies within a faulty region
                    adj_coords = vec![
                        [min_c[0], coord[1]],
                        [coord[0], min_c[1]],
                        [coord[0], max_c[1]],
                        [max_c[0], coord[1]],
                    ];
                    if is_reversed {
                        // Swap first and last points for zig-zag pattern
                        adj_coords.swap(0, 3);
                    }
                    break;
                }
            }
            if adj_coords.is_empty() {
                // coord is not located within a faulty region
                continue;
            }
            let mut valid_coords = Vec::new();
            for ac in adj_coords {
                // make sure that coordinates are within the mesh boundary
                match self.radius {
                    None => {
                        if within(ac, [min_x, min_y], [max_x, max_y], 0.000001) {
                            valid_coords.push(ac);
                        }
                    }
                    Some(r) => {
                        if (ac[0] * ac[0] + ac[1] * ac[1]).sqrt() <= r {
                            valid_coords.push(ac);
                        }
                    }
                }
            }
            if valid_coords.is_empty() {
                return Err(GenError::Other(format!(
                    "bed_mesh: Unable to generate coordinates for faulty region at index: {i}"
                )));
            }
            match self.substituted_indices.iter_mut().find(|(k, _)| *k == i) {
                Some(slot) => slot.1 = valid_coords,
                None => self.substituted_indices.push((i, valid_coords)),
            }
        }
        Ok(())
    }

    /// print_generated_points(): the lines handed to print_func, up to an error if one comes.
    fn generated_points(&self, offsets: (f64, f64), out: &mut Vec<String>) -> PResult<()> {
        let (x_offset, y_offset) = offsets;
        out.push("bed_mesh: generated points\nIndex |  Tool Adjusted  |   Probe".into());
        for (i, [x, y]) in self.points.iter().enumerate() {
            let adj_pt = format!("({:.1}, {:.1})", x - x_offset, y - y_offset);
            let mesh_pt = format!("({x:.1}, {y:.1})");
            out.push(format!("  {i:<4}| {adj_pt:<16}| {mesh_pt}"));
        }
        if let Some(rri) = self.relative_reference_index {
            let pt = pyget(&self.points, rri).ok_or_else(index_err)?;
            out.push(format!(
                "bed_mesh: relative_reference_index {rri} is ({:.2}, {:.2})",
                pt[0], pt[1]
            ));
        }
        if !self.substituted_indices.is_empty() {
            out.push("bed_mesh: faulty region points".into());
            for (i, v) in &self.substituted_indices {
                let pt = self.points.get(*i).ok_or_else(index_err)?;
                out.push(format!(
                    "{i} ({:.2}, {:.2}), substituted points: {}",
                    pt[0],
                    pt[1],
                    repr_points(v, true)
                ));
            }
        }
        Ok(())
    }

    /// _verify_algorithm(): the same texts for config.error and gcmd.error.
    fn verify_algorithm(&mut self) -> PResult<()> {
        let mc = &mut self.mesh_config;
        let (x_pps, y_pps) = (mc.mesh_x_pps, mc.mesh_y_pps);
        if !ALGOS.contains(&mc.algo.as_str()) {
            return Err(format!("bed_mesh: Unknown algorithm <{}>", mc.algo));
        }
        // Check the algorithm against the current configuration
        let max_probe_cnt = mc.x_count.max(mc.y_count);
        let min_probe_cnt = mc.x_count.min(mc.y_count);
        if x_pps.max(y_pps) == 0 {
            // Interpolation disabled
            mc.algo = "direct".into();
        } else if mc.algo == "lagrange" && max_probe_cnt > 6 {
            // Lagrange interpolation tends to oscillate when using more than 6 samples
            return Err(format!(
                "bed_mesh: cannot exceed a probe_count of 6 when using lagrange interpolation. Configured Probe Count: {}, {}",
                mc.x_count, mc.y_count
            ));
        } else if mc.algo == "bicubic" && min_probe_cnt < 4 {
            if max_probe_cnt > 6 {
                return Err(format!(
                    "bed_mesh: invalid probe_count option when using bicubic interpolation.  Combination of 3 points on one axis with more than 6 on another is not permitted. Configured Probe Count: {}, {}",
                    mc.x_count, mc.y_count
                ));
            }
            klog!(
                "bed_mesh: bicubic interpolation with a probe_count of less than 4 points detected.  Forcing lagrange interpolation. Configured Probe Count: {}, {}",
                mc.x_count,
                mc.y_count
            );
            mc.algo = "lagrange".into();
        }
        Ok(())
    }

    /// _get_adjusted_points()
    fn adjusted_points(&self) -> Vec<[f64; 2]> {
        if self.substituted_indices.is_empty() {
            return self.points.clone();
        }
        let mut adj_pts = Vec::new();
        let mut last_index = 0;
        for (i, pts) in &self.substituted_indices {
            adj_pts.extend(pyslice(&self.points, last_index, Some(*i)));
            adj_pts.extend(pts.iter().copied());
            // Add one to the last index to skip the point we are replacing
            last_index = i + 1;
        }
        adj_pts.extend(pyslice(&self.points, last_index, None));
        adj_pts
    }

    /// _dump_points(): logged when the probed points do not match the generated ones.
    fn dump_points(&self, probed_pts: &[[f64; 3]], corrected_pts: &[[f64; 3]], offsets: [f64; 3]) {
        let max_len = self.points.len().max(probed_pts.len()).max(corrected_pts.len());
        klog!(
            "bed_mesh: calibration point dump\nIndex | {:<17}| {:<25}| Corrected Point",
            "Generated Point",
            "Probed Point"
        );
        for i in 0..max_len {
            let gen_pt = self
                .points
                .get(i)
                .map(|p| format!("({:.2}, {:.2})", p[0] - offsets[0], p[1] - offsets[1]))
                .unwrap_or_default();
            let probed_pt = probed_pts
                .get(i)
                .map(|p| format!("({:.2}, {:.2}, {:.4})", p[0], p[1], p[2]))
                .unwrap_or_default();
            let corr_pt = corrected_pts
                .get(i)
                .map(|p| format!("({:.2}, {:.2}, {:.4})", p[0], p[1], p[2]))
                .unwrap_or_default();
            klog!("  {i:<4}| {gen_pt:<17}| {probed_pt:<25}| {corr_pt}");
        }
    }
}

// ---- ProfileManager

#[derive(Clone, Debug)]
pub struct Profile {
    pub points: Vec<Vec<f64>>,
    /// loaded from the config (getlists' tuples), not saved this session (lists)
    pub points_tuple: bool,
    pub mesh_params: MeshParams,
}

pub struct ProfileManager {
    pub name: String,
    /// in insertion order, as the Python dict keeps them
    pub profiles: Vec<(String, Profile)>,
    pub current_profile: String,
    pub incompatible_profiles: Vec<String>,
}

impl ProfileManager {
    fn get(&self, name: &str) -> Option<&Profile> {
        self.profiles.iter().find(|(n, _)| n == name).map(|(_, p)| p)
    }

    fn profiles_value(&self) -> Value {
        Value::Dict(Rc::new(
            self.profiles
                .iter()
                .map(|(n, p)| {
                    (
                        Value::from(n.as_str()),
                        dict(vec![
                            ("points", matrix_value(&p.points, p.points_tuple)),
                            ("mesh_params", params_value(&p.mesh_params)),
                        ]),
                    )
                })
                .collect(),
        ))
    }
}

/// The "points" text save_profile() writes: each row on its own line.
pub fn profile_points_text(probed_matrix: &[Vec<f64>]) -> String {
    let mut z_values = String::new();
    for line in probed_matrix {
        z_values.push_str("\n  ");
        for p in line {
            z_values.push_str(&format!("{p:.6}, "));
        }
        z_values.truncate(z_values.len().saturating_sub(2));
    }
    z_values
}

// ---- BedMesh

pub struct BedMesh {
    pub last_position: [f64; 4],
    pub bmc: BedMeshCalibrate,
    pub z_mesh: Option<MeshRef>,
    pub z_mesh_bak: Option<MeshRef>,
    pub horizontal_move_z: f64,
    pub fade_start: f64,
    pub fade_end: f64,
    pub fade_dist: f64,
    pub log_fade_complete: bool,
    pub base_fade_target: Option<f64>,
    pub fade_target: f64,
    pub splitter: MoveSplitter,
    pub pmgr: ProfileManager,
    /// get_status()'s dict, rebuilt by update_status() only (as in the Python)
    pub status: Value,
    /// The ZMesh that BED_MESH_SET_DISABLE / _ENABLE were registered with (the first one made).
    pub disable_target: Option<MeshRef>,
    pub enable_target: Option<MeshRef>,
}

impl BedMesh {
    fn get_z_factor(&self, z_pos: f64) -> f64 {
        if z_pos >= self.fade_end {
            0.
        } else if z_pos >= self.fade_start {
            (self.fade_end - z_pos) / self.fade_dist
        } else {
            1.
        }
    }
}

fn bmc_helper(p: &mut Printer) -> &mut ProbePointsHelper {
    &mut p.bed_mesh.as_mut().expect("bed_mesh").bmc.probe_helper
}

impl Printer {
    fn bm(&self) -> &BedMesh {
        self.bed_mesh.as_ref().expect("bed_mesh")
    }

    fn bm_mut(&mut self) -> &mut BedMesh {
        self.bed_mesh.as_mut().expect("bed_mesh")
    }

    /// bed_mesh.BedMesh(config): [bed_mesh] and its [bed_mesh NAME] profiles.
    pub fn load_bed_mesh(&mut self, sec: &str) -> PResult<()> {
        let cfg = &self.cfg;
        // BedMeshCalibrate
        let relative_reference_index = cfg_opt_int(cfg, sec, "relative_reference_index")?;
        // _init_mesh_config()
        let mut radius = cfg_opt_float(cfg, sec, "mesh_radius", Some(0.))?;
        let mut origin = None;
        let (x_cnt, y_cnt, min_x, min_y, max_x, max_y);
        if let Some(r) = radius {
            let o = cfg_floatlist(cfg, sec, "mesh_origin", Some(2))?.unwrap_or_else(|| vec![0., 0.]);
            origin = Some([o[0], o[1]]);
            let cnt = cfg_int(cfg, sec, "round_probe_count", Some(5), Some(3))?;
            // round beds must have an odd number of points along each axis
            if cnt & 1 == 0 {
                return Err("bed_mesh: probe_count must be odd for round beds".into());
            }
            // radius may have precision to .1mm
            let r = (r * 10.).floor() / 10.;
            radius = Some(r);
            (x_cnt, y_cnt) = (cnt, cnt);
            (min_x, min_y, max_x, max_y) = (-r, -r, r, r);
        } else {
            // rectangular
            (x_cnt, y_cnt) = parse_config_pair(cfg, sec, "probe_count", 3, Some(3), None)?;
            let req = |k: &str| -> PResult<Vec<f64>> {
                cfg_floatlist(cfg, sec, k, Some(2))?.ok_or_else(|| format!("Option '{k}' in section '{sec}' must be specified"))
            };
            let mn = req("mesh_min")?;
            let mx = req("mesh_max")?;
            (min_x, min_y, max_x, max_y) = (mn[0], mn[1], mx[0], mx[1]);
            if max_x <= min_x || max_y <= min_y {
                return Err("bed_mesh: invalid min/max points".into());
            }
        }
        let pps = parse_config_pair(cfg, sec, "mesh_pps", 2, Some(0), None)?;
        let algo = match cfg.get(sec, "algorithm") {
            Some(a) => a.trim().to_lowercase(),
            None => {
                cfg.record(sec, "algorithm", Typed::Str("lagrange".into()));
                "lagrange".into()
            }
        };
        let tension = cfg_float(cfg, sec, "bicubic_tension", Some(0.2), Some(0.), Some(2.), None)?;
        let mut faulty_regions: Vec<([f64; 2], [f64; 2])> = Vec::new();
        for i in 1..100 {
            let Some(start) = cfg_floatlist(cfg, sec, &format!("faulty_region_{i}_min"), Some(2))? else {
                break;
            };
            let k = format!("faulty_region_{i}_max");
            let end = cfg_floatlist(cfg, sec, &k, Some(2))?
                .ok_or_else(|| format!("Option '{k}' in section '{sec}' must be specified"))?;
            // Validate the corners.  If necessary reorganize them.
            // c1 = min point, c3 = max point
            //  c4 ---- c3
            //  |        |
            //  c1 ---- c2
            let c1 = [pymin(start[0], end[0]), pymin(start[1], end[1])];
            let c3 = [pymax(start[0], end[0]), pymax(start[1], end[1])];
            let c2 = [c1[0], c3[1]];
            let c4 = [c3[0], c1[1]];
            // Check for overlapping regions
            for (j, (prev_c1, prev_c3)) in faulty_regions.iter().enumerate() {
                let prev_c2 = [prev_c1[0], prev_c3[1]];
                let prev_c4 = [prev_c3[0], prev_c1[1]];
                // Validate that no existing corner is within the new region
                for coord in [*prev_c1, prev_c2, *prev_c3, prev_c4] {
                    if within(coord, c1, c3, 0.) {
                        return Err(format!(
                            "bed_mesh: Existing faulty_region_{} {} overlaps added faulty_region_{i} {}",
                            j + 1,
                            repr_points(&[*prev_c1, *prev_c3], false),
                            repr_points(&[c1, c3], false)
                        ));
                    }
                }
                // Validate that no new corner is within an existing region
                for coord in [c1, c2, c3, c4] {
                    if within(coord, *prev_c1, *prev_c3, 0.) {
                        return Err(format!(
                            "bed_mesh: Added faulty_region_{i} {} overlaps existing faulty_region_{} {}",
                            repr_points(&[c1, c3], false),
                            j + 1,
                            repr_points(&[*prev_c1, *prev_c3], false)
                        ));
                    }
                }
            }
            faulty_regions.push((c1, c3));
        }
        let mesh_config = MeshConfig {
            x_count: x_cnt,
            y_count: y_cnt,
            mesh_x_pps: pps.0,
            mesh_y_pps: pps.1,
            algo,
            tension,
        };
        let orig_config = OrigConfig {
            radius,
            origin,
            rri: relative_reference_index,
            mesh_min: [min_x, min_y],
            mesh_max: [max_x, max_y],
            mesh: mesh_config.clone(),
        };
        let mut bmc = BedMeshCalibrate {
            orig_config,
            radius,
            origin,
            mesh_min: [min_x, min_y],
            mesh_max: [max_x, max_y],
            relative_reference_index,
            faulty_regions,
            substituted_indices: Vec::new(),
            mesh_config,
            points: Vec::new(),
            orig_points: Vec::new(),
            profile_name: None,
            // made below, once the points are known
            probe_helper: ProbePointsHelper::placeholder(bmc_probe_finalize),
        };
        bmc.verify_algorithm()?;
        if let Err(e) = bmc.generate_points() {
            return Err(self.gen_error(e));
        }
        bmc.orig_points = bmc.points.clone();
        let handover = self.prtouch_handover();
        let cfg = &self.cfg;
        bmc.probe_helper = ProbePointsHelper::new(cfg, sec, bmc_probe_finalize, Some(bmc.adjusted_points()), handover)?;
        bmc.probe_helper.minimum_points(self, 3)?;
        bmc.probe_helper.use_xy_offsets(true);
        self.register_command(
            "BED_MESH_CALIBRATE",
            cmd_bed_mesh_calibrate,
            false,
            Some("Perform Mesh Bed Leveling"),
        )?;
        // BedMesh
        let cfg = &self.cfg;
        let horizontal_move_z = cfg.get_f64(sec, "horizontal_move_z", Some(5.))?;
        let mut fade_start = cfg.get_f64(sec, "fade_start", Some(1.))?;
        let mut fade_end = cfg.get_f64(sec, "fade_end", Some(0.))?;
        let fade_dist = fade_end - fade_start;
        if fade_dist <= 0. {
            fade_start = FADE_DISABLE;
            fade_end = FADE_DISABLE;
        }
        let base_fade_target = cfg.get_opt_f64(sec, "fade_target")?;
        if let Some(t) = base_fade_target {
            cfg.record(sec, "fade_target", Typed::Float(t));
        }
        // MoveSplitter
        let split_delta_z = cfg_float(cfg, sec, "split_delta_z", Some(0.025), Some(0.01), None, None)?;
        let move_check_distance = cfg_float(cfg, sec, "move_check_distance", Some(5.), Some(3.), None, None)?;
        // ProfileManager: the stored profiles
        let mut profiles: Vec<(String, Profile)> = Vec::new();
        let mut incompatible_profiles = Vec::new();
        let stored: Vec<String> = cfg
            .prefix_sections(sec)
            .map(|s| s.name.clone())
            .filter(|n| n != sec)
            .collect();
        for psec in stored {
            let name = psec.split_once(' ').map(|(_, n)| n.to_string()).unwrap_or_default();
            let version = cfg_int(cfg, &psec, "version", Some(0), None)?;
            if version != PROFILE_VERSION {
                klog!(
                    "bed_mesh: Profile [{name}] not compatible with this version\nof bed_mesh.  Profile Version: {version} Current Version: {PROFILE_VERSION} "
                );
                incompatible_profiles.push(name);
                continue;
            }
            let points = cfg_lists_f64(cfg, &psec, "points", None)?
                .ok_or_else(|| format!("Option 'points' in section '{psec}' must be specified"))?;
            let mut mesh_params = MeshParams::new();
            for (key, t) in PROFILE_OPTIONS {
                let v = match t {
                    'i' => PVal::Int(cfg_int(cfg, &psec, key, None, None)?),
                    'f' => PVal::Float(cfg.get_f64(&psec, key, None)?),
                    _ => PVal::Str(cfg.get_str(&psec, key)?),
                };
                mesh_params.push((key.to_string(), v));
            }
            let prof = Profile {
                points,
                points_tuple: true,
                mesh_params,
            };
            match profiles.iter_mut().find(|(n, _)| *n == name) {
                Some(slot) => slot.1 = prof,
                None => profiles.push((name, prof)),
            }
        }
        self.bed_mesh = Some(Box::new(BedMesh {
            last_position: [0.; 4],
            bmc,
            z_mesh: None,
            z_mesh_bak: None,
            horizontal_move_z,
            fade_start,
            fade_end,
            fade_dist,
            log_fade_complete: false,
            base_fade_target,
            fade_target: 0.,
            splitter: MoveSplitter::new(split_delta_z, move_check_distance),
            pmgr: ProfileManager {
                name: sec.to_string(),
                profiles,
                current_profile: String::new(),
                incompatible_profiles,
            },
            status: Value::None,
            disable_target: None,
            enable_target: None,
        }));
        self.register_command(
            "BED_MESH_PROFILE",
            cmd_bed_mesh_profile,
            false,
            Some("Bed Mesh Persistent Storage management"),
        )?;
        self.register_command(
            "BED_MESH_OUTPUT",
            cmd_bed_mesh_output,
            false,
            Some("Retrieve interpolated grid of probed z-points"),
        )?;
        self.register_command(
            "BED_MESH_MAP",
            cmd_bed_mesh_map,
            false,
            Some("Serialize mesh and output to terminal"),
        )?;
        self.register_command(
            "BED_MESH_CLEAR",
            cmd_bed_mesh_clear,
            false,
            Some("Clear the Mesh so no z-adjustment is made"),
        )?;
        self.register_command(
            "BED_MESH_OFFSET",
            cmd_bed_mesh_offset,
            false,
            Some("Add X/Y offsets to the mesh lookup"),
        )?;
        self.register_command("BED_MESH_SAVE", cmd_bed_mesh_save, false, Some("Save the Mesh to bak"))?;
        self.register_command(
            "BED_MESH_RESTORE",
            cmd_bed_mesh_restore,
            false,
            Some("Restore the bak Mesh to Mesh"),
        )?;
        // webhooks get_mesh and update_mesh: Printer::bed_mesh_get_mesh / bed_mesh_update_mesh
        // (creality.rs's endpoints); the move transform: gcode.rs's gm_move_with_transform
        self.bed_mesh_update_status();
        Ok(())
    }

    fn gen_error(&self, e: GenError) -> String {
        match e {
            GenError::TooClose => self.cx_raw(
                r#"{"code":"key43", "msg":"bed_mesh: min/max points too close together", "values": []}"#.into(),
                "bed_mesh: min/max points too close together".into(),
            ),
            GenError::Other(s) => s,
        }
    }

    /// klippy:connect: the generated points to the log, then ProfileManager.initialize().
    pub fn bed_mesh_connect(&mut self) -> PResult<()> {
        if self.bed_mesh.is_none() {
            return Ok(());
        }
        let mut lines = Vec::new();
        let r = self.bm().bmc.generated_points(self.probe_xy_offsets(), &mut lines);
        for l in lines {
            klog!("{l}");
        }
        r?;
        // _check_incompatible_profiles()
        let inc = self.bm().pmgr.incompatible_profiles.clone();
        if !inc.is_empty() {
            for profile in &inc {
                self.configfile_remove_section(&format!("bed_mesh {profile}"));
            }
            self.respond_info(
                &format!(
                    "The following incompatible profiles have been detected\nand are scheduled for removal:\n{}\nThe SAVE_CONFIG command will update the printer config\nfile and restart the printer",
                    inc.join("\n")
                ),
                true,
            );
        }
        if self.bm().pmgr.get("default").is_some() {
            self.pmgr_load_profile("default")?;
        }
        Ok(())
    }

    /// The probe's X and Y offsets, (0, 0) without a probe.
    fn probe_xy_offsets(&self) -> (f64, f64) {
        self.probe.as_ref().map(|p| (p.x_offset, p.y_offset)).unwrap_or((0., 0.))
    }

    /// ZMesh(params, printer): the first one made registers BED_MESH_SET_DISABLE/ENABLE.
    fn zmesh_new(&mut self, params: MeshParams) -> PResult<MeshRef> {
        let m = Rc::new(RefCell::new(ZMesh::new(params)?));
        if !self.gcode.cmds.contains_key("BED_MESH_SET_DISABLE") {
            self.register_command(
                "BED_MESH_SET_DISABLE",
                cmd_bed_mesh_set_disable,
                false,
                Some(" set  MESH disable"),
            )?;
            self.bm_mut().disable_target = Some(m.clone());
        }
        if !self.gcode.cmds.contains_key("BED_MESH_SET_ENABLE") {
            self.register_command(
                "BED_MESH_SET_ENABLE",
                cmd_bed_mesh_set_enable,
                false,
                Some("set  MESH enable "),
            )?;
            self.bm_mut().enable_target = Some(m.clone());
        }
        Ok(m)
    }

    /// set_mesh()
    pub fn bed_mesh_set_mesh(&mut self, mesh: Option<MeshRef>) -> PResult<()> {
        let bm = self.bm_mut();
        match &mesh {
            Some(m) if bm.fade_end != FADE_DISABLE => {
                bm.log_fade_complete = true;
                match bm.base_fade_target {
                    None => bm.fade_target = m.borrow().avg_z,
                    Some(t) => {
                        bm.fade_target = t;
                        let (min_z, max_z) = m.borrow().get_z_range();
                        if !(min_z <= t && t <= max_z) && t != 0. {
                            // fade target is non-zero, out of mesh range
                            bm.z_mesh = None;
                            bm.fade_target = 0.;
                            return Err(format!(
                                "bed_mesh: ERROR, fade_target lies outside of mesh z range\nmin: {min_z:.4}, max: {max_z:.4}, fade_target: {t:.4}"
                            ));
                        }
                    }
                }
                let (min_z, max_z) = m.borrow().get_z_range();
                if bm.fade_dist <= pymax(min_z.abs(), max_z.abs()) {
                    bm.z_mesh = None;
                    bm.fade_target = 0.;
                    return Err(format!(
                        "bed_mesh:  Mesh extends outside of the fade range, please see the fade_start and fade_end options inexample-extras.cfg. fade distance: {:.2} mesh min: {min_z:.4}mesh max: {max_z:.4}",
                        bm.fade_dist
                    ));
                }
            }
            _ => bm.fade_target = 0.,
        }
        bm.z_mesh = mesh.clone();
        let ft = bm.fade_target;
        bm.splitter.initialize(mesh, ft);
        // cache the current position before a transform takes place
        self.reset_last_position();
        self.bed_mesh_update_status();
        Ok(())
    }

    /// get_position(): the last position without the mesh's adjustment (gcode_move's
    /// position_with_transform).
    pub fn bed_mesh_get_position(&mut self) -> [Pos; 4] {
        let tp = self.th.commanded_pos;
        let t = tp.map(pos_mm);
        let bm = self.bm_mut();
        match &bm.z_mesh {
            None => {
                // No mesh calibrated, so send toolhead position
                bm.last_position = t;
                bm.last_position[2] -= bm.fade_target;
                let mut r = tp;
                r[2] -= mm64_to_pos(bm.fade_target);
                r
            }
            Some(m) => {
                // return current position minus the current z-adjustment
                let [x, y, z, e] = t;
                let max_adj = m.borrow().calc_z(x, y);
                let mut factor = 1.;
                let z_adj = max_adj - bm.fade_target;
                if pymin(z, z - max_adj) >= bm.fade_end {
                    // Fade out is complete, no factor
                    factor = 0.;
                } else if pymax(z, z - max_adj) >= bm.fade_start {
                    // Likely in the process of fading out adjustment.  Because we don't yet know
                    // the gcode z position, use algebra to calculate the factor from the toolhead
                    // pos
                    factor = (bm.fade_end + bm.fade_target - z) / (bm.fade_dist - z_adj);
                    factor = constrain(factor, 0., 1.);
                }
                let final_z_adj = factor * z_adj + bm.fade_target;
                bm.last_position = [x, y, z - final_z_adj, e];
                bm.last_position.map(mm64_to_pos)
            }
        }
    }

    /// move(): gcode_move's move_with_transform.
    pub fn bed_mesh_move(&mut self, newpos: [Pos; 4], speed: f64) -> PResult<()> {
        let np = newpos.map(pos_mm);
        let bm = self.bm_mut();
        let factor = bm.get_z_factor(np[2]);
        if bm.z_mesh.is_none() || factor == 0. {
            // No mesh calibrated, or mesh leveling phased out.
            if bm.log_fade_complete {
                bm.log_fade_complete = false;
                klog!(
                    "bed_mesh fade complete: Current Z: {:.4} fade_target: {:.4} ",
                    np[2],
                    bm.fade_target
                );
            }
            let mut pos = newpos;
            pos[2] += mm64_to_pos(bm.fade_target);
            self.move_to(pos, speed)?;
        } else {
            let last = bm.last_position;
            bm.splitter.build_move(last, np, factor);
            loop {
                // the splitter's state is borrowed between the toolhead's moves only
                let split_move = {
                    let s = &mut self.bm_mut().splitter;
                    if s.traverse_complete {
                        break;
                    }
                    s.split()?
                };
                match split_move {
                    Some(m) => self.move_to(m.map(mm64_to_pos), speed)?,
                    None => return Err("Mesh Leveling: Error splitting move ".into()),
                }
            }
        }
        self.bm_mut().last_position = np;
        Ok(())
    }

    /// update_status()
    fn bed_mesh_update_status(&mut self) {
        let bm = self.bm();
        let mut profile_name = Value::from("");
        let mut mesh_min = pair_tuple(0., 0.);
        let mut mesh_max = pair_tuple(0., 0.);
        let mut probed_matrix = Value::from(vec![Value::from(Vec::<Value>::new())]);
        let mut mesh_matrix = probed_matrix.clone();
        if let Some(m) = &bm.z_mesh {
            let m = m.borrow();
            let p = &m.mesh_params;
            let g = |k: &str| param_f64(p, k).unwrap_or(0.);
            mesh_min = pair_tuple(g("min_x"), g("min_y"));
            mesh_max = pair_tuple(g("max_x"), g("max_y"));
            probed_matrix = matrix_value(&m.get_probed_matrix(), false);
            mesh_matrix = matrix_value(&m.get_mesh_matrix(), false);
            profile_name = Value::from(bm.pmgr.current_profile.as_str());
        }
        let status = dict(vec![
            ("profile_name", profile_name),
            ("mesh_min", mesh_min),
            ("mesh_max", mesh_max),
            ("probed_matrix", probed_matrix),
            ("mesh_matrix", mesh_matrix),
            ("profiles", bm.pmgr.profiles_value()),
        ]);
        self.bm_mut().status = status;
    }

    /// The `bed_mesh` status (get_status()).
    pub fn bed_mesh_status(&self) -> Option<Value> {
        self.bed_mesh.as_ref().map(|b| b.status.clone())
    }

    // ---- BedMeshCalibrate

    /// update_config()
    fn bmc_update_config(&mut self, g: &GCmd) -> PResult<()> {
        // reset default configuration
        {
            let b = &mut self.bm_mut().bmc;
            let o = b.orig_config.clone();
            b.radius = o.radius;
            b.origin = o.origin;
            b.relative_reference_index = o.rri;
            b.mesh_min = o.mesh_min;
            b.mesh_max = o.mesh_max;
            b.mesh_config = o.mesh;
        }
        let mut need_cfg_update = false;
        if g.has("RELATIVE_REFERENCE_INDEX") {
            let v = g.get_int(self, "RELATIVE_REFERENCE_INDEX", None)?;
            self.bm_mut().bmc.relative_reference_index = if v < 0 { None } else { Some(v) };
            need_cfg_update = true;
        }
        if self.bm().bmc.radius.is_some() {
            if g.has("MESH_RADIUS") {
                let r = g.get_float(self, "MESH_RADIUS", None)?;
                let r = (r * 10.).floor() / 10.;
                let b = &mut self.bm_mut().bmc;
                b.radius = Some(r);
                b.mesh_min = [-r, -r];
                b.mesh_max = [r, r];
                need_cfg_update = true;
            }
            if g.has("MESH_ORIGIN") {
                let o = parse_gcmd_coord(self, g, "MESH_ORIGIN")?;
                self.bm_mut().bmc.origin = Some(o);
                need_cfg_update = true;
            }
            if g.has("ROUND_PROBE_COUNT") {
                let cnt = g.get_int_lim(self, "ROUND_PROBE_COUNT", None, Some(3), None)?;
                let mc = &mut self.bm_mut().bmc.mesh_config;
                mc.x_count = cnt;
                mc.y_count = cnt;
                need_cfg_update = true;
            }
        } else {
            if g.has("MESH_MIN") {
                let v = parse_gcmd_coord(self, g, "MESH_MIN")?;
                self.bm_mut().bmc.mesh_min = v;
                need_cfg_update = true;
            }
            if g.has("MESH_MAX") {
                let v = parse_gcmd_coord(self, g, "MESH_MAX")?;
                self.bm_mut().bmc.mesh_max = v;
                need_cfg_update = true;
            }
            if g.has("PROBE_COUNT") {
                let (x_cnt, y_cnt) = parse_gcmd_pair(self, g, "PROBE_COUNT", Some(3))?;
                let mc = &mut self.bm_mut().bmc.mesh_config;
                mc.x_count = x_cnt;
                mc.y_count = y_cnt;
                need_cfg_update = true;
            }
        }
        if g.has("ALGORITHM") {
            let a = g.get(self, "ALGORITHM", None)?.trim().to_lowercase();
            self.bm_mut().bmc.mesh_config.algo = a;
            need_cfg_update = true;
        }
        if need_cfg_update {
            self.bm_mut().bmc.verify_algorithm()?;
            if let Err(e) = self.bm_mut().bmc.generate_points() {
                return Err(self.gen_error(e));
            }
            self.respond_info("Generating new points...", true);
            let mut lines = Vec::new();
            let r = self.bm().bmc.generated_points(self.probe_xy_offsets(), &mut lines);
            for l in lines {
                self.respond_info(&l, true);
            }
            r?;
            let pts = self.bm().bmc.adjusted_points();
            self.pph_update_probe_points(bmc_helper, pts, 3)?;
            let b = &self.bm().bmc;
            let rri = b
                .relative_reference_index
                .map(|v| v.to_string())
                .unwrap_or_else(|| "None".into());
            let mut msg = format!("relative_reference_index: {rri}\n");
            let items: Vec<String> = b
                .mesh_config
                .params()
                .iter()
                .map(|(k, v)| format!("{k}: {}", v.py_str()))
                .collect();
            msg.push_str(&items.join("\n"));
            klog!("Updated Mesh Configuration:\n{msg}");
        } else {
            let b = &mut self.bm_mut().bmc;
            b.points = b.orig_points.clone();
            let pts = b.adjusted_points();
            self.pph_update_probe_points(bmc_helper, pts, 3)?;
        }
        Ok(())
    }

    // ---- ProfileManager

    /// save_profile()
    pub fn pmgr_save_profile(&mut self, prof_name: &str) {
        let Some(z_mesh) = self.bm().z_mesh.clone() else {
            self.respond_info(
                &format!("Unable to save to profile [{prof_name}], the bed has not been probed"),
                true,
            );
            return;
        };
        let probed_matrix = z_mesh.borrow().get_probed_matrix();
        let mesh_params = z_mesh.borrow().mesh_params.clone();
        let cfg_name = format!("{} {}", self.bm().pmgr.name, prof_name);
        // set params
        let z_values = profile_points_text(&probed_matrix);
        self.configfile_set(&cfg_name, "version", &PROFILE_VERSION.to_string());
        self.configfile_set(&cfg_name, "points", &z_values);
        for (key, value) in &mesh_params {
            self.configfile_set(&cfg_name, key, &value.py_str());
        }
        // save copy in local storage
        let prof = Profile {
            points: probed_matrix,
            points_tuple: false,
            mesh_params,
        };
        let pm = &mut self.bm_mut().pmgr;
        match pm.profiles.iter_mut().find(|(n, _)| n == prof_name) {
            Some(slot) => slot.1 = prof,
            None => pm.profiles.push((prof_name.to_string(), prof)),
        }
        pm.current_profile = prof_name.to_string();
        self.bed_mesh_update_status();
        self.respond_info(
            &format!(
                "Bed Mesh state has been saved to profile [{prof_name}]\nfor the current session.  The SAVE_CONFIG command will\nupdate the printer config file and restart the printer."
            ),
            true,
        );
    }

    /// load_profile()
    pub fn pmgr_load_profile(&mut self, prof_name: &str) -> PResult<()> {
        let Some(profile) = self.bm().pmgr.get(prof_name).cloned() else {
            self.respond_info(&format!("bed_mesh: Unknown profile [{prof_name}]"), true);
            return Ok(());
        };
        let z_mesh = self.zmesh_new(profile.mesh_params)?;
        z_mesh.borrow_mut().build_mesh(profile.points)?;
        self.bm_mut().pmgr.current_profile = prof_name.to_string();
        self.bed_mesh_set_mesh(Some(z_mesh))
    }

    /// remove_profile()
    pub fn pmgr_remove_profile(&mut self, prof_name: &str) {
        if self.bm().pmgr.get(prof_name).is_some() {
            self.configfile_remove_section(&format!("bed_mesh {prof_name}"));
            self.bm_mut().pmgr.profiles.retain(|(n, _)| n != prof_name);
            self.bed_mesh_update_status();
            self.respond_info(
                &format!(
                    "Profile [{prof_name}] removed from storage for this session.\nThe SAVE_CONFIG command will update the printer\nconfiguration and restart the printer"
                ),
                true,
            );
        } else {
            self.respond_info(&format!("No profile named [{prof_name}] to remove"), true);
        }
    }

    // ---- webhooks

    /// The get_mesh endpoint: the loaded mesh's probed matrix ([[]] and an error logged without one).
    pub fn bed_mesh_get_mesh(&mut self) -> Value {
        let probed_matrix = match &self.bm().z_mesh {
            Some(m) => matrix_value(&m.borrow().get_probed_matrix(), false),
            None => {
                klog!("'NoneType' object has no attribute 'get_probed_matrix'");
                Value::from(vec![Value::from(Vec::<Value>::new())])
            }
        };
        dict(vec![("probed_matrix", probed_matrix)])
    }

    /// The update_mesh endpoint: a new probed matrix for the loaded mesh, saved to its profile
    /// and loaded again, then CXSAVE_CONFIG.
    pub fn bed_mesh_update_mesh(&mut self, params: &Value) -> PResult<Value> {
        let v =
            crate::api::dict_get(params, "probed_matrix").unwrap_or_else(|| Value::from(vec![Value::from(Vec::<Value>::new())]));
        let rows: Vec<Vec<f64>> = v
            .iter_items()
            .and_then(|rows| {
                rows.iter()
                    .map(|r| {
                        r.iter_items()
                            .and_then(|xs| xs.iter().map(|x| x.as_f64()).collect::<Option<Vec<f64>>>())
                    })
                    .collect::<Option<Vec<_>>>()
            })
            .ok_or_else(|| "bed_mesh: update_mesh: probed_matrix must be a list of lists of numbers".to_string())?;
        let Some(z_mesh) = self.bm().z_mesh.clone() else {
            return Err("'NoneType' object has no attribute 'update_mesh_probed_matrix'".into());
        };
        z_mesh.borrow_mut().update_mesh_probed_matrix(rows);
        self.bed_mesh_set_mesh(Some(z_mesh))?;
        self.bed_mesh_update_status();
        let cur = self.bm().pmgr.current_profile.clone();
        self.pmgr_save_profile(&cur);
        self.pmgr_load_profile(&cur)?;
        self.run_script("CXSAVE_CONFIG")?;
        let pm = match &self.bm().z_mesh {
            Some(m) => matrix_value(&m.borrow().get_probed_matrix(), false),
            None => return Err("'NoneType' object has no attribute 'get_probed_matrix'".into()),
        };
        Ok(dict(vec![("probed_matrix", pm)]))
    }
}

/// BedMeshCalibrate.probe_finalize(), 1.3.3.46: ProbePointsHelper's finalize callback.
/// ProbePointsHelper's finalize callback, as Klipper v0.11 receives it: the helper's offsets and
/// the probed positions.
fn bmc_probe_finalize(p: &mut Printer, results: Vec<crate::probe::ProbeResult>) -> PResult<bool> {
    let offsets = bmc_helper(p).probe_offsets;
    let positions = results.iter().map(|r| r.test()).collect();
    bmc_probe_finalize_v011(p, offsets, positions)
}

fn bmc_probe_finalize_v011(p: &mut Printer, offsets: [f64; 3], positions: Vec<[f64; 3]>) -> PResult<bool> {
    let [x_offset, y_offset, mut z_offset] = offsets;
    let raw_positions = positions;
    let mut positions: Vec<[f64; 3]> = raw_positions
        .iter()
        .map(|q| [py_round(q[0], 2), py_round(q[1], 2), q[2]])
        .collect();
    if positions.is_empty() {
        return Err("min() arg is an empty sequence".into());
    }
    let b = &p.bm().bmc;
    let mut params = b.mesh_config.params();
    let first_by = |k: usize, max: bool| {
        let mut best = positions[0];
        for q in &positions[1..] {
            if (max && q[k] > best[k]) || (!max && q[k] < best[k]) {
                best = *q;
            }
        }
        best[k]
    };
    param_set(&mut params, "min_x", PVal::Float(first_by(0, false) + x_offset));
    param_set(&mut params, "max_x", PVal::Float(first_by(0, true) + x_offset));
    param_set(&mut params, "min_y", PVal::Float(first_by(1, false) + y_offset));
    param_set(&mut params, "max_y", PVal::Float(first_by(1, true) + y_offset));
    let x_cnt = b.mesh_config.x_count;
    let y_cnt = b.mesh_config.y_count;

    if !b.substituted_indices.is_empty() {
        // Replace substituted points with the original generated point.  Its Z Value is the
        // average probed Z of the substituted points.
        let mut corrected_pts: Vec<[f64; 3]> = Vec::new();
        let mut idx_offset: usize = 0;
        let mut start_idx = 0;
        for (i, pts) in &b.substituted_indices {
            let gp = b.points.get(*i).ok_or_else(index_err)?;
            let fpt = [gp[0] - offsets[0], gp[1] - offsets[1]];
            // offset the index to account for additional samples
            let idx = i + idx_offset;
            // Add "normal" points
            corrected_pts.extend(pyslice(&positions, start_idx, Some(idx)));
            let avg_z = pyslice(&positions, idx, Some(idx + pts.len()))
                .iter()
                .fold(0., |a, q| a + q[2])
                / pts.len() as f64;
            idx_offset += pts.len() - 1;
            start_idx = idx + pts.len();
            klog!(
                "bed_mesh: Replacing value at faulty index {i} ({:.4}, {:.4}): avg value = {avg_z:.6}, avg w/ z_offset = {:.6}",
                fpt[0],
                fpt[1],
                avg_z - z_offset
            );
            corrected_pts.push([fpt[0], fpt[1], avg_z]);
        }
        corrected_pts.extend(pyslice(&positions, start_idx, None));
        // validate corrected positions
        if b.points.len() != corrected_pts.len() {
            b.dump_points(&positions, &corrected_pts, offsets);
            return Err(format!(
                "bed_mesh: invalid position list size, generated count: {}, probed count: {}",
                b.points.len(),
                corrected_pts.len()
            ));
        }
        for (gen_pt, probed) in b.points.iter().zip(corrected_pts.iter()) {
            let off_pt = [gen_pt[0] - offsets[0], gen_pt[1] - offsets[1]];
            if !isclose(off_pt[0], probed[0], 1e-09, 0.1) || !isclose(off_pt[1], probed[1], 1e-09, 0.1) {
                b.dump_points(&positions, &corrected_pts, offsets);
                return Err(format!(
                    "bed_mesh: point mismatch, orig = ({:.2}, {:.2}), probed = ({:.2}, {:.2})",
                    off_pt[0], off_pt[1], probed[0], probed[1]
                ));
            }
        }
        positions = corrected_pts;
    }

    if let Some(rri) = b.relative_reference_index {
        // zero out probe z offset and set offset relative to reference index
        z_offset = pyget(&positions, rri).ok_or_else(index_err)?[2];
    }

    let mut probed_matrix: Vec<Vec<f64>> = Vec::new();
    let mut row: Vec<f64> = Vec::new();
    let mut prev_pos = positions[0];
    for pos in &positions {
        if !isclose(pos[1], prev_pos[1], 1e-09, 0.1) {
            // y has changed, append row and start new
            probed_matrix.push(std::mem::take(&mut row));
        }
        if pos[0] > prev_pos[0] {
            // probed in the positive direction
            row.push(pos[2] - z_offset);
        } else {
            // probed in the negative direction
            row.insert(0, pos[2] - z_offset);
        }
        prev_pos = *pos;
    }
    // append last row
    probed_matrix.push(row);

    // make sure the y-axis is the correct length
    if probed_matrix.len() as i64 != y_cnt {
        return Err(format!(
            "bed_mesh: Invalid y-axis table length\nProbed table length: {} Probed Table:\n{}",
            probed_matrix.len(),
            matrix_repr(&probed_matrix)
        ));
    }

    if b.radius.is_some() {
        // round bed, extrapolate probed values to create a square mesh
        for r in 0..probed_matrix.len() {
            let row_size = probed_matrix[r].len() as i64;
            if row_size & 1 == 0 {
                // an even number of points in a row shouldn't be possible
                let mut msg = String::from("bed_mesh: incorrect number of points sampled on X\n");
                msg.push_str("Probed Table:\n");
                msg.push_str(&matrix_repr(&probed_matrix));
                return Err(msg);
            }
            let buf_cnt = (x_cnt - row_size).div_euclid(2);
            if buf_cnt <= 0 {
                continue;
            }
            let row = &mut probed_matrix[r];
            let (first, last) = (row[0], row[row.len() - 1]);
            for _ in 0..buf_cnt {
                row.insert(0, first);
                row.push(last);
            }
        }
    }

    //  make sure that the x-axis is the correct length
    for row in &probed_matrix {
        if row.len() as i64 != x_cnt {
            return Err(format!(
                "bed_mesh: invalid x-axis table length\nProbed table length: {} Probed Table:\n{}",
                probed_matrix.len(),
                matrix_repr(&probed_matrix)
            ));
        }
    }

    let profile_name = b.profile_name.clone().unwrap_or_else(|| "default".into());
    let z_mesh = p.zmesh_new(params)?;
    z_mesh.borrow_mut().build_mesh(probed_matrix)?;
    p.bed_mesh_set_mesh(Some(z_mesh))?;
    p.respond_info("Mesh Bed Leveling Complete", true);
    p.pmgr_save_profile(&profile_name);
    Ok(false)
}

// ---- G-code commands

fn cmd_bed_mesh_calibrate(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let name = g.get(p, "PROFILE", Some("default"))?;
    if name.trim().is_empty() {
        return Err("Value for parameter 'PROFILE' must be specified".into());
    }
    p.bm_mut().bmc.profile_name = Some(name);
    p.bed_mesh_set_mesh(None)?;
    p.bmc_update_config(g)?;
    // prtouch counts the mesh's points from here (owner's fix of stock bug B2)
    p.prtouch_mesh_begin(true);
    let r = p.pph_start_probe(bmc_helper, g);
    p.prtouch_mesh_begin(false);
    r
}

fn cmd_bed_mesh_output(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if g.get_int(p, "PGP", Some(0))? != 0 {
        // Print Generated Points instead of mesh
        let mut lines = Vec::new();
        let r = p.bm().bmc.generated_points(p.probe_xy_offsets(), &mut lines);
        for l in lines {
            p.respond_info(&l, true);
        }
        return r;
    }
    let Some(m) = p.bm().z_mesh.clone() else {
        p.respond_info("Bed has not been probed", true);
        return Ok(());
    };
    let probed = m.borrow().probed_matrix_text();
    p.respond_info(&probed, true);
    let hmz = p.bm().horizontal_move_z;
    let text = m.borrow().mesh_text(Some(hmz))?;
    p.gcode_respond_raw(&text);
    Ok(())
}

fn cmd_bed_mesh_map(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let Some(m) = p.bm().z_mesh.clone() else {
        p.respond_info("Bed has not been probed", true);
        return Ok(());
    };
    let m = m.borrow();
    let pr = &m.mesh_params;
    let g = |k: &str| param(pr, k).map(|v| v.value()).unwrap_or(Value::None);
    let outdict = dict(vec![
        ("mesh_min", Value::Tuple(Rc::new(vec![g("min_x"), g("min_y")]))),
        ("mesh_max", Value::Tuple(Rc::new(vec![g("max_x"), g("max_y")]))),
        ("z_positions", matrix_value(&m.get_probed_matrix(), false)),
    ]);
    drop(m);
    let mut s = String::from("mesh_map_output ");
    json_dumps(&outdict, &mut s);
    p.gcode_respond_raw(&s);
    Ok(())
}

fn cmd_bed_mesh_clear(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    p.bed_mesh_set_mesh(None)
}

fn cmd_bed_mesh_offset(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    let Some(m) = p.bm().z_mesh.clone() else {
        p.respond_info("No mesh loaded to offset", true);
        return Ok(());
    };
    let offsets = [g.get_opt_float(p, "X")?, g.get_opt_float(p, "Y")?];
    m.borrow_mut().set_mesh_offsets(offsets);
    p.reset_last_position();
    Ok(())
}

fn cmd_bed_mesh_save(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let bm = p.bm_mut();
    if bm.z_mesh.is_some() {
        bm.z_mesh_bak = bm.z_mesh.clone();
    }
    Ok(())
}

fn cmd_bed_mesh_restore(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let bak = p.bm().z_mesh_bak.clone();
    p.bed_mesh_set_mesh(bak)
}

/// BED_MESH_SET_DISABLE: bound to the first ZMesh made, as Klippy's bound method is.
fn cmd_bed_mesh_set_disable(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if let Some(m) = p.bed_mesh.as_ref().and_then(|b| b.disable_target.clone()) {
        m.borrow_mut().isenable = false;
    }
    Ok(())
}

fn cmd_bed_mesh_set_enable(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if let Some(m) = p.bed_mesh.as_ref().and_then(|b| b.enable_target.clone()) {
        m.borrow_mut().isenable = true;
    }
    Ok(())
}

fn cmd_bed_mesh_profile(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    for key in ["LOAD", "SAVE", "REMOVE"] {
        let Some(name) = g.get_raw(key).map(|s| s.to_string()) else {
            continue;
        };
        if name.trim().is_empty() {
            return Err(format!("Value for parameter '{key}' must be specified"));
        }
        if name == "default" && key == "SAVE" {
            p.respond_info("Profile 'default' is reserved, please choose another profile name.", true);
        } else {
            match key {
                "LOAD" => p.pmgr_load_profile(&name)?,
                "SAVE" => p.pmgr_save_profile(&name),
                _ => p.pmgr_remove_profile(&name),
            }
        }
        return Ok(());
    }
    let line = g.commandline.clone();
    p.respond_info(&format!("Invalid syntax '{line}'"), true);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params(x_count: i64, y_count: i64, pps: i64, algo: &str, max: f64) -> MeshParams {
        vec![
            ("x_count".into(), PVal::Int(x_count)),
            ("y_count".into(), PVal::Int(y_count)),
            ("mesh_x_pps".into(), PVal::Int(pps)),
            ("mesh_y_pps".into(), PVal::Int(pps)),
            ("algo".into(), PVal::Str(algo.into())),
            ("tension".into(), PVal::Float(0.2)),
            ("min_x".into(), PVal::Float(0.)),
            ("max_x".into(), PVal::Float(max)),
            ("min_y".into(), PVal::Float(0.)),
            ("max_y".into(), PVal::Float(max)),
        ]
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn lagrange_reproduces_a_quadratic() {
        // probes at 0, 1, 2 on both axes; z = x^2 + y. Lagrange through three points is exact
        // for this surface: at x=0.5 the weights are 0.375, 0.75, -0.125 -> 0.25.
        let mut m = ZMesh::new(params(3, 3, 1, "lagrange", 2.)).unwrap();
        let probed: Vec<Vec<f64>> = (0..3).map(|y| (0..3).map(|x| (x * x + y) as f64).collect()).collect();
        m.build_mesh(probed).unwrap();
        let mm = m.mesh_matrix.as_ref().unwrap();
        assert_eq!(m.mesh_x_count, 5);
        assert_eq!(mm.len(), 5);
        let want_row0 = [0., 0.25, 1., 2.25, 4.];
        for (a, b) in mm[0].iter().zip(want_row0) {
            assert!(close(*a, b), "{:?}", mm[0]);
        }
        // x=0.5, y=0.5: 0.25 + 0.5
        assert!(close(mm[1][1], 0.75), "{}", mm[1][1]);
        // x=1.5, y=1.5: 2.25 + 1.5
        assert!(close(mm[3][3], 3.75));
        // calc_z between grid points: linear between (0.25 at x=.5) and (1.0 at x=1) on y=0
        assert!(close(m.calc_z(0.75, 0.), 0.625));
        // outside the mesh: clamped to the edge
        assert!(close(m.calc_z(-5., 0.), 0.));
        assert!(close(m.calc_z(10., 2.), 6.));
        // avg_z rounded to 0.01 (Python's round)
        let sum: f64 = mm.iter().flatten().sum();
        assert_eq!(m.avg_z, py_round(sum / 25., 2));
        assert_eq!(m.get_z_range(), (0., 6.));
    }

    #[test]
    fn bicubic_matches_hand_computed_spline() {
        // probes at x = 0..3 with z = x^2 on every row, 1 point between probes, tension 0.2:
        // x index 1 (t=.5, p = 0, 0, 1, 4): 0.5 + 0.025 - 0.1 = 0.425
        // x index 3 (p = 0, 1, 4, 9): 0.5 + 2 + 0.1 - 0.2 = 2.4
        // x index 5 (p = 1, 4, 9, 9): 2 + 4.5 + 0.2 - 0.125 = 6.575
        let mut m = ZMesh::new(params(4, 4, 1, "bicubic", 3.)).unwrap();
        let probed: Vec<Vec<f64>> = (0..4).map(|_| (0..4).map(|x| (x * x) as f64).collect()).collect();
        m.build_mesh(probed).unwrap();
        let mm = m.mesh_matrix.as_ref().unwrap();
        let want = [0., 0.425, 1., 2.4, 4., 6.575, 9.];
        for row in mm {
            for (a, b) in row.iter().zip(want) {
                assert!(close(*a, b), "{row:?}");
            }
        }
        assert_eq!(mm.len(), 7);
    }

    #[test]
    fn direct_keeps_the_probed_matrix() {
        let mut m = ZMesh::new(params(3, 3, 0, "direct", 2.)).unwrap();
        let probed = vec![vec![0.1, 0.2, 0.3], vec![0.4, 0.5, 0.6], vec![0.7, 0.8, 0.9]];
        m.build_mesh(probed.clone()).unwrap();
        assert_eq!(m.mesh_matrix.as_ref().unwrap(), &probed);
        assert!(close(m.calc_z(0.5, 0.), 0.15));
        assert!(close(m.calc_z(1., 1.), 0.5));
    }

    #[test]
    fn python_number_formatting() {
        // Python's "%.Nf" and round() both round the exact binary value, halves to even
        assert_eq!(format!("{:.1}", 0.25), "0.2");
        assert_eq!(format!("{:.0}", 0.5), "0");
        assert_eq!(format!("{:.2}", 0.125), "0.12");
        assert_eq!(format!("{:.2}", 1.005), "1.00");
        assert_eq!(format!("{:.6}", -1e-9), "-0.000000");
        assert_eq!(py_round(2.675, 2), 2.67);
        assert_eq!(py_round(0.0125, 3), 0.013);
        assert_eq!(py_round(-0.001, 2).to_string(), "-0");
        assert_eq!(pct_d(5.9), 5);
        assert_eq!(PVal::Float(5.0).py_str(), "5.0");
        assert_eq!(PVal::Float(0.2).py_str(), "0.2");
        assert_eq!(PVal::Float(215.00000000000003).py_str(), "215.00000000000003");
        assert_eq!(PVal::Int(5).py_str(), "5");
    }

    #[test]
    fn bed_mesh_output_text() {
        let mut m = ZMesh::new(params(3, 3, 0, "direct", 2.)).unwrap();
        m.build_mesh(vec![vec![0.0125, -0.05, 0.], vec![0.1, 0.2, 0.3], vec![-0.0000004, 1., 2.]])
            .unwrap();
        assert_eq!(
            m.probed_matrix_text(),
            "Mesh Leveling Probed Z positions:\n 0.012500 -0.050000 0.000000\n 0.100000 0.200000 0.300000\n -0.000000 1.000000 2.000000\n"
        );
        assert_eq!(
            m.mesh_text(Some(5.)).unwrap(),
            "Mesh X,Y: 3,3\nSearch Height: 5\nMesh Offsets: X=0.0000, Y=0.0000\nMesh Average: 0.40\nMesh Range: min=-0.0500 max=2.0000\nInterpolation Algorithm: direct\nMeasured points:\n  -0.000000  1.000000  2.000000\n  0.100000  0.200000  0.300000\n  0.012500  -0.050000  0.000000\n"
        );
        assert_eq!(
            profile_points_text(&m.get_probed_matrix()),
            "\n  0.012500, -0.050000, 0.000000\n  0.100000, 0.200000, 0.300000\n  -0.000000, 1.000000, 2.000000"
        );
        let mut s = String::new();
        json_dumps(
            &dict(vec![
                ("mesh_min", pair_tuple(5., 5.)),
                ("mesh_max", pair_tuple(215.00000000000003, 220.)),
                ("z_positions", matrix_value(&m.get_probed_matrix(), false)),
            ]),
            &mut s,
        );
        assert_eq!(
            s,
            "{\"mesh_min\": [5.0, 5.0], \"mesh_max\": [215.00000000000003, 220.0], \"z_positions\": [[0.0125, -0.05, 0.0], [0.1, 0.2, 0.3], [-0.0, 1.0, 2.0]]}"
        );
        assert_eq!(matrix_repr(&[vec![0.1, -0.0], vec![]]), "[[0.1, -0.0], []]");
        assert_eq!(repr_points(&[[1., 2.5]], true), "[(1.0, 2.5)]");
    }

    #[test]
    fn move_splitter_follows_the_mesh() {
        let mut m = ZMesh::new(params(3, 3, 0, "direct", 20.)).unwrap();
        // a slope of 0.01 per mm along X
        m.build_mesh(vec![vec![0., 0.1, 0.2], vec![0., 0.1, 0.2], vec![0., 0.1, 0.2]])
            .unwrap();
        let mut s = MoveSplitter::new(0.025, 5.);
        s.initialize(Some(Rc::new(RefCell::new(m))), 0.);
        s.build_move([0., 0., 1., 0.], [20., 0., 1., 2.], 1.);
        let mut out = Vec::new();
        while !s.traverse_complete {
            out.push(s.split().unwrap().unwrap());
        }
        // checks every 5 mm: the offset changes by 0.05 each time, so every check splits
        assert_eq!(out.len(), 4);
        assert!(close(out[0][0], 5.) && close(out[0][2], 1.05) && close(out[0][3], 0.5));
        assert!(close(out[3][0], 20.) && close(out[3][2], 1.2) && close(out[3][3], 2.));
        assert_eq!(s.split().unwrap(), None);
    }
}
