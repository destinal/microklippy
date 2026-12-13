// Mesh bed levelling: Klipper's klippy/extras/bed_mesh.py, mainline v0.14
// (Copyright (C) 2018-2019 Eric Callahan <arksine.code@gmail.com>, GPLv3):
// the mesh and its move transform, BED_MESH_CALIBRATE with its probe manager
// (faulty regions, zero_reference_position, adaptive meshes, the rapid scan's
// path), the stored profiles and the bed_mesh/dump_mesh endpoint.
//
// Creality's bed_mesh.py on the K1 line (1.3.3.46) and the Nebula Pad line
// (1.1.0.x) is Klipper v0.11's with changes of its own. Both are switched by
// the profile (modules.md 3.2), each place marked with the profile(s) it is
// for (`profile.creality` throughout):
// - what clients see of Klipper v0.11: the "default" profile loaded at
//   connect (after the incompatible profiles are scheduled for removal), the
//   status's profile_name as the profile last loaded or saved,
//   relative_reference_index (option and parameter) in place of
//   zero_reference_position, BED_MESH_CALIBRATE's parameters as v0.11 has
//   them (no MESH_PPS, ADAPTIVE or rapid scan; the algorithm checked and the
//   points generated again only when a parameter changes them, with
//   "Generating new points..." and the points answered; faulty-region
//   substitutions kept from earlier runs), the probed matrix and the mesh's
//   bounds from the probed positions and the probe's offsets as v0.11
//   computes them (so the SAVE_CONFIG text is v0.11's), a faulty-region
//   point that misses its generated point as an error, the generated points
//   logged in full with the reference index, no ZFADE in BED_MESH_OFFSET and
//   no bed_mesh/dump_mesh endpoint;
// - Creality's own changes: the JSON error text of key43, BED_MESH_SAVE and
//   BED_MESH_RESTORE (a backup mesh), BED_MESH_SET_DISABLE and
//   BED_MESH_SET_ENABLE (registered by the first ZMesh made, and acting on
//   that mesh only, as in the Python), the webhooks endpoints get_mesh and
//   update_mesh (creality.rs routes them here), and BED_MESH_PROFILE LOAD of
//   an unknown profile answering instead of failing.
//
// Shape (modules.md 1.11): the state lives in `Printer::bed_mesh`; the
// functions take `&mut Printer` and borrow the state only between waits. A
// ZMesh is shared as Klippy shares the Python object (the current mesh, the
// backup, the move splitter and the SET_DISABLE command may all hold it).

use crate::api::dict;
use crate::gcode::GCmd;
use crate::klog;
use crate::printer::{PResult, Printer};
use crate::probe::{ProbePointsHelper, ProbeResult};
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

/// config.getfloat(key, None, minval=...): None when the option isn't given.
pub fn cfg_float_opt(cfg: &Config, sec: &str, key: &str, minval: Option<f64>) -> PResult<Option<f64>> {
    let v = cfg.get_opt_f64(sec, key)?;
    if let Some(v) = v {
        cfg.record(sec, key, Typed::Float(v));
        opt_limit(sec, key, v, minval, None, None)?;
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
    /// The profile it was loaded from or saved to ("adaptive-..." for an adaptive mesh).
    pub profile_name: String,
    /// Creality's BED_MESH_SET_DISABLE / _ENABLE (creality; always true on mainline)
    pub isenable: bool,
    pub probed_matrix: Option<Vec<Vec<f64>>>,
    pub mesh_matrix: Option<Vec<Vec<f64>>>,
    pub mesh_params: MeshParams,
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
    /// ZMesh(params, name): Printer::zmesh_new names an adaptive mesh and registers Creality's
    /// BED_MESH_SET_DISABLE/ENABLE.
    pub fn new(params: MeshParams, name: String) -> PResult<ZMesh> {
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
            profile_name: name,
            isenable: true,
            probed_matrix: None,
            mesh_matrix: None,
            mesh_params: params,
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
        msg.push_str(&format!("Mesh Average: {:.2}\n", self.get_z_average()?));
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
        // print_mesh(logging.debug): its average fails on an empty mesh
        self.get_z_average()?;
        Ok(())
    }

    /// set_zero_reference(): the mesh moved so that it is 0 at (xpos, ypos).
    pub fn set_zero_reference(&mut self, xpos: f64, ypos: f64) {
        let offset = self.calc_z(xpos, ypos);
        klog!("bed_mesh: setting zero reference at ({xpos:.2}, {ypos:.2}, {offset:.6})");
        for matrix in [&mut self.probed_matrix, &mut self.mesh_matrix].into_iter().flatten() {
            for row in matrix.iter_mut() {
                for z in row.iter_mut() {
                    *z -= offset;
                }
            }
        }
    }

    /// get_z_average(): the mesh's average, rounded to the nearest 100th. This should produce
    /// an offset that is divisible by common z step distances. (Klipper v0.11 keeps it from
    /// build_mesh() as avg_z; its mesh does not change after that, so the two agree.)
    pub fn get_z_average(&self) -> PResult<f64> {
        let Some(mm) = &self.mesh_matrix else { return Ok(0.) };
        let total = mm.iter().map(|x| x.iter().fold(0., |a, b| a + b)).fold(0., |a, b| a + b);
        let n: usize = mm.iter().map(|x| x.len()).sum();
        if n == 0 {
            return Err("float division by zero".into());
        }
        Ok(py_round(total / n as f64, 2))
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
        let axes_d: [f64; 4] = std::array::from_fn(|i| self.next_pos[i] - self.prev_pos[i]);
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
        #[allow(clippy::manual_range_contains)] // as bed_mesh.py: a NaN passes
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
    /// Klipper v0.11's relative_reference_index (creality)
    rri: Option<i64>,
    mesh_min: [f64; 2],
    mesh_max: [f64; 2],
    mesh: MeshConfig,
}

/// BedMeshError from generate_points(): key43 takes the profile's JSON text.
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
    adaptive_margin: f64,
    /// Klipper v0.11's relative_reference_index (creality; mainline has zero_reference_position)
    pub relative_reference_index: Option<i64>,
    pub mesh_config: MeshConfig,
    pub probe_mgr: ProbeManager,
    /// None for an adaptive mesh (not saved)
    profile_name: Option<String>,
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

/// The faulty_region_N_min/max options, validated against each other.
fn read_faulty_regions(cfg: &Config, sec: &str) -> PResult<Vec<([f64; 2], [f64; 2])>> {
    let mut faulty_regions: Vec<([f64; 2], [f64; 2])> = Vec::new();
    for i in 1..100 {
        let Some(start) = cfg_floatlist(cfg, sec, &format!("faulty_region_{i}_min"), Some(2))? else {
            break;
        };
        let k = format!("faulty_region_{i}_max");
        let end =
            cfg_floatlist(cfg, sec, &k, Some(2))?.ok_or_else(|| format!("Option '{k}' in section '{sec}' must be specified"))?;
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
    Ok(faulty_regions)
}

impl BedMeshCalibrate {
    /// print_generated_points(): the lines handed to print_func, up to an error if one comes.
    /// `truncate`: mainline's log at connect stops after 50 points.
    fn generated_points(&self, v011: bool, offsets: (f64, f64), truncate: bool, out: &mut Vec<String>) -> PResult<()> {
        let (x_offset, y_offset) = offsets;
        out.push("bed_mesh: generated points\nIndex |  Tool Adjusted  |   Probe".into());
        let points = &self.probe_mgr.base_points;
        for (i, [x, y]) in points.iter().enumerate() {
            // Klipper v0.11 lists every point (creality)
            if i >= 50 && truncate && !v011 {
                out.push(format!("...points {i} through {} truncated", points.len() - 1));
                break;
            }
            let adj_pt = format!("({:.1}, {:.1})", x - x_offset, y - y_offset);
            let mesh_pt = format!("({x:.1}, {y:.1})");
            out.push(format!("  {i:<4}| {adj_pt:<16}| {mesh_pt}"));
        }
        if v011 {
            // Klipper v0.11's reference index (creality)
            if let Some(rri) = self.relative_reference_index {
                let pt = pyget(points, rri).ok_or_else(index_err)?;
                out.push(format!(
                    "bed_mesh: relative_reference_index {rri} is ({:.2}, {:.2})",
                    pt[0], pt[1]
                ));
            }
        } else if let Some(zero_ref_pos) = self.probe_mgr.zero_ref_pos {
            out.push(format!(
                "bed_mesh: zero_reference_position is ({:.2}, {:.2})",
                zero_ref_pos[0], zero_ref_pos[1]
            ));
        }
        let substitutes = &self.probe_mgr.substitutes;
        if !substitutes.is_empty() {
            out.push("bed_mesh: faulty region points".into());
            for (i, v) in substitutes {
                let pt = points.get(*i).ok_or_else(index_err)?;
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

    /// probe_mgr.generate_points() with this calibration's mesh.
    fn generate_points(&mut self, probe_method: &str, v011: bool) -> Result<(), GenError> {
        let (mc, min, max, radius, origin) = (
            self.mesh_config.clone(),
            self.mesh_min,
            self.mesh_max,
            self.radius,
            self.origin,
        );
        self.probe_mgr
            .generate_points(&mc, min, max, radius, origin, probe_method, v011)
    }

    /// _dump_points(): logged when the probed points do not match the generated ones. Klipper
    /// v0.11 shows the generated points less the probe's offsets (creality).
    fn dump_points(&self, probed_pts: &[[f64; 3]], corrected_pts: &[[f64; 3]], v011_offsets: Option<[f64; 3]>) {
        let points = &self.probe_mgr.base_points;
        let max_len = points.len().max(probed_pts.len()).max(corrected_pts.len());
        klog!(
            "bed_mesh: calibration point dump\nIndex | {:<17}| {:<25}| Corrected Point",
            "Generated Point",
            "Probed Point"
        );
        let [ox, oy, _] = v011_offsets.unwrap_or([0.; 3]);
        for i in 0..max_len {
            let gen_pt = points
                .get(i)
                .map(|p| match v011_offsets {
                    Some(_) => format!("({:.2}, {:.2})", p[0] - ox, p[1] - oy),
                    None => format!("({:.2}, {:.2})", p[0], p[1]),
                })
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

// ---- ProbeManager

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ZrefMode {
    /// Zero reference disabled
    Disabled,
    /// Zero reference position within mesh
    InMesh,
    /// Zero reference position outside of mesh, probe needed
    Probe,
}

const MAX_HIT_DIST: f64 = 2.;
const MM_WIN_SPEED: f64 = 125.;

/// RapidScanHelper's settings.
pub struct RapidScanHelper {
    speed: f64,
    scan_height: f64,
}

pub struct ProbeManager {
    cfg_overshoot: f64,
    orig_mesh_min: [f64; 2],
    orig_mesh_max: [f64; 2],
    pub faulty_regions: Vec<([f64; 2], [f64; 2])>,
    overshoot: f64,
    pub zero_ref_pos: Option<[f64; 2]>,
    zref_mode: ZrefMode,
    pub base_points: Vec<[f64; 2]>,
    /// The points from the config: Klipper v0.11 goes back to them when BED_MESH_CALIBRATE
    /// changes nothing (creality).
    orig_points: Vec<[f64; 2]>,
    /// an OrderedDict: index -> substituted points
    pub substitutes: Vec<(usize, Vec<[f64; 2]>)>,
    is_round: bool,
    pub probe_helper: ProbePointsHelper,
    rapid_scan_helper: RapidScanHelper,
}

impl ProbeManager {
    #[allow(clippy::too_many_arguments)]
    fn generate_points(
        &mut self,
        mesh_config: &MeshConfig,
        mesh_min: [f64; 2],
        mesh_max: [f64; 2],
        radius: Option<f64>,
        origin: Option<[f64; 2]>,
        probe_method: &str,
        v011: bool,
    ) -> Result<(), GenError> {
        let x_cnt = mesh_config.x_count;
        let y_cnt = mesh_config.y_count;
        let [mut min_x, mut min_y] = mesh_min;
        let [mut max_x, mut max_y] = mesh_max;
        let x_dist = (max_x - min_x) / (x_cnt - 1) as f64;
        let y_dist = (max_y - min_y) / (y_cnt - 1) as f64;
        // floor distances down to next hundredth
        let x_dist = (x_dist * 100.).floor() / 100.;
        let mut y_dist = (y_dist * 100.).floor() / 100.;
        if x_dist < 1. || y_dist < 1. {
            return Err(GenError::TooClose);
        }
        if radius.is_some() {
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
                    // move in positive direction
                    min_x + j as f64 * x_dist
                } else {
                    // move in negative direction
                    max_x - j as f64 * x_dist
                };
                match (radius, origin) {
                    // rectangular bed, append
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
        self.zref_mode = match self.zero_ref_pos {
            // Zero Reference Disabled
            None => ZrefMode::Disabled,
            Some(_) if probe_method == "manual" => ZrefMode::Disabled,
            // Zero Reference position within mesh
            Some(z) if within(z, mesh_min, mesh_max, 0.) => ZrefMode::InMesh,
            // Zero Reference position outside of mesh
            Some(_) => ZrefMode::Probe,
        };
        self.base_points = points;
        // Klipper v0.11 keeps the substitutions of earlier runs (creality)
        if !v011 {
            self.substitutes.clear();
        }
        // adjust overshoot
        let og_min_x = self.orig_mesh_min[0];
        let og_max_x = self.orig_mesh_max[0];
        let add_ovs = pymin(pymax(0., min_x - og_min_x), pymax(0., og_max_x - max_x));
        self.overshoot = self.cfg_overshoot + add_ovs.floor();
        self.process_faulty_regions([min_x, min_y], [max_x, max_y], radius)
    }

    fn process_faulty_regions(&mut self, min_pt: [f64; 2], max_pt: [f64; 2], radius: Option<f64>) -> Result<(), GenError> {
        if self.faulty_regions.is_empty() {
            return Ok(());
        }
        // Cannot probe a reference within a faulty region
        if let (ZrefMode::Probe, Some(z)) = (self.zref_mode, self.zero_ref_pos) {
            for (min_c, max_c) in &self.faulty_regions {
                if within(z, *min_c, *max_c, 0.) {
                    return Err(GenError::Other(format!(
                        "bed_mesh: Cannot probe zero reference position at ({:.2}, {:.2}) as it is located within a faulty region. Check the value for option 'zero_reference_position'",
                        z[0], z[1]
                    )));
                }
            }
        }
        // Check to see if any points fall within faulty regions
        let mut last_y = self.base_points[0][1];
        let mut is_reversed = false;
        for (i, coord) in self.base_points.iter().enumerate() {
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
                match radius {
                    None => {
                        if within(ac, min_pt, max_pt, 0.000001) {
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
            match self.substitutes.iter_mut().find(|(k, _)| *k == i) {
                Some(slot) => slot.1 = valid_coords,
                None => self.substitutes.push((i, valid_coords)),
            }
        }
        Ok(())
    }

    /// get_std_path(): the points to probe, a faulty point replaced by its substitutes, and the
    /// zero reference last when it is outside the mesh. Klipper v0.11's _get_adjusted_points()
    /// splices the substitutes in their order (creality: they may include earlier runs').
    fn get_std_path(&self, v011: bool) -> Vec<[f64; 2]> {
        let mut path = Vec::new();
        if v011 {
            if self.substitutes.is_empty() {
                return self.base_points.clone();
            }
            let mut last_index = 0;
            for (i, pts) in &self.substitutes {
                path.extend(pyslice(&self.base_points, last_index, Some(*i)));
                path.extend(pts.iter().copied());
                // Add one to the last index to skip the point we are replacing
                last_index = i + 1;
            }
            path.extend(pyslice(&self.base_points, last_index, None));
            return path;
        }
        for (idx, pt) in self.base_points.iter().enumerate() {
            match self.substitutes.iter().find(|(k, _)| *k == idx) {
                Some((_, subs)) => path.extend(subs.iter().copied()),
                None => path.push(*pt),
            }
        }
        if let (ZrefMode::Probe, Some(z)) = (self.zref_mode, self.zero_ref_pos) {
            path.append(&mut vec![z]);
        }
        path
    }

    fn substitutes_of(&self, idx: usize) -> Option<&Vec<[f64; 2]>> {
        self.substitutes.iter().find(|(k, _)| *k == idx).map(|(_, v)| v)
    }

    /// iter_rapid_path(): the scan's moves, each with whether it takes a sample.
    fn iter_rapid_path(&self) -> Vec<([f64; 2], bool)> {
        let mut out = Vec::new();
        let Some(first) = self.base_points.first() else { return out };
        let mut ascnd_x = true;
        let mut last_base_pt = *first;
        let mut last_mv_pt = *first;
        // Generate initial move point
        if self.overshoot != 0. {
            let overshoot = pymin(8., self.overshoot);
            last_mv_pt = [last_base_pt[0] - overshoot, last_base_pt[1]];
            out.push((last_mv_pt, false));
        }
        for (idx, pt) in self.base_points.iter().enumerate() {
            // increasing Y indicates direction change
            let dir_change = !isclose(pt[1], last_base_pt[1], 1e-09, 1e-6);
            if self.substitutes_of(idx).is_some() {
                for (sub_pt, is_smp) in self.gen_faulty_path(last_mv_pt, idx, ascnd_x, dir_change) {
                    out.push((sub_pt, is_smp));
                    last_mv_pt = sub_pt;
                }
            } else {
                if dir_change {
                    for dpt in self.gen_dir_change(last_mv_pt, *pt, ascnd_x) {
                        out.push((dpt, false));
                    }
                }
                out.push((*pt, true));
                last_mv_pt = *pt;
            }
            last_base_pt = *pt;
            ascnd_x ^= dir_change;
        }
        if let (ZrefMode::Probe, Some(z)) = (self.zref_mode, self.zero_ref_pos) {
            if self.overshoot != 0. {
                let ovs = pymin(4., self.overshoot);
                let ovs = if ascnd_x { ovs } else { -ovs };
                out.push(([last_mv_pt[0] + ovs, last_mv_pt[1]], false));
            }
            out.push((z, true));
        }
        out
    }

    fn gen_faulty_path(&self, last_pt: [f64; 2], idx: usize, ascnd_x: bool, dir_change: bool) -> Vec<([f64; 2], bool)> {
        let mut out = Vec::new();
        let subs = self.substitutes_of(idx).cloned().unwrap_or_default();
        let sub_cnt = subs.len();
        if dir_change {
            for dpt in self.gen_dir_change(last_pt, subs[0], ascnd_x) {
                out.push((dpt, false));
            }
        }
        if self.is_round {
            // No faulty region path handling for round beds
            for pt in subs {
                out.push((pt, true));
            }
            return out;
        }
        // Check to see if this is the first corner
        let mut first_corner = false;
        let mut sorted_sub_idx: Vec<usize> = self.substitutes.iter().map(|(k, _)| *k).collect();
        sorted_sub_idx.sort();
        if sub_cnt == 2 && idx < sorted_sub_idx.len() {
            first_corner = sorted_sub_idx[idx] == idx;
        }
        out.push((subs[0], true));
        if sub_cnt == 1 {
            return out;
        }
        let (mut last_pt, mut next_pt) = (subs[0], subs[1]);
        if sub_cnt == 2 {
            if first_corner || dir_change {
                // horizontal move first
                out.push(([next_pt[0], last_pt[1]], false));
            } else {
                out.push(([last_pt[0], next_pt[1]], false));
            }
            out.push((next_pt, true));
        } else if sub_cnt >= 3 {
            if dir_change {
                // first move should be a vertical switch up.  If overshoot is available, simulate
                // another direction change.  Otherwise move inward 2 mm, then up through the
                // faulty region.
                if self.overshoot != 0. {
                    for dpt in self.gen_dir_change(last_pt, next_pt, ascnd_x) {
                        out.push((dpt, false));
                    }
                } else {
                    let shift = if ascnd_x { -2. } else { 2. };
                    out.push(([last_pt[0] + shift, last_pt[1]], false));
                    out.push(([last_pt[0] + shift, next_pt[1]], false));
                }
                out.push((next_pt, true));
                (last_pt, next_pt) = (subs[1], subs[2]);
            } else {
                // vertical move
                out.push(([last_pt[0], next_pt[1]], false));
                out.push((next_pt, true));
                (last_pt, next_pt) = (subs[1], subs[2]);
                if sub_cnt == 4 {
                    // Vertical switch up within faulty region
                    let shift = if ascnd_x { 2. } else { -2. };
                    out.push(([last_pt[0] + shift, last_pt[1]], false));
                    out.push(([next_pt[0] - shift, next_pt[1]], false));
                    out.push((next_pt, true));
                    (last_pt, next_pt) = (subs[2], subs[3]);
                }
            }
            // horizontal move before final point
            out.push(([next_pt[0], last_pt[1]], false));
            out.push((next_pt, true));
        }
        out
    }

    fn gen_dir_change(&self, last_pt: [f64; 2], next_pt: [f64; 2], ascnd_x: bool) -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        if self.overshoot == 0. {
            return out;
        }
        // overshoot X beyond the outer point
        let xdir: i64 = if ascnd_x { 1 } else { -1 };
        let overshoot = if self.overshoot >= 3. { 2. } else { self.overshoot };
        let ovr_pt = [last_pt[0] + overshoot * xdir as f64, last_pt[1]];
        out.push(ovr_pt);
        if self.overshoot < 3. {
            // No room to generate an arc, move up to next y
            out.push([next_pt[0] + overshoot * xdir as f64, next_pt[1]]);
            return out;
        }
        // generate arc
        const STEP_ANGLE: i64 = 3;
        const START_ANGLE: i64 = 270;
        let ydiff = (next_pt[1] - last_pt[1]).abs();
        let xdiff = (next_pt[0] - last_pt[0]).abs();
        let max_radius = pymin(self.overshoot - 2., 8.);
        let radius = pymin(ydiff / 2., max_radius);
        let origin = [ovr_pt[0], last_pt[1] + radius];
        let next_origin_y = next_pt[1] - radius;
        // determine angle
        let angle = if xdiff < 0.01 {
            // Move is aligned on the x-axis
            if next_origin_y - origin[1] < 0.05 {
                // The move can be completed in a single arc
                180
            } else {
                90
            }
        } else {
            let a = (ydiff / xdiff).atan().to_degrees() as i64;
            if (ascnd_x && next_pt[0] < last_pt[0]) || (!ascnd_x && next_pt[0] > last_pt[0]) {
                180 - a
            } else {
                a
            }
        };
        let count = angle.div_euclid(STEP_ANGLE);
        // Gen first arc
        let step = STEP_ANGLE * xdir;
        let start = START_ANGLE + step;
        gen_arc(origin, radius, start, step, count, &mut out);
        if angle == 180 {
            // arc complete
            return out;
        }
        // generate next arc
        let origin = [next_pt[0] + overshoot * xdir as f64, next_origin_y];
        // start at the angle where the last arc finished
        let start = START_ANGLE + count * step;
        // recalculate the count to make sure we generate a full 180 degrees.  Add a step for the
        // repeated connecting angle
        let count = 61 - count;
        gen_arc(origin, radius, start, step, count, &mut out);
        out
    }
}

/// _gen_arc(): a segment for every 3 degrees of travel.
fn gen_arc(origin: [f64; 2], radius: f64, start: i64, step: i64, count: i64, out: &mut Vec<[f64; 2]>) {
    let end = start + step * count;
    let mut angle = start;
    while (step > 0 && angle < end) || (step < 0 && angle > end) {
        let rad = (angle.rem_euclid(360) as f64).to_radians();
        let opp = rad.sin() * radius;
        let adj = rad.cos() * radius;
        out.push([origin[0] + adj, origin[1] + opp]);
        angle += step;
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
    /// Klipper v0.11's current_profile: the profile last loaded or saved (creality)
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
    /// Creality's BED_MESH_SAVE backup (creality)
    pub z_mesh_bak: Option<MeshRef>,
    pub horizontal_move_z: f64,
    pub fade_start: f64,
    pub fade_end: f64,
    pub fade_dist: f64,
    pub log_fade_complete: bool,
    pub base_fade_target: Option<f64>,
    pub fade_target: f64,
    /// BED_MESH_OFFSET ZFADE (mainline)
    pub tool_offset: f64,
    pub splitter: MoveSplitter,
    pub pmgr: ProfileManager,
    /// get_status()'s dict, rebuilt by update_status() only (as in the Python)
    pub status: Value,
    /// The ZMesh that Creality's BED_MESH_SET_DISABLE / _ENABLE were registered with (the first
    /// one made; creality).
    pub disable_target: Option<MeshRef>,
    pub enable_target: Option<MeshRef>,
}

impl BedMesh {
    fn get_z_factor(&self, z_pos: f64) -> f64 {
        let z_pos = z_pos + self.tool_offset;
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
    &mut p.bed_mesh.as_mut().expect("bed_mesh").bmc.probe_mgr.probe_helper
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
        let v011 = self.profile.creality;
        let cfg = &self.cfg;
        // BedMeshCalibrate
        let relative_reference_index = if v011 {
            // Klipper v0.11's reference index (creality)
            cfg_opt_int(cfg, sec, "relative_reference_index")?
        } else {
            None
        };
        let adaptive_margin = if v011 {
            0.
        } else {
            cfg.get_f64(sec, "adaptive_margin", Some(0.))?
        };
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
        // Klipper v0.11 reads the faulty regions here, mainline in its ProbeManager (the order
        // of their config errors)
        let mut faulty_regions = if v011 { read_faulty_regions(cfg, sec)? } else { Vec::new() };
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
            adaptive_margin,
            relative_reference_index,
            mesh_config,
            probe_mgr: ProbeManager {
                cfg_overshoot: 0.,
                orig_mesh_min: [min_x, min_y],
                orig_mesh_max: [max_x, max_y],
                faulty_regions: Vec::new(),
                overshoot: 0.,
                zero_ref_pos: None,
                zref_mode: ZrefMode::Disabled,
                base_points: Vec::new(),
                orig_points: Vec::new(),
                substitutes: Vec::new(),
                is_round: radius.is_some(),
                // made below
                probe_helper: ProbePointsHelper::placeholder(bmc_probe_finalize),
                rapid_scan_helper: RapidScanHelper {
                    speed: 50.,
                    scan_height: 5.,
                },
            },
            profile_name: Some("default".into()),
        };
        bmc.verify_algorithm()?;
        let handover = self.prtouch_handover();
        let cfg = &self.cfg;
        if !v011 {
            // ProbeManager(config, orig_config, probe_finalize)
            let pm = &mut bmc.probe_mgr;
            pm.cfg_overshoot = if cfg.get(sec, "scan_overshoot").is_some() {
                cfg_float(cfg, sec, "scan_overshoot", None, Some(1.), None, None)?
            } else {
                // getfloat("scan_overshoot", 0, minval=1.): the default is an int
                cfg.record(sec, "scan_overshoot", Typed::Int(0));
                0.
            };
            pm.overshoot = pm.cfg_overshoot;
            pm.zero_ref_pos = cfg_floatlist(cfg, sec, "zero_reference_position", Some(2))?.map(|v| [v[0], v[1]]);
            pm.probe_helper = ProbePointsHelper::new(cfg, sec, bmc_probe_finalize, Some(Vec::new()), handover)?;
            pm.probe_helper.use_xy_offsets(true);
            pm.rapid_scan_helper = RapidScanHelper {
                speed: cfg_float(cfg, sec, "speed", Some(50.), None, None, Some(0.))?,
                scan_height: cfg.get_f64(sec, "horizontal_move_z", Some(5.))?,
            };
            faulty_regions = read_faulty_regions(cfg, sec)?;
        }
        bmc.probe_mgr.faulty_regions = faulty_regions;
        if let Err(e) = bmc.generate_points("automatic", v011) {
            return Err(self.gen_error(e));
        }
        let path = bmc.probe_mgr.get_std_path(v011);
        if v011 {
            // Klipper v0.11: ProbePointsHelper(config, probe_finalize, adjusted points) (creality)
            bmc.probe_mgr.orig_points = bmc.probe_mgr.base_points.clone();
            let cfg = &self.cfg;
            bmc.probe_mgr.probe_helper = ProbePointsHelper::new(cfg, sec, bmc_probe_finalize, Some(path), handover)?;
            bmc.probe_mgr.probe_helper.use_xy_offsets(true);
        } else {
            // probe_helper.update_probe_points(path, 3)
            bmc.probe_mgr.probe_helper.probe_points = path;
        }
        bmc.probe_mgr.probe_helper.minimum_points(self, 3)?;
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
            tool_offset: 0.,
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
        if v011 {
            // Creality's backup mesh (creality)
            self.register_command("BED_MESH_SAVE", cmd_bed_mesh_save, false, Some("Save the Mesh to bak"))?;
            self.register_command(
                "BED_MESH_RESTORE",
                cmd_bed_mesh_restore,
                false,
                Some("Restore the bak Mesh to Mesh"),
            )?;
        }
        // webhooks: bed_mesh/dump_mesh (mainline) is klippy.rs's, Creality's get_mesh and
        // update_mesh creality.rs's (Printer::bed_mesh_dump_request, bed_mesh_get_mesh,
        // bed_mesh_update_mesh); the move transform: gcode.rs's gm_move_with_transform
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

    /// klippy:connect: the generated points to the log; Klipper v0.11 then runs
    /// ProfileManager.initialize() (creality).
    pub fn bed_mesh_connect(&mut self) -> PResult<()> {
        if self.bed_mesh.is_none() {
            return Ok(());
        }
        let v011 = self.profile.creality;
        let mut lines = Vec::new();
        let r = self
            .bm()
            .bmc
            .generated_points(v011, self.probe_xy_offsets(), true, &mut lines);
        for l in lines {
            klog!("{l}");
        }
        r?;
        if !v011 {
            return Ok(());
        }
        // ProfileManager.initialize(): Klipper v0.11 loads the "default" profile at connect
        // (creality). _check_incompatible_profiles()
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

    /// ZMesh(params, name): without a name an adaptive mesh's ("adaptive-" and the object's id).
    /// Creality's first ZMesh registers BED_MESH_SET_DISABLE/ENABLE (creality).
    fn zmesh_new(&mut self, params: MeshParams, name: Option<String>) -> PResult<MeshRef> {
        let m = Rc::new(RefCell::new(ZMesh::new(params, name.clone().unwrap_or_default())?));
        if name.is_none() {
            m.borrow_mut().profile_name = format!("adaptive-{:X}", Rc::as_ptr(&m) as usize);
        }
        if !self.profile.creality {
            return Ok(m);
        }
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
                    None => bm.fade_target = m.borrow().get_z_average()?,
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
        bm.tool_offset = 0.;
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
                let fade_z_pos = z + bm.tool_offset;
                if pymin(fade_z_pos, fade_z_pos - max_adj) >= bm.fade_end {
                    // Fade out is complete, no factor
                    factor = 0.;
                } else if pymax(fade_z_pos, fade_z_pos - max_adj) >= bm.fade_start {
                    // Likely in the process of fading out adjustment.  Because we don't yet know
                    // the gcode z position, use algebra to calculate the factor from the toolhead
                    // pos
                    factor = (bm.fade_end + bm.fade_target - fade_z_pos) / (bm.fade_dist - z_adj);
                    factor = constrain(factor, 0., 1.);
                }
                let final_z_adj = factor * z_adj + bm.fade_target;
                bm.last_position = [x, y, z - final_z_adj, e];
                bm.last_position.map(mm64_to_pos)
            }
        }
    }

    /// The Z that move() adds to the G-code position (x, y, z): the mesh at (x, y), faded by z,
    /// or the fade target where there is no mesh or the fade is complete. 0 without [bed_mesh].
    /// (Not in Klippy: used by the power-loss resume, which has to declare a raw Z.)
    pub fn bed_mesh_z_adjust(&self, x: f64, y: f64, z: f64) -> f64 {
        let Some(bm) = self.bed_mesh.as_ref() else {
            return 0.;
        };
        let factor = bm.get_z_factor(z);
        match &bm.z_mesh {
            Some(m) if factor != 0. => factor * (m.borrow().calc_z(x, y) - bm.fade_target) + bm.fade_target,
            _ => bm.fade_target,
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
            profile_name = if self.profile.creality {
                // Klipper v0.11: the profile last loaded or saved (creality)
                Value::from(bm.pmgr.current_profile.as_str())
            } else {
                Value::from(m.profile_name.as_str())
            };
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

    /// set_adaptive_mesh(): the mesh shrunk to the print's objects (exclude_object's) with
    /// ADAPTIVE=1 (mainline).
    fn bmc_set_adaptive_mesh(&mut self, g: &GCmd) -> PResult<bool> {
        if g.get_int(self, "ADAPTIVE", Some(0))? == 0 {
            return Ok(false);
        }
        let Some(eo) = self.exclude_object_status() else {
            self.respond_info("Exclude objects not enabled. Using full mesh...", true);
            return Ok(false);
        };
        let objects = crate::api::dict_get(&eo, "objects")
            .and_then(|o| o.iter_items())
            .unwrap_or_default();
        if objects.is_empty() {
            return Ok(false);
        }
        let margin = g.get_float(self, "ADAPTIVE_MARGIN", Some(self.bm().bmc.adaptive_margin))?;
        // List all exclude_object points by axis and iterate over all polygon points, and pick
        // the min and max or each axis
        let mut list_of_xs: Vec<f64> = Vec::new();
        let mut list_of_ys: Vec<f64> = Vec::new();
        self.respond_info(&format!("Found {} objects", objects.len()), true);
        for obj in &objects {
            let polygon = crate::api::dict_get(obj, "polygon")
                .and_then(|p| p.iter_items())
                .ok_or_else(|| "'polygon'".to_string())?;
            for point in polygon {
                let xy = point.iter_items().unwrap_or_default();
                let c = |i: usize| xy.get(i).and_then(|v| v.as_f64()).ok_or_else(index_err);
                list_of_xs.push(c(0)?);
                list_of_ys.push(c(1)?);
            }
        }
        let fmin = |v: &[f64]| v.iter().copied().reduce(pymin).ok_or("min() arg is an empty sequence");
        let fmax = |v: &[f64]| v.iter().copied().reduce(pymax).ok_or("max() arg is an empty sequence");
        // Define bounds of adaptive mesh area
        let mesh_min = [fmin(&list_of_xs)?, fmin(&list_of_ys)?];
        let mesh_max = [fmax(&list_of_xs)?, fmax(&list_of_ys)?];
        let mut adjusted_mesh_min = mesh_min.map(|x| x - margin);
        let mut adjusted_mesh_max = mesh_max.map(|x| x + margin);
        // Force margin to respect original mesh bounds
        let (orig_min, orig_max, x_count, y_count, radius) = {
            let b = &self.bm().bmc;
            (
                b.orig_config.mesh_min,
                b.orig_config.mesh_max,
                b.mesh_config.x_count,
                b.mesh_config.y_count,
                b.radius,
            )
        };
        adjusted_mesh_min[0] = pymax(adjusted_mesh_min[0], orig_min[0]);
        adjusted_mesh_min[1] = pymax(adjusted_mesh_min[1], orig_min[1]);
        adjusted_mesh_max[0] = pymin(adjusted_mesh_max[0], orig_max[0]);
        adjusted_mesh_max[1] = pymin(adjusted_mesh_max[1], orig_max[1]);
        let adjusted_mesh_size = [
            adjusted_mesh_max[0] - adjusted_mesh_min[0],
            adjusted_mesh_max[1] - adjusted_mesh_min[1],
        ];
        // Compute a ratio between the adapted and original sizes
        let ratio = [
            adjusted_mesh_size[0] / (orig_max[0] - orig_min[0]),
            adjusted_mesh_size[1] / (orig_max[1] - orig_min[1]),
        ];
        let tup = |v: [f64; 2]| Value::Tuple(Rc::new(vec![Value::Float(v[0]), Value::Float(v[1])])).repr();
        let lst = |v: [f64; 2]| Value::from(vec![Value::Float(v[0]), Value::Float(v[1])]).repr();
        self.respond_info(&format!("Original mesh bounds: ({},{})", tup(orig_min), tup(orig_max)), true);
        self.respond_info(&format!("Original probe count: ({x_count},{y_count})"), true);
        self.respond_info(
            &format!("Adapted mesh bounds: ({},{})", lst(adjusted_mesh_min), lst(adjusted_mesh_max)),
            true,
        );
        self.respond_info(&format!("Ratio: ({}, {})", float_repr(ratio[0]), float_repr(ratio[1])), true);
        let mut new_x_probe_count = (x_count as f64 * ratio[0]).ceil() as i64;
        let mut new_y_probe_count = (y_count as f64 * ratio[1]).ceil() as i64;
        // There is one case, where we may have to adjust the probe counts: axis0 < 4 and axis1 >
        // 6 (see _verify_algorithm).
        let mut min_num_of_probes = 3;
        if new_x_probe_count.max(new_y_probe_count) > 6 && new_x_probe_count.min(new_y_probe_count) < 4 {
            min_num_of_probes = 4;
        }
        new_x_probe_count = new_x_probe_count.max(min_num_of_probes);
        new_y_probe_count = new_y_probe_count.max(min_num_of_probes);
        self.respond_info(
            &format!("Adapted probe count: ({new_x_probe_count},{new_y_probe_count})"),
            true,
        );
        // If the adapted mesh size is too small, adjust it to something useful.
        let adjusted_mesh_size = [
            pymax(adjusted_mesh_size[0], new_x_probe_count as f64),
            pymax(adjusted_mesh_size[1], new_y_probe_count as f64),
        ];
        let b = &mut self.bm_mut().bmc;
        if let Some(r) = radius {
            let adapted_radius =
                (adjusted_mesh_size[0] * adjusted_mesh_size[0] + adjusted_mesh_size[1] * adjusted_mesh_size[1]).sqrt() / 2.;
            let adapted_origin = [
                adjusted_mesh_min[0] + adjusted_mesh_size[0] / 2.,
                adjusted_mesh_min[1] + adjusted_mesh_size[1] / 2.,
            ];
            let to_adapted_origin = (adapted_origin[0] * adapted_origin[0] + adapted_origin[1] * adapted_origin[1]).sqrt();
            // If the adapted mesh size is smaller than the default/full mesh, adjust the
            // parameters. Otherwise, just do the full mesh.
            if adapted_radius + to_adapted_origin < r {
                b.radius = Some(adapted_radius);
                b.origin = Some(adapted_origin);
                b.mesh_min = [-adapted_radius, -adapted_radius];
                b.mesh_max = [adapted_radius, adapted_radius];
                let mut new_probe_count = new_x_probe_count.max(new_y_probe_count);
                // Adaptive meshes require odd number of points
                new_probe_count += 1 - new_probe_count.rem_euclid(2);
                b.mesh_config.x_count = new_probe_count;
                b.mesh_config.y_count = new_probe_count;
            }
        } else {
            b.mesh_min = adjusted_mesh_min;
            b.mesh_max = adjusted_mesh_max;
            b.mesh_config.x_count = new_x_probe_count;
            b.mesh_config.y_count = new_y_probe_count;
        }
        b.profile_name = None;
        Ok(true)
    }

    /// update_config(): the mesh BED_MESH_CALIBRATE's parameters ask for, its points generated.
    fn bmc_update_config(&mut self, g: &GCmd) -> PResult<()> {
        let v011 = self.profile.creality;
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
        if v011 && g.has("RELATIVE_REFERENCE_INDEX") {
            // Klipper v0.11's reference index (creality)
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
        // MESH_PPS: mainline's (not in Klipper v0.11)
        if !v011 && g.has("MESH_PPS") {
            let (xpps, ypps) = parse_gcmd_pair(self, g, "MESH_PPS", Some(0))?;
            let mc = &mut self.bm_mut().bmc.mesh_config;
            mc.mesh_x_pps = xpps;
            mc.mesh_y_pps = ypps;
            need_cfg_update = true;
        }
        if g.has("ALGORITHM") {
            let a = g.get(self, "ALGORITHM", None)?.trim().to_lowercase();
            self.bm_mut().bmc.mesh_config.algo = a;
            need_cfg_update = true;
        }
        if v011 {
            return self.bmc_update_points_v011(need_cfg_update);
        }
        need_cfg_update |= self.bmc_set_adaptive_mesh(g)?;
        let probe_method = g.get(self, "METHOD", Some("automatic"))?;
        self.bm_mut().bmc.verify_algorithm()?;
        if let Err(e) = self.bm_mut().bmc.generate_points(&probe_method, false) {
            return Err(self.gen_error(e));
        }
        let path = self.bm().bmc.probe_mgr.get_std_path(false);
        self.pph_update_probe_points(bmc_helper, path, 3)?;
        if need_cfg_update {
            let items: Vec<String> = self
                .bm()
                .bmc
                .mesh_config
                .params()
                .iter()
                .map(|(k, v)| format!("{k}: {}", v.py_str()))
                .collect();
            klog!("Updated Mesh Configuration:\n{}", items.join("\n"));
        }
        Ok(())
    }

    /// Klipper v0.11's end of update_config() (creality): the algorithm checked and the points
    /// generated and answered only when a parameter changed them; otherwise the config's points
    /// again.
    fn bmc_update_points_v011(&mut self, need_cfg_update: bool) -> PResult<()> {
        if !need_cfg_update {
            let pm = &mut self.bm_mut().bmc.probe_mgr;
            pm.base_points = pm.orig_points.clone();
            let pts = pm.get_std_path(true);
            return self.pph_update_probe_points(bmc_helper, pts, 3);
        }
        self.bm_mut().bmc.verify_algorithm()?;
        if let Err(e) = self.bm_mut().bmc.generate_points("automatic", true) {
            return Err(self.gen_error(e));
        }
        self.respond_info("Generating new points...", true);
        let mut lines = Vec::new();
        let r = self
            .bm()
            .bmc
            .generated_points(true, self.probe_xy_offsets(), false, &mut lines);
        for l in lines {
            self.respond_info(&l, true);
        }
        r?;
        let pts = self.bm().bmc.probe_mgr.get_std_path(true);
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
        Ok(())
    }

    /// dump_calibration(gcmd): the calibration's points, settings and paths (mainline's
    /// bed_mesh/dump_mesh); parameters change the calibration as BED_MESH_CALIBRATE's do.
    fn bmc_dump_calibration(&mut self, g: Option<&GCmd>) -> PResult<Value> {
        if let Some(g) = g {
            if !g.params.is_empty() {
                self.bmc_update_config(g)?;
            }
        }
        let b = &self.bm().bmc;
        let pt = |p: &[f64; 2]| pair_tuple(p[0], p[1]);
        let mut cfg: Vec<(&str, Value)> = Vec::new();
        let params = b.mesh_config.params();
        for (k, v) in &params {
            cfg.push((k.as_str(), v.value()));
        }
        cfg.push(("mesh_min", pt(&b.mesh_min)));
        cfg.push(("mesh_max", pt(&b.mesh_max)));
        cfg.push(("origin", b.origin.as_ref().map(pt).unwrap_or(Value::None)));
        cfg.push(("radius", b.radius.map(Value::Float).unwrap_or(Value::None)));
        let pm = &b.probe_mgr;
        let points = Value::from(pm.base_points.iter().map(pt).collect::<Vec<_>>());
        let probe_path = Value::from(pm.get_std_path(false).iter().map(pt).collect::<Vec<_>>());
        let rapid_path = Value::from(
            pm.iter_rapid_path()
                .iter()
                .map(|(p, s)| Value::Tuple(Rc::new(vec![pt(p), Value::Bool(*s)])))
                .collect::<Vec<_>>(),
        );
        Ok(dict(vec![
            ("points", points),
            ("config", dict(cfg)),
            ("probe_path", probe_path),
            ("rapid_path", rapid_path),
        ]))
    }

    /// The bed_mesh/dump_mesh endpoint (mainline): the current mesh, the profiles and the
    /// calibration. With mesh_args it waits for the G-code mutex as Klippy does (Ok(None): it
    /// is answered later).
    pub fn bed_mesh_dump_request(&mut self, client: u64, id: &Value, params: &Value) -> PResult<Option<Value>> {
        let bm = self.bm();
        let current_mesh = match &bm.z_mesh {
            Some(m) => {
                let m = m.borrow();
                dict(vec![
                    ("name", Value::from(m.profile_name.as_str())),
                    ("probed_matrix", matrix_value(&m.get_probed_matrix(), false)),
                    ("mesh_matrix", matrix_value(&m.get_mesh_matrix(), false)),
                    ("mesh_params", params_value(&m.mesh_params)),
                ])
            }
            None => dict(vec![]),
        };
        let result = dict(vec![("current_mesh", current_mesh), ("profiles", bm.pmgr.profiles_value())]);
        let mesh_args = match crate::api::dict_get(params, "mesh_args") {
            None => dict(vec![]),
            Some(v @ Value::Dict(_)) => v,
            Some(_) => return Err(self.cx("key180", "Invalid Argument Type [mesh_args]", &["mesh_args"], None)),
        };
        let with_args = !mesh_args.is_empty();
        let arg = dict(vec![("result", result), ("mesh_args", mesh_args)]);
        if !with_args {
            return bed_mesh_dump_finish(self, &arg).map(Some);
        }
        if self.kx.mutex_held > 0 || !self.kx.pending.is_empty() {
            self.queue_call(bed_mesh_dump_finish, arg, (client, id.clone()));
            return Ok(None);
        }
        self.kx.mutex_held += 1;
        let r = bed_mesh_dump_finish(self, &arg);
        self.kx.mutex_held -= 1;
        r.map(Some)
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
        let creality = self.profile.creality;
        let pm = &mut self.bm_mut().pmgr;
        match pm.profiles.iter_mut().find(|(n, _)| n == prof_name) {
            Some(slot) => slot.1 = prof,
            None => pm.profiles.push((prof_name.to_string(), prof)),
        }
        if creality {
            // Klipper v0.11's current profile (creality)
            pm.current_profile = prof_name.to_string();
        }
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
            if self.profile.creality {
                // Creality's: an answer, not an error (creality)
                self.respond_info(&format!("bed_mesh: Unknown profile [{prof_name}]"), true);
                return Ok(());
            }
            return Err(format!("bed_mesh: Unknown profile [{prof_name}]"));
        };
        let z_mesh = self.zmesh_new(profile.mesh_params, Some(prof_name.to_string()))?;
        z_mesh.borrow_mut().build_mesh(profile.points)?;
        if self.profile.creality {
            // Klipper v0.11's current profile (creality)
            self.bm_mut().pmgr.current_profile = prof_name.to_string();
        }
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

    // ---- Creality's webhooks (creality)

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

    // ---- RapidScanHelper (mainline)

    /// ProbeManager.start_probe(): a rapid scan with METHOD=rapid_scan on a scanning probe (an
    /// eddy current probe, which microklippy has not), else the probe helper (Klipper v0.11 has
    /// only the helper: creality).
    fn bmc_start_probe(&mut self, g: &mut GCmd) -> PResult<()> {
        if !self.profile.creality {
            let method = g.get(self, "METHOD", Some("automatic"))?.to_lowercase();
            let can_scan = self.probe.as_ref().is_some_and(|p| p.name.starts_with("probe_eddy_current"));
            if method == "rapid_scan" && can_scan {
                return self.rapid_scan(g);
            }
        }
        self.pph_start_probe(bmc_helper, g)
    }

    /// perform_rapid_scan()
    fn rapid_scan(&mut self, g: &mut GCmd) -> PResult<()> {
        let (def_speed, def_height) = {
            let r = &self.bm().bmc.probe_mgr.rapid_scan_helper;
            (r.speed, r.scan_height)
        };
        let speed = g.get_float(self, "SCAN_SPEED", Some(def_speed))?;
        let scan_height = g.get_float(self, "HORIZONTAL_MOVE_Z", Some(def_height))?;
        self.respond_info(&format!("Beginning rapid surface scan at height {scan_height:.2}..."), true);
        // Calculate time window around which a sample is valid.  Current assumption is anything
        // within 2mm is usable, so: window = 2 / max_speed
        //
        // TODO: validate maximum speed allowed based on sample rate of probe Scale the hit
        // distance window for speeds lower than 125mm/s.  The lower the speed the less the
        // window shrinks.
        let scale = pymax(0., 1. - speed / MM_WIN_SPEED) + 1.;
        let hit_dist = pymin(MAX_HIT_DIST, scale * speed / MM_WIN_SPEED);
        let half_window = hit_dist / speed;
        self.respond_info(
            &format!(
                "Sample hit distance +/- {hit_dist:.4}mm, time window +/- ms {:.4}",
                half_window * 1000.
            ),
            true,
        );
        let sample_time = float_repr(half_window * 2.);
        match g.params.iter_mut().find(|(k, _)| k == "SAMPLE_TIME") {
            Some(slot) => slot.1 = sample_time,
            None => g.params.push(("SAMPLE_TIME".into(), sample_time)),
        }
        self.rapid_raise_tool(g, scan_height)?;
        self.probe_start_session()?;
        let offsets = self.probe_get_offsets();
        let mut initial_move = true;
        let path = self.bm().bmc.probe_mgr.iter_rapid_path();
        for (pos, is_probe_pt) in path {
            let pos = [pos[0] - offsets[0], pos[1] - offsets[1]];
            self.manual_move([Some(pos[0]), Some(pos[1]), None], speed)?;
            if initial_move {
                initial_move = false;
                self.rapid_move_to_scan_height(g, scan_height)?;
            }
            if is_probe_pt {
                self.probe_session_run(g, None)?;
            }
        }
        let results = self.probe_pull_results();
        self.get_last_move_time();
        let finalize = bmc_helper(self).finalize_callback;
        finalize(self, results)?;
        self.probe_end_session()
    }

    /// _raise_tool(): if the nozzle is below scan height raise the tool
    fn rapid_raise_tool(&mut self, g: &GCmd, scan_height: f64) -> PResult<()> {
        let cur_z = pos_mm(self.th.commanded_pos[2]);
        if cur_z >= scan_height {
            return Ok(());
        }
        let lift_speed = self.probe_get_params(Some(g))?.lift_speed;
        // the configured scan height, as mainline has it
        let z = self.bm().bmc.probe_mgr.rapid_scan_helper.scan_height + 0.5;
        self.manual_move([None, None, Some(z)], lift_speed)
    }

    /// _move_to_scan_height()
    fn rapid_move_to_scan_height(&mut self, g: &GCmd, scan_height: f64) -> PResult<()> {
        let time_window = g.get_float(self, "SAMPLE_TIME", None)?;
        let pp = self.probe_get_params(Some(g))?;
        self.manual_move([None, None, Some(scan_height + 0.5)], pp.lift_speed)?;
        self.manual_move([None, None, Some(scan_height)], pp.probe_speed)?;
        self.dwell(mkl_time::secs(time_window / 2. + 0.01));
        Ok(())
    }
}

/// The rest of bed_mesh/dump_mesh, under the G-code mutex when it has mesh_args.
fn bed_mesh_dump_finish(p: &mut Printer, arg: &Value) -> PResult<Value> {
    let mut result = crate::api::dict_get(arg, "result").unwrap_or_else(|| dict(vec![]));
    let mesh_args = crate::api::dict_get(arg, "mesh_args").unwrap_or_else(|| dict(vec![]));
    // gcode.create_gcode_command("", "", mesh_args): the names as given
    let gcmd = match &mesh_args {
        Value::Dict(d) if !d.is_empty() => Some(GCmd {
            command: String::new(),
            commandline: String::new(),
            params: d.iter().map(|(k, v)| (k.to_py_str(), v.to_py_str())).collect(),
            arg: 0,
        }),
        _ => None,
    };
    let calibration = p.bmc_dump_calibration(gcmd.as_ref())?;
    crate::api::dict_set(&mut result, "calibration", calibration);
    let offsets = match &p.probe {
        None => Value::from(vec![Value::Int(0), Value::Int(0), Value::Int(0)]),
        Some(_) => Value::Tuple(Rc::new(p.probe_get_offsets().iter().map(|v| Value::Float(*v)).collect())),
    };
    crate::api::dict_set(&mut result, "probe_offsets", offsets);
    let th = p.status("toolhead", crate::clock::now()).unwrap_or_else(|| dict(vec![]));
    for k in ["axis_minimum", "axis_maximum"] {
        let v = crate::api::dict_get(&th, k).unwrap_or(Value::None);
        crate::api::dict_set(&mut result, k, v);
    }
    Ok(result)
}

/// BedMeshCalibrate.probe_finalize(): ProbePointsHelper's finalize callback. Mainline reads where
/// the nozzle meets the bed (the results' bed_* fields); Klipper v0.11 read the probe's own
/// positions and added the probe's offsets itself, with its own rounding (creality: the test_*
/// fields and the helper's offsets, so the numbers come out as v0.11's).
fn bmc_probe_finalize(p: &mut Printer, results: Vec<ProbeResult>) -> PResult<bool> {
    let v011 = p.profile.creality;
    let offsets = bmc_helper(p).probe_offsets;
    let v011_offsets = v011.then_some(offsets);
    let mut z_offset = 0.;
    let mut positions: Vec<[f64; 3]> = if v011 {
        // Klipper v0.11 (creality)
        z_offset = offsets[2];
        results
            .iter()
            .map(|r| [py_round(r.test_x, 2), py_round(r.test_y, 2), r.test_z])
            .collect()
    } else {
        results
            .iter()
            .map(|r| [py_round(r.bed_x, 2), py_round(r.bed_y, 2), r.bed_z])
            .collect()
    };
    let b = &p.bm().bmc;
    let pm = &b.probe_mgr;
    if !v011 && pm.zref_mode == ZrefMode::Probe {
        let ref_pos = positions.pop().ok_or("pop from empty list")?;
        klog!(
            "bed_mesh: z-offset replaced with probed z value at position ({:.2}, {:.2}, {:.6})",
            ref_pos[0],
            ref_pos[1],
            ref_pos[2]
        );
        z_offset = ref_pos[2];
    }
    let base_points = &pm.base_points;
    let mut params = b.mesh_config.params();
    {
        // Klipper v0.11 takes the bounds from the probed positions and the probe's offsets
        // (creality), mainline from the generated points
        let (src, add): (Vec<[f64; 2]>, [f64; 2]) = if v011 {
            (positions.iter().map(|q| [q[0], q[1]]).collect(), [offsets[0], offsets[1]])
        } else {
            (base_points.clone(), [0., 0.])
        };
        if src.is_empty() {
            return Err("min() arg is an empty sequence".into());
        }
        // min()/max() with a key: the first of the smallest/largest
        let first_by = |k: usize, max: bool| {
            let mut best = src[0];
            for q in &src[1..] {
                if (max && q[k] > best[k]) || (!max && q[k] < best[k]) {
                    best = *q;
                }
            }
            best[k]
        };
        let bound = |v: f64, a: f64| if v011 { v + a } else { v };
        param_set(&mut params, "min_x", PVal::Float(bound(first_by(0, false), add[0])));
        param_set(&mut params, "max_x", PVal::Float(bound(first_by(0, true), add[0])));
        param_set(&mut params, "min_y", PVal::Float(bound(first_by(1, false), add[1])));
        param_set(&mut params, "max_y", PVal::Float(bound(first_by(1, true), add[1])));
    }
    let x_cnt = b.mesh_config.x_count;
    let y_cnt = b.mesh_config.y_count;

    let substitutes = &pm.substitutes;
    let probed_pts = positions.clone();
    if !substitutes.is_empty() {
        // Replace substituted points with the original generated point.  Its Z Value is the
        // average probed Z of the substituted points.
        let mut corrected_pts: Vec<[f64; 3]> = Vec::new();
        let mut idx_offset: usize = 0;
        let mut start_idx = 0;
        for (i, pts) in substitutes {
            let gp = base_points.get(*i).ok_or_else(index_err)?;
            // Klipper v0.11 less the probe's offsets (creality)
            let fpt = if v011 {
                [gp[0] - offsets[0], gp[1] - offsets[1]]
            } else {
                [gp[0], gp[1]]
            };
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
        if v011 {
            // Klipper v0.11 validates the corrected positions here, against the generated
            // points less the probe's offsets (creality)
            if base_points.len() != corrected_pts.len() {
                b.dump_points(&positions, &corrected_pts, v011_offsets);
                return Err(format!(
                    "bed_mesh: invalid position list size, generated count: {}, probed count: {}",
                    base_points.len(),
                    corrected_pts.len()
                ));
            }
            for (gen_pt, probed) in base_points.iter().zip(corrected_pts.iter()) {
                let off_pt = [gen_pt[0] - offsets[0], gen_pt[1] - offsets[1]];
                if !isclose(off_pt[0], probed[0], 1e-09, 0.1) || !isclose(off_pt[1], probed[1], 1e-09, 0.1) {
                    b.dump_points(&positions, &corrected_pts, v011_offsets);
                    return Err(format!(
                        "bed_mesh: point mismatch, orig = ({:.2}, {:.2}), probed = ({:.2}, {:.2})",
                        off_pt[0], off_pt[1], probed[0], probed[1]
                    ));
                }
            }
        }
        positions = corrected_pts;
    }

    let mut probed_matrix: Vec<Vec<f64>> = Vec::new();
    let mut row: Vec<f64> = Vec::new();
    if v011 {
        // Klipper v0.11: the rows follow the probed positions (creality)
        if let Some(rri) = b.relative_reference_index {
            // zero out probe z offset and set offset relative to reference index
            z_offset = pyget(&positions, rri).ok_or_else(index_err)?[2];
        }
        let mut prev_pos = *positions.first().ok_or_else(index_err)?;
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
    } else {
        // validate length of result
        if base_points.len() != positions.len() {
            b.dump_points(&probed_pts, &positions, None);
            return Err(format!(
                "bed_mesh: invalid position list size, generated count: {}, probed count: {}",
                base_points.len(),
                positions.len()
            ));
        }
        let mut prev_pos = *base_points.first().ok_or_else(index_err)?;
        for (pos, result) in base_points.iter().zip(positions.iter()) {
            let offset_pos = pos;
            if !isclose(offset_pos[0], result[0], 1e-09, 0.5) || !isclose(offset_pos[1], result[1], 1e-09, 0.5) {
                klog!(
                    "bed_mesh: point deviation > .5mm: orig pt = ({:.2}, {:.2}), probed pt = ({:.2}, {:.2})",
                    offset_pos[0],
                    offset_pos[1],
                    result[0],
                    result[1]
                );
            }
            let z_pos = result[2] - z_offset;
            if !isclose(pos[1], prev_pos[1], 1e-09, 0.1) {
                // y has changed, append row and start new
                probed_matrix.push(std::mem::take(&mut row));
            }
            if pos[0] > prev_pos[0] {
                // probed in the positive direction
                row.push(z_pos);
            } else {
                // probed in the negative direction
                row.insert(0, z_pos);
            }
            prev_pos = *pos;
        }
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

    let profile_name = b.profile_name.clone();
    let zero_ref = match (pm.zref_mode, pm.zero_ref_pos) {
        (ZrefMode::InMesh, Some(z)) if !v011 => Some(z),
        _ => None,
    };
    let z_mesh = p.zmesh_new(params, profile_name.clone())?;
    z_mesh.borrow_mut().build_mesh(probed_matrix)?;
    if let Some(z) = zero_ref {
        // The reference can be anywhere in the mesh, therefore it is necessary to set the
        // reference after the initial mesh is generated to lookup the correct z value.
        z_mesh.borrow_mut().set_zero_reference(z[0], z[1]);
    }
    p.bed_mesh_set_mesh(Some(z_mesh))?;
    p.respond_info("Mesh Bed Leveling Complete", true);
    if let Some(name) = profile_name {
        p.pmgr_save_profile(&name);
    }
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
    let r = p.bmc_start_probe(g);
    p.prtouch_mesh_begin(false);
    r
}

fn cmd_bed_mesh_output(p: &mut Printer, g: &mut GCmd) -> PResult<()> {
    if g.get_int(p, "PGP", Some(0))? != 0 {
        // Print Generated Points instead of mesh
        let mut lines = Vec::new();
        let r = p
            .bm()
            .bmc
            .generated_points(p.profile.creality, p.probe_xy_offsets(), false, &mut lines);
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
    // ZFADE: mainline's (not in Klipper v0.11: creality)
    if !p.profile.creality {
        if let Some(tool_offset) = g.get_opt_float(p, "ZFADE")? {
            p.bm_mut().tool_offset = tool_offset;
        }
    }
    p.reset_last_position();
    Ok(())
}

/// Creality's BED_MESH_SAVE (creality)
fn cmd_bed_mesh_save(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let bm = p.bm_mut();
    if bm.z_mesh.is_some() {
        bm.z_mesh_bak = bm.z_mesh.clone();
    }
    Ok(())
}

/// Creality's BED_MESH_RESTORE (creality)
fn cmd_bed_mesh_restore(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let bak = p.bm().z_mesh_bak.clone();
    p.bed_mesh_set_mesh(bak)
}

/// Creality's BED_MESH_SET_DISABLE (creality): bound to the first ZMesh made, as Klippy's bound
/// method is.
fn cmd_bed_mesh_set_disable(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    if let Some(m) = p.bed_mesh.as_ref().and_then(|b| b.disable_target.clone()) {
        m.borrow_mut().isenable = false;
    }
    Ok(())
}

/// Creality's BED_MESH_SET_ENABLE (creality)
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
pub(crate) mod tests {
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

    pub(crate) fn test_printer(cfg_text: &str, profile_id: &str) -> Printer {
        let cfg = Config::parse(cfg_text, &mut |_| Err("no includes".into())).unwrap();
        let (mtx, mrx) = std::sync::mpsc::channel();
        let (ptx, prx) = std::sync::mpsc::channel();
        Box::leak(Box::new((mrx, ptx)));
        let shared = std::sync::Arc::new(std::sync::Mutex::new(crate::msgs::Shared::default()));
        let profile = crate::creality::Profile::choose(Some(profile_id), cfg_text);
        Printer::new(cfg, mtx, prx, shared, profile)
    }

    const OFFSETS: [f64; 3] = [-12.3, 17.65, 2.137];

    /// A probe result for each probe point, as the helper's travel would give them.
    fn fake_results(p: &mut Printer) -> Vec<crate::probe::ProbeResult> {
        let pts = bmc_helper(p).probe_points.clone();
        pts.iter()
            .enumerate()
            .map(|(i, pt)| {
                let k = i as f64;
                let test = [
                    pt[0] - OFFSETS[0] + 0.0049 * (k % 3.),
                    pt[1] - OFFSETS[1] - 0.0031 * (k % 2.),
                    2.137 + 0.0173 * ((k * 1.7).sin()) - 0.0041 * k,
                ];
                crate::probe::ProbeResult::new(test, OFFSETS)
            })
            .collect()
    }

    const CFG_PLAIN: &str =
        "[bed_mesh]\nspeed: 150\nmesh_min: 5,5\nmesh_max: 215,215\nprobe_count: 5,5\nalgorithm: bicubic\nmesh_pps: 2,2\n";
    const CFG_RRI: &str = "[bed_mesh]\nspeed: 150\nmesh_min: 5,5\nmesh_max: 215,215\nprobe_count: 5,5\nalgorithm: bicubic\nmesh_pps: 2,2\nrelative_reference_index: 12\nfaulty_region_1_min: 100,100\nfaulty_region_1_max: 120,120\n";

    /// The probed matrix, mesh parameters and SAVE_CONFIG settings Klipper v0.11's
    /// probe_finalize gave before the rebase onto mainline (taken from the earlier port), for a
    /// 5x5 mesh with probe offsets; the second also with a reference index and a faulty region.
    const V011_ORACLE: [(&str, [&str; 3]); 2] = [
        (
            CFG_PLAIN,
            [
                r#"[[0.0, 0.013055801220827501, -0.012620861065064215, -0.02831659400427, -0.007851839025302176], [-0.03003638808484066, -0.017936500602982353, -0.0393937720417008, -0.03670783209536843, -0.006686172951613667], [-0.05763217660951625, -0.047677683146585714, -0.03190358282753181, -0.055179413100836516, -0.07421211311136888], [-0.06452142751050438, -0.08640064128348657, -0.07983152598155563, -0.050388576033442156, -0.05528829047541661], [-0.07284686953012365, -0.10183723342272, -0.09529781870595411, -0.07724911483092223, -0.09769600664784717]]"#,
                r#"[("x_count", Int(5)), ("y_count", Int(5)), ("mesh_x_pps", Int(2)), ("mesh_y_pps", Int(2)), ("algo", Str("bicubic")), ("tension", Float(0.2)), ("min_x", Float(5.0)), ("max_x", Float(215.01)), ("min_y", Float(4.999999999999998)), ("max_y", Float(215.0))]"#,
                r#"[("bed_mesh default", [("version", "1"), ("points", "\n  0.000000, 0.013056, -0.012621, -0.028317, -0.007852\n  -0.030036, -0.017937, -0.039394, -0.036708, -0.006686\n  -0.057632, -0.047678, -0.031904, -0.055179, -0.074212\n  -0.064521, -0.086401, -0.079832, -0.050389, -0.055288\n  -0.072847, -0.101837, -0.095298, -0.077249, -0.097696"), ("x_count", "5"), ("y_count", "5"), ("mesh_x_pps", "2"), ("mesh_y_pps", "2"), ("algo", "bicubic"), ("tension", "0.2"), ("min_x", "5.0"), ("max_x", "215.01"), ("min_y", "4.999999999999998"), ("max_y", "215.0")])]"#,
            ],
        ),
        (
            CFG_RRI,
            [
                r#"[[0.054145849878788344, 0.06720165109961584, 0.04152498881372413, 0.025829255874518342, 0.04629401085348617], [0.024109461793947684, 0.03620934927580599, 0.01475207783708754, 0.017438017783419912, 0.04745967692717468], [-0.0034863267307279067, 0.006468166732202629, 0.0, 0.0037572738453461874, -0.025685676102767285], [-0.041151968827165764, -0.047691383543931654, -0.018701019651335304, -0.010375577631716038, -0.032254791404698224], [-0.023103264952133884, -0.04355015676905882, -0.06558644662518054, -0.0487175704161551, -0.040284729062228575]]"#,
                r#"[("x_count", Int(5)), ("y_count", Int(5)), ("mesh_x_pps", Int(2)), ("mesh_y_pps", Int(2)), ("algo", Str("bicubic")), ("tension", Float(0.2)), ("min_x", Float(5.0)), ("max_x", Float(215.01)), ("min_y", Float(4.999999999999998)), ("max_y", Float(215.0))]"#,
                r#"[("bed_mesh default", [("version", "1"), ("points", "\n  0.054146, 0.067202, 0.041525, 0.025829, 0.046294\n  0.024109, 0.036209, 0.014752, 0.017438, 0.047460\n  -0.003486, 0.006468, 0.000000, 0.003757, -0.025686\n  -0.041152, -0.047691, -0.018701, -0.010376, -0.032255\n  -0.023103, -0.043550, -0.065586, -0.048718, -0.040285"), ("x_count", "5"), ("y_count", "5"), ("mesh_x_pps", "2"), ("mesh_y_pps", "2"), ("algo", "bicubic"), ("tension", "0.2"), ("min_x", "5.0"), ("max_x", "215.01"), ("min_y", "4.999999999999998"), ("max_y", "215.0")])]"#,
            ],
        ),
    ];

    #[test]
    fn creality_probe_finalize_is_klipper_v011s() {
        for (cfg, [probed, params, pending]) in V011_ORACLE {
            for profile in ["creality-k1/1.3.3", "creality-nebula/1.1.0"] {
                let mut p = test_printer(cfg, profile);
                p.load_bed_mesh("bed_mesh").unwrap();
                bmc_helper(&mut p).probe_offsets = OFFSETS;
                p.bm_mut().bmc.profile_name = Some("default".into());
                let res = fake_results(&mut p);
                assert!(!bmc_probe_finalize(&mut p, res).unwrap());
                let m = p.bm().z_mesh.clone().unwrap();
                let m = m.borrow();
                assert_eq!(format!("{:?}", m.probed_matrix.as_ref().unwrap()), probed);
                assert_eq!(format!("{:?}", m.mesh_params), params);
                assert_eq!(format!("{:?}", p.cfg_pending), pending);
                assert_eq!(status_name(&p), "default");
            }
        }
    }

    fn status_name(p: &Printer) -> String {
        crate::api::dict_get(&p.bm().status, "profile_name").unwrap().to_py_str()
    }

    fn calibrate_cmd() -> GCmd {
        GCmd {
            command: "BED_MESH_CALIBRATE".into(),
            commandline: "BED_MESH_CALIBRATE".into(),
            params: Vec::new(),
            arg: 0,
        }
    }

    /// Mainline's results: probed off the generated points a little, bed z = index / 8.
    fn mainline_results(p: &mut Printer, offsets: [f64; 3]) -> Vec<ProbeResult> {
        let pts = bmc_helper(p).probe_points.clone();
        pts.iter()
            .enumerate()
            .map(|(i, pt)| {
                let test = [
                    pt[0] - offsets[0] + 0.3,
                    pt[1] - offsets[1] - 0.2,
                    i as f64 * 0.125 + offsets[2],
                ];
                ProbeResult::new(test, offsets)
            })
            .collect()
    }

    const CFG_SMALL: &str = "[bed_mesh]\nmesh_min: 10,10\nmesh_max: 30,30\nprobe_count: 3,3\nmesh_pps: 0\n";

    #[test]
    fn mainline_probe_finalize_with_zero_reference_in_the_mesh() {
        let cfg = format!("{CFG_SMALL}zero_reference_position: 20,20\n");
        let mut p = test_printer(&cfg, "mainline");
        p.load_bed_mesh("bed_mesh").unwrap();
        p.bmc_update_config(&calibrate_cmd()).unwrap();
        assert_eq!(p.bm().bmc.probe_mgr.zref_mode, ZrefMode::InMesh);
        assert_eq!(bmc_helper(&mut p).probe_points.len(), 9);
        let res = mainline_results(&mut p, [-5., 3., 1.5]);
        assert!(!bmc_probe_finalize(&mut p, res).unwrap());
        let m = p.bm().z_mesh.clone().unwrap();
        let m = m.borrow();
        // rows by Y, X ascending (the middle row was probed from the right); 0 at (20, 20)
        assert_eq!(
            m.probed_matrix.as_ref().unwrap(),
            &vec![vec![-0.5, -0.375, -0.25], vec![0.125, 0., -0.125], vec![0.25, 0.375, 0.5]]
        );
        // the bounds are the generated points', not the probed ones
        assert_eq!(
            format!("{:?}", m.mesh_params),
            r#"[("x_count", Int(3)), ("y_count", Int(3)), ("mesh_x_pps", Int(0)), ("mesh_y_pps", Int(0)), ("algo", Str("direct")), ("tension", Float(0.2)), ("min_x", Float(10.0)), ("max_x", Float(30.0)), ("min_y", Float(10.0)), ("max_y", Float(30.0))]"#
        );
        assert_eq!(m.profile_name, "default");
        assert_eq!(
            p.cfg_pending[0].1[1],
            (
                "points".to_string(),
                "\n  -0.500000, -0.375000, -0.250000\n  0.125000, 0.000000, -0.125000\n  0.250000, 0.375000, 0.500000"
                    .to_string()
            )
        );
        assert_eq!(status_name(&p), "default");
    }

    #[test]
    fn mainline_probes_a_zero_reference_outside_the_mesh_last() {
        let cfg = format!("{CFG_SMALL}zero_reference_position: 5,5\n");
        let mut p = test_printer(&cfg, "mainline");
        p.load_bed_mesh("bed_mesh").unwrap();
        p.bmc_update_config(&calibrate_cmd()).unwrap();
        assert_eq!(p.bm().bmc.probe_mgr.zref_mode, ZrefMode::Probe);
        let pts = bmc_helper(&mut p).probe_points.clone();
        assert_eq!(pts.len(), 10);
        assert_eq!(pts[9], [5., 5.]);
        let res = mainline_results(&mut p, [0., 0., 2.]);
        assert!(!bmc_probe_finalize(&mut p, res).unwrap());
        let m = p.bm().z_mesh.clone().unwrap();
        // less the reference's z (9 / 8)
        assert_eq!(
            m.borrow().probed_matrix.as_ref().unwrap(),
            &vec![
                vec![-1.125, -1., -0.875],
                vec![-0.5, -0.625, -0.75],
                vec![-0.375, -0.25, -0.125]
            ]
        );
        // with METHOD=manual the reference is not probed
        let mut g = calibrate_cmd();
        g.params.push(("METHOD".into(), "manual".into()));
        p.bmc_update_config(&g).unwrap();
        assert_eq!(p.bm().bmc.probe_mgr.zref_mode, ZrefMode::Disabled);
        assert_eq!(bmc_helper(&mut p).probe_points.len(), 9);
    }

    const CFG_STORED: &str = "[bed_mesh]\nmesh_min: 10,10\nmesh_max: 30,30\nprobe_count: 3,3\n\n[bed_mesh default]\nversion: 1\npoints:\n  0.1, 0.2, 0.3\n  0.1, 0.2, 0.3\n  0.1, 0.2, 0.3\nx_count: 3\ny_count: 3\nmesh_x_pps: 0\nmesh_y_pps: 0\nalgo: direct\ntension: 0.2\nmin_x: 10.0\nmax_x: 30.0\nmin_y: 10.0\nmax_y: 30.0\n";

    #[test]
    fn the_default_profile_is_loaded_at_connect_on_creality_only() {
        for (profile, loaded) in [
            ("creality-k1/1.3.3", true),
            ("creality-nebula/1.1.0", true),
            ("mainline", false),
        ] {
            let mut p = test_printer(CFG_STORED, profile);
            p.load_bed_mesh("bed_mesh").unwrap();
            assert_eq!(p.bm().pmgr.profiles.len(), 1);
            p.bed_mesh_connect().unwrap();
            assert_eq!(p.bm().z_mesh.is_some(), loaded, "{profile}");
            assert_eq!(status_name(&p), if loaded { "default" } else { "" });
        }
    }

    /// The power-loss resume declares raw Z = G-code Z + bed_mesh_z_adjust(): get_position()
    /// must take that raw Z back to the same G-code Z, with the fade too.
    #[test]
    fn z_adjust_is_what_get_position_takes_off() {
        let cfg = CFG_STORED.replace("probe_count: 3,3\n", "probe_count: 3,3\nfade_start: 1\nfade_end: 10\n");
        for profile in ["creality-k1/1.3.3", "creality-nebula/1.1.0"] {
            let mut p = test_printer(&cfg, profile);
            p.load_bed_mesh("bed_mesh").unwrap();
            assert_eq!(p.bed_mesh_z_adjust(20., 20., 1.), 0.);
            p.pmgr_load_profile("default").unwrap();
            assert!(close(p.bm().fade_target, 0.2));
            for (x, y, z, adj) in [
                (10., 20., 1.0, 0.1),
                (30., 20., 0.4, 0.3),
                (25., 12., 1.0, 0.25),
                (30., 20., 5.5, 0.25),
                (30., 20., 12., 0.2),
            ] {
                let a = p.bed_mesh_z_adjust(x, y, z);
                assert!((a - adj).abs() < 1e-9, "({x}, {y}, {z}): {a}");
                p.th.commanded_pos = [x, y, z + a, 0.].map(mm64_to_pos);
                let g = pos_mm(p.bed_mesh_get_position()[2]);
                assert!((g - z).abs() < 1e-6, "({x}, {y}, {z}): {g}");
            }
        }
    }

    #[test]
    fn profile_switches() {
        for creality in [true, false] {
            let mut p = test_printer(CFG_STORED, if creality { "creality-k1/1.3.3" } else { "mainline" });
            p.load_bed_mesh("bed_mesh").unwrap();
            // an unknown profile: Creality answers, mainline fails
            assert_eq!(p.pmgr_load_profile("nope").is_ok(), creality);
            // Creality's commands
            for c in ["BED_MESH_SAVE", "BED_MESH_RESTORE"] {
                assert_eq!(p.gcode.cmds.contains_key(c), creality);
            }
            p.pmgr_load_profile("default").unwrap();
            for c in ["BED_MESH_SET_DISABLE", "BED_MESH_SET_ENABLE"] {
                assert_eq!(p.gcode.cmds.contains_key(c), creality);
            }
            // a mesh saved under another name: v0.11's status names the profile saved last,
            // mainline's the mesh's own
            p.pmgr_save_profile("other");
            assert_eq!(status_name(&p), if creality { "other" } else { "default" });
            // the dump endpoint is mainline's
            assert_eq!(p.endpoint_names().iter().any(|e| e == "bed_mesh/dump_mesh"), !creality);
        }
    }

    #[test]
    fn dump_mesh_answers_the_calibration() {
        let mut p = test_printer(CFG_STORED, "mainline");
        p.load_bed_mesh("bed_mesh").unwrap();
        p.pmgr_load_profile("default").unwrap();
        let r = p.bed_mesh_dump_request(0, &Value::None, &dict(vec![])).unwrap().unwrap();
        let cur = crate::api::dict_get(&r, "current_mesh").unwrap();
        assert_eq!(crate::api::dict_get(&cur, "name").unwrap().to_py_str(), "default");
        let cal = crate::api::dict_get(&r, "calibration").unwrap();
        assert_eq!(crate::api::dict_get(&cal, "probe_path").unwrap().len(), Some(9));
        // no overshoot: the rapid path is the points themselves
        assert_eq!(crate::api::dict_get(&cal, "rapid_path").unwrap().len(), Some(9));
        assert_eq!(crate::api::dict_get(&r, "probe_offsets").unwrap().repr(), "[0, 0, 0]");
        // mesh_args change the calibration as BED_MESH_CALIBRATE's parameters do
        let args = dict(vec![("mesh_args", dict(vec![("PROBE_COUNT", Value::from("5,3"))]))]);
        let r = p.bed_mesh_dump_request(0, &Value::None, &args).unwrap().unwrap();
        let cal = crate::api::dict_get(&r, "calibration").unwrap();
        assert_eq!(crate::api::dict_get(&cal, "points").unwrap().len(), Some(15));
    }

    #[test]
    fn rapid_path_overshoots_at_the_turns() {
        let cfg = format!("{CFG_SMALL}scan_overshoot: 8\n");
        let mut p = test_printer(&cfg, "mainline");
        p.load_bed_mesh("bed_mesh").unwrap();
        let path = p.bm().bmc.probe_mgr.iter_rapid_path();
        // a lead-in 8 mm before the first point, then the nine samples with arcs between rows
        assert_eq!(path[0], ([2., 10.], false));
        assert_eq!(path.iter().filter(|(_, s)| *s).count(), 9);
        let samples: Vec<[f64; 2]> = path.iter().filter(|(_, s)| *s).map(|(q, _)| *q).collect();
        assert_eq!(samples, p.bm().bmc.probe_mgr.base_points);
        // the first turn: 2 mm past (30, 10), then a half circle of radius 5 up to y = 20
        assert_eq!(path[4], ([32., 10.], false));
        let arc: Vec<[f64; 2]> = path[5..].iter().take_while(|(_, s)| !*s).map(|(q, _)| *q).collect();
        assert_eq!(arc.len(), 60);
        for q in &arc {
            assert!((((q[0] - 32.).powi(2) + (q[1] - 15.).powi(2)).sqrt() - 5.).abs() < 1e-9);
        }
    }

    #[test]
    fn lagrange_reproduces_a_quadratic() {
        // probes at 0, 1, 2 on both axes; z = x^2 + y. Lagrange through three points is exact
        // for this surface: at x=0.5 the weights are 0.375, 0.75, -0.125 -> 0.25.
        let mut m = ZMesh::new(params(3, 3, 1, "lagrange", 2.), "default".into()).unwrap();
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
        assert_eq!(m.get_z_average().unwrap(), py_round(sum / 25., 2));
        assert_eq!(m.get_z_range(), (0., 6.));
    }

    #[test]
    fn bicubic_matches_hand_computed_spline() {
        // probes at x = 0..3 with z = x^2 on every row, 1 point between probes, tension 0.2:
        // x index 1 (t=.5, p = 0, 0, 1, 4): 0.5 + 0.025 - 0.1 = 0.425
        // x index 3 (p = 0, 1, 4, 9): 0.5 + 2 + 0.1 - 0.2 = 2.4
        // x index 5 (p = 1, 4, 9, 9): 2 + 4.5 + 0.2 - 0.125 = 6.575
        let mut m = ZMesh::new(params(4, 4, 1, "bicubic", 3.), "default".into()).unwrap();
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
        let mut m = ZMesh::new(params(3, 3, 0, "direct", 2.), "default".into()).unwrap();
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
        let mut m = ZMesh::new(params(3, 3, 0, "direct", 2.), "default".into()).unwrap();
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
        let mut m = ZMesh::new(params(3, 3, 0, "direct", 20.), "default".into()).unwrap();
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
