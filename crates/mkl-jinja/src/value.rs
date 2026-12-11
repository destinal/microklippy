// Values with Python's semantics: what a Jinja2 template in Klipper computes
// with (Klipper evaluates its macros in Python).

use crate::pyfmt::float_repr;
use alloc::rc::Rc;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::cell::RefCell;
use core::fmt::Write;

/// An object whose attributes and items are looked up when the template asks
/// (a status object, a named tuple).
pub trait Object {
    fn get_attr(&self, name: &str) -> Option<Value>;
    fn get_item(&self, key: &Value) -> Option<Value> {
        match key {
            Value::Str(s) => self.get_attr(s),
            _ => None,
        }
    }
    /// Python's repr() of it.
    fn repr(&self) -> String;
    /// Its items in order, if it can be iterated.
    fn items(&self) -> Option<Vec<Value>> {
        None
    }
}

#[derive(Clone, Default)]
pub enum Value {
    /// A name the template looked up that does not exist (Jinja's Undefined).
    #[default]
    Undefined,
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(Rc<str>),
    List(Rc<Vec<Value>>),
    /// A tuple: as a list, but shown with round brackets.
    Tuple(Rc<Vec<Value>>),
    /// A dictionary, in insertion order as Python keeps it.
    Dict(Rc<Vec<(Value, Value)>>),
    /// Jinja's namespace(): a dictionary whose attributes may be set.
    Namespace(Rc<RefCell<Vec<(String, Value)>>>),
    Obj(Rc<dyn Object>),
    /// The printer's objects (Klipper's GetStatusWrapper): looked up through the host.
    Printer,
}

impl core::fmt::Debug for Value {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(&self.repr())
    }
}

impl From<&str> for Value {
    fn from(s: &str) -> Self {
        Value::Str(Rc::from(s))
    }
}
impl From<String> for Value {
    fn from(s: String) -> Self {
        Value::Str(Rc::from(s.as_str()))
    }
}
impl From<i64> for Value {
    fn from(v: i64) -> Self {
        Value::Int(v)
    }
}
impl From<f64> for Value {
    fn from(v: f64) -> Self {
        Value::Float(v)
    }
}
impl From<bool> for Value {
    fn from(v: bool) -> Self {
        Value::Bool(v)
    }
}
impl From<Vec<Value>> for Value {
    fn from(v: Vec<Value>) -> Self {
        Value::List(Rc::new(v))
    }
}

impl Value {
    pub fn str(s: &str) -> Value {
        Value::from(s)
    }

    pub fn dict(items: Vec<(&str, Value)>) -> Value {
        Value::Dict(Rc::new(items.into_iter().map(|(k, v)| (Value::from(k), v)).collect()))
    }

    pub fn is_undefined(&self) -> bool {
        matches!(self, Value::Undefined)
    }

    pub fn type_name(&self) -> &'static str {
        match self {
            Value::Undefined => "Undefined",
            Value::None => "NoneType",
            Value::Bool(_) => "bool",
            Value::Int(_) => "int",
            Value::Float(_) => "float",
            Value::Str(_) => "str",
            Value::List(_) => "list",
            Value::Tuple(_) => "tuple",
            Value::Dict(_) => "dict",
            Value::Namespace(_) => "Namespace",
            Value::Obj(_) | Value::Printer => "object",
        }
    }

    /// Python's truth value.
    pub fn truthy(&self) -> bool {
        match self {
            Value::Undefined | Value::None => false,
            Value::Bool(b) => *b,
            Value::Int(i) => *i != 0,
            Value::Float(f) => *f != 0.0,
            Value::Str(s) => !s.is_empty(),
            Value::List(l) | Value::Tuple(l) => !l.is_empty(),
            Value::Dict(d) => !d.is_empty(),
            Value::Namespace(_) | Value::Obj(_) | Value::Printer => true,
        }
    }

    /// The number, if it is one (bool counts as int, as in Python).
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Bool(b) => Some(*b as i64 as f64),
            Value::Int(i) => Some(*i as f64),
            Value::Float(f) => Some(*f),
            _ => None,
        }
    }

    pub fn as_int(&self) -> Option<i64> {
        match self {
            Value::Bool(b) => Some(*b as i64),
            Value::Int(i) => Some(*i),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }

    /// Python's str().
    pub fn to_py_str(&self) -> String {
        match self {
            Value::Undefined => String::new(),
            Value::Str(s) => s.to_string(),
            _ => self.repr(),
        }
    }

    /// Python's repr().
    pub fn repr(&self) -> String {
        let mut out = String::new();
        self.write_repr(&mut out);
        out
    }

    fn write_repr(&self, out: &mut String) {
        match self {
            Value::Undefined => {}
            Value::None => out.push_str("None"),
            Value::Bool(true) => out.push_str("True"),
            Value::Bool(false) => out.push_str("False"),
            Value::Int(i) => {
                let _ = write!(out, "{i}");
            }
            Value::Float(f) => out.push_str(&float_repr(*f)),
            Value::Str(s) => str_repr(s, out),
            Value::List(l) => {
                out.push('[');
                for (i, v) in l.iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    v.write_repr(out);
                }
                out.push(']');
            }
            Value::Tuple(l) => {
                out.push('(');
                for (i, v) in l.iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    v.write_repr(out);
                }
                if l.len() == 1 {
                    out.push(',');
                }
                out.push(')');
            }
            Value::Dict(d) => {
                out.push('{');
                for (i, (k, v)) in d.iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    k.write_repr(out);
                    out.push_str(": ");
                    v.write_repr(out);
                }
                out.push('}');
            }
            Value::Namespace(n) => {
                out.push_str("<Namespace {");
                for (i, (k, v)) in n.borrow().iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    str_repr(k, out);
                    out.push_str(": ");
                    v.write_repr(out);
                }
                out.push_str("}>");
            }
            Value::Obj(o) => out.push_str(&o.repr()),
            Value::Printer => out.push_str("<GetStatusWrapper>"),
        }
    }

    /// A dictionary's value for a key, comparing as Python does.
    pub fn dict_get(d: &[(Value, Value)], key: &Value) -> Option<Value> {
        d.iter().find(|(k, _)| py_eq(k, key)).map(|(_, v)| v.clone())
    }

    /// The items of a list, tuple, dictionary (its keys) or string (its characters).
    pub fn iter_items(&self) -> Option<Vec<Value>> {
        match self {
            Value::List(l) | Value::Tuple(l) => Some(l.as_ref().clone()),
            Value::Dict(d) => Some(d.iter().map(|(k, _)| k.clone()).collect()),
            Value::Str(s) => Some(s.chars().map(|c| Value::from(c.encode_utf8(&mut [0; 4]) as &str)).collect()),
            Value::Obj(o) => o.items(),
            _ => None,
        }
    }

    pub fn len(&self) -> Option<usize> {
        match self {
            Value::List(l) | Value::Tuple(l) => Some(l.len()),
            Value::Dict(d) => Some(d.len()),
            Value::Str(s) => Some(s.chars().count()),
            Value::Namespace(n) => Some(n.borrow().len()),
            Value::Obj(o) => o.items().map(|i| i.len()),
            _ => None,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == Some(0)
    }
}

/// Python's repr() of a string: single quotes unless it holds one and no double quote.
pub fn str_repr(s: &str, out: &mut String) {
    let q = if s.contains('\'') && !s.contains('"') { '"' } else { '\'' };
    out.push(q);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c == q => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 || c as u32 == 0x7f => {
                let _ = write!(out, "\\x{:02x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push(q);
}

/// Python's ==.
pub fn py_eq(a: &Value, b: &Value) -> bool {
    use Value::*;
    match (a, b) {
        (Undefined, Undefined) | (None, None) | (Printer, Printer) => true,
        (Str(x), Str(y)) => x == y,
        (List(x), List(y)) | (Tuple(x), Tuple(y)) => x.len() == y.len() && x.iter().zip(y.iter()).all(|(p, q)| py_eq(p, q)),
        (Dict(x), Dict(y)) => {
            x.len() == y.len() && x.iter().all(|(k, v)| Value::dict_get(y, k).is_some_and(|w| py_eq(v, &w)))
        }
        (Namespace(x), Namespace(y)) => Rc::ptr_eq(x, y),
        (Obj(x), Obj(y)) => Rc::ptr_eq(x, y),
        _ => match (a.as_f64(), b.as_f64()) {
            (Some(x), Some(y)) => {
                // ints compare exactly
                match (a.as_int(), b.as_int()) {
                    (Some(i), Some(j)) => i == j,
                    _ => x == y,
                }
            }
            _ => false,
        },
    }
}

/// Python's ordering for <, <=, >, >=; None where Python raises TypeError.
pub fn py_cmp(a: &Value, b: &Value) -> Option<core::cmp::Ordering> {
    use Value::*;
    match (a, b) {
        (Str(x), Str(y)) => Some(x.as_ref().cmp(y.as_ref())),
        (List(x), List(y)) | (Tuple(x), Tuple(y)) => {
            for (p, q) in x.iter().zip(y.iter()) {
                if !py_eq(p, q) {
                    return py_cmp(p, q);
                }
            }
            Some(x.len().cmp(&y.len()))
        }
        _ => match (a.as_int(), b.as_int()) {
            (Some(i), Some(j)) => Some(i.cmp(&j)),
            _ => match (a.as_f64(), b.as_f64()) {
                (Some(x), Some(y)) => x.partial_cmp(&y),
                _ => Option::None,
            },
        },
    }
}
