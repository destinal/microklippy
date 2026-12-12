// Rendering: the tree evaluated with Python's semantics, as Jinja2 does it
// for Klipper's macros.

use crate::parse::{BinOp, CmpOp, Expr, Node, Target};
use crate::pyfmt::{float_repr, parse_py_float, parse_py_int, percent_format};
use crate::value::{py_cmp, py_eq, Value};
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::rc::Rc;
use alloc::string::{String, ToString};
use alloc::vec;
use alloc::vec::Vec;
use core::cell::RefCell;

/// What a template may ask of the program that renders it.
pub trait Env {
    /// The status of the printer object `name` (printer.NAME, printer["NAME"]), or None.
    fn status(&mut self, name: &str) -> Option<Value>;
    /// A function the engine does not provide itself (action_respond_info, ...); None if unknown.
    fn call(&mut self, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> Option<Result<Value, Error>>;
}

/// An error while rendering: the Python exception's class and message, as
/// Klipper reports them ("Error evaluating 'NAME': CLASS: MESSAGE").
#[derive(Debug, Clone, PartialEq)]
pub struct Error {
    pub class: String,
    pub msg: String,
}

impl Error {
    pub fn new(class: &str, msg: impl Into<String>) -> Self {
        Error {
            class: class.into(),
            msg: msg.into(),
        }
    }
    fn type_err(msg: impl Into<String>) -> Self {
        Error::new("TypeError", msg)
    }
    fn undefined(msg: impl Into<String>) -> Self {
        Error::new("jinja2.exceptions.UndefinedError", msg)
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{}: {}", self.class, self.msg)
    }
}

type R<T> = Result<T, Error>;

pub(crate) struct Ctx<'a> {
    scopes: Vec<Vec<(String, Value)>>,
    globals: &'a BTreeMap<String, Value>,
    env: &'a mut dyn Env,
    status_cache: BTreeMap<String, Option<Value>>,
}

impl<'a> Ctx<'a> {
    pub(crate) fn new(globals: &'a BTreeMap<String, Value>, env: &'a mut dyn Env) -> Self {
        Ctx {
            scopes: vec![Vec::new()],
            globals,
            env,
            status_cache: BTreeMap::new(),
        }
    }

    fn lookup(&self, name: &str) -> Value {
        for s in self.scopes.iter().rev() {
            if let Some((_, v)) = s.iter().rev().find(|(k, _)| k == name) {
                return v.clone();
            }
        }
        self.globals.get(name).cloned().unwrap_or(Value::Undefined)
    }

    fn assign(&mut self, name: &str, v: Value) {
        let s = self.scopes.last_mut().unwrap();
        if let Some(slot) = s.iter_mut().find(|(k, _)| k == name) {
            slot.1 = v;
        } else {
            s.push((name.to_string(), v));
        }
    }

    fn printer_status(&mut self, name: &str) -> Option<Value> {
        let key = name.trim().to_string();
        if let Some(v) = self.status_cache.get(&key) {
            return v.clone();
        }
        let v = self.env.status(&key);
        self.status_cache.insert(key, v.clone());
        v
    }

    pub(crate) fn render(&mut self, nodes: &[Node], out: &mut String) -> R<()> {
        for n in nodes {
            match n {
                Node::Text(t) => out.push_str(t),
                Node::Output(e) => {
                    let v = self.eval(e)?;
                    out.push_str(&v.to_py_str());
                }
                Node::Set(t, e) => {
                    let v = self.eval(e)?;
                    match t {
                        Target::Name(n) => self.assign(n, v),
                        Target::Attr(n, a) => match self.lookup(n) {
                            Value::Namespace(ns) => {
                                let mut m = ns.borrow_mut();
                                if let Some(slot) = m.iter_mut().find(|(k, _)| k == a) {
                                    slot.1 = v;
                                } else {
                                    m.push((a.clone(), v));
                                }
                            }
                            _ => {
                                return Err(Error::new(
                                    "jinja2.exceptions.TemplateRuntimeError",
                                    "cannot assign attribute on non-namespace object",
                                ))
                            }
                        },
                        Target::Tuple(names) => {
                            let items = v
                                .iter_items()
                                .ok_or_else(|| Error::type_err("cannot unpack non-iterable object"))?;
                            if items.len() != names.len() {
                                return Err(Error::new("ValueError", "wrong number of values to unpack"));
                            }
                            for (n, v) in names.iter().zip(items) {
                                self.assign(n, v);
                            }
                        }
                    }
                }
                Node::If(branches, else_body) => {
                    let mut done = false;
                    for (c, body) in branches {
                        if self.eval(c)?.truthy() {
                            self.render(body, out)?;
                            done = true;
                            break;
                        }
                    }
                    if !done {
                        self.render(else_body, out)?;
                    }
                }
                Node::For {
                    vars,
                    iter,
                    filter,
                    body,
                    else_body,
                } => {
                    let it = self.eval(iter)?;
                    let items = match &it {
                        Value::Undefined => Vec::new(),
                        _ => it
                            .iter_items()
                            .ok_or_else(|| Error::type_err(format!("'{}' object is not iterable", it.type_name())))?,
                    };
                    // the filter applies before loop.* is counted
                    let mut kept = Vec::new();
                    for item in items {
                        if let Some(f) = filter {
                            self.scopes.push(Vec::new());
                            self.bind(vars, item.clone())?;
                            let ok = self.eval(f);
                            self.scopes.pop();
                            if !ok?.truthy() {
                                continue;
                            }
                        }
                        kept.push(item);
                    }
                    if kept.is_empty() {
                        self.render(else_body, out)?;
                        continue;
                    }
                    let n = kept.len() as i64;
                    for (i, item) in kept.into_iter().enumerate() {
                        let i = i as i64;
                        self.scopes.push(Vec::new());
                        let lp = Value::dict(vec![
                            ("index", Value::Int(i + 1)),
                            ("index0", Value::Int(i)),
                            ("revindex", Value::Int(n - i)),
                            ("revindex0", Value::Int(n - i - 1)),
                            ("first", Value::Bool(i == 0)),
                            ("last", Value::Bool(i == n - 1)),
                            ("length", Value::Int(n)),
                        ]);
                        self.assign("loop", lp);
                        let r = self.bind(vars, item).and_then(|_| self.render(body, out));
                        self.scopes.pop();
                        r?;
                    }
                }
            }
        }
        Ok(())
    }

    fn bind(&mut self, vars: &[String], item: Value) -> R<()> {
        if vars.len() == 1 {
            self.assign(&vars[0], item);
            return Ok(());
        }
        let parts = item
            .iter_items()
            .ok_or_else(|| Error::type_err("cannot unpack non-iterable object"))?;
        if parts.len() != vars.len() {
            return Err(Error::new("ValueError", "wrong number of values to unpack"));
        }
        for (v, p) in vars.iter().zip(parts) {
            self.assign(v, p);
        }
        Ok(())
    }

    fn eval(&mut self, e: &Expr) -> R<Value> {
        Ok(match e {
            Expr::Const(v) => v.clone(),
            Expr::Name(n) => self.lookup(n),
            Expr::List(items) => Value::List(Rc::new(self.eval_all(items)?)),
            Expr::Tuple(items) => Value::Tuple(Rc::new(self.eval_all(items)?)),
            Expr::Dict(items) => {
                let mut d: Vec<(Value, Value)> = Vec::new();
                for (k, v) in items {
                    let k = self.eval(k)?;
                    let v = self.eval(v)?;
                    if let Some(slot) = d.iter_mut().find(|(x, _)| py_eq(x, &k)) {
                        slot.1 = v;
                    } else {
                        d.push((k, v));
                    }
                }
                Value::Dict(Rc::new(d))
            }
            Expr::Attr(obj, name) => {
                let o = self.eval(obj)?;
                self.get_attr(&o, name)?
            }
            Expr::Item(obj, key) => {
                let o = self.eval(obj)?;
                let k = self.eval(key)?;
                self.get_item(&o, &k)?
            }
            Expr::Slice(obj, a, b) => {
                let o = self.eval(obj)?;
                let a = match a {
                    Some(x) => self.eval(x)?.as_int(),
                    None => None,
                };
                let b = match b {
                    Some(x) => self.eval(x)?.as_int(),
                    None => None,
                };
                slice(&o, a, b)?
            }
            Expr::Call(f, args, kw) => self.call(f, args, kw)?,
            Expr::Filter(v, name, args, kw) => {
                let v = self.eval(v)?;
                let args = self.eval_all(args)?;
                let kw = self.eval_kw(kw)?;
                filter(name, v, &args, &kw)?
            }
            Expr::Test(v, name, args, neg) => {
                let v = self.eval(v)?;
                let args = self.eval_all(args)?;
                let r = self.test(name, &v, &args)?;
                Value::Bool(r != *neg)
            }
            Expr::Unary(op, v) => {
                let v = self.eval(v)?;
                match (op, &v) {
                    ('-', Value::Int(i)) => Value::Int(-i),
                    ('-', Value::Bool(b)) => Value::Int(-(*b as i64)),
                    ('-', Value::Float(f)) => Value::Float(-f),
                    ('+', Value::Int(_)) | ('+', Value::Float(_)) => v,
                    ('+', Value::Bool(b)) => Value::Int(*b as i64),
                    (_, Value::Undefined) => return Err(Error::undefined("value is undefined")),
                    _ => {
                        return Err(Error::type_err(format!(
                            "bad operand type for unary {op}: '{}'",
                            v.type_name()
                        )))
                    }
                }
            }
            Expr::Not(v) => Value::Bool(!self.eval(v)?.truthy()),
            Expr::And(a, b) => {
                let a = self.eval(a)?;
                if !a.truthy() {
                    a
                } else {
                    self.eval(b)?
                }
            }
            Expr::Or(a, b) => {
                let a = self.eval(a)?;
                if a.truthy() {
                    a
                } else {
                    self.eval(b)?
                }
            }
            Expr::Bin(op, a, b) => {
                let a = self.eval(a)?;
                let b = self.eval(b)?;
                binop(*op, &a, &b)?
            }
            Expr::Cmp(first, rest) => {
                let mut left = self.eval(first)?;
                for (op, e) in rest {
                    let right = self.eval(e)?;
                    if !self.compare(*op, &left, &right)? {
                        return Ok(Value::Bool(false));
                    }
                    left = right;
                }
                Value::Bool(true)
            }
            Expr::Cond(c, a, b) => {
                if self.eval(c)?.truthy() {
                    self.eval(a)?
                } else {
                    match b {
                        Some(b) => self.eval(b)?,
                        None => Value::Undefined,
                    }
                }
            }
        })
    }

    fn eval_all(&mut self, items: &[Expr]) -> R<Vec<Value>> {
        items.iter().map(|e| self.eval(e)).collect()
    }

    fn eval_kw(&mut self, kw: &[(String, Expr)]) -> R<Vec<(String, Value)>> {
        kw.iter().map(|(k, e)| Ok((k.clone(), self.eval(e)?))).collect()
    }

    fn get_attr(&mut self, o: &Value, name: &str) -> R<Value> {
        Ok(match o {
            Value::Printer => self.printer_status(name).unwrap_or(Value::Undefined),
            Value::Dict(d) => Value::dict_get(d, &Value::from(name)).unwrap_or(Value::Undefined),
            Value::Namespace(n) => n
                .borrow()
                .iter()
                .find(|(k, _)| k == name)
                .map(|(_, v)| v.clone())
                .unwrap_or(Value::Undefined),
            Value::Obj(ob) => ob.get_attr(name).unwrap_or(Value::Undefined),
            Value::Undefined => return Err(Error::undefined(format!("'{name}' is undefined"))),
            _ => Value::Undefined,
        })
    }

    fn get_item(&mut self, o: &Value, k: &Value) -> R<Value> {
        Ok(match o {
            Value::Printer => match k {
                Value::Str(s) => self.printer_status(s).unwrap_or(Value::Undefined),
                _ => Value::Undefined,
            },
            Value::Dict(d) => Value::dict_get(d, k).unwrap_or(Value::Undefined),
            Value::List(l) | Value::Tuple(l) => match k.as_int() {
                Some(i) => {
                    let n = l.len() as i64;
                    let i = if i < 0 { i + n } else { i };
                    if (0..n).contains(&i) {
                        l[i as usize].clone()
                    } else {
                        Value::Undefined
                    }
                }
                None => Value::Undefined,
            },
            Value::Str(s) => match k.as_int() {
                Some(i) => {
                    let chars: Vec<char> = s.chars().collect();
                    let n = chars.len() as i64;
                    let i = if i < 0 { i + n } else { i };
                    if (0..n).contains(&i) {
                        Value::from(chars[i as usize].to_string())
                    } else {
                        Value::Undefined
                    }
                }
                None => Value::Undefined,
            },
            Value::Namespace(_) => match k {
                Value::Str(s) => self.get_attr(o, s)?,
                _ => Value::Undefined,
            },
            Value::Obj(ob) => ob.get_item(k).unwrap_or(Value::Undefined),
            Value::Undefined => return Err(Error::undefined(format!("'{}' is undefined", k.to_py_str()))),
            _ => Value::Undefined,
        })
    }

    fn call(&mut self, f: &Expr, args: &[Expr], kw: &[(String, Expr)]) -> R<Value> {
        // a method of a value
        if let Expr::Attr(obj, m) = f {
            let o = self.eval(obj)?;
            let a = self.eval_all(args)?;
            let k = self.eval_kw(kw)?;
            if let Some(r) = method(&o, m, &a, &k) {
                return r;
            }
            let v = self.get_attr(&o, m)?;
            if v.is_undefined() {
                return Err(Error::undefined(format!("'{}' has no attribute '{m}'", type_desc(&o))));
            }
            return Err(Error::type_err(format!("'{}' object is not callable", v.type_name())));
        }
        let Expr::Name(name) = f else {
            return Err(Error::type_err("object is not callable"));
        };
        let a = self.eval_all(args)?;
        let k = self.eval_kw(kw)?;
        match name.as_str() {
            "range" => {
                let ints: Option<Vec<i64>> = a.iter().map(|v| v.as_int()).collect();
                let ints = ints.ok_or_else(|| Error::type_err("range() wants integers"))?;
                let (start, stop, step) = match ints.as_slice() {
                    [n] => (0, *n, 1),
                    [s, e] => (*s, *e, 1),
                    [s, e, st] => (*s, *e, *st),
                    _ => return Err(Error::type_err("range expected 1 to 3 arguments")),
                };
                if step == 0 {
                    return Err(Error::new("ValueError", "range() arg 3 must not be zero"));
                }
                let mut out = Vec::new();
                let mut i = start;
                while (step > 0 && i < stop) || (step < 0 && i > stop) {
                    out.push(Value::Int(i));
                    i += step;
                    if out.len() > 100_000 {
                        return Err(Error::new("OverflowError", "range too big"));
                    }
                }
                Ok(Value::List(Rc::new(out)))
            }
            "namespace" => {
                let mut m: Vec<(String, Value)> = Vec::new();
                if let Some(Value::Dict(d)) = a.first() {
                    for (k, v) in d.iter() {
                        m.push((k.to_py_str(), v.clone()));
                    }
                }
                m.extend(k);
                Ok(Value::Namespace(Rc::new(RefCell::new(m))))
            }
            "dict" => {
                let mut d: Vec<(Value, Value)> = Vec::new();
                if let Some(Value::Dict(x)) = a.first() {
                    d.extend(x.iter().cloned());
                }
                for (key, v) in k {
                    d.push((Value::from(key), v));
                }
                Ok(Value::Dict(Rc::new(d)))
            }
            _ => {
                let local = self.lookup(name);
                if !local.is_undefined() {
                    return Err(Error::type_err(format!("'{}' object is not callable", local.type_name())));
                }
                match self.env.call(name, &a, &k) {
                    Some(r) => r,
                    None => Err(Error::undefined(format!("'{name}' is undefined"))),
                }
            }
        }
    }

    fn compare(&mut self, op: CmpOp, a: &Value, b: &Value) -> R<bool> {
        use core::cmp::Ordering::*;
        Ok(match op {
            CmpOp::Eq => py_eq(a, b),
            CmpOp::Ne => !py_eq(a, b),
            CmpOp::In => self.contains(b, a)?,
            CmpOp::NotIn => !self.contains(b, a)?,
            _ => {
                if a.is_undefined() || b.is_undefined() {
                    return Err(Error::undefined("value is undefined"));
                }
                let o = py_cmp(a, b).ok_or_else(|| {
                    let s = match op {
                        CmpOp::Lt => "<",
                        CmpOp::Le => "<=",
                        CmpOp::Gt => ">",
                        _ => ">=",
                    };
                    Error::type_err(format!(
                        "'{s}' not supported between instances of '{}' and '{}'",
                        a.type_name(),
                        b.type_name()
                    ))
                })?;
                match op {
                    CmpOp::Lt => o == Less,
                    CmpOp::Le => o != Greater,
                    CmpOp::Gt => o == Greater,
                    _ => o != Less,
                }
            }
        })
    }

    fn contains(&mut self, container: &Value, item: &Value) -> R<bool> {
        Ok(match container {
            Value::Str(s) => match item {
                Value::Str(x) => s.contains(x.as_ref()),
                _ => return Err(Error::type_err("'in <string>' requires string as left operand")),
            },
            Value::List(l) | Value::Tuple(l) => l.iter().any(|x| py_eq(x, item)),
            Value::Dict(d) => d.iter().any(|(k, _)| py_eq(k, item)),
            Value::Namespace(n) => n.borrow().iter().any(|(k, _)| Some(k.as_str()) == item.as_str()),
            Value::Printer => match item {
                Value::Str(s) => self.printer_status(s).is_some(),
                _ => false,
            },
            Value::Obj(o) => match item {
                Value::Str(s) => o.get_attr(s).is_some(),
                _ => false,
            },
            Value::Undefined => false,
            _ => {
                return Err(Error::type_err(format!(
                    "argument of type '{}' is not iterable",
                    container.type_name()
                )))
            }
        })
    }

    fn test(&mut self, name: &str, v: &Value, args: &[Value]) -> R<bool> {
        let arg = |i: usize| args.get(i).cloned().unwrap_or(Value::Undefined);
        Ok(match name {
            "defined" => !v.is_undefined(),
            "undefined" => v.is_undefined(),
            "none" => matches!(v, Value::None),
            "number" => matches!(v, Value::Int(_) | Value::Float(_) | Value::Bool(_)),
            "integer" => matches!(v, Value::Int(_)),
            "float" => matches!(v, Value::Float(_)),
            "string" => matches!(v, Value::Str(_)),
            "boolean" => matches!(v, Value::Bool(_)),
            "true" => matches!(v, Value::Bool(true)),
            "false" => matches!(v, Value::Bool(false)),
            "mapping" => matches!(v, Value::Dict(_)),
            "sequence" | "iterable" => v.iter_items().is_some(),
            "even" => v.as_int().is_some_and(|i| i % 2 == 0),
            "odd" => v.as_int().is_some_and(|i| i % 2 != 0),
            "divisibleby" => match (v.as_int(), arg(0).as_int()) {
                (Some(a), Some(b)) if b != 0 => a % b == 0,
                _ => false,
            },
            "eq" | "equalto" | "==" | "sameas" => py_eq(v, &arg(0)),
            "ne" | "!=" => !py_eq(v, &arg(0)),
            "lt" | "lessthan" | "<" => self.compare(CmpOp::Lt, v, &arg(0))?,
            "le" | "<=" => self.compare(CmpOp::Le, v, &arg(0))?,
            "gt" | "greaterthan" | ">" => self.compare(CmpOp::Gt, v, &arg(0))?,
            "ge" | ">=" => self.compare(CmpOp::Ge, v, &arg(0))?,
            "in" => self.contains(&arg(0), v)?,
            "lower" => v.as_str().is_some_and(|s| s.chars().all(|c| !c.is_uppercase())),
            "upper" => v.as_str().is_some_and(|s| s.chars().all(|c| !c.is_lowercase())),
            _ => {
                return Err(Error::new(
                    "jinja2.exceptions.TemplateRuntimeError",
                    format!("No test named '{name}'."),
                ))
            }
        })
    }
}

fn type_desc(v: &Value) -> String {
    format!("{} object", v.type_name())
}

fn slice(o: &Value, a: Option<i64>, b: Option<i64>) -> R<Value> {
    let norm = |i: Option<i64>, n: i64, def: i64| -> usize {
        let i = i.unwrap_or(def);
        let i = if i < 0 { (i + n).max(0) } else { i.min(n) };
        i as usize
    };
    Ok(match o {
        Value::List(l) | Value::Tuple(l) => {
            let n = l.len() as i64;
            let (s, e) = (norm(a, n, 0), norm(b, n, n));
            let v = if s < e { l[s..e].to_vec() } else { Vec::new() };
            if matches!(o, Value::Tuple(_)) {
                Value::Tuple(Rc::new(v))
            } else {
                Value::List(Rc::new(v))
            }
        }
        Value::Str(st) => {
            let chars: Vec<char> = st.chars().collect();
            let n = chars.len() as i64;
            let (s, e) = (norm(a, n, 0), norm(b, n, n));
            Value::from(if s < e {
                chars[s..e].iter().collect::<String>()
            } else {
                String::new()
            })
        }
        _ => return Err(Error::type_err(format!("'{}' object is not subscriptable", o.type_name()))),
    })
}

fn num_pair(a: &Value, b: &Value) -> Option<(f64, f64, bool)> {
    let both_int = a.as_int().is_some() && b.as_int().is_some();
    Some((a.as_f64()?, b.as_f64()?, both_int))
}

fn unsupported(op: &str, a: &Value, b: &Value) -> Error {
    if a.is_undefined() || b.is_undefined() {
        return Error::undefined("value is undefined");
    }
    Error::type_err(format!(
        "unsupported operand type(s) for {op}: '{}' and '{}'",
        a.type_name(),
        b.type_name()
    ))
}

/// Python's binary operators.
pub fn binop(op: BinOp, a: &Value, b: &Value) -> R<Value> {
    match op {
        BinOp::Concat => {
            let mut s = a.to_py_str();
            s.push_str(&b.to_py_str());
            Ok(Value::from(s))
        }
        BinOp::Add => match (a, b) {
            (Value::Str(x), Value::Str(y)) => {
                let mut s = x.to_string();
                s.push_str(y);
                Ok(Value::from(s))
            }
            (Value::List(x), Value::List(y)) => Ok(Value::List(Rc::new(x.iter().chain(y.iter()).cloned().collect()))),
            (Value::Tuple(x), Value::Tuple(y)) => Ok(Value::Tuple(Rc::new(x.iter().chain(y.iter()).cloned().collect()))),
            _ => match num_pair(a, b) {
                Some((x, y, true)) => Ok(a
                    .as_int()
                    .unwrap()
                    .checked_add(b.as_int().unwrap())
                    .map(Value::Int)
                    .unwrap_or(Value::Float(x + y))),
                Some((x, y, false)) => Ok(Value::Float(x + y)),
                None => Err(unsupported("+", a, b)),
            },
        },
        BinOp::Sub => match num_pair(a, b) {
            Some((x, y, true)) => Ok(a
                .as_int()
                .unwrap()
                .checked_sub(b.as_int().unwrap())
                .map(Value::Int)
                .unwrap_or(Value::Float(x - y))),
            Some((x, y, false)) => Ok(Value::Float(x - y)),
            None => Err(unsupported("-", a, b)),
        },
        BinOp::Mul => match (a, b) {
            (Value::Str(s), n) | (n, Value::Str(s)) if n.as_int().is_some() => {
                Ok(Value::from(s.repeat(n.as_int().unwrap().max(0) as usize)))
            }
            (Value::List(l), n) | (n, Value::List(l)) if n.as_int().is_some() => {
                let k = n.as_int().unwrap().max(0) as usize;
                let mut v = Vec::new();
                for _ in 0..k {
                    v.extend(l.iter().cloned());
                }
                Ok(Value::List(Rc::new(v)))
            }
            _ => match num_pair(a, b) {
                Some((x, y, true)) => Ok(a
                    .as_int()
                    .unwrap()
                    .checked_mul(b.as_int().unwrap())
                    .map(Value::Int)
                    .unwrap_or(Value::Float(x * y))),
                Some((x, y, false)) => Ok(Value::Float(x * y)),
                None => Err(unsupported("*", a, b)),
            },
        },
        BinOp::Div => match num_pair(a, b) {
            Some((_, y, _)) if y == 0.0 => Err(Error::new("ZeroDivisionError", "division by zero")),
            Some((x, y, _)) => Ok(Value::Float(x / y)),
            None => Err(unsupported("/", a, b)),
        },
        BinOp::FloorDiv => match num_pair(a, b) {
            Some((_, y, _)) if y == 0.0 => Err(Error::new("ZeroDivisionError", "integer division or modulo by zero")),
            Some((_, _, true)) => {
                let (x, y) = (a.as_int().unwrap(), b.as_int().unwrap());
                Ok(Value::Int(
                    x.div_euclid(y) - if y < 0 && x.rem_euclid(y) != 0 { 1 } else { 0 },
                ))
            }
            Some((x, y, false)) => Ok(Value::Float(libm::floor(x / y))),
            None => Err(unsupported("//", a, b)),
        },
        BinOp::Mod => match (a, b) {
            (Value::Str(s), args) => percent_format(s, args).map(Value::from).map_err(Error::type_err),
            _ => match num_pair(a, b) {
                Some((_, y, _)) if y == 0.0 => Err(Error::new("ZeroDivisionError", "integer division or modulo by zero")),
                Some((_, _, true)) => {
                    let (x, y) = (a.as_int().unwrap(), b.as_int().unwrap());
                    let r = x % y;
                    Ok(Value::Int(if r != 0 && ((r < 0) != (y < 0)) { r + y } else { r }))
                }
                Some((x, y, false)) => {
                    let r = libm::fmod(x, y);
                    Ok(Value::Float(if r != 0.0 && ((r < 0.0) != (y < 0.0)) { r + y } else { r }))
                }
                None => Err(unsupported("%", a, b)),
            },
        },
        BinOp::Pow => match num_pair(a, b) {
            Some((x, y, true)) => {
                let (i, j) = (a.as_int().unwrap(), b.as_int().unwrap());
                if j >= 0 {
                    match i.checked_pow(j.min(u32::MAX as i64) as u32) {
                        Some(r) => Ok(Value::Int(r)),
                        None => Ok(Value::Float(libm::pow(x, y))),
                    }
                } else {
                    Ok(Value::Float(libm::pow(x, y)))
                }
            }
            Some((x, y, false)) => Ok(Value::Float(libm::pow(x, y))),
            None => Err(unsupported("** or pow()", a, b)),
        },
    }
}

/// Python's int() as Jinja's int filter does it (a string through float if need be).
fn to_int(v: &Value, default: i64) -> i64 {
    match v {
        Value::Int(i) => *i,
        Value::Bool(b) => *b as i64,
        Value::Float(f) if f.is_finite() => *f as i64,
        Value::Str(s) => parse_py_int(s)
            .or_else(|| parse_py_float(s).filter(|f| f.is_finite()).map(|f| f as i64))
            .unwrap_or(default),
        _ => default,
    }
}

fn to_float(v: &Value, default: f64) -> f64 {
    match v {
        Value::Int(i) => *i as f64,
        Value::Bool(b) => *b as i64 as f64,
        Value::Float(f) => *f,
        Value::Str(s) => parse_py_float(s).unwrap_or(default),
        _ => default,
    }
}

/// Python's round(x, n) for floats (exact halves to even, on the exact decimal value).
fn py_round(x: f64, n: i64) -> f64 {
    if !x.is_finite() {
        return x;
    }
    if n >= 0 {
        let n = n.min(300) as usize;
        format!("{x:.n$}").parse().unwrap_or(x)
    } else {
        let p = libm::pow(10.0, (-n) as f64);
        let y = x / p;
        let r = libm::round(y);
        // ties to even
        let r = if (y - libm::trunc(y)).abs() == 0.5 && libm::fmod(r, 2.0) != 0.0 {
            r - y.signum()
        } else {
            r
        };
        r * p
    }
}

fn filter(name: &str, v: Value, args: &[Value], kw: &[(String, Value)]) -> R<Value> {
    let arg = |i: usize, key: &str| -> Option<Value> {
        kw.iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.clone())
            .or_else(|| args.get(i).cloned())
    };
    Ok(match name {
        "int" => {
            let d = arg(0, "default").and_then(|d| d.as_int()).unwrap_or(0);
            Value::Int(to_int(&v, d))
        }
        "float" => {
            let d = arg(0, "default").and_then(|d| d.as_f64()).unwrap_or(0.0);
            Value::Float(to_float(&v, d))
        }
        "string" => Value::from(v.to_py_str()),
        "lower" => Value::from(v.to_py_str().to_lowercase()),
        "upper" => Value::from(v.to_py_str().to_uppercase()),
        "capitalize" => {
            let s = v.to_py_str().to_lowercase();
            let mut c = s.chars();
            Value::from(match c.next() {
                Some(f) => f.to_uppercase().chain(c).collect::<String>(),
                None => String::new(),
            })
        }
        "title" => {
            let s = v.to_py_str();
            let mut out = String::new();
            let mut prev_alpha = false;
            for ch in s.chars() {
                if prev_alpha {
                    out.extend(ch.to_lowercase());
                } else {
                    out.extend(ch.to_uppercase());
                }
                prev_alpha = ch.is_alphanumeric();
            }
            Value::from(out)
        }
        "trim" => Value::from(v.to_py_str().trim().to_string()),
        "abs" => match v {
            Value::Int(i) => Value::Int(i.abs()),
            Value::Bool(b) => Value::Int(b as i64),
            Value::Float(f) => Value::Float(f.abs()),
            _ => return Err(Error::type_err(format!("bad operand type for abs(): '{}'", v.type_name()))),
        },
        "round" => {
            let prec = arg(0, "precision").and_then(|p| p.as_int()).unwrap_or(0);
            let method = arg(1, "method").map(|m| m.to_py_str()).unwrap_or_else(|| "common".into());
            match method.as_str() {
                "common" => match v {
                    Value::Int(_) | Value::Bool(_) => Value::Int(v.as_int().unwrap()),
                    _ => Value::Float(py_round(
                        v.as_f64()
                            .ok_or_else(|| Error::type_err("type doesn't define __round__ method"))?,
                        prec,
                    )),
                },
                "ceil" | "floor" => {
                    let x = v.as_f64().ok_or_else(|| Error::type_err("must be real number"))?;
                    let p = libm::pow(10.0, prec as f64);
                    let y = if method == "ceil" {
                        libm::ceil(x * p)
                    } else {
                        libm::floor(x * p)
                    };
                    Value::Float(y / p)
                }
                _ => {
                    return Err(Error::new(
                        "jinja2.exceptions.FilterArgumentError",
                        "method must be common, ceil or floor",
                    ))
                }
            }
        }
        "default" | "d" => {
            let d = arg(0, "default_value").unwrap_or_else(|| Value::from(""));
            let boolean = arg(1, "boolean").is_some_and(|b| b.truthy());
            if v.is_undefined() || (boolean && !v.truthy()) {
                d
            } else {
                v
            }
        }
        "length" | "count" => Value::Int(
            v.len()
                .ok_or_else(|| Error::type_err(format!("object of type '{}' has no len()", v.type_name())))? as i64,
        ),
        "list" => Value::List(Rc::new(v.iter_items().unwrap_or_default())),
        "first" => v.iter_items().and_then(|i| i.first().cloned()).unwrap_or(Value::Undefined),
        "last" => v.iter_items().and_then(|i| i.last().cloned()).unwrap_or(Value::Undefined),
        "reverse" => match &v {
            Value::Str(s) => Value::from(s.chars().rev().collect::<String>()),
            _ => {
                let mut i = v.iter_items().unwrap_or_default();
                i.reverse();
                Value::List(Rc::new(i))
            }
        },
        "join" => {
            let sep = arg(0, "d").map(|s| s.to_py_str()).unwrap_or_default();
            let items = v.iter_items().unwrap_or_default();
            Value::from(items.iter().map(|x| x.to_py_str()).collect::<Vec<_>>().join(&sep))
        }
        "replace" => {
            let s = v.to_py_str();
            let old = arg(0, "old").map(|x| x.to_py_str()).unwrap_or_default();
            let new = arg(1, "new").map(|x| x.to_py_str()).unwrap_or_default();
            match arg(2, "count").and_then(|c| c.as_int()) {
                Some(c) => Value::from(s.replacen(&old, &new, c.max(0) as usize)),
                None => Value::from(s.replace(&old, &new)),
            }
        }
        "min" | "max" => {
            let items = v.iter_items().unwrap_or_default();
            let mut best: Option<Value> = None;
            for x in items {
                best = Some(match best {
                    None => x,
                    Some(b) => {
                        let o = py_cmp(&x, &b).ok_or_else(|| Error::type_err("values cannot be compared"))?;
                        if (name == "min" && o == core::cmp::Ordering::Less)
                            || (name == "max" && o == core::cmp::Ordering::Greater)
                        {
                            x
                        } else {
                            b
                        }
                    }
                });
            }
            best.unwrap_or(Value::Undefined)
        }
        "sum" => {
            let mut total = arg(1, "start").unwrap_or(Value::Int(0));
            for x in v.iter_items().unwrap_or_default() {
                total = binop(BinOp::Add, &total, &x)?;
            }
            total
        }
        "sort" => {
            let mut items = v.iter_items().unwrap_or_default();
            let rev = arg(0, "reverse").is_some_and(|r| r.truthy());
            items.sort_by(|a, b| py_cmp(a, b).unwrap_or(core::cmp::Ordering::Equal));
            if rev {
                items.reverse();
            }
            Value::List(Rc::new(items))
        }
        "unique" => {
            let mut out: Vec<Value> = Vec::new();
            for x in v.iter_items().unwrap_or_default() {
                if !out.iter().any(|y| py_eq(y, &x)) {
                    out.push(x);
                }
            }
            Value::List(Rc::new(out))
        }
        "format" => {
            let a = if args.len() == 1 {
                args[0].clone()
            } else {
                Value::Tuple(Rc::new(args.to_vec()))
            };
            Value::from(percent_format(&v.to_py_str(), &a).map_err(Error::type_err)?)
        }
        "tojson" => Value::from(to_json(&v)),
        "attr" => match arg(0, "name") {
            Some(Value::Str(n)) => match &v {
                Value::Dict(d) => Value::dict_get(d, &Value::Str(n)).unwrap_or(Value::Undefined),
                Value::Obj(o) => o.get_attr(&n).unwrap_or(Value::Undefined),
                _ => Value::Undefined,
            },
            _ => Value::Undefined,
        },
        _ => {
            return Err(Error::new(
                "jinja2.exceptions.TemplateAssertionError",
                format!("No filter named '{name}'."),
            ))
        }
    })
}

fn to_json(v: &Value) -> String {
    match v {
        Value::Undefined | Value::None => "null".into(),
        Value::Bool(b) => (if *b { "true" } else { "false" }).into(),
        Value::Int(i) => i.to_string(),
        Value::Float(f) => float_repr(*f),
        Value::Str(s) => {
            let mut o = String::from("\"");
            for c in s.chars() {
                match c {
                    '"' => o.push_str("\\\""),
                    '\\' => o.push_str("\\\\"),
                    '\n' => o.push_str("\\n"),
                    c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
                    c => o.push(c),
                }
            }
            o.push('"');
            o
        }
        Value::List(l) | Value::Tuple(l) => format!("[{}]", l.iter().map(to_json).collect::<Vec<_>>().join(", ")),
        Value::Dict(d) => format!(
            "{{{}}}",
            d.iter()
                .map(|(k, v)| format!("{}: {}", to_json(&Value::from(k.to_py_str())), to_json(v)))
                .collect::<Vec<_>>()
                .join(", ")
        ),
        _ => to_json(&Value::from(v.repr())),
    }
}

/// Python's str.format() with the common fields: {}, {0}, {name}, and specs like {:.2f}, {:>5}.
fn str_format(fmt: &str, args: &[Value], kw: &[(String, Value)]) -> R<String> {
    let mut out = String::new();
    let mut auto = 0usize;
    let mut chars = fmt.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '{' {
            if chars.peek() == Some(&'{') {
                chars.next();
                out.push('{');
                continue;
            }
            let mut field = String::new();
            for d in chars.by_ref() {
                if d == '}' {
                    break;
                }
                field.push(d);
            }
            let (name, spec) = match field.split_once(':') {
                Some((n, s)) => (n.to_string(), s.to_string()),
                None => (field.clone(), String::new()),
            };
            let v = if name.is_empty() {
                let v = args
                    .get(auto)
                    .cloned()
                    .ok_or_else(|| Error::new("IndexError", "Replacement index out of range"))?;
                auto += 1;
                v
            } else if let Ok(i) = name.parse::<usize>() {
                args.get(i)
                    .cloned()
                    .ok_or_else(|| Error::new("IndexError", "Replacement index out of range"))?
            } else {
                kw.iter()
                    .find(|(k, _)| *k == name)
                    .map(|(_, v)| v.clone())
                    .ok_or_else(|| Error::new("KeyError", format!("'{name}'")))?
            };
            if spec.is_empty() {
                out.push_str(&v.to_py_str());
            } else {
                // [[fill]align][sign][0][width][.prec][type] through the % operator
                let mut s = spec.as_str();
                let mut align = None;
                let mut fill = ' ';
                let cs: Vec<char> = s.chars().collect();
                if cs.len() >= 2 && matches!(cs[1], '<' | '>' | '^') {
                    fill = cs[0];
                    align = Some(cs[1]);
                    s = &s[cs[0].len_utf8() + 1..];
                } else if !cs.is_empty() && matches!(cs[0], '<' | '>' | '^') {
                    align = Some(cs[0]);
                    s = &s[1..];
                }
                let ty = s.chars().last().filter(|c| c.is_ascii_alphabetic());
                let body = if ty.is_some() { &s[..s.len() - 1] } else { s };
                let (width, rest): (String, &str) = {
                    let flags: String = body.chars().take_while(|c| matches!(c, '+' | '-' | ' ' | '0')).collect();
                    let after = &body[flags.len()..];
                    let w: String = after.chars().take_while(|c| c.is_ascii_digit()).collect();
                    (format!("{flags}{w}"), &after[w.len()..])
                };
                let conv = ty.unwrap_or(match v {
                    Value::Float(_) => 'g',
                    Value::Int(_) => 'd',
                    _ => 's',
                });
                let conv = if conv == 'g' && ty.is_none() && rest.is_empty() {
                    's'
                } else {
                    conv
                };
                let pf = if align.is_some() {
                    format!("%{rest}{conv}")
                } else {
                    format!("%{width}{rest}{conv}")
                };
                let mut body = percent_format(&pf, &v).map_err(|e| Error::new("ValueError", e))?;
                if let Some(a) = align {
                    let w: usize = width.trim_start_matches(['+', '-', ' ', '0']).parse().unwrap_or(0);
                    let n = body.chars().count();
                    if n < w {
                        let pad = w - n;
                        let (l, r) = match a {
                            '<' => (0, pad),
                            '>' => (pad, 0),
                            _ => (pad / 2, pad - pad / 2),
                        };
                        let mut b = String::new();
                        b.extend(core::iter::repeat_n(fill, l));
                        b.push_str(&body);
                        b.extend(core::iter::repeat_n(fill, r));
                        body = b;
                    }
                }
                out.push_str(&body);
            }
        } else if c == '}' {
            if chars.peek() == Some(&'}') {
                chars.next();
            }
            out.push('}');
        } else {
            out.push(c);
        }
    }
    Ok(out)
}

/// The methods of Python's str, dict and list that macros call.
fn method(o: &Value, m: &str, a: &[Value], kw: &[(String, Value)]) -> Option<R<Value>> {
    let s_arg = |i: usize| a.get(i).map(|v| v.to_py_str());
    Some(Ok(match (o, m) {
        (Value::Str(s), "lower") => Value::from(s.to_lowercase()),
        (Value::Str(s), "upper") => Value::from(s.to_uppercase()),
        (Value::Str(s), "strip") => Value::from(match s_arg(0) {
            Some(c) => s.trim_matches(|x| c.contains(x)).to_string(),
            None => s.trim().to_string(),
        }),
        (Value::Str(s), "lstrip") => Value::from(match s_arg(0) {
            Some(c) => s.trim_start_matches(|x| c.contains(x)).to_string(),
            None => s.trim_start().to_string(),
        }),
        (Value::Str(s), "rstrip") => Value::from(match s_arg(0) {
            Some(c) => s.trim_end_matches(|x| c.contains(x)).to_string(),
            None => s.trim_end().to_string(),
        }),
        (Value::Str(s), "split") => {
            let max = a.get(1).and_then(|v| v.as_int()).unwrap_or(-1);
            let parts: Vec<Value> = match a.first().filter(|v| !matches!(v, Value::None)) {
                Some(sep) => {
                    let sep = sep.to_py_str();
                    if sep.is_empty() {
                        return Some(Err(Error::new("ValueError", "empty separator")));
                    }
                    if max >= 0 {
                        s.splitn(max as usize + 1, sep.as_str()).map(Value::from).collect()
                    } else {
                        s.split(sep.as_str()).map(Value::from).collect()
                    }
                }
                None => s.split_whitespace().map(Value::from).collect(),
            };
            Value::List(Rc::new(parts))
        }
        (Value::Str(s), "replace") => Value::from(s.replace(&s_arg(0).unwrap_or_default(), &s_arg(1).unwrap_or_default())),
        (Value::Str(s), "startswith") => Value::Bool(s.starts_with(s_arg(0).unwrap_or_default().as_str())),
        (Value::Str(s), "endswith") => Value::Bool(s.ends_with(s_arg(0).unwrap_or_default().as_str())),
        (Value::Str(s), "find") => Value::Int(
            s.find(s_arg(0).unwrap_or_default().as_str())
                .map(|i| s[..i].chars().count() as i64)
                .unwrap_or(-1),
        ),
        (Value::Str(s), "count") => Value::Int(s.matches(s_arg(0).unwrap_or_default().as_str()).count() as i64),
        (Value::Str(s), "join") => {
            let items = a.first().and_then(|v| v.iter_items()).unwrap_or_default();
            Value::from(items.iter().map(|x| x.to_py_str()).collect::<Vec<_>>().join(s))
        }
        (Value::Str(s), "isdigit") => Value::Bool(!s.is_empty() && s.chars().all(|c| c.is_ascii_digit())),
        (Value::Str(s), "isalpha") => Value::Bool(!s.is_empty() && s.chars().all(|c| c.is_alphabetic())),
        (Value::Str(s), "capitalize") => return Some(filter("capitalize", Value::Str(s.clone()), &[], &[])),
        (Value::Str(s), "title") => return Some(filter("title", Value::Str(s.clone()), &[], &[])),
        (Value::Str(s), "format") => return Some(str_format(s, a, kw).map(Value::from)),
        (Value::Dict(d), "items") => Value::List(Rc::new(
            d.iter()
                .map(|(k, v)| Value::Tuple(Rc::new(vec![k.clone(), v.clone()])))
                .collect(),
        )),
        (Value::Dict(d), "keys") => Value::List(Rc::new(d.iter().map(|(k, _)| k.clone()).collect())),
        (Value::Dict(d), "values") => Value::List(Rc::new(d.iter().map(|(_, v)| v.clone()).collect())),
        (Value::Dict(d), "get") => {
            Value::dict_get(d, a.first().unwrap_or(&Value::None)).unwrap_or_else(|| a.get(1).cloned().unwrap_or(Value::None))
        }
        (Value::List(l) | Value::Tuple(l), "index") => {
            let x = a.first().cloned().unwrap_or(Value::None);
            match l.iter().position(|y| py_eq(y, &x)) {
                Some(i) => Value::Int(i as i64),
                None => return Some(Err(Error::new("ValueError", format!("{} is not in list", x.repr())))),
            }
        }
        (Value::List(l) | Value::Tuple(l), "count") => {
            let x = a.first().cloned().unwrap_or(Value::None);
            Value::Int(l.iter().filter(|y| py_eq(y, &x)).count() as i64)
        }
        (Value::Obj(ob), "items") => match ob.items() {
            Some(keys) => Value::List(Rc::new(
                keys.into_iter()
                    .map(|k| {
                        let v = ob.get_item(&k).unwrap_or(Value::None);
                        Value::Tuple(Rc::new(vec![k, v]))
                    })
                    .collect(),
            )),
            None => return None,
        },
        _ => return None,
    }))
}
