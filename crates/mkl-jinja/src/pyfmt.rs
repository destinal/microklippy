// Python's number formatting: repr() of a float, and the % operator on
// strings ("x = %.2f" % x), as Klipper's macros use them.

use crate::value::Value;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;

/// Python's repr() (and str()) of a float: the shortest digits that read back
/// as the same number, positional from 1e-4 up to 1e16, otherwise with an exponent.
pub fn float_repr(f: f64) -> String {
    if f.is_nan() {
        return "nan".into();
    }
    if f.is_infinite() {
        return if f > 0.0 { "inf".into() } else { "-inf".into() };
    }
    let s = format!("{f:e}");
    let (mant, exp) = s.split_once('e').unwrap_or((&s, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let neg = mant.starts_with('-');
    let digits: String = mant.chars().filter(|c| c.is_ascii_digit()).collect();
    let mut out = String::new();
    if neg {
        out.push('-');
    }
    if (-4..16).contains(&exp) {
        if exp >= 0 {
            let e = exp as usize;
            if digits.len() > e + 1 {
                out.push_str(&digits[..e + 1]);
                out.push('.');
                out.push_str(&digits[e + 1..]);
            } else {
                out.push_str(&digits);
                for _ in digits.len()..e + 1 {
                    out.push('0');
                }
                out.push_str(".0");
            }
        } else {
            out.push_str("0.");
            for _ in 0..(-exp - 1) {
                out.push('0');
            }
            out.push_str(&digits);
        }
    } else {
        out.push_str(&digits[..1]);
        if digits.len() > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        out.push('e');
        out.push(if exp < 0 { '-' } else { '+' });
        let a = exp.unsigned_abs();
        if a < 10 {
            out.push('0');
        }
        out.push_str(&a.to_string());
    }
    out
}

/// Python's int() of a string: an optional sign, digits, underscores between digits.
pub fn parse_py_int(s: &str) -> Option<i64> {
    let t = s.trim();
    let t2: String = t.chars().filter(|&c| c != '_').collect();
    t2.parse::<i64>().ok()
}

/// Python's float() of a string.
pub fn parse_py_float(s: &str) -> Option<f64> {
    let t = s.trim();
    match t.to_ascii_lowercase().as_str() {
        "nan" | "+nan" | "-nan" => return Some(f64::NAN),
        "inf" | "+inf" | "infinity" | "+infinity" => return Some(f64::INFINITY),
        "-inf" | "-infinity" => return Some(f64::NEG_INFINITY),
        _ => {}
    }
    let t2: String = t.chars().filter(|&c| c != '_').collect();
    t2.parse::<f64>().ok()
}

/// "%e" with Python's exponent (sign and at least two digits).
fn fmt_exp(v: f64, prec: usize, upper: bool) -> String {
    let s = format!("{v:.prec$e}");
    let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
    let e: i32 = e.parse().unwrap_or(0);
    let mut out = String::from(m);
    out.push(if upper { 'E' } else { 'e' });
    out.push(if e < 0 { '-' } else { '+' });
    let a = e.unsigned_abs();
    if a < 10 {
        out.push('0');
    }
    out.push_str(&a.to_string());
    out
}

fn strip_zeros(s: &str) -> String {
    if let Some((m, e)) = s.split_once(['e', 'E']) {
        let m = if m.contains('.') {
            m.trim_end_matches('0').trim_end_matches('.')
        } else {
            m
        };
        let sep = if s.contains('E') { 'E' } else { 'e' };
        format!("{m}{sep}{e}")
    } else if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s.to_string()
    }
}

/// "%g": the shorter of %e and %f, trailing zeros removed (unless '#').
fn fmt_general(v: f64, prec: usize, upper: bool, alt: bool) -> String {
    let p = if prec == 0 { 1 } else { prec };
    if v == 0.0 {
        return if alt { format!("{:.*}", p - 1, 0.0) } else { "0".into() };
    }
    // the exponent after rounding to p digits
    let e = fmt_exp(v, p - 1, false);
    let exp: i32 = e.split_once('e').map(|(_, x)| x.parse().unwrap_or(0)).unwrap_or(0);
    let s = if exp < -4 || exp >= p as i32 {
        fmt_exp(v, p - 1, upper)
    } else {
        let decimals = (p as i32 - 1 - exp).max(0) as usize;
        format!("{v:.decimals$}")
    };
    if alt {
        s
    } else {
        strip_zeros(&s)
    }
}

/// The % operator: `fmt % args` (args a tuple, or one value).
pub fn percent_format(fmt: &str, args: &Value) -> Result<String, String> {
    let list: Vec<Value> = match args {
        Value::Tuple(t) => t.as_ref().clone(),
        v => alloc::vec![v.clone()],
    };
    let named = matches!(args, Value::Dict(_));
    let mut next = 0usize;
    let mut out = String::new();
    let mut chars = fmt.chars().peekable();
    while let Some(c) = chars.next() {
        if c != '%' {
            out.push(c);
            continue;
        }
        // %(name)s
        let mut arg: Option<Value> = None;
        if chars.peek() == Some(&'(') {
            chars.next();
            let mut key = String::new();
            for k in chars.by_ref() {
                if k == ')' {
                    break;
                }
                key.push(k);
            }
            if let Value::Dict(d) = args {
                arg = Some(Value::dict_get(d, &Value::from(key.as_str())).ok_or_else(|| format!("KeyError: '{key}'"))?);
            } else {
                return Err("format requires a mapping".into());
            }
        }
        let mut left = false;
        let mut plus = false;
        let mut space = false;
        let mut zero = false;
        let mut alt = false;
        while let Some(&f) = chars.peek() {
            match f {
                '-' => left = true,
                '+' => plus = true,
                ' ' => space = true,
                '0' => zero = true,
                '#' => alt = true,
                _ => break,
            }
            chars.next();
        }
        let mut width: Option<usize> = None;
        if chars.peek() == Some(&'*') {
            chars.next();
            let w = list.get(next).and_then(|v| v.as_int()).ok_or("* wants int")?;
            next += 1;
            width = Some(w.max(0) as usize);
        } else {
            let mut w = String::new();
            while let Some(&d) = chars.peek() {
                if d.is_ascii_digit() {
                    w.push(d);
                    chars.next();
                } else {
                    break;
                }
            }
            if !w.is_empty() {
                width = w.parse().ok();
            }
        }
        let mut prec: Option<usize> = None;
        if chars.peek() == Some(&'.') {
            chars.next();
            let mut p = String::new();
            while let Some(&d) = chars.peek() {
                if d.is_ascii_digit() {
                    p.push(d);
                    chars.next();
                } else {
                    break;
                }
            }
            prec = Some(p.parse().unwrap_or(0));
        }
        // length modifiers are accepted and ignored, as in Python
        while matches!(chars.peek(), Some('h') | Some('l') | Some('L')) {
            chars.next();
        }
        let Some(conv) = chars.next() else {
            return Err("incomplete format".into());
        };
        if conv == '%' {
            out.push('%');
            continue;
        }
        let v = match arg {
            Some(v) => v,
            None if named => return Err("format requires a mapping".into()),
            None => {
                let v = list.get(next).cloned().ok_or("not enough arguments for format string")?;
                next += 1;
                v
            }
        };
        let sign = |neg: bool| -> &'static str {
            if neg {
                "-"
            } else if plus {
                "+"
            } else if space {
                " "
            } else {
                ""
            }
        };
        let mut numeric = true;
        let body = match conv {
            's' => {
                numeric = false;
                let s = v.to_py_str();
                match prec {
                    Some(p) => s.chars().take(p).collect(),
                    None => s,
                }
            }
            'r' | 'a' => {
                numeric = false;
                v.repr()
            }
            'c' => {
                numeric = false;
                match &v {
                    Value::Str(s) => s.to_string(),
                    _ => {
                        let i = v.as_int().ok_or("%c requires int or char")?;
                        char::from_u32(i as u32).map(|c| c.to_string()).unwrap_or_default()
                    }
                }
            }
            'd' | 'i' | 'u' => {
                let i = match &v {
                    Value::Float(f) => *f as i64,
                    _ => v
                        .as_int()
                        .ok_or_else(|| format!("%{conv} format: a number is required, not {}", v.type_name()))?,
                };
                let mut d = i.unsigned_abs().to_string();
                if let Some(p) = prec {
                    while d.len() < p {
                        d.insert(0, '0');
                    }
                }
                format!("{}{d}", sign(i < 0))
            }
            'x' | 'X' | 'o' => {
                let i = v
                    .as_int()
                    .ok_or_else(|| format!("%{conv} format: an integer is required, not {}", v.type_name()))?;
                let a = i.unsigned_abs();
                let d = match conv {
                    'x' => format!("{}{a:x}", if alt { "0x" } else { "" }),
                    'X' => format!("{}{a:X}", if alt { "0X" } else { "" }),
                    _ => format!("{}{a:o}", if alt { "0o" } else { "" }),
                };
                format!("{}{d}", sign(i < 0))
            }
            'f' | 'F' | 'e' | 'E' | 'g' | 'G' => {
                let f = match &v {
                    Value::Str(_) => return Err(format!("must be real number, not {}", v.type_name())),
                    _ => v
                        .as_f64()
                        .ok_or_else(|| format!("must be real number, not {}", v.type_name()))?,
                };
                let p = prec.unwrap_or(6);
                let mag = f.abs();
                let d = if f.is_nan() {
                    if conv.is_ascii_uppercase() {
                        "NAN".into()
                    } else {
                        "nan".into()
                    }
                } else if f.is_infinite() {
                    if conv.is_ascii_uppercase() {
                        "INF".into()
                    } else {
                        "inf".into()
                    }
                } else {
                    match conv {
                        'f' | 'F' => format!("{mag:.p$}"),
                        'e' | 'E' => fmt_exp(mag, p, conv == 'E'),
                        _ => fmt_general(mag, p, conv == 'G', alt),
                    }
                };
                format!("{}{d}", sign(f.is_sign_negative()))
            }
            other => return Err(format!("unsupported format character '{other}'")),
        };
        let w = width.unwrap_or(0);
        let n = body.chars().count();
        if n >= w {
            out.push_str(&body);
        } else if left {
            out.push_str(&body);
            for _ in n..w {
                out.push(' ');
            }
        } else if zero && numeric {
            // zeros go after the sign
            let (s, rest) = match body.chars().next() {
                Some(c @ ('-' | '+' | ' ')) => (c.to_string(), &body[1..]),
                _ => (String::new(), body.as_str()),
            };
            out.push_str(&s);
            for _ in n..w {
                out.push('0');
            }
            out.push_str(rest);
        } else {
            for _ in n..w {
                out.push(' ');
            }
            out.push_str(&body);
        }
    }
    if !named && next < list.len() && !matches!(args, Value::Tuple(_)) && next == 0 {
        return Err("not all arguments converted during string formatting".into());
    }
    if !named && next < list.len() && matches!(args, Value::Tuple(_)) {
        return Err("not all arguments converted during string formatting".into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repr_like_python() {
        assert_eq!(float_repr(1.0), "1.0");
        assert_eq!(float_repr(0.1), "0.1");
        assert_eq!(float_repr(150.0), "150.0");
        assert_eq!(float_repr(-2.5), "-2.5");
        assert_eq!(float_repr(1e-5), "1e-05");
        assert_eq!(float_repr(0.0001), "0.0001");
        assert_eq!(float_repr(1e16), "1e+16");
        assert_eq!(float_repr(1.5e16), "1.5e+16");
        assert_eq!(float_repr(123456789012345.6), "123456789012345.6");
        assert_eq!(float_repr(0.0), "0.0");
        assert_eq!(float_repr(1.0 / 3.0), "0.3333333333333333");
    }

    #[test]
    #[allow(clippy::approx_constant)] // a number to format, not pi
    fn percent() {
        let t = |f: &str, v: Value| percent_format(f, &v).unwrap();
        assert_eq!(t("x = %s", Value::Float(2.0)), "x = 2.0");
        assert_eq!(t("%.3f", Value::Float(1.23456)), "1.235");
        assert_eq!(t("%d%%", Value::Float(7.9)), "7%");
        assert_eq!(
            t(
                "%5.1f|%-4d|%04d",
                Value::Tuple(alloc::rc::Rc::new(alloc::vec![
                    Value::Float(3.14159),
                    Value::Int(7),
                    Value::Int(-5)
                ]))
            ),
            "  3.1|7   |-005"
        );
        assert_eq!(t("%e", Value::Float(12345.678)), "1.234568e+04");
        assert_eq!(t("%g", Value::Float(0.0001)), "0.0001");
        assert_eq!(t("%g", Value::Float(1234567.0)), "1.23457e+06");
        assert_eq!(t("%s", Value::from("a")), "a");
        assert_eq!(t("%r", Value::from("a")), "'a'");
    }
}
