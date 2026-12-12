// The Jinja2 subset that Klipper's gcode_macro needs, for microklippy:
// Klipper's delimiters ('{ }' for expressions, '{% %}' for statements,
// '{# #}' for comments), set, if/elif/else, for loops, namespace(), the
// filters and tests macros use, and Python's value semantics (number
// formatting, the % operator on strings, str and dict methods).
//
// Written for microklippy from the Jinja2 documentation and Python's
// language reference; it holds no Jinja2 code. no_std + alloc.
#![no_std]
extern crate alloc;

pub mod parse;
pub mod pyfmt;
pub mod render;
pub mod value;

pub use render::{Env, Error};
pub use value::{Object, Value};

use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::vec::Vec;

/// A parsed template, rendered as often as needed.
#[derive(Debug, Clone)]
pub struct Template {
    nodes: Vec<parse::Node>,
}

impl Template {
    pub fn new(src: &str) -> Result<Self, parse::SyntaxError> {
        Ok(Template {
            nodes: parse::parse_template(src)?,
        })
    }

    /// Renders with the given names and the host's printer objects and functions.
    pub fn render(&self, globals: &BTreeMap<String, Value>, env: &mut dyn Env) -> Result<String, Error> {
        let mut out = String::new();
        let mut cx = render::Ctx::new(globals, env);
        cx.render(&self.nodes, &mut out)?;
        Ok(out)
    }
}

/// Python's ast.literal_eval for a macro's variable_* option: numbers, strings,
/// True/False/None, lists, tuples and dicts of them. None if it is not a literal.
pub fn literal_eval(src: &str) -> Option<Value> {
    let e = parse::parse_expr(src, 1).ok()?;
    lit(&e)
}

fn lit(e: &parse::Expr) -> Option<Value> {
    use alloc::rc::Rc;
    use parse::Expr;
    Some(match e {
        Expr::Const(v) => v.clone(),
        Expr::Unary('-', x) => match lit(x)? {
            Value::Int(i) => Value::Int(-i),
            Value::Float(f) => Value::Float(-f),
            _ => return None,
        },
        Expr::Unary('+', x) => match lit(x)? {
            v @ (Value::Int(_) | Value::Float(_)) => v,
            _ => return None,
        },
        Expr::List(items) => Value::List(Rc::new(items.iter().map(lit).collect::<Option<Vec<_>>>()?)),
        Expr::Tuple(items) => Value::Tuple(Rc::new(items.iter().map(lit).collect::<Option<Vec<_>>>()?)),
        Expr::Dict(items) => Value::Dict(Rc::new(
            items
                .iter()
                .map(|(k, v)| Some((lit(k)?, lit(v)?)))
                .collect::<Option<Vec<_>>>()?,
        )),
        // ast.literal_eval allows these two names only as constants
        Expr::Name(_) => return None,
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use alloc::string::ToString;
    use alloc::vec;

    struct TestEnv {
        said: Vec<String>,
    }
    impl Env for TestEnv {
        fn status(&mut self, name: &str) -> Option<Value> {
            match name {
                "extruder" => Some(Value::dict(vec![
                    ("temperature", Value::Float(25.5)),
                    ("can_extrude", Value::Bool(false)),
                ])),
                "gcode_macro PRINTER_PARAM" => Some(Value::dict(vec![("fans", Value::Int(3)), ("fan0_min", Value::Int(25))])),
                _ => None,
            }
        }
        fn call(&mut self, name: &str, args: &[Value], _kw: &[(String, Value)]) -> Option<Result<Value, Error>> {
            match name {
                "action_respond_info" => {
                    self.said.push(args[0].to_py_str());
                    Some(Ok(Value::from("")))
                }
                "action_raise_error" => Some(Err(Error::new("gcode.CommandError", args[0].to_py_str()))),
                _ => None,
            }
        }
    }

    fn run(src: &str, params: Vec<(&str, &str)>) -> Result<String, Error> {
        let t = Template::new(src).unwrap();
        let mut g = BTreeMap::new();
        g.insert("printer".to_string(), Value::Printer);
        g.insert(
            "params".to_string(),
            Value::dict(params.into_iter().map(|(k, v)| (k, Value::from(v))).collect()),
        );
        t.render(&g, &mut TestEnv { said: Vec::new() })
    }

    #[test]
    fn basics() {
        assert_eq!(run("G1 X{1 + 2} Y{10 / 4}", vec![]).unwrap(), "G1 X3 Y2.5");
        assert_eq!(run("{% set a = 5 %}{a * 2}", vec![]).unwrap(), "10");
        assert_eq!(
            run("{% if params.P is defined %}p{% else %}n{% endif %}", vec![]).unwrap(),
            "n"
        );
        assert_eq!(
            run("{% if params.P is defined %}p{params.P|int + 1}{% endif %}", vec![("P", "2")]).unwrap(),
            "p3"
        );
        assert_eq!(
            run("{printer.extruder.can_extrude|lower == 'true'}", vec![]).unwrap(),
            "False"
        );
        assert_eq!(run("{printer['gcode_macro PRINTER_PARAM'].fans|int}", vec![]).unwrap(), "3");
        assert_eq!(
            run(
                "{(255 - printer[\"gcode_macro PRINTER_PARAM\"].fan0_min) / 255 * 128.0}",
                vec![]
            )
            .unwrap(),
            "115.45098039215686"
        );
        assert_eq!(run("{'x = %s' % (2.0)}|{\"%.2f\" % 1.005}", vec![]).unwrap(), "x = 2.0|1.00");
        assert_eq!(
            run(
                "{% for i in range(3) %}{i}{% if not loop.last %},{% endif %}{% endfor %}",
                vec![]
            )
            .unwrap(),
            "0,1,2"
        );
        assert_eq!(
            run(
                "{% set ns = namespace(n=0) %}{% for i in [1,2,3] %}{% set ns.n = ns.n + i %}{% endfor %}{ns.n}",
                vec![]
            )
            .unwrap(),
            "6"
        );
        assert_eq!(
            run("{3.7|round}|{2.5|round}|{1.2345|round(2)}|{7|round}", vec![]).unwrap(),
            "4.0|2.0|1.23|7"
        );
        assert_eq!(
            run("{'1.5'|int}|{'abc'|float}|{-7 // 2}|{-7 % 3}|{2**10}", vec![]).unwrap(),
            "1|0.0|-4|2|1024"
        );
        assert_eq!(
            run("{'a,b'.split(',')}|{'Abc'.upper()}|{[1,'x']}", vec![]).unwrap(),
            "['a', 'b']|ABC|[1, 'x']"
        );
        assert_eq!(
            run("{'extruder' in printer}|{'nothing' in printer}", vec![]).unwrap(),
            "True|False"
        );
        assert_eq!(run("{% set x = 1 if params.S is defined else 2 %}{x}", vec![]).unwrap(), "2");
        assert_eq!(run("{'{:.1f} {}'.format(1.25, 'a')}", vec![]).unwrap(), "1.2 a");
        let e = run("{action_raise_error('nope')}", vec![]).unwrap_err();
        assert_eq!(e.class, "gcode.CommandError");
    }

    #[test]
    fn test_argument_without_parentheses() {
        // as in Mainsail's _TOOLHEAD_PARK_PAUSE_CANCEL
        assert_eq!(
            run("{True if 'corexy' is in ['delta','polar'] else False}", vec![]).unwrap(),
            "False"
        );
        assert_eq!(run("{'delta' is in ['delta','polar']}", vec![]).unwrap(), "True");
        assert_eq!(run("{9 is divisibleby 3}", vec![]).unwrap(), "True");
        assert_eq!(run("{% set x = 5 %}{x is divisibleby x}", vec![]).unwrap(), "True");
        assert_eq!(run("{1 if params.X is defined else 2}", vec![]).unwrap(), "2");
        assert_eq!(
            run("{params.X is defined and 1 is in [1]}", vec![("X", "3")]).unwrap(),
            "True"
        );
        assert_eq!(run("{[[3, 1]|max, 2]|min}", vec![]).unwrap(), "2");
    }

    #[test]
    fn whitespace_control() {
        assert_eq!(run("a  {%- if 1 -%}  b  {%- endif -%}  c", vec![]).unwrap(), "abc");
    }

    #[test]
    fn literals() {
        assert_eq!(literal_eval("0.27").unwrap().repr(), "0.27");
        assert_eq!(literal_eval("'ei'").unwrap().repr(), "'ei'");
        assert_eq!(literal_eval("-5").unwrap().repr(), "-5");
        assert_eq!(literal_eval("[1, 2.0, 'a']").unwrap().repr(), "[1, 2.0, 'a']");
        assert!(literal_eval("abc").is_none());
    }
}
