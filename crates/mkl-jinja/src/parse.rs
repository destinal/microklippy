// Templates into trees: Jinja2's syntax with Klipper's delimiters ('{' and
// '}' for expressions, '{%' '%}' for statements, '{#' '#}' for comments).

use crate::value::Value;
use alloc::boxed::Box;
use alloc::format;
use alloc::rc::Rc;
use alloc::string::{String, ToString};
use alloc::vec;
use alloc::vec::Vec;

#[derive(Debug, Clone)]
pub enum Expr {
    Const(Value),
    Name(String),
    List(Vec<Expr>),
    Tuple(Vec<Expr>),
    Dict(Vec<(Expr, Expr)>),
    Attr(Box<Expr>, String),
    Item(Box<Expr>, Box<Expr>),
    Slice(Box<Expr>, Option<Box<Expr>>, Option<Box<Expr>>),
    Call(Box<Expr>, Vec<Expr>, Vec<(String, Expr)>),
    Filter(Box<Expr>, String, Vec<Expr>, Vec<(String, Expr)>),
    Test(Box<Expr>, String, Vec<Expr>, bool),
    Unary(char, Box<Expr>),
    Not(Box<Expr>),
    Bin(BinOp, Box<Expr>, Box<Expr>),
    And(Box<Expr>, Box<Expr>),
    Or(Box<Expr>, Box<Expr>),
    Cmp(Box<Expr>, Vec<(CmpOp, Expr)>),
    Cond(Box<Expr>, Box<Expr>, Option<Box<Expr>>),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    FloorDiv,
    Mod,
    Pow,
    Concat,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CmpOp {
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    In,
    NotIn,
}

#[derive(Debug, Clone)]
pub enum Target {
    Name(String),
    Attr(String, String),
    Tuple(Vec<String>),
}

#[derive(Debug, Clone)]
pub enum Node {
    Text(Rc<str>),
    Output(Expr),
    Set(Target, Expr),
    If(Vec<(Expr, Vec<Node>)>, Vec<Node>),
    For {
        vars: Vec<String>,
        iter: Expr,
        filter: Option<Expr>,
        body: Vec<Node>,
        else_body: Vec<Node>,
    },
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Name(String),
    Int(i64),
    Float(f64),
    Str(String),
    Op(&'static str),
}

/// The parse error, with the line it is on (counted from 1).
#[derive(Debug, Clone)]
pub struct SyntaxError {
    pub msg: String,
    pub line: usize,
}

impl core::fmt::Display for SyntaxError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{} (line {})", self.msg, self.line)
    }
}

const OPS: [&str; 30] = [
    "**", "//", "==", "!=", "<=", ">=", "+", "-", "*", "/", "%", "<", ">", "=", "(", ")", "[", "]", "{", "}", ",", ".", ":", "|",
    "~", ";", "!", "?", "&", "^",
];

fn lex_expr(src: &str, line: usize) -> Result<Vec<Tok>, SyntaxError> {
    let b = src.as_bytes();
    let mut i = 0;
    let mut out = Vec::new();
    let err = |m: String| SyntaxError { msg: m, line };
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if c.is_ascii_alphabetic() || c == b'_' {
            let s = i;
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_') {
                i += 1;
            }
            out.push(Tok::Name(src[s..i].to_string()));
            continue;
        }
        if c.is_ascii_digit()
            || (c == b'.'
                && i + 1 < b.len()
                && b[i + 1].is_ascii_digit()
                && !matches!(out.last(), Some(Tok::Name(_)) | Some(Tok::Op(")")) | Some(Tok::Op("]"))))
        {
            let s = i;
            let mut float = false;
            while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'_') {
                i += 1;
            }
            if i < b.len()
                && b[i] == b'.'
                && (i + 1 >= b.len() || b[i + 1].is_ascii_digit() || !(b[i + 1].is_ascii_alphabetic() || b[i + 1] == b'_'))
            {
                float = true;
                i += 1;
                while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'_') {
                    i += 1;
                }
            }
            if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
                let mut j = i + 1;
                if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
                    j += 1;
                }
                if j < b.len() && b[j].is_ascii_digit() {
                    float = true;
                    i = j;
                    while i < b.len() && b[i].is_ascii_digit() {
                        i += 1;
                    }
                }
            }
            let t: String = src[s..i].chars().filter(|&c| c != '_').collect();
            if float {
                out.push(Tok::Float(t.parse().map_err(|_| err(format!("bad number '{t}'")))?));
            } else {
                out.push(Tok::Int(t.parse().map_err(|_| err(format!("bad number '{t}'")))?));
            }
            continue;
        }
        if c == b'\'' || c == b'"' {
            let q = c;
            i += 1;
            let mut s = String::new();
            loop {
                if i >= b.len() {
                    return Err(err("unexpected end of string".into()));
                }
                let ch = src[i..].chars().next().unwrap();
                if ch as u32 == q as u32 {
                    i += 1;
                    break;
                }
                if ch == '\\' && i + 1 < b.len() {
                    let n = src[i + 1..].chars().next().unwrap();
                    i += 1 + n.len_utf8();
                    match n {
                        'n' => s.push('\n'),
                        't' => s.push('\t'),
                        'r' => s.push('\r'),
                        '\\' => s.push('\\'),
                        '\'' => s.push('\''),
                        '"' => s.push('"'),
                        '\n' => {}
                        o => {
                            s.push('\\');
                            s.push(o);
                        }
                    }
                    continue;
                }
                s.push(ch);
                i += ch.len_utf8();
            }
            out.push(Tok::Str(s));
            continue;
        }
        let rest = &src[i..];
        if let Some(op) = OPS.iter().find(|o| rest.starts_with(**o)) {
            out.push(Tok::Op(op));
            i += op.len();
            continue;
        }
        return Err(err(format!("unexpected char '{}'", rest.chars().next().unwrap())));
    }
    Ok(out)
}

struct P {
    toks: Vec<Tok>,
    pos: usize,
    line: usize,
}

impl P {
    fn err<T>(&self, m: impl Into<String>) -> Result<T, SyntaxError> {
        Err(SyntaxError {
            msg: m.into(),
            line: self.line,
        })
    }
    fn peek(&self) -> Option<&Tok> {
        self.toks.get(self.pos)
    }
    fn peek_at(&self, k: usize) -> Option<&Tok> {
        self.toks.get(self.pos + k)
    }
    fn is_op(&self, op: &str) -> bool {
        matches!(self.peek(), Some(Tok::Op(o)) if *o == op)
    }
    fn is_name(&self, n: &str) -> bool {
        matches!(self.peek(), Some(Tok::Name(x)) if x == n)
    }
    /// After a test's name: does an argument without parentheses follow? As Jinja: a name
    /// (not else, or, and), a string, a number, a list or a dict.
    fn test_arg_follows(&self) -> bool {
        match self.peek() {
            Some(Tok::Name(n)) => !matches!(n.as_str(), "else" | "or" | "and"),
            Some(Tok::Int(_)) | Some(Tok::Float(_)) | Some(Tok::Str(_)) => true,
            Some(Tok::Op(o)) => matches!(*o, "[" | "{"),
            None => false,
        }
    }
    fn eat_op(&mut self, op: &str) -> bool {
        if self.is_op(op) {
            self.pos += 1;
            true
        } else {
            false
        }
    }
    fn eat_name(&mut self, n: &str) -> bool {
        if self.is_name(n) {
            self.pos += 1;
            true
        } else {
            false
        }
    }
    fn expect_op(&mut self, op: &str) -> Result<(), SyntaxError> {
        if self.eat_op(op) {
            Ok(())
        } else {
            self.err(format!("expected '{op}', got {}", self.describe()))
        }
    }
    fn name(&mut self) -> Result<String, SyntaxError> {
        match self.peek().cloned() {
            Some(Tok::Name(n)) => {
                self.pos += 1;
                Ok(n)
            }
            _ => self.err(format!("expected name, got {}", self.describe())),
        }
    }
    fn describe(&self) -> String {
        match self.peek() {
            None => "end of expression".into(),
            Some(Tok::Name(n)) => format!("'{n}'"),
            Some(Tok::Int(i)) => format!("'{i}'"),
            Some(Tok::Float(f)) => format!("'{f}'"),
            Some(Tok::Str(s)) => format!("'{s}'"),
            Some(Tok::Op(o)) => format!("'{o}'"),
        }
    }
    fn at_end(&self) -> bool {
        self.pos >= self.toks.len()
    }

    fn expr(&mut self) -> Result<Expr, SyntaxError> {
        let e = self.or_expr()?;
        if self.is_name("if") {
            self.pos += 1;
            let cond = self.or_expr()?;
            let other = if self.eat_name("else") {
                Some(Box::new(self.expr()?))
            } else {
                None
            };
            return Ok(Expr::Cond(Box::new(cond), Box::new(e), other));
        }
        Ok(e)
    }
    fn or_expr(&mut self) -> Result<Expr, SyntaxError> {
        let mut e = self.and_expr()?;
        while self.eat_name("or") {
            e = Expr::Or(Box::new(e), Box::new(self.and_expr()?));
        }
        Ok(e)
    }
    fn and_expr(&mut self) -> Result<Expr, SyntaxError> {
        let mut e = self.not_expr()?;
        while self.eat_name("and") {
            e = Expr::And(Box::new(e), Box::new(self.not_expr()?));
        }
        Ok(e)
    }
    fn not_expr(&mut self) -> Result<Expr, SyntaxError> {
        if self.eat_name("not") {
            return Ok(Expr::Not(Box::new(self.not_expr()?)));
        }
        self.compare()
    }
    fn compare(&mut self) -> Result<Expr, SyntaxError> {
        let e = self.concat()?;
        let mut ops = Vec::new();
        loop {
            let op = match self.peek() {
                Some(Tok::Op("==")) => CmpOp::Eq,
                Some(Tok::Op("!=")) => CmpOp::Ne,
                Some(Tok::Op("<")) => CmpOp::Lt,
                Some(Tok::Op("<=")) => CmpOp::Le,
                Some(Tok::Op(">")) => CmpOp::Gt,
                Some(Tok::Op(">=")) => CmpOp::Ge,
                Some(Tok::Name(n)) if n == "in" => CmpOp::In,
                Some(Tok::Name(n)) if n == "not" && matches!(self.peek_at(1), Some(Tok::Name(x)) if x == "in") => {
                    self.pos += 1;
                    CmpOp::NotIn
                }
                _ => break,
            };
            self.pos += 1;
            ops.push((op, self.concat()?));
        }
        if ops.is_empty() {
            Ok(e)
        } else {
            Ok(Expr::Cmp(Box::new(e), ops))
        }
    }
    fn concat(&mut self) -> Result<Expr, SyntaxError> {
        let mut e = self.math1()?;
        while self.eat_op("~") {
            e = Expr::Bin(BinOp::Concat, Box::new(e), Box::new(self.math1()?));
        }
        Ok(e)
    }
    fn math1(&mut self) -> Result<Expr, SyntaxError> {
        let mut e = self.math2()?;
        loop {
            let op = if self.is_op("+") {
                BinOp::Add
            } else if self.is_op("-") {
                BinOp::Sub
            } else {
                break;
            };
            self.pos += 1;
            e = Expr::Bin(op, Box::new(e), Box::new(self.math2()?));
        }
        Ok(e)
    }
    fn math2(&mut self) -> Result<Expr, SyntaxError> {
        let mut e = self.pow()?;
        loop {
            let op = match self.peek() {
                Some(Tok::Op("*")) => BinOp::Mul,
                Some(Tok::Op("/")) => BinOp::Div,
                Some(Tok::Op("//")) => BinOp::FloorDiv,
                Some(Tok::Op("%")) => BinOp::Mod,
                _ => break,
            };
            self.pos += 1;
            e = Expr::Bin(op, Box::new(e), Box::new(self.pow()?));
        }
        Ok(e)
    }
    fn pow(&mut self) -> Result<Expr, SyntaxError> {
        let mut e = self.unary()?;
        while self.eat_op("**") {
            e = Expr::Bin(BinOp::Pow, Box::new(e), Box::new(self.unary()?));
        }
        Ok(e)
    }
    fn unary(&mut self) -> Result<Expr, SyntaxError> {
        if self.eat_op("-") {
            let e = self.unary()?;
            return self.filters(Expr::Unary('-', Box::new(e)));
        }
        if self.eat_op("+") {
            let e = self.unary()?;
            return self.filters(Expr::Unary('+', Box::new(e)));
        }
        let p = self.primary()?;
        let p = self.postfix(p)?;
        self.filters(p)
    }
    fn filters(&mut self, mut e: Expr) -> Result<Expr, SyntaxError> {
        loop {
            if self.eat_op("|") {
                let name = self.dotted_name()?;
                let (args, kw) = if self.is_op("(") {
                    self.pos += 1;
                    self.call_args()?
                } else {
                    (Vec::new(), Vec::new())
                };
                e = Expr::Filter(Box::new(e), name, args, kw);
                e = self.postfix(e)?;
            } else if self.is_name("is") {
                self.pos += 1;
                let neg = self.eat_name("not");
                let name = self.name()?;
                let mut args = Vec::new();
                if self.is_op("(") {
                    self.pos += 1;
                    args = self.call_args()?.0;
                } else if self.test_arg_follows() {
                    // Jinja's parse_test(): one argument without parentheses (`x is in [1, 2]`,
                    // `x is divisibleby 3`, `x is sameas y`), a primary with its postfix
                    let a = self.primary()?;
                    args.push(self.postfix(a)?);
                }
                e = Expr::Test(Box::new(e), name, args, neg);
            } else {
                return Ok(e);
            }
        }
    }
    fn dotted_name(&mut self) -> Result<String, SyntaxError> {
        let mut n = self.name()?;
        while self.is_op(".") && matches!(self.peek_at(1), Some(Tok::Name(_))) {
            self.pos += 1;
            n.push('.');
            n.push_str(&self.name()?);
        }
        Ok(n)
    }
    fn call_args(&mut self) -> Result<CallArgs, SyntaxError> {
        let mut args = Vec::new();
        let mut kw = Vec::new();
        while !self.eat_op(")") {
            if matches!(self.peek(), Some(Tok::Name(_))) && matches!(self.peek_at(1), Some(Tok::Op("="))) {
                let n = self.name()?;
                self.pos += 1;
                kw.push((n, self.expr()?));
            } else {
                args.push(self.expr()?);
            }
            if !self.eat_op(",") {
                self.expect_op(")")?;
                break;
            }
        }
        Ok((args, kw))
    }
    fn postfix(&mut self, mut e: Expr) -> Result<Expr, SyntaxError> {
        loop {
            if self.eat_op(".") {
                match self.peek().cloned() {
                    Some(Tok::Name(n)) => {
                        self.pos += 1;
                        e = Expr::Attr(Box::new(e), n);
                    }
                    Some(Tok::Int(i)) => {
                        self.pos += 1;
                        e = Expr::Item(Box::new(e), Box::new(Expr::Const(Value::Int(i))));
                    }
                    _ => return self.err("expected attribute name"),
                }
            } else if self.eat_op("[") {
                let start = if self.is_op(":") { None } else { Some(self.expr()?) };
                if self.eat_op(":") {
                    let end = if self.is_op("]") { None } else { Some(Box::new(self.expr()?)) };
                    self.expect_op("]")?;
                    e = Expr::Slice(Box::new(e), start.map(Box::new), end);
                } else {
                    self.expect_op("]")?;
                    e = Expr::Item(Box::new(e), Box::new(start.unwrap()));
                }
            } else if self.eat_op("(") {
                let (args, kw) = self.call_args()?;
                e = Expr::Call(Box::new(e), args, kw);
            } else {
                return Ok(e);
            }
        }
    }
    fn primary(&mut self) -> Result<Expr, SyntaxError> {
        let Some(t) = self.peek().cloned() else {
            return self.err("unexpected end of expression");
        };
        self.pos += 1;
        Ok(match t {
            Tok::Int(i) => Expr::Const(Value::Int(i)),
            Tok::Float(f) => Expr::Const(Value::Float(f)),
            Tok::Str(mut s) => {
                // adjacent strings join, as in Python
                while let Some(Tok::Str(n)) = self.peek().cloned() {
                    self.pos += 1;
                    s.push_str(&n);
                }
                Expr::Const(Value::from(s))
            }
            Tok::Name(n) => match n.as_str() {
                "true" | "True" => Expr::Const(Value::Bool(true)),
                "false" | "False" => Expr::Const(Value::Bool(false)),
                "none" | "None" => Expr::Const(Value::None),
                _ => Expr::Name(n),
            },
            Tok::Op("(") => {
                if self.eat_op(")") {
                    return Ok(Expr::Tuple(Vec::new()));
                }
                let e = self.expr()?;
                if self.is_op(",") {
                    let mut items = vec![e];
                    while self.eat_op(",") {
                        if self.is_op(")") {
                            break;
                        }
                        items.push(self.expr()?);
                    }
                    self.expect_op(")")?;
                    Expr::Tuple(items)
                } else {
                    self.expect_op(")")?;
                    e
                }
            }
            Tok::Op("[") => {
                let mut items = Vec::new();
                while !self.eat_op("]") {
                    items.push(self.expr()?);
                    if !self.eat_op(",") {
                        self.expect_op("]")?;
                        break;
                    }
                }
                Expr::List(items)
            }
            Tok::Op("{") => {
                let mut items = Vec::new();
                while !self.eat_op("}") {
                    let k = self.expr()?;
                    self.expect_op(":")?;
                    let v = self.expr()?;
                    items.push((k, v));
                    if !self.eat_op(",") {
                        self.expect_op("}")?;
                        break;
                    }
                }
                Expr::Dict(items)
            }
            Tok::Op(o) => return self.err(format!("unexpected '{o}'")),
        })
    }
}

/// Parses one expression filling `src` entirely.
pub fn parse_expr(src: &str, line: usize) -> Result<Expr, SyntaxError> {
    let toks = lex_expr(src, line)?;
    let mut p = P { toks, pos: 0, line };
    let e = p.expr()?;
    // a bare tuple: a, b
    if p.is_op(",") {
        let mut items = vec![e];
        while p.eat_op(",") {
            if p.at_end() {
                break;
            }
            items.push(p.expr()?);
        }
        if !p.at_end() {
            return p.err(format!("unexpected {}", p.describe()));
        }
        return Ok(Expr::Tuple(items));
    }
    if !p.at_end() {
        return p.err(format!("unexpected {}", p.describe()));
    }
    Ok(e)
}

// ---- the template's text and tags

enum Piece {
    Text(String),
    Output(String, usize),
    Stmt(String, usize),
}

/// Splits the source into text, expressions and statements, applying the
/// '-' whitespace control.
fn split(src: &str) -> Result<Vec<Piece>, SyntaxError> {
    let mut out: Vec<Piece> = Vec::new();
    let b = src.as_bytes();
    let mut i = 0;
    let mut text = String::new();
    let mut line = 1;
    let line_at = |pos: usize| src[..pos].bytes().filter(|&c| c == b'\n').count() + 1;
    while i < b.len() {
        if b[i] == b'{' && i + 1 < b.len() && (b[i + 1] == b'%' || b[i + 1] == b'#') {
            let kind = b[i + 1];
            let close = if kind == b'%' { "%}" } else { "#}" };
            let mut start = i + 2;
            let trim_before = start < b.len() && b[start] == b'-';
            if trim_before {
                start += 1;
                let t = text.trim_end().len();
                text.truncate(t);
            }
            let Some(rel) = src[start..].find(close) else {
                return Err(SyntaxError {
                    msg: if kind == b'%' {
                        "unexpected end of template, expected '%}'".into()
                    } else {
                        "missing end of comment tag".into()
                    },
                    line: line_at(i),
                });
            };
            let mut end = start + rel;
            let mut body_end = end;
            let mut trim_next = false;
            if body_end > start && b[body_end - 1] == b'-' {
                body_end -= 1;
                trim_next = true;
            }
            line = line_at(i);
            if !text.is_empty() {
                out.push(Piece::Text(core::mem::take(&mut text)));
            }
            if kind == b'%' {
                out.push(Piece::Stmt(src[start..body_end].trim().to_string(), line));
            }
            end += 2;
            i = end;
            if trim_next {
                while i < b.len() && b[i].is_ascii_whitespace() {
                    i += 1;
                }
            }
            continue;
        }
        if b[i] == b'{' {
            // an expression: up to the matching '}', outside strings
            let start = i + 1;
            let mut depth = 0i32;
            let mut j = start;
            let mut quote: Option<u8> = None;
            while j < b.len() {
                let c = b[j];
                if let Some(q) = quote {
                    if c == b'\\' {
                        j += 2;
                        continue;
                    }
                    if c == q {
                        quote = None;
                    }
                } else if c == b'\'' || c == b'"' {
                    quote = Some(c);
                } else if c == b'{' || c == b'[' || c == b'(' {
                    depth += 1;
                } else if c == b']' || c == b')' {
                    depth -= 1;
                } else if c == b'}' {
                    if depth == 0 {
                        break;
                    }
                    depth -= 1;
                }
                j += 1;
            }
            if j >= b.len() {
                return Err(SyntaxError {
                    msg: "unexpected end of template, expected '}'".into(),
                    line: line_at(i),
                });
            }
            let mut s = start;
            if s < j && b[s] == b'-' && !(s + 1 < j && b[s + 1].is_ascii_digit()) {
                s += 1;
                let t = text.trim_end().len();
                text.truncate(t);
            }
            let mut e = j;
            let mut trim_after = false;
            if e > s && b[e - 1] == b'-' {
                e -= 1;
                trim_after = true;
            }
            if !text.is_empty() {
                out.push(Piece::Text(core::mem::take(&mut text)));
            }
            out.push(Piece::Output(src[s..e].to_string(), line_at(i)));
            i = j + 1;
            if trim_after {
                while i < b.len() && b[i].is_ascii_whitespace() {
                    i += 1;
                }
            }
            continue;
        }
        let ch = src[i..].chars().next().unwrap();
        text.push(ch);
        i += ch.len_utf8();
    }
    let _ = line;
    if !text.is_empty() {
        out.push(Piece::Text(text));
    }
    Ok(out)
}

struct Builder {
    pieces: Vec<Piece>,
    pos: usize,
}

/// A call's positional and keyword arguments.
type CallArgs = (Vec<Expr>, Vec<(String, Expr)>);
/// A block's nodes and the statement that ended it (keyword, rest, line).
type Block = (Vec<Node>, Option<(String, String, usize)>);

impl Builder {
    /// Nodes until one of the `ends` statements; returns it (keyword, rest, line).
    fn block(&mut self, ends: &[&str]) -> Result<Block, SyntaxError> {
        let mut nodes = Vec::new();
        while self.pos < self.pieces.len() {
            let p = core::mem::replace(&mut self.pieces[self.pos], Piece::Text(String::new()));
            self.pos += 1;
            match p {
                Piece::Text(t) => nodes.push(Node::Text(Rc::from(t.as_str()))),
                Piece::Output(e, line) => nodes.push(Node::Output(parse_expr(&e, line)?)),
                Piece::Stmt(s, line) => {
                    let (kw, rest) = match s.find(|c: char| c.is_whitespace()) {
                        Some(k) => (&s[..k], s[k..].trim()),
                        None => (s.as_str(), ""),
                    };
                    if ends.contains(&kw) {
                        return Ok((nodes, Some((kw.to_string(), rest.to_string(), line))));
                    }
                    nodes.push(self.statement(kw, rest, line)?);
                }
            }
        }
        if ends.is_empty() {
            Ok((nodes, None))
        } else {
            Err(SyntaxError {
                msg: format!("unexpected end of template, expected '{}'", ends.last().unwrap()),
                line: 0,
            })
        }
    }

    fn statement(&mut self, kw: &str, rest: &str, line: usize) -> Result<Node, SyntaxError> {
        match kw {
            "set" => {
                let Some(eq) = find_assign(rest) else {
                    return Err(SyntaxError {
                        msg: "block set is not supported".into(),
                        line,
                    });
                };
                let lhs = rest[..eq].trim();
                let rhs = parse_expr(&rest[eq + 1..], line)?;
                let target = if lhs.contains(',') {
                    Target::Tuple(
                        lhs.split(',')
                            .map(|s| s.trim().to_string())
                            .filter(|s| !s.is_empty())
                            .collect(),
                    )
                } else if let Some((a, b)) = lhs.split_once('.') {
                    Target::Attr(a.trim().to_string(), b.trim().to_string())
                } else {
                    Target::Name(lhs.to_string())
                };
                Ok(Node::Set(target, rhs))
            }
            "if" => {
                let mut branches = Vec::new();
                let mut cond = parse_expr(rest, line)?;
                loop {
                    let (body, end) = self.block(&["elif", "else", "endif"])?;
                    branches.push((cond, body));
                    let (k, r, l) = end.unwrap();
                    match k.as_str() {
                        "elif" => cond = parse_expr(&r, l)?,
                        "else" => {
                            let (else_body, _) = self.block(&["endif"])?;
                            return Ok(Node::If(branches, else_body));
                        }
                        _ => return Ok(Node::If(branches, Vec::new())),
                    }
                }
            }
            "for" => {
                // for a[, b] in EXPR [if COND]
                let Some(k) = find_word(rest, "in") else {
                    return Err(SyntaxError {
                        msg: "expected 'in' in for".into(),
                        line,
                    });
                };
                let vars: Vec<String> = rest[..k]
                    .split(',')
                    .map(|s| s.trim().trim_matches(|c| c == '(' || c == ')').to_string())
                    .filter(|s| !s.is_empty())
                    .collect();
                let mut iter_src = &rest[k + 2..];
                let mut filter = None;
                if let Some(f) = find_word(iter_src, "if") {
                    filter = Some(parse_expr(&iter_src[f + 2..], line)?);
                    iter_src = &iter_src[..f];
                }
                let iter = parse_expr(iter_src, line)?;
                let (body, end) = self.block(&["else", "endfor"])?;
                let else_body = if end.as_ref().is_some_and(|e| e.0 == "else") {
                    self.block(&["endfor"])?.0
                } else {
                    Vec::new()
                };
                Ok(Node::For {
                    vars,
                    iter,
                    filter,
                    body,
                    else_body,
                })
            }
            other => Err(SyntaxError {
                msg: format!("Encountered unknown tag '{other}'."),
                line,
            }),
        }
    }
}

/// The '=' of an assignment (not '==', '<=', '>=', '!=').
fn find_assign(s: &str) -> Option<usize> {
    let b = s.as_bytes();
    let mut quote = None;
    for i in 0..b.len() {
        let c = b[i];
        if let Some(q) = quote {
            if c == q {
                quote = None;
            }
            continue;
        }
        if c == b'\'' || c == b'"' {
            quote = Some(c);
        } else if c == b'=' {
            let prev = if i > 0 { b[i - 1] } else { 0 };
            let next = b.get(i + 1).copied().unwrap_or(0);
            if next != b'=' && !matches!(prev, b'=' | b'<' | b'>' | b'!') {
                return Some(i);
            }
        }
    }
    None
}

/// A keyword standing alone (outside strings and brackets).
fn find_word(s: &str, w: &str) -> Option<usize> {
    let b = s.as_bytes();
    let mut quote = None;
    let mut depth = 0;
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if let Some(q) = quote {
            if c == q {
                quote = None;
            }
        } else if c == b'\'' || c == b'"' {
            quote = Some(c);
        } else if matches!(c, b'(' | b'[' | b'{') {
            depth += 1;
        } else if matches!(c, b')' | b']' | b'}') {
            depth -= 1;
        } else if depth == 0
            && s[i..].starts_with(w)
            && (i == 0 || !(b[i - 1].is_ascii_alphanumeric() || b[i - 1] == b'_'))
            && b.get(i + w.len()).is_none_or(|n| !(n.is_ascii_alphanumeric() || *n == b'_'))
        {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// Parses a template into its nodes.
pub fn parse_template(src: &str) -> Result<Vec<Node>, SyntaxError> {
    let pieces = split(src)?;
    let mut b = Builder { pieces, pos: 0 };
    let (nodes, end) = b.block(&[])?;
    if let Some((k, _, line)) = end {
        return Err(SyntaxError {
            msg: format!("Encountered unknown tag '{k}'."),
            line,
        });
    }
    Ok(nodes)
}
