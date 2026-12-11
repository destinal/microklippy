// The data dictionary a board sends at identify, and messages built and
// parsed with it.
//
// Derived from Klipper's klippy/msgproto.py (Copyright (C) 2016-2024 Kevin
// O'Connor <kevin@koconnor.net>), GPLv3.

use crate::vlq;
use alloc::borrow::ToOwned;
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// The identify data could not be inflated or parsed.
    BadDictionary(String),
    /// No command or response of this name (or with this format).
    Unknown(String),
    /// A parameter is missing, or a value cannot be encoded.
    BadParam(String),
    /// A pin or other enumeration name the board does not have.
    Enumeration { enumeration: String, value: String },
    /// A received message that does not parse.
    BadMessage(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::BadDictionary(s) => write!(f, "bad data dictionary: {s}"),
            Error::Unknown(s) => write!(f, "unknown message '{s}'"),
            Error::BadParam(s) => write!(f, "bad parameter: {s}"),
            Error::Enumeration { enumeration, value } => {
                write!(f, "Unknown value '{value}' in enumeration '{enumeration}'")
            }
            Error::BadMessage(s) => write!(f, "bad message: {s}"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamType {
    U32,
    I32,
    U16,
    I16,
    Byte,
    /// %s, %.*s and %*s: a length byte and the bytes
    Bytes,
}

impl ParamType {
    fn from_fmt(f: &str) -> Option<Self> {
        Some(match f {
            "%u" => ParamType::U32,
            "%i" => ParamType::I32,
            "%hu" => ParamType::U16,
            "%hi" => ParamType::I16,
            "%c" => ParamType::Byte,
            "%s" | "%.*s" | "%*s" => ParamType::Bytes,
            _ => return None,
        })
    }

    fn signed(self) -> bool {
        matches!(self, ParamType::I32 | ParamType::I16)
    }
}

#[derive(Debug, Clone)]
pub struct Param {
    pub name: String,
    pub ty: ParamType,
    /// The enumeration this parameter takes its values from ("pin", ...).
    pub enumeration: Option<String>,
}

/// One command or response format: "name a=%c b=%u".
#[derive(Debug, Clone)]
pub struct MsgFormat {
    pub id: i32,
    pub format: String,
    pub name: String,
    pub params: Vec<Param>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Value {
    Int(i64),
    Bytes(Vec<u8>),
}

impl Value {
    pub fn int(&self) -> i64 {
        match self {
            Value::Int(v) => *v,
            Value::Bytes(_) => 0,
        }
    }
}

/// A received message: its format and the parameters' values in order.
#[derive(Debug, Clone)]
pub struct Msg {
    pub fmt: Arc<MsgFormat>,
    pub values: Vec<Value>,
}

impl Msg {
    pub fn name(&self) -> &str {
        &self.fmt.name
    }

    pub fn get(&self, name: &str) -> Option<&Value> {
        self.fmt.params.iter().position(|p| p.name == name).map(|i| &self.values[i])
    }

    /// An integer parameter; 0 if absent.
    pub fn int(&self, name: &str) -> i64 {
        self.get(name).map(Value::int).unwrap_or(0)
    }

    pub fn bytes(&self, name: &str) -> &[u8] {
        match self.get(name) {
            Some(Value::Bytes(b)) => b,
            _ => &[],
        }
    }

    /// The message in Klipper's text form ("clock clock=123").
    pub fn to_text(&self) -> String {
        let mut s = self.fmt.name.clone();
        for (p, v) in self.fmt.params.iter().zip(&self.values) {
            match v {
                Value::Int(i) => s.push_str(&format!(" {}={}", p.name, i)),
                Value::Bytes(b) => {
                    s.push_str(&format!(" {}=", p.name));
                    for x in b {
                        s.push_str(&format!("{:02x}", x));
                    }
                }
            }
        }
        s
    }
}

fn parse_format(id: i32, format: &str, enumerations: &BTreeMap<String, BTreeMap<String, i64>>) -> Result<MsgFormat, Error> {
    let mut parts = format.split_whitespace();
    let name = parts
        .next()
        .ok_or_else(|| Error::BadDictionary(format.to_string()))?
        .to_string();
    let mut params = Vec::new();
    for arg in parts {
        let (pname, pfmt) = arg.split_once('=').ok_or_else(|| Error::BadDictionary(format.to_string()))?;
        let ty = ParamType::from_fmt(pfmt).ok_or_else(|| Error::BadDictionary(format.to_string()))?;
        // as msgproto.lookup_params(): "pin" or anything ending in "_pin" takes the pin enumeration
        let enumeration = if ty != ParamType::Bytes {
            enumerations
                .keys()
                .find(|e| pname == e.as_str() || pname.ends_with(&format!("_{e}")))
                .cloned()
        } else {
            None
        };
        params.push(Param {
            name: pname.to_string(),
            ty,
            enumeration,
        });
    }
    Ok(MsgFormat {
        id,
        format: format.to_string(),
        name,
        params,
    })
}

/// The protocol a board speaks, from its data dictionary.
#[derive(Debug, Clone, Default)]
pub struct Dictionary {
    /// Commands (host to board) by name.
    pub commands: BTreeMap<String, Arc<MsgFormat>>,
    /// Responses and output strings (board to host) by id.
    pub responses: BTreeMap<i32, Arc<MsgFormat>>,
    pub enumerations: BTreeMap<String, BTreeMap<String, i64>>,
    pub constants: BTreeMap<String, String>,
    pub version: String,
    pub build_versions: String,
    /// The dictionary as received (JSON text).
    pub raw: String,
}

impl Dictionary {
    /// The two messages every board knows before its dictionary is read.
    pub fn default_messages() -> Self {
        let mut d = Dictionary::default();
        let e = BTreeMap::new();
        let resp = parse_format(0, "identify_response offset=%u data=%.*s", &e).unwrap();
        let cmd = parse_format(1, "identify offset=%u count=%c", &e).unwrap();
        d.responses.insert(0, Arc::new(resp));
        d.commands.insert(cmd.name.clone(), Arc::new(cmd));
        d
    }

    /// Builds the dictionary from the zlib-compressed identify data.
    pub fn from_identify(compressed: &[u8]) -> Result<Self, Error> {
        let data = miniz_oxide::inflate::decompress_to_vec_zlib(compressed)
            .map_err(|e| Error::BadDictionary(format!("{:?}", e.status)))?;
        let text = String::from_utf8(data).map_err(|_| Error::BadDictionary("not UTF-8".to_owned()))?;
        Self::from_json(&text)
    }

    pub fn from_json(text: &str) -> Result<Self, Error> {
        let v: serde_json::Value = serde_json::from_str(text).map_err(|e| Error::BadDictionary(e.to_string()))?;
        let mut d = Dictionary {
            raw: text.to_owned(),
            ..Default::default()
        };
        // enumerations: a name to a number, or a range "PA0": [0, 16] (msgproto.fill_enumerations)
        if let Some(en) = v.get("enumerations").and_then(|e| e.as_object()) {
            for (ename, values) in en {
                let mut map = BTreeMap::new();
                for (k, val) in values.as_object().into_iter().flatten() {
                    if let Some(n) = val.as_i64() {
                        map.insert(k.clone(), n);
                    } else if let Some(arr) = val.as_array() {
                        let start = arr.first().and_then(|x| x.as_i64()).unwrap_or(0);
                        let count = arr.get(1).and_then(|x| x.as_i64()).unwrap_or(0);
                        let digits = k.len() - k.trim_end_matches(|c: char| c.is_ascii_digit()).len();
                        let root = &k[..k.len() - digits];
                        let first: i64 = if digits > 0 {
                            k[k.len() - digits..].parse().unwrap_or(0)
                        } else {
                            0
                        };
                        for i in 0..count {
                            map.insert(format!("{}{}", root, first + i), start + i);
                        }
                    }
                }
                d.enumerations.insert(ename.clone(), map);
            }
        }
        for (key, out_is_cmd) in [("commands", true), ("responses", false), ("output", false)] {
            if let Some(obj) = v.get(key).and_then(|c| c.as_object()) {
                for (fmt_s, id) in obj {
                    let id = id.as_i64().ok_or_else(|| Error::BadDictionary(fmt_s.clone()))? as i32;
                    if key == "output" {
                        // printf-style debug output: kept by id, parameters by position
                        let mf = output_format(id, fmt_s);
                        d.responses.insert(id, Arc::new(mf));
                        continue;
                    }
                    let mf = Arc::new(parse_format(id, fmt_s, &d.enumerations)?);
                    if out_is_cmd {
                        d.commands.insert(mf.name.clone(), mf);
                    } else {
                        d.responses.insert(id, mf);
                    }
                }
            }
        }
        if let Some(c) = v.get("config").and_then(|c| c.as_object()) {
            for (k, val) in c {
                let s = match val {
                    serde_json::Value::String(s) => s.clone(),
                    other => other.to_string(),
                };
                d.constants.insert(k.clone(), s);
            }
        }
        d.version = v.get("version").and_then(|x| x.as_str()).unwrap_or("").to_owned();
        d.build_versions = v.get("build_versions").and_then(|x| x.as_str()).unwrap_or("").to_owned();
        Ok(d)
    }

    pub fn constant(&self, name: &str) -> Option<&str> {
        self.constants.get(name).map(|s| s.as_str())
    }

    /// A numeric constant (CLOCK_FREQ, ADC_MAX, ...) as Klipper's float().
    pub fn constant_f64(&self, name: &str) -> Option<f64> {
        self.constant(name).and_then(|s| s.trim().parse::<f64>().ok())
    }

    /// A command by its full format, as mcu.lookup_command(): the format must match.
    pub fn lookup_command(&self, format: &str) -> Result<Arc<MsgFormat>, Error> {
        let name = format.split_whitespace().next().unwrap_or("");
        let c = self.commands.get(name).ok_or_else(|| Error::Unknown(format.to_owned()))?;
        let want: Vec<&str> = format.split_whitespace().collect();
        let have: Vec<&str> = c.format.split_whitespace().collect();
        if want != have {
            return Err(Error::Unknown(format.to_owned()));
        }
        Ok(c.clone())
    }

    pub fn has_command(&self, name: &str) -> bool {
        self.commands.contains_key(name)
    }

    /// A response format by name.
    pub fn lookup_response(&self, name: &str) -> Option<Arc<MsgFormat>> {
        self.responses.values().find(|r| r.name == name).cloned()
    }

    /// Encodes a command from its values in order.
    pub fn encode(&self, cmd: &MsgFormat, values: &[i64]) -> Result<Vec<u8>, Error> {
        if values.len() != cmd.params.len() {
            return Err(Error::BadParam(format!("{} takes {} values", cmd.name, cmd.params.len())));
        }
        let mut out = Vec::with_capacity(8);
        vlq::encode(&mut out, cmd.id as i64);
        for (p, &v) in cmd.params.iter().zip(values) {
            if p.ty == ParamType::Bytes {
                return Err(Error::BadParam(format!("{}: {} is a buffer", cmd.name, p.name)));
            }
            vlq::encode(&mut out, v);
        }
        Ok(out)
    }

    /// Encodes a command from Klipper's text form, as msgproto.create_command():
    /// "config_endstop oid=1 pin=PG6 pull_up=0". Enumerated values are names.
    pub fn encode_text(&self, text: &str) -> Result<Vec<u8>, Error> {
        let mut parts = text.split_whitespace();
        let name = parts.next().ok_or_else(|| Error::Unknown(text.to_owned()))?;
        let cmd = self.commands.get(name).ok_or_else(|| Error::Unknown(text.to_owned()))?;
        let mut args: BTreeMap<&str, &str> = BTreeMap::new();
        for a in parts {
            let (k, v) = a.split_once('=').ok_or_else(|| Error::BadParam(text.to_owned()))?;
            args.insert(k, v);
        }
        let mut out = Vec::with_capacity(8);
        vlq::encode(&mut out, cmd.id as i64);
        for p in &cmd.params {
            let v = args
                .get(p.name.as_str())
                .ok_or_else(|| Error::BadParam(format!("{}: no {}", text, p.name)))?;
            if p.ty == ParamType::Bytes {
                // msgproto._parse_buffer(): the bytes in hexadecimal
                let h = v.as_bytes();
                if h.len() % 2 != 0 {
                    return Err(Error::BadParam(format!("{}: {}={}", text, p.name, v)));
                }
                let mut bytes = Vec::with_capacity(h.len() / 2);
                for pair in h.chunks(2) {
                    let s = core::str::from_utf8(pair).unwrap_or("");
                    let b = u8::from_str_radix(s, 16).map_err(|_| Error::BadParam(format!("{}: {}={}", text, p.name, v)))?;
                    bytes.push(b);
                }
                out.push(bytes.len() as u8);
                out.extend_from_slice(&bytes);
                continue;
            }
            let n = match &p.enumeration {
                Some(e) => *self
                    .enumerations
                    .get(e)
                    .and_then(|m| m.get(*v))
                    .ok_or_else(|| Error::Enumeration {
                        enumeration: e.clone(),
                        value: (*v).to_owned(),
                    })?,
                None => parse_int(v).ok_or_else(|| Error::BadParam(format!("{}: {}={}", text, p.name, v)))?,
            };
            vlq::encode(&mut out, n);
        }
        Ok(out)
    }

    /// Splits a block's payload into messages.
    pub fn decode_payload(&self, payload: &[u8]) -> Result<Vec<Msg>, Error> {
        let mut out = Vec::new();
        let mut pos = 0;
        while pos < payload.len() {
            let (m, next) = self.decode_one(payload, pos)?;
            out.push(m);
            pos = next;
        }
        Ok(out)
    }

    fn decode_one(&self, s: &[u8], pos: usize) -> Result<(Msg, usize), Error> {
        let (id, mut pos) = vlq::decode(s, pos).ok_or_else(|| Error::BadMessage("cut off".to_owned()))?;
        let fmt = self
            .responses
            .get(&(id as i32))
            .or_else(|| self.commands.values().find(|c| c.id as i64 == id))
            .ok_or_else(|| Error::BadMessage(format!("unknown message id {id}")))?
            .clone();
        let mut values = Vec::with_capacity(fmt.params.len());
        for p in &fmt.params {
            if p.ty == ParamType::Bytes {
                let l = *s.get(pos).ok_or_else(|| Error::BadMessage("cut off".to_owned()))? as usize;
                let b = s
                    .get(pos + 1..pos + 1 + l)
                    .ok_or_else(|| Error::BadMessage("cut off".to_owned()))?;
                values.push(Value::Bytes(b.to_vec()));
                pos += 1 + l;
            } else {
                let (v, next) = vlq::decode(s, pos).ok_or_else(|| Error::BadMessage("cut off".to_owned()))?;
                let v = if p.ty.signed() { v } else { v & 0xffff_ffff };
                values.push(Value::Int(v));
                pos = next;
            }
        }
        Ok((Msg { fmt, values }, pos))
    }

    /// Decodes a command (host to board) payload: used for logs and tests.
    pub fn decode_commands(&self, payload: &[u8]) -> Result<Vec<Msg>, Error> {
        let mut out = Vec::new();
        let mut pos = 0;
        while pos < payload.len() {
            let (id, mut p) = vlq::decode(payload, pos).ok_or_else(|| Error::BadMessage("cut off".to_owned()))?;
            let fmt = self
                .commands
                .values()
                .find(|c| c.id as i64 == id)
                .ok_or_else(|| Error::BadMessage(format!("unknown command id {id}")))?
                .clone();
            let mut values = Vec::new();
            for prm in &fmt.params {
                if prm.ty == ParamType::Bytes {
                    let l = payload[p] as usize;
                    values.push(Value::Bytes(payload[p + 1..p + 1 + l].to_vec()));
                    p += 1 + l;
                } else {
                    let (v, n) = vlq::decode(payload, p).ok_or_else(|| Error::BadMessage("cut off".to_owned()))?;
                    values.push(Value::Int(if prm.ty.signed() { v } else { v & 0xffff_ffff }));
                    p = n;
                }
            }
            out.push(Msg { fmt, values });
            pos = p;
        }
        Ok(out)
    }

    /// The name an enumeration gives a value (a shutdown's static_string_id).
    pub fn enum_name(&self, enumeration: &str, value: i64) -> Option<&str> {
        self.enumerations
            .get(enumeration)?
            .iter()
            .find(|(_, v)| **v == value)
            .map(|(k, _)| k.as_str())
    }

    /// The enumeration value of a pin name.
    pub fn pin_number(&self, pin: &str) -> Option<i64> {
        self.enumerations.get("pin").and_then(|m| m.get(pin)).copied()
    }
}

fn parse_int(s: &str) -> Option<i64> {
    if let Some(h) = s.strip_prefix("0x") {
        i64::from_str_radix(h, 16).ok()
    } else {
        s.parse().ok()
    }
}

/// A printf-style output format ("Stepper too far in past %u"): its numbers
/// become parameters named arg0, arg1...
fn output_format(id: i32, fmt_s: &str) -> MsgFormat {
    let mut params = Vec::new();
    let b = fmt_s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' && i + 1 < b.len() {
            let rest = &fmt_s[i..];
            let (ty, l) = if rest.starts_with("%hu") {
                (ParamType::U16, 3)
            } else if rest.starts_with("%hi") {
                (ParamType::I16, 3)
            } else if rest.starts_with("%.*s") {
                (ParamType::Bytes, 4)
            } else if rest.starts_with("%*s") {
                (ParamType::Bytes, 3)
            } else if rest.starts_with("%u") {
                (ParamType::U32, 2)
            } else if rest.starts_with("%i") {
                (ParamType::I32, 2)
            } else if rest.starts_with("%c") {
                (ParamType::Byte, 2)
            } else if rest.starts_with("%s") {
                (ParamType::Bytes, 2)
            } else {
                i += 1;
                continue;
            };
            params.push(Param {
                name: format!("arg{}", params.len()),
                ty,
                enumeration: None,
            });
            i += l;
        } else {
            i += 1;
        }
    }
    MsgFormat {
        id,
        format: fmt_s.to_owned(),
        name: "#output".to_owned(),
        params,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DICT: &str = r#"{"commands":{"identify offset=%u count=%c":1,"get_clock":5,
        "config_endstop oid=%c pin=%c pull_up=%c":20,"queue_step oid=%c interval=%u count=%hu add=%hi":30},
        "responses":{"identify_response offset=%u data=%.*s":0,"clock clock=%u":6,
        "stepper_position oid=%c pos=%i":31},
        "output":{"Got %u bytes":90},
        "enumerations":{"pin":{"PA0":[0,16],"PG0":[96,16]}},
        "config":{"CLOCK_FREQ":180000000,"MCU":"stm32f446xx"},"version":"v0.12.0-125-gbfb71bc2d"}"#;

    #[test]
    fn dictionary_parses() {
        let d = Dictionary::from_json(DICT).unwrap();
        assert_eq!(d.pin_number("PG6"), Some(102));
        assert_eq!(d.pin_number("PA15"), Some(15));
        assert_eq!(d.constant_f64("CLOCK_FREQ"), Some(180_000_000.0));
        assert_eq!(d.constant("MCU"), Some("stm32f446xx"));
        let b = d.encode_text("config_endstop oid=1 pin=PG6 pull_up=0").unwrap();
        assert_eq!(b, [20, 1, 0x80, 102, 0]);
        let q = d.lookup_command("queue_step oid=%c interval=%u count=%hu add=%hi").unwrap();
        let b = d.encode(&q, &[0, 45000, 325, -27437]).unwrap();
        let m = d.decode_commands(&b).unwrap();
        assert_eq!(m[0].to_text(), "queue_step oid=0 interval=45000 count=325 add=-27437");
    }

    #[test]
    fn responses_decode() {
        let d = Dictionary::from_json(DICT).unwrap();
        let mut p = Vec::new();
        vlq::encode(&mut p, 31);
        vlq::encode(&mut p, 0);
        vlq::encode(&mut p, -8000);
        vlq::encode(&mut p, 6);
        vlq::encode(&mut p, 3_324_072_726);
        let m = d.decode_payload(&p).unwrap();
        assert_eq!(m[0].int("pos"), -8000);
        assert_eq!(m[1].int("clock"), 3_324_072_726);
    }
}
