// Klippy's API server: a Unix socket (klippy.py -a PATH), JSON messages
// ended by 0x03, requests with "id", "method" and "params". The socket's
// threads only move bytes; every request is answered by the planning core
// (webhooks.py's handlers run there, as in Klippy's reactor).
//
// Follows Klipper's klippy/webhooks.py (Copyright (C) 2020 Eric Callahan
// <arksine.code@gmail.com>), GPLv3.

use crate::msgs::{ApiEvent, FromMotion};
use mkl_jinja::pyfmt::float_repr;
use mkl_jinja::value::Value;
use std::collections::HashMap;
use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

pub struct ApiServer {
    path: String,
    stop: Arc<AtomicBool>,
    streams: Arc<Mutex<HashMap<u64, std::os::unix::net::UnixStream>>>,
}

static NEXT_CLIENT: AtomicUsize = AtomicUsize::new(1);

impl ApiServer {
    /// Listens on `path` (an old socket there is removed first, as Klippy does).
    pub fn start(path: &str, tx: Sender<FromMotion>) -> std::io::Result<ApiServer> {
        let _ = std::fs::remove_file(path);
        let listener = std::os::unix::net::UnixListener::bind(path)?;
        let stop = Arc::new(AtomicBool::new(false));
        let streams: Arc<Mutex<HashMap<u64, std::os::unix::net::UnixStream>>> = Arc::default();
        let (stop2, streams2) = (stop.clone(), streams.clone());
        std::thread::Builder::new().name("api-accept".into()).spawn(move || {
            for conn in listener.incoming() {
                if stop2.load(Ordering::SeqCst) {
                    break;
                }
                let Ok(stream) = conn else { continue };
                let client = NEXT_CLIENT.fetch_add(1, Ordering::SeqCst) as u64;
                let Ok(reader) = stream.try_clone() else { continue };
                let Ok(writer) = stream.try_clone() else { continue };
                streams2.lock().unwrap().insert(client, stream);
                let (otx, orx) = std::sync::mpsc::channel::<Vec<u8>>();
                if tx.send(FromMotion::Api(ApiEvent::Connected { client, out: otx })).is_err() {
                    break;
                }
                spawn_writer(client, writer, orx);
                spawn_reader(client, reader, tx.clone(), streams2.clone());
            }
        })?;
        Ok(ApiServer {
            path: path.to_string(),
            stop,
            streams,
        })
    }
}

impl Drop for ApiServer {
    /// klippy:disconnect: every client is dropped and the socket removed.
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        for (_, s) in self.streams.lock().unwrap().drain() {
            let _ = s.shutdown(std::net::Shutdown::Both);
        }
        // wake the accept loop so that it sees the stop flag
        let _ = std::os::unix::net::UnixStream::connect(&self.path);
        let _ = std::fs::remove_file(&self.path);
    }
}

fn spawn_writer(client: u64, mut w: std::os::unix::net::UnixStream, rx: std::sync::mpsc::Receiver<Vec<u8>>) {
    let _ = std::thread::Builder::new().name(format!("api-tx{client}")).spawn(move || {
        while let Ok(mut msg) = rx.recv() {
            msg.push(0x03);
            if w.write_all(&msg).is_err() {
                break;
            }
        }
    });
}

fn spawn_reader(
    client: u64,
    mut r: std::os::unix::net::UnixStream,
    tx: Sender<FromMotion>,
    streams: Arc<Mutex<HashMap<u64, std::os::unix::net::UnixStream>>>,
) {
    let _ = std::thread::Builder::new().name(format!("api-rx{client}")).spawn(move || {
        let mut buf = vec![0u8; 8192];
        let mut partial: Vec<u8> = Vec::new();
        loop {
            let n = match r.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => n,
            };
            partial.extend_from_slice(&buf[..n]);
            while let Some(k) = partial.iter().position(|&b| b == 0x03) {
                let msg: Vec<u8> = partial.drain(..=k).collect();
                let body = &msg[..msg.len() - 1];
                let ev = match serde_json::from_slice::<serde_json::Value>(body) {
                    Ok(req) => ApiEvent::Request { client, req },
                    Err(e) => ApiEvent::Bad {
                        client,
                        why: format!("{e}: {}", String::from_utf8_lossy(body)),
                    },
                };
                if tx.send(FromMotion::Api(ev)).is_err() {
                    return;
                }
            }
        }
        streams.lock().unwrap().remove(&client);
        let _ = tx.send(FromMotion::Api(ApiEvent::Disconnected { client }));
    });
}

// ---- JSON as Python's json.dumps writes it (ensure_ascii, float repr)

pub fn to_json(v: &Value) -> String {
    let mut s = String::new();
    write_json(v, &mut s);
    s
}

pub fn write_json(v: &Value, out: &mut String) {
    match v {
        Value::Undefined | Value::None => out.push_str("null"),
        Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Value::Int(i) => out.push_str(&i.to_string()),
        Value::Float(f) => {
            if f.is_nan() {
                out.push_str("NaN")
            } else if f.is_infinite() {
                out.push_str(if *f > 0. { "Infinity" } else { "-Infinity" })
            } else {
                out.push_str(&float_repr(*f))
            }
        }
        Value::Str(s) => write_str(s, out),
        Value::List(l) | Value::Tuple(l) => {
            out.push('[');
            for (i, x) in l.iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                write_json(x, out);
            }
            out.push(']');
        }
        Value::Dict(d) => {
            out.push('{');
            for (i, (k, x)) in d.iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                let key = match k {
                    Value::Str(s) => s.to_string(),
                    Value::Bool(b) => (if *b { "true" } else { "false" }).to_string(),
                    Value::None => "null".to_string(),
                    other => other.to_py_str(),
                };
                write_str(&key, out);
                out.push(':');
                write_json(x, out);
            }
            out.push('}');
        }
        Value::Namespace(n) => {
            let d: Vec<(Value, Value)> = n.borrow().iter().map(|(k, v)| (Value::from(k.as_str()), v.clone())).collect();
            write_json(&Value::Dict(std::rc::Rc::new(d)), out)
        }
        Value::Obj(o) => match o.items() {
            // a named tuple (Coord) is a list in JSON
            Some(items) => write_json(&Value::List(std::rc::Rc::new(items)), out),
            None => write_str(&o.repr(), out),
        },
        Value::Printer => out.push_str("null"),
    }
}

fn write_str(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 || (c as u32) > 0x7e => {
                let mut buf = [0u16; 2];
                for u in c.encode_utf16(&mut buf) {
                    out.push_str(&format!("\\u{u:04x}"));
                }
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// A request's JSON as a template value.
pub fn from_serde(v: &serde_json::Value) -> Value {
    match v {
        serde_json::Value::Null => Value::None,
        serde_json::Value::Bool(b) => Value::Bool(*b),
        serde_json::Value::Number(n) => match n.as_i64() {
            Some(i) => Value::Int(i),
            None => Value::Float(n.as_f64().unwrap_or(0.)),
        },
        serde_json::Value::String(s) => Value::from(s.as_str()),
        serde_json::Value::Array(a) => Value::List(std::rc::Rc::new(a.iter().map(from_serde).collect())),
        serde_json::Value::Object(o) => Value::Dict(std::rc::Rc::new(
            o.iter().map(|(k, v)| (Value::from(k.as_str()), from_serde(v))).collect(),
        )),
    }
}

/// A dictionary value from name/value pairs.
pub fn dict(items: Vec<(&str, Value)>) -> Value {
    Value::dict(items)
}

/// Sets a key of a dictionary value (adding it at the end).
pub fn dict_set(d: &mut Value, key: &str, v: Value) {
    if let Value::Dict(items) = d {
        let items = std::rc::Rc::make_mut(items);
        let k = Value::from(key);
        if let Some(slot) = items.iter_mut().find(|(x, _)| mkl_jinja::value::py_eq(x, &k)) {
            slot.1 = v;
        } else {
            items.push((k, v));
        }
    }
}

pub fn dict_get(d: &Value, key: &str) -> Option<Value> {
    match d {
        Value::Dict(items) => Value::dict_get(items, &Value::from(key)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_like_python() {
        let v = dict(vec![
            ("a", Value::Float(1.0)),
            ("b", Value::from("é\n")),
            (
                "c",
                Value::List(std::rc::Rc::new(vec![Value::None, Value::Bool(true), Value::Float(1e-5)])),
            ),
        ]);
        assert_eq!(to_json(&v), "{\"a\":1.0,\"b\":\"\\u00e9\\n\",\"c\":[null,true,1e-05]}");
    }
}
