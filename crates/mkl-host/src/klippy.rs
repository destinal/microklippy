// Klippy's life cycle on the planning core: the printer's state and its
// messages, start-up (identify, configure, connect, ready), shutdown, the
// restart requests, the timers, the G-code mutex, and the webhooks
// endpoints with their subscriptions.
//
// Follows Klipper's klippy/klippy.py, klippy/webhooks.py and klippy/mcu.py
// (Copyright (C) 2016-2022 Kevin O'Connor <kevin@koconnor.net>, webhooks.py
// Copyright (C) 2020 Eric Callahan <arksine.code@gmail.com>), with
// Creality's changes to them in the creality-k1 profile (Creality's Klipper
// for the K1 series, GPLv3).

use crate::api::{dict, dict_get, dict_set, from_serde, to_json};
use crate::clock::now;
use crate::klog;
use crate::msgs::*;
use crate::printer::{PResult, Printer};
use mkl_jinja::value::Value;
use mkl_time::{ms, HOST_HZ};
use std::collections::{HashMap, VecDeque};
use std::sync::mpsc::Sender;

pub const NEVER: u64 = u64::MAX;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum State {
    #[default]
    Startup,
    Ready,
    Error,
    Shutdown,
}

impl State {
    pub fn name(&self) -> &'static str {
        match self {
            State::Startup => "startup",
            State::Ready => "ready",
            State::Error => "error",
            State::Shutdown => "shutdown",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExitReason {
    Exit,
    ErrorExit,
    Restart,
    FirmwareRestart,
}

/// klippy.py's start_args.
#[derive(Debug, Clone, Default)]
pub struct StartArgs {
    pub config_file: String,
    pub log_file: Option<String>,
    pub apiserver: Option<String>,
    pub start_reason: String,
    pub software_version: String,
    pub cpu_info: String,
    /// what `info` reports as python_path (--python-path; else this program)
    pub python_path: String,
}

pub type TimerCb = fn(&mut Printer, usize, u64) -> u64;

pub struct Timer {
    pub cb: TimerCb,
    pub arg: usize,
    pub when: u64,
    pub running: bool,
}

/// A G-code script waiting for the G-code mutex: from the API (answered when it has run), or
/// from a timer (delayed_gcode, idle_timeout).
pub struct Script {
    pub text: String,
    pub reply: Option<(u64, Value)>,
    /// The delayed_gcode whose timer queued it.
    pub delayed: Option<usize>,
    /// An endpoint's work that holds the mutex (`with gcode.get_mutex()`), run instead of the
    /// text; its result is the answer.
    pub call: Option<(MutexCall, Value)>,
}

/// An endpoint's work under the G-code mutex, with its argument.
pub type MutexCall = fn(&mut Printer, &Value) -> PResult<Value>;

pub struct Subscription {
    pub client: u64,
    pub objects: Vec<(String, Option<Vec<String>>)>,
    pub template: Value,
}

#[derive(Default)]
pub struct Klippy {
    pub state: State,
    pub state_message: String,
    pub args: StartArgs,
    pub exit: Option<ExitReason>,
    pub clients: HashMap<u64, Sender<Vec<u8>>>,
    pub pending: VecDeque<Script>,
    pub mutex_held: u32,
    pub output_subs: Vec<(u64, Value)>,
    pub subs: Vec<Subscription>,
    pub last_query: HashMap<String, Value>,
    pub sub_timer: Option<usize>,
    pub timers: Vec<Timer>,
    pub remote_methods: HashMap<String, (u64, Value)>,
    /// breakheater: an M109/M190/TEMPERATURE_WAIT under way stops waiting.
    pub break_heater: bool,
    /// Messages the planning core answers on the G-code output before the API has a client.
    pub is_printer_ready: bool,
    /// Sections whose module is not ported yet, skipped (listed in the log and in `info`).
    pub skipped: Vec<String>,
}

impl Printer {
    // ---- state

    pub fn state_message(&self) -> (String, State) {
        (self.kx.state_message.clone(), self.kx.state)
    }

    pub fn set_state(&mut self, state: State, msg: &str) {
        self.kx.state = state;
        self.kx.state_message = msg.to_string();
        klog!("state {}: {}", state.name(), msg.trim());
    }

    /// klippy.py's message_ready / message_startup and the restart hints, as the profile has them.
    pub fn msg_ready(&self) -> String {
        "Printer is ready".to_string()
    }

    pub fn msg_startup(&self) -> String {
        if self.profile.creality {
            r#"{"code":"key3", "msg":"Printer is not ready The klippy host software is attempting to connect.  Please retry in a few moments."}"#.to_string()
        } else {
            "Printer is not ready\nThe klippy host software is attempting to connect.  Please\nretry in a few moments.\n"
                .to_string()
        }
    }

    fn message_restart(&self) -> &'static str {
        "Once the underlying issue is corrected, use the \"RESTART\"\ncommand to reload the config and restart the host software.\nPrinter is halted\n"
    }

    fn message_firmware_restart(&self) -> &'static str {
        if self.profile.creality {
            "Once the underlying issue is corrected, use the\n'FIRMWARE_RESTART' command to reset the firmware, reload the\nconfig, and restart the host software.\nError configuring printer\n"
        } else {
            "Once the underlying issue is corrected, use the\n\"FIRMWARE_RESTART\" command to reset the firmware, reload the\nconfig, and restart the host software.\nError configuring printer\n"
        }
    }

    fn message_shutdown(&self) -> &'static str {
        if self.profile.creality {
            "Once the underlying issue is corrected, use the\n'FIRMWARE_RESTART' command to reset the firmware, reload the\nconfig, and restart the host software.\nPrinter is shutdown\n"
        } else {
            "Once the underlying issue is corrected, use the\n\"FIRMWARE_RESTART\" command to reset the firmware, reload the\nconfig, and restart the host software.\nPrinter is shutdown\n"
        }
    }

    /// A configuration error: the state message as klippy.py's _connect() sets it.
    pub fn config_error_state(&mut self, e: &str) {
        let restart = self.message_restart();
        let msg = if self.profile.creality && e.contains("{\"code\":") {
            // klippy.py: the JSON's msg gets the restart hint
            match serde_json::from_str::<serde_json::Value>(e) {
                Ok(mut j) => {
                    if let Some(m) = j.get("msg").and_then(|m| m.as_str()).map(|m| format!("{m}\n{restart}")) {
                        j["msg"] = serde_json::Value::String(m);
                    }
                    py_json_dumps(&j)
                }
                Err(_) => format!("{e}\n{restart}"),
            }
        } else {
            // klippy.py's message_restart starts with a newline
            format!("{e}\n\n{restart}")
        };
        self.set_state(State::Error, &msg);
    }

    /// An MCU connection error (klippy.py: message_mcu_connect_error).
    pub fn mcu_connect_error_state(&mut self, e: &str) {
        let hint = "\n\nOnce the underlying issue is corrected, use the\n\"FIRMWARE_RESTART\" command to reset the firmware, reload the\nconfig, and restart the host software.\nError configuring printer\n";
        let hint = if self.profile.creality {
            self.message_firmware_restart().to_string()
        } else {
            hint.to_string()
        };
        let msg = if self.profile.creality {
            if e.contains("\"msg\"") {
                e.to_string()
            } else {
                format!("{{\"code\":\"key0\", \"msg\":\"{e}{}\"}}", hint)
            }
        } else {
            format!("{e}{hint}")
        };
        self.set_state(State::Error, &msg);
    }

    /// klippy.py's invoke_shutdown().
    pub fn invoke_shutdown(&mut self, msg: &str) {
        self.invoke_shutdown_echo(msg, true);
    }

    /// invoke_shutdown() from inside a command that then fails with the same text (prtouch's
    /// errors on the Nebula line): its "!!" line comes from the command's error alone, as on stock.
    pub fn invoke_shutdown_quiet(&mut self, msg: &str) {
        self.invoke_shutdown_echo(msg, false);
    }

    fn invoke_shutdown_echo(&mut self, msg: &str, echo: bool) {
        if self.kx.state == State::Shutdown {
            return;
        }
        klog!("Transition to shutdown state: {msg}");
        let result = if self.profile.creality {
            if msg.contains('{') {
                msg.to_string()
            } else {
                format!(
                    "{{\"code\":\"key1\", \"msg\":\"{msg}{}\"}}",
                    self.message_shutdown().replace('"', "'")
                )
            }
        } else {
            format!("{msg}{}", self.message_shutdown())
        };
        self.set_state(State::Shutdown, &result);
        if self.shutdown.is_none() {
            self.shutdown = Some(msg.to_string());
        }
        self.end_lease("a shutdown");
        self.vsd_handle_shutdown();
        self.kx.is_printer_ready = false;
        // the MCUs stop (emergency_stop), the heaters drop
        for m in 0..self.mcus.len() {
            if self.mcus[m].dict.lookup_command("emergency_stop").is_ok() && self.mcus[m].freq > 0. {
                let _ = self.send_text(m, "emergency_stop");
            }
        }
        for h in 0..self.heaters.len() {
            self.heaters[h].target = 0.;
        }
        self.respond_info(&format!("Klipper state: {}", "Shutdown"), false);
        if echo {
            self.gcode_respond_raw(&format!("!! {}", result.lines().next().unwrap_or("")));
        }
    }

    pub fn request_exit(&mut self, r: ExitReason) {
        if self.kx.exit.is_none() {
            klog!("Exit request: {r:?}");
            self.kx.exit = Some(r);
        }
    }

    pub fn is_ready(&self) -> bool {
        self.kx.state == State::Ready
    }

    // ---- timers (reactor.register_timer)

    pub fn register_timer(&mut self, cb: TimerCb, arg: usize, when: u64) -> usize {
        self.kx.timers.push(Timer {
            cb,
            arg,
            when,
            running: false,
        });
        self.kx.timers.len() - 1
    }

    pub fn update_timer(&mut self, id: usize, when: u64) {
        if let Some(t) = self.kx.timers.get_mut(id) {
            t.when = when;
        }
    }

    pub fn next_timer(&self) -> u64 {
        self.kx
            .timers
            .iter()
            .filter(|t| !t.running)
            .map(|t| t.when)
            .min()
            .unwrap_or(NEVER)
    }

    /// Runs the timers that are due (a timer that is running is not entered again).
    pub fn run_timers(&mut self) {
        loop {
            let t = now();
            let Some(id) = self.kx.timers.iter().position(|x| !x.running && x.when <= t) else {
                return;
            };
            let (cb, arg) = (self.kx.timers[id].cb, self.kx.timers[id].arg);
            self.kx.timers[id].running = true;
            let next = cb(self, arg, t);
            if let Some(x) = self.kx.timers.get_mut(id) {
                x.running = false;
                // the callback may have moved its own timer (update_timer); keep the earlier
                x.when = if x.when > t { x.when.min(next) } else { next };
            }
        }
    }

    // ---- the G-code mutex and scripts from outside

    /// Queues a script to run once the G-code mutex is free (gcode.run_script()).
    pub fn queue_script(&mut self, text: String, reply: Option<(u64, Value)>) {
        self.kx.pending.push_back(Script {
            text,
            reply,
            delayed: None,
            call: None,
        });
    }

    /// Queues an endpoint's work to run once the G-code mutex is free; its result answers.
    pub fn queue_call(&mut self, f: MutexCall, arg: Value, reply: (u64, Value)) {
        self.kx.pending.push_back(Script {
            text: String::new(),
            reply: Some(reply),
            delayed: None,
            call: Some((f, arg)),
        });
    }

    /// A delayed_gcode's script (its timer has fired; it repeats if the script asks).
    pub fn queue_delayed(&mut self, text: String, i: usize) {
        self.kx.pending.push_back(Script {
            text,
            reply: None,
            delayed: Some(i),
            call: None,
        });
    }

    /// The main loop's turn: one waiting script, if the mutex is free.
    pub fn run_pending(&mut self) -> bool {
        if self.kx.mutex_held > 0 {
            return false;
        }
        let Some(s) = self.kx.pending.pop_front() else {
            return false;
        };
        self.kx.mutex_held += 1;
        let r = match &s.call {
            Some((f, arg)) => f(self, arg),
            None => self.run_script(&s.text).map(|()| dict(vec![])),
        };
        self.kx.mutex_held -= 1;
        if let Some(i) = s.delayed {
            if let Err(e) = &r {
                klog!("Script running error: {e}");
            }
            self.delayed_done(i);
        }
        if let Some((client, id)) = s.reply {
            match r {
                Ok(v) => self.api_send_result(client, &id, v),
                Err(e) => self.api_send_error(client, &id, &e),
            }
        }
        true
    }

    // ---- webhooks

    fn api_send(&mut self, client: u64, msg: &Value) {
        if let Some(out) = self.kx.clients.get(&client) {
            if out.send(to_json(msg).into_bytes()).is_err() {
                self.kx.clients.remove(&client);
            }
        }
    }

    pub fn api_send_result(&mut self, client: u64, id: &Value, result: Value) {
        if id.is_undefined() {
            return;
        }
        let msg = dict(vec![("id", id.clone()), ("result", result)]);
        self.api_send(client, &msg);
    }

    pub fn api_send_error(&mut self, client: u64, id: &Value, e: &str) {
        let msg = dict(vec![
            ("id", id.clone()),
            (
                "error",
                dict(vec![("error", Value::from("WebRequestError")), ("message", Value::from(e))]),
            ),
        ]);
        self.api_send(client, &msg);
    }

    pub fn handle_api(&mut self, ev: ApiEvent) {
        match ev {
            ApiEvent::Connected { client, out } => {
                self.kx.clients.insert(client, out);
            }
            ApiEvent::Disconnected { client } => {
                self.kx.clients.remove(&client);
                self.kx.output_subs.retain(|(c, _)| *c != client);
                self.kx.subs.retain(|s| s.client != client);
                self.kx.remote_methods.retain(|_, (c, _)| *c != client);
            }
            ApiEvent::Bad { client, why } => {
                klog!("webhooks: error decoding request from client {client}: {why}");
                let msg = dict(vec![
                    ("id", Value::None),
                    (
                        "error",
                        dict(vec![("error", Value::from("ValueError")), ("message", Value::from(why))]),
                    ),
                ]);
                self.api_send(client, &msg);
            }
            ApiEvent::Request { client, req } => {
                let id = req.get("id").map(from_serde).unwrap_or(Value::Undefined);
                let method = req.get("method").and_then(|m| m.as_str()).unwrap_or("").to_string();
                let params = req.get("params").map(from_serde).unwrap_or_else(|| dict(vec![]));
                if !matches!(params, Value::Dict(_)) {
                    let e = self.cx("key178", "Invalid request type", &[], None);
                    self.api_send_error(client, &id, &e);
                    return;
                }
                match self.handle_endpoint(client, &id, &method, &params) {
                    Ok(Some(result)) => self.api_send_result(client, &id, result),
                    Ok(None) => {}
                    Err(e) => self.api_send_error(client, &id, &e),
                }
            }
        }
    }

    /// The endpoints: Ok(Some(result)) answered now, Ok(None) answered later.
    fn handle_endpoint(&mut self, client: u64, id: &Value, method: &str, params: &Value) -> PResult<Option<Value>> {
        let get_str = |p: &Printer, k: &str| -> PResult<String> {
            match dict_get(params, k) {
                Some(Value::Str(s)) => Ok(s.to_string()),
                Some(_) => Err(p.cx("key180", &format!("Invalid Argument Type [{k}]"), &[k], None)),
                None => Err(p.cx("key179", &format!("Missing Argument [{k}]"), &[k], None)),
            }
        };
        match method {
            "info" => {
                let (msg, state) = self.state_message();
                let a = &self.kx.args;
                let host = std::fs::read_to_string("/proc/sys/kernel/hostname")
                    .map(|s| s.trim().to_string())
                    .unwrap_or_default();
                let opt = |s: &Option<String>| s.clone().map(Value::from).unwrap_or(Value::None);
                Ok(Some(dict(vec![
                    ("state", Value::from(state.name())),
                    ("state_message", Value::from(msg)),
                    ("hostname", Value::from(host)),
                    ("klipper_path", Value::from(self.profile.klipper_path.as_str())),
                    ("python_path", Value::from(a.python_path.as_str())),
                    ("log_file", opt(&a.log_file)),
                    ("config_file", Value::from(a.config_file.as_str())),
                    ("software_version", Value::from(a.software_version.as_str())),
                    ("cpu_info", Value::from(a.cpu_info.as_str())),
                ])))
            }
            "shakehands" if self.profile.creality => {
                let (msg, state) = self.state_message();
                Ok(Some(dict(vec![
                    ("state", Value::from(state.name())),
                    ("state_message", Value::from(msg)),
                    ("shakehands_id", id.clone()),
                    ("curtime", Value::Float(now() as f64 / HOST_HZ as f64)),
                ])))
            }
            "emergency_stop" => {
                self.invoke_shutdown("Shutdown due to webhooks request");
                Ok(Some(dict(vec![])))
            }
            "list_endpoints" => Ok(Some(dict(vec![(
                "endpoints",
                Value::from(self.endpoint_names().into_iter().map(Value::from).collect::<Vec<_>>()),
            )]))),
            "register_remote_method" => {
                let name = get_str(self, "remote_method")?;
                let template = dict_get(params, "response_template").unwrap_or_else(|| dict(vec![]));
                self.kx.remote_methods.insert(name, (client, template));
                Ok(Some(dict(vec![])))
            }
            "gcode/help" => Ok(Some(self.gcode_help_value())),
            "gcode/script" => {
                let script = get_str(self, "script")?;
                self.queue_script(script, Some((client, id.clone())));
                Ok(None)
            }
            "gcode/restart" => {
                self.queue_script("RESTART".into(), None);
                Ok(Some(dict(vec![])))
            }
            "gcode/firmware_restart" => {
                self.queue_script("FIRMWARE_RESTART".into(), None);
                Ok(Some(dict(vec![])))
            }
            "gcode/subscribe_output" => {
                let template = dict_get(params, "response_template").unwrap_or_else(|| dict(vec![]));
                self.kx.output_subs.push((client, template));
                Ok(Some(dict(vec![])))
            }
            "objects/list" => Ok(Some(dict(vec![(
                "objects",
                Value::from(self.object_names().into_iter().map(Value::from).collect::<Vec<_>>()),
            )]))),
            "objects/query" | "objects/subscribe" => {
                let objs = match dict_get(params, "objects") {
                    Some(Value::Dict(d)) => d.clone(),
                    _ => return Err(self.cx("key179", "Missing Argument [objects]", &["objects"], None)),
                };
                let mut spec: Vec<(String, Option<Vec<String>>)> = Vec::new();
                for (k, v) in objs.iter() {
                    let Value::Str(name) = k else {
                        return Err(self.cx("key187", "Invalid argument", &[], None));
                    };
                    let fields = match v {
                        Value::None => None,
                        Value::List(l) => {
                            let mut f = Vec::new();
                            for x in l.iter() {
                                match x {
                                    Value::Str(s) => f.push(s.to_string()),
                                    _ => return Err(self.cx("key187", "Invalid argument", &[], None)),
                                }
                            }
                            Some(f)
                        }
                        _ => return Err(self.cx("key187", "Invalid argument", &[], None)),
                    };
                    spec.push((name.to_string(), fields));
                }
                let eventtime = now();
                let status = self.query_status(&mut spec, eventtime, true);
                if method == "objects/subscribe" {
                    let template = dict_get(params, "response_template").unwrap_or_else(|| dict(vec![]));
                    self.kx.subs.retain(|s| s.client != client);
                    self.kx.subs.push(Subscription {
                        client,
                        objects: spec,
                        template,
                    });
                    if self.kx.sub_timer.is_none() {
                        let t = self.register_timer(subscription_timer, 0, now() + ms(250));
                        self.kx.sub_timer = Some(t);
                    }
                }
                Ok(Some(dict(vec![
                    ("eventtime", Value::Float(eventtime as f64 / HOST_HZ as f64)),
                    ("status", status),
                ])))
            }
            "query_endstops/status" if self.rails.len() == 3 => self.query_endstops_request(client, id),
            // bed_mesh's (mainline; not in Klipper v0.11: creality)
            "bed_mesh/dump_mesh" if self.bed_mesh.is_some() && !self.profile.creality => {
                self.bed_mesh_dump_request(client, id, params)
            }
            m if m.starts_with("phase_correction/") && self.pc.is_some() => match self.pc_endpoint(m, params) {
                Some(r) => r.map(Some),
                None => Err(self.cx(
                    "key184",
                    &format!("webhooks: No registered callback for path '{m}'"),
                    &[m],
                    None,
                )),
            },
            _ => match self.vendor_endpoint(client, id, method, params)? {
                // answered later (a script waiting for the G-code mutex)
                Some(Value::Undefined) => Ok(None),
                Some(r) => Ok(Some(r)),
                None => Err(self.cx(
                    "key184",
                    &format!("webhooks: No registered callback for path '{method}'"),
                    &[method],
                    None,
                )),
            },
        }
    }

    pub fn endpoint_names(&self) -> Vec<String> {
        let mut v: Vec<String> = [
            "list_endpoints",
            "gcode/help",
            "gcode/script",
            "gcode/restart",
            "gcode/firmware_restart",
            "gcode/subscribe_output",
            "info",
            "emergency_stop",
            "register_remote_method",
            "objects/list",
            "objects/query",
            "objects/subscribe",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        if self.rails.len() == 3 {
            v.push("query_endstops/status".to_string());
        }
        if self.bed_mesh.is_some() && !self.profile.creality {
            v.push("bed_mesh/dump_mesh".to_string());
        }
        v.extend(self.vendor_endpoint_names());
        v.extend(self.pc_endpoint_names());
        v
    }

    /// QueryStatusHelper._do_query() for one client: the fields asked for; changed ones only
    /// unless `is_query` (compared with the last query of all clients, as Klippy does).
    fn query_status(&mut self, spec: &mut [(String, Option<Vec<String>>)], eventtime: u64, is_query: bool) -> Value {
        let mut out: Vec<(Value, Value)> = Vec::new();
        let mut cache: HashMap<String, Value> = HashMap::new();
        for (name, fields) in spec.iter_mut() {
            let res = match cache.get(name.as_str()) {
                Some(r) => r.clone(),
                None => {
                    let r = self.status(name, eventtime).unwrap_or_else(|| dict(vec![]));
                    cache.insert(name.clone(), r.clone());
                    r
                }
            };
            let req: Vec<String> = match fields {
                Some(f) => f.clone(),
                None => {
                    let keys: Vec<String> = match &res {
                        Value::Dict(d) => d.iter().map(|(k, _)| k.to_py_str()).collect(),
                        _ => Vec::new(),
                    };
                    if !keys.is_empty() {
                        *fields = Some(keys.clone());
                    }
                    keys
                }
            };
            let last = self.kx.last_query.get(name.as_str()).cloned().unwrap_or_else(|| dict(vec![]));
            let mut cres: Vec<(Value, Value)> = Vec::new();
            for f in req {
                let rd = dict_get(&res, &f).unwrap_or(Value::None);
                // compared as Python compares the two values (named tuples by their items)
                let changed = match dict_get(&last, &f) {
                    Some(l) => !value_eq(&l, &rd),
                    None => !matches!(rd, Value::None),
                };
                if is_query || changed {
                    cres.push((Value::from(f.as_str()), rd));
                }
            }
            if !cres.is_empty() || is_query {
                out.push((Value::from(name.as_str()), Value::Dict(std::rc::Rc::new(cres))));
            }
        }
        if !is_query {
            for (k, v) in cache {
                self.kx.last_query.insert(k, v);
            }
        }
        Value::Dict(std::rc::Rc::new(out))
    }

    /// The subscription timer (every 250 ms while anyone is subscribed).
    fn push_subscriptions(&mut self) {
        let eventtime = now();
        let mut subs = std::mem::take(&mut self.kx.subs);
        // all clients compare with the same last query, refreshed once per round
        let mut sends = Vec::new();
        let saved_last = self.kx.last_query.clone();
        for s in subs.iter_mut() {
            self.kx.last_query = saved_last.clone();
            let status = self.query_status(&mut s.objects, eventtime, false);
            if !status.is_empty() {
                let mut msg = s.template.clone();
                if !matches!(msg, Value::Dict(_)) {
                    msg = dict(vec![]);
                }
                dict_set(
                    &mut msg,
                    "params",
                    dict(vec![
                        ("eventtime", Value::Float(eventtime as f64 / HOST_HZ as f64)),
                        ("status", status),
                    ]),
                );
                sends.push((s.client, msg));
            }
        }
        // the new last query: every object any client asked for, as it is now
        let mut newlast = saved_last;
        for s in subs.iter() {
            for (name, _) in &s.objects {
                if let Some(v) = self.status(name, eventtime) {
                    newlast.insert(name.clone(), v);
                }
            }
        }
        self.kx.last_query = newlast;
        // a client may have subscribed while the status was computed
        subs.append(&mut self.kx.subs);
        self.kx.subs = subs;
        for (c, m) in sends {
            self.api_send(c, &m);
        }
    }

    /// G-code output to the clients that subscribed to it (gcode.respond_raw()).
    pub fn gcode_respond_raw(&mut self, msg: &str) {
        klog!("{msg}");
        if self.kx.output_subs.is_empty() {
            if self.echo_output {
                println!("{msg}");
            }
            return;
        }
        let subs = self.kx.output_subs.clone();
        for (c, template) in subs {
            let mut m = template;
            if !matches!(m, Value::Dict(_)) {
                m = dict(vec![]);
            }
            dict_set(&mut m, "params", dict(vec![("response", Value::from(msg))]));
            self.api_send(c, &m);
        }
        if self.echo_output {
            println!("{msg}");
        }
    }

    /// gcode.respond_info(): each line with "// ".
    pub fn respond_info(&mut self, msg: &str, log: bool) {
        if log {
            klog!("{msg}");
        }
        let lines: Vec<&str> = msg.trim().split('\n').map(|l| l.trim()).collect();
        let text = format!("// {}", lines.join("\n// "));
        self.gcode_respond_raw(&text);
    }

    /// action_call_remote_method(): a client's method, called with keyword arguments.
    pub fn call_remote_method(&mut self, method: &str, kwargs: Value) -> PResult<()> {
        let Some((client, template)) = self.kx.remote_methods.get(method).cloned() else {
            return Err(self.cx("key185", &format!("Remote method '{method}' not registered"), &[method], None));
        };
        if !self.kx.clients.contains_key(&client) {
            return Err(self.cx(
                "key186",
                &format!("No active connections for method '{method}'"),
                &[method],
                None,
            ));
        }
        let mut m = template;
        if !matches!(m, Value::Dict(_)) {
            m = dict(vec![]);
        }
        dict_set(&mut m, "params", kwargs);
        self.api_send(client, &m);
        Ok(())
    }

    // ---- the event pump

    /// Handles what came in without a waiter (API requests), runs the timers.
    pub fn poll_events(&mut self) {
        self.run_timers();
        if !self.tmc.enable_pending.is_empty() && !self.tmc.uarts.iter().any(|u| u.busy) {
            self.tmc_run_enables();
        }
    }

    /// The main loop: until an exit is requested, run waiting scripts and let time pass.
    pub fn main_loop(&mut self) -> ExitReason {
        while self.kx.exit.is_none() {
            if self.run_pending() {
                continue;
            }
            if self.sd_work() {
                continue;
            }
            let _ = self.wait_for(ms(100), |p, _| {
                (p.kx.exit.is_some() || !p.kx.pending.is_empty()).then_some(())
            });
        }
        self.kx.exit.unwrap_or(ExitReason::Exit)
    }
}

fn subscription_timer(p: &mut Printer, _arg: usize, t: u64) -> u64 {
    if p.kx.subs.is_empty() {
        return t + ms(250);
    }
    p.push_subscriptions();
    t + ms(250)
}

/// Python's json.dumps() with its default separators (", " and ": "), for the state message
/// klippy.py re-writes from Creality's JSON errors.
pub fn py_json_dumps(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::Object(o) => {
            let parts: Vec<String> = o
                .iter()
                .map(|(k, v)| {
                    format!(
                        "{}: {}",
                        py_json_dumps(&serde_json::Value::String(k.clone())),
                        py_json_dumps(v)
                    )
                })
                .collect();
            format!("{{{}}}", parts.join(", "))
        }
        serde_json::Value::Array(a) => format!("[{}]", a.iter().map(py_json_dumps).collect::<Vec<_>>().join(", ")),
        other => to_json(&from_serde(other)),
    }
}

/// Python's == on status values: named tuples by their items, dictionaries and lists deeply.
pub fn value_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Obj(x), Value::Obj(y)) => match (x.items(), y.items()) {
            (Some(p), Some(q)) => p.len() == q.len() && p.iter().zip(q.iter()).all(|(u, v)| value_eq(u, v)),
            _ => std::rc::Rc::ptr_eq(x, y),
        },
        (Value::List(x), Value::List(y)) | (Value::Tuple(x), Value::Tuple(y)) => {
            std::rc::Rc::ptr_eq(x, y) || (x.len() == y.len() && x.iter().zip(y.iter()).all(|(u, v)| value_eq(u, v)))
        }
        (Value::Dict(x), Value::Dict(y)) => {
            std::rc::Rc::ptr_eq(x, y)
                || (x.len() == y.len()
                    && x.iter()
                        .zip(y.iter())
                        .all(|((k1, v1), (k2, v2))| mkl_jinja::value::py_eq(k1, k2) && value_eq(v1, v2)))
        }
        _ => mkl_jinja::value::py_eq(a, b),
    }
}
