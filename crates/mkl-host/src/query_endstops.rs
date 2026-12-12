// QUERY_ENDSTOPS (and M119), the query_endstops/status endpoint and the query_endstops status
// object: each rail's endstop read from its board.
//
// Follows Klipper's klippy/extras/query_endstops.py (Copyright (C) 2018-2019 Kevin O'Connor
// <kevin@koconnor.net>), GPLv3; the same in v0.11 and v0.14.

use crate::gcode::GCmd;
use crate::printer::{PResult, Printer};
use mkl_jinja::Value;

impl Printer {
    /// The registered endstops in the order Klipper registers them (stepper.PrinterRail's
    /// lookup_endstop(), rail by rail): (endstop, name). A probe:z_virtual_endstop is the
    /// probe's own endstop, read as the probe's query_endstop() reads it.
    fn query_endstops_list(&self) -> Vec<(usize, String)> {
        let mut out: Vec<(usize, String)> = Vec::new();
        // the rail's name, whatever the pin: Klipper v0.14 reports "stepper_z" for
        // [stepper_z]; v0.11 (the Creality profiles) the stepper's short name, "z"
        for (axis, r) in self.rails.iter().enumerate() {
            for (e, _) in &r.endstops {
                if !out.iter().any(|(x, _)| x == e) {
                    let short = ["x", "y", "z"][axis];
                    let name = if self.profile.creality {
                        short.to_string()
                    } else {
                        format!("stepper_{short}")
                    };
                    out.push((*e, name));
                }
            }
        }
        out
    }

    /// The pins' states now, kept as last_query.
    fn query_endstops_now(&mut self) -> PResult<Vec<(String, bool)>> {
        let print_time = self.get_last_move_time();
        let mut state = Vec::new();
        for (e, name) in self.query_endstops_list() {
            state.push((name, self.endstop_query(e, print_time)?));
        }
        self.query_endstops_last = state.clone();
        Ok(state)
    }

    /// The query_endstops status object.
    pub fn query_endstops_status(&self) -> Value {
        let last = self
            .query_endstops_last
            .iter()
            // the pin's value as the board gives it (0 or 1), not a boolean
            .map(|(n, t)| (n.as_str(), Value::Int(*t as i64)))
            .collect();
        Value::dict(vec![("last_query", Value::dict(last))])
    }

    /// The query_endstops/status endpoint: under the G-code mutex, as Klippy runs it (Ok(None):
    /// answered later).
    pub fn query_endstops_request(&mut self, client: u64, id: &Value) -> PResult<Option<Value>> {
        if self.kx.mutex_held > 0 || !self.kx.pending.is_empty() {
            self.queue_call(query_endstops_finish, Value::None, (client, id.clone()));
            return Ok(None);
        }
        self.kx.mutex_held += 1;
        let r = query_endstops_finish(self, &Value::None);
        self.kx.mutex_held -= 1;
        r.map(Some)
    }
}

fn state_text(t: bool) -> &'static str {
    if t {
        "TRIGGERED"
    } else {
        "open"
    }
}

fn query_endstops_finish(p: &mut Printer, _arg: &Value) -> PResult<Value> {
    let state = p.query_endstops_now()?;
    Ok(Value::dict(
        state.iter().map(|(n, t)| (n.as_str(), Value::from(state_text(*t)))).collect(),
    ))
}

/// QUERY_ENDSTOPS, M119
pub fn cmd_query_endstops(p: &mut Printer, _g: &mut GCmd) -> PResult<()> {
    let state = p.query_endstops_now()?;
    let msg: Vec<String> = state.iter().map(|(n, t)| format!("{n}:{}", state_text(*t))).collect();
    p.gcode_respond_raw(&msg.join(" "));
    Ok(())
}
