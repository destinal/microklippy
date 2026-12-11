// Creality's prtouch (the K1 family's strain-gauge probe, `pr_version: 1`),
// ported clean-room: from the specification written from the compiled
// module and scribbler's bench captures only
// (mkl-specs: PRTOUCH-SPEC-CR.md), never from Creality's own source.
//
// The interface other modules use is in place; the bodies wait for the
// specification. Parts a separate coder writes from the specification (see
// the clean-room record of the K1C pilot) are marked SPEC-ONLY below.

use crate::printer::{PResult, Printer};

/// The [prtouch_v2] section's prtouch state.
#[derive(Default)]
pub struct Prtouch {
    pub section: String,
}

fn not_yet(what: &str) -> String {
    format!("prtouch: {what} is not ported yet (stage 3 of the K1C pilot)")
}

// SPEC-ONLY (written by a separate coder from the specification alone):
// - the error table and its message texts (codes key520 .. key533);
// - the step count and step period of a touch (get_step_cnts);
// - the mesh post-processing at a mesh's last point, with its neighbour handling;
// - SAFE_DOWN_Z.

impl Printer {
    /// [prtouch_v2]: the loader picks version 1 or 2 by pr_version and adds the `probe` object.
    pub fn load_prtouch(&mut self, sec: &str) -> PResult<()> {
        let v = self.cfg.get_i64(sec, "pr_version", Some(1))?;
        if v != 1 {
            return Err(format!("[{sec}] pr_version {v}: only version 1 is ported"));
        }
        self.prtouch = Some(Prtouch {
            section: sec.to_string(),
        });
        self.load_probe(sec)
    }

    /// Z homing (homing's hand-over for G28 Z): true when it homed.
    pub fn prtouch_run_g28_z(&mut self) -> PResult<bool> {
        Err(not_yet("Z homing (run_G28_Z)"))
    }

    /// One probe at the current XY (homing's probing_move): the toolhead's X, Y and the touch's Z.
    pub fn prtouch_run_g29_z(&mut self) -> PResult<[f64; 3]> {
        Err(not_yet("probing (run_G29_Z)"))
    }

    /// The travel to a mesh point (ProbePointsHelper's move to the next point).
    pub fn prtouch_run_to_next(&mut self, _next: [f64; 2]) -> PResult<()> {
        Err(not_yet("travel between probe points (run_to_next)"))
    }

    /// QUERY_PROBE's query: the bench shows "probe: open" and no board traffic.
    pub fn prtouch_query_endstop(&mut self, _print_time: u64) -> PResult<bool> {
        Ok(false)
    }

    pub fn prtouch_multi_probe_begin(&mut self) -> PResult<()> {
        Ok(())
    }

    pub fn prtouch_multi_probe_end(&mut self) -> PResult<()> {
        Ok(())
    }
}
