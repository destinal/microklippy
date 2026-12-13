// Phase correction left out of the build (the cargo feature `phase-correction`
// off): a [phase_correction] section is refused as any section microklippy does
// not have, and the hooks the rest of the host calls do nothing.
//
// This file is part of microklippy and may be distributed under the terms of
// the GNU GPLv3 license.

use crate::printer::{PResult, Printer};
use mkl_jinja::Value;

/// Never made: Printer::pc stays None.
pub struct PhaseCorrection;

impl Printer {
    pub fn phase_correction_connect(&mut self) -> PResult<()> {
        Ok(())
    }

    pub fn pc_homing(&mut self, _begin: bool) {}

    pub fn pc_status(&mut self) -> Option<Value> {
        None
    }

    pub fn pc_endpoint(&mut self, _method: &str, _params: &Value) -> Option<PResult<Value>> {
        None
    }

    pub fn pc_endpoint_names(&self) -> Vec<String> {
        Vec::new()
    }
}
