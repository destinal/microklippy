// The desktop's host tick: nanoseconds of the monotonic clock since the
// program started.

use std::sync::OnceLock;
use std::time::Instant;

static ORIGIN: OnceLock<Instant> = OnceLock::new();

pub fn init() {
    ORIGIN.get_or_init(Instant::now);
}

/// Host ticks (ns) now. Starts at one second so that 0 can mean "never".
pub fn now() -> u64 {
    let o = ORIGIN.get_or_init(Instant::now);
    o.elapsed().as_nanos() as u64 + mkl_time::HOST_HZ
}
