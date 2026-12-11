// The log (klippy.py -l FILE): lines with their time, to the file and, without one, to
// standard error.

use std::io::Write;
use std::sync::Mutex;

static LOG: Mutex<Option<std::fs::File>> = Mutex::new(None);

pub fn init(path: Option<&str>) {
    if let Some(p) = path {
        match std::fs::OpenOptions::new().create(true).append(true).open(p) {
            Ok(f) => *LOG.lock().unwrap() = Some(f),
            Err(e) => eprintln!("microklippy: log {p}: {e}"),
        }
    }
}

pub fn write(msg: &str) {
    let t = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.);
    let mut g = LOG.lock().unwrap();
    match g.as_mut() {
        Some(f) => {
            let _ = writeln!(f, "[{t:.3}] {msg}");
        }
        None => eprintln!("{msg}"),
    }
}

#[macro_export]
macro_rules! klog {
    ($($arg:tt)*) => {
        $crate::log::write(&format!($($arg)*))
    };
}
