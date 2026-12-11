// The log (klippy.py -l FILE): lines with their time, to the file and, without one, to
// standard error.
//
// As Klippy's queuelogger, the file is written by a thread of its own: the K1's /usr/data is
// mounted `sync`, where each write waits for the flash (tens of milliseconds on scribbler's
// emulated eMMC), and a module that logs much (prtouch logs every touch's samples) must not
// wait for that. The writer takes whatever has queued up and writes it in one go.

use std::io::Write;
use std::sync::mpsc::{channel, Sender};
use std::sync::Mutex;

enum Item {
    Line(String),
    /// written up to here: tell the sender
    Flush(Sender<()>),
}

static LOG: Mutex<Option<Sender<Item>>> = Mutex::new(None);

pub fn init(path: Option<&str>) {
    let Some(p) = path else { return };
    let mut f = match std::fs::OpenOptions::new().create(true).append(true).open(p) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("microklippy: log {p}: {e}");
            return;
        }
    };
    let (tx, rx) = channel::<Item>();
    let spawned = std::thread::Builder::new().name("log".into()).spawn(move || {
        while let Ok(first) = rx.recv() {
            let mut buf = String::new();
            let mut acks = Vec::new();
            let mut item = Some(first);
            while let Some(i) = item {
                match i {
                    Item::Line(l) => buf.push_str(&l),
                    Item::Flush(a) => acks.push(a),
                }
                item = rx.try_recv().ok();
            }
            let _ = f.write_all(buf.as_bytes());
            for a in acks {
                let _ = a.send(());
            }
        }
    });
    if spawned.is_ok() {
        *LOG.lock().unwrap() = Some(tx);
    }
}

pub fn write(msg: &str) {
    let t = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.);
    let g = LOG.lock().unwrap();
    match g.as_ref() {
        Some(tx) => {
            let _ = tx.send(Item::Line(format!("[{t:.3}] {msg}\n")));
        }
        None => eprintln!("{msg}"),
    }
}

/// Waits (up to two seconds) until everything logged so far is in the file: before the
/// program exits.
pub fn flush() {
    let tx = LOG.lock().unwrap().clone();
    if let Some(tx) = tx {
        let (atx, arx) = channel::<()>();
        if tx.send(Item::Flush(atx)).is_ok() {
            let _ = arx.recv_timeout(std::time::Duration::from_secs(2));
        }
    }
}

#[macro_export]
macro_rules! klog {
    ($($arg:tt)*) => {
        $crate::log::write(&format!($($arg)*))
    };
}
