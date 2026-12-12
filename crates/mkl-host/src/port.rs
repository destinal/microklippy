// A board's line on the desktop: a Unix socket (a simulated board), a TCP
// port, or a serial device. A reader thread hands received bytes with their
// arrival time to the motion core.

use crate::clock::now;
use crate::motion::MotionIn;
use std::io::{Read, Write};
use std::sync::mpsc::Sender;

pub struct Opened {
    pub reader: Box<dyn Read + Send>,
    pub writer: Box<dyn Write + Send>,
}

/// Opens "unix:PATH", "tcp:HOST:PORT", or a serial device path.
pub fn open(spec: &str, baud: u32) -> Result<Opened, String> {
    if let Some(path) = spec.strip_prefix("unix:") {
        #[cfg(unix)]
        {
            let s = std::os::unix::net::UnixStream::connect(path).map_err(|e| format!("{path}: {e}"))?;
            let r = s.try_clone().map_err(|e| e.to_string())?;
            return Ok(Opened {
                reader: Box::new(r),
                writer: Box::new(s),
            });
        }
        #[cfg(not(unix))]
        return Err(format!("{path}: Unix sockets are not available here"));
    }
    if let Some(addr) = spec.strip_prefix("tcp:") {
        let s = std::net::TcpStream::connect(addr).map_err(|e| format!("{addr}: {e}"))?;
        s.set_nodelay(true).ok();
        let r = s.try_clone().map_err(|e| e.to_string())?;
        return Ok(Opened {
            reader: Box::new(r),
            writer: Box::new(s),
        });
    }
    open_serial(spec, baud)
}

#[cfg(unix)]
fn open_serial(path: &str, baud: u32) -> Result<Opened, String> {
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;
    // O_NOCTTY, as pyserial opens it for Klippy: a program started by systemd has no controlling
    // terminal, and would otherwise take the board's tty as its own; when a USB board then goes
    // away (a firmware restart re-enumerates it) the kernel hangs that terminal up and SIGHUP
    // ends the program.
    let f = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOCTTY)
        .open(path)
        .map_err(|e| format!("{path}: {e}"))?;
    // raw mode at the board's speed
    unsafe {
        let fd = f.as_raw_fd();
        let mut t: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut t) == 0 {
            libc::cfmakeraw(&mut t);
            // pyserial's: ignore the modem lines, enable the receiver
            t.c_cflag |= libc::CLOCAL | libc::CREAD;
            let speed = match baud {
                115200 => libc::B115200,
                230400 => libc::B230400,
                #[cfg(target_os = "linux")]
                250000 => 0o010003, // a custom rate; Linux USB serial devices ignore it
                _ => libc::B115200,
            };
            libc::cfsetispeed(&mut t, speed);
            libc::cfsetospeed(&mut t, speed);
            libc::tcsetattr(fd, libc::TCSANOW, &t);
        }
    }
    let r = f.try_clone().map_err(|e| e.to_string())?;
    Ok(Opened {
        reader: Box::new(r),
        writer: Box::new(f),
    })
}

#[cfg(not(unix))]
fn open_serial(path: &str, _baud: u32) -> Result<Opened, String> {
    Err(format!(
        "{path}: serial ports are not supported on this system yet (use tcp:HOST:PORT)"
    ))
}

/// Starts the reader thread of board `board`.
pub fn spawn_reader(board: usize, mut r: Box<dyn Read + Send>, tx: Sender<MotionIn>) {
    std::thread::Builder::new()
        .name(format!("board{board}-rx"))
        .spawn(move || {
            let mut buf = [0u8; 4096];
            loop {
                match r.read(&mut buf) {
                    Ok(0) => {
                        let _ = tx.send(MotionIn::Closed {
                            board,
                            why: "end of file".into(),
                        });
                        return;
                    }
                    Ok(n) => {
                        let t = now();
                        if tx
                            .send(MotionIn::Bytes {
                                board,
                                data: buf[..n].to_vec(),
                                t,
                            })
                            .is_err()
                        {
                            return;
                        }
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(e) => {
                        let _ = tx.send(MotionIn::Closed {
                            board,
                            why: e.to_string(),
                        });
                        return;
                    }
                }
            }
        })
        .expect("reader thread");
}
