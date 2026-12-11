// microklippy: a Klipper host without Python. Phase 1, the desktop
// prototype: reads printer.cfg, connects to and configures the board, keeps
// its clock, and homes.
//
// Copyright (C) 2026 the microklippy authors. Large parts follow Klipper
// (https://www.klipper3d.org, Copyright (C) 2016-2024 Kevin O'Connor
// <kevin@koconnor.net>); each file says which. This program is free
// software: you can redistribute it and/or modify it under the terms of the
// GNU General Public License version 3.

mod clock;
mod gcode;
mod heaters;
mod motion;
mod msgs;
mod port;
mod printer;
mod toolhead;
mod wirelog;

use clock::now;
use mkl_config::Config;
use motion::{MotionCore, MotionIn};
use msgs::*;
use printer::Printer;
use std::io::BufRead;
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};

const USAGE: &str = "usage: microklippy PRINTER.CFG [options]
  --serial NAME=PORT   the board NAME's line instead of printer.cfg's serial:
                       unix:PATH (a Unix socket), tcp:HOST:PORT, or a device
  --log FILE           every message on the lines, decoded, to FILE
  -c COMMAND           a G-code command to run once ready (may be repeated)
  --file FILE          then print FILE (G-code), as virtual_sdcard does: line by line, stopping at an error
  --stdin              then read G-code lines from standard input
  --exit               leave once the commands have run (the default without --stdin)
";

fn main() {
    clock::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut cfg_path = None;
    let mut serial = Vec::new();
    let mut log_path = None;
    let mut commands = Vec::new();
    let mut use_stdin = false;
    let mut file = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--serial" => {
                i += 1;
                let Some((n, p)) = args.get(i).and_then(|a| a.split_once('=')) else {
                    eprint!("{USAGE}");
                    std::process::exit(2);
                };
                serial.push((n.to_string(), p.to_string()));
            }
            "--log" => {
                i += 1;
                log_path = args.get(i).cloned();
            }
            "-c" => {
                i += 1;
                if let Some(c) = args.get(i) {
                    commands.push(c.clone());
                }
            }
            "--stdin" => use_stdin = true,
            "--file" => {
                i += 1;
                file = args.get(i).cloned();
            }
            "--exit" => {}
            "-h" | "--help" => {
                print!("{USAGE}");
                return;
            }
            a if cfg_path.is_none() && !a.starts_with('-') => cfg_path = Some(a.to_string()),
            a => {
                eprintln!("unknown option {a}\n{USAGE}");
                std::process::exit(2);
            }
        }
        i += 1;
    }
    let Some(cfg_path) = cfg_path else {
        eprint!("{USAGE}");
        std::process::exit(2);
    };
    if let Err(e) = run(&cfg_path, &serial, log_path.as_deref(), &commands, file.as_deref(), use_stdin) {
        eprintln!("microklippy: {e}");
        std::process::exit(1);
    }
}

fn read_config(path: &str) -> Result<Config, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let dir = std::path::Path::new(path)
        .parent()
        .map(|p| p.to_path_buf())
        .unwrap_or_default();
    Config::parse(&text, &mut |inc| {
        let p = dir.join(inc);
        std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))
    })
}

fn run(
    cfg_path: &str,
    serial: &[(String, String)],
    log_path: Option<&str>,
    commands: &[String],
    file: Option<&str>,
    use_stdin: bool,
) -> Result<(), String> {
    let cfg = read_config(cfg_path)?;
    let (mtx, mrx) = channel::<MotionIn>();
    let (ptx, prx) = channel::<FromMotion>();
    let shared = Arc::new(Mutex::new(Shared::default()));
    let mut printer = Printer::new(cfg, mtx.clone(), prx, shared.clone())?;
    printer.build(serial)?;
    // the boards' lines
    let names: Vec<String> = printer.mcus.iter().map(|m| m.name.clone()).collect();
    let log = match log_path {
        Some(p) => Some(wirelog::WireLog::create(p, names.clone()).map_err(|e| format!("{p}: {e}"))?),
        None => None,
    };
    let mut core = MotionCore::new(mrx, ptx, shared.clone(), log);
    for m in &printer.mcus {
        let opened = port::open(&m.serial, m.baud)?;
        let id = core.add_board(&m.name, opened.writer);
        port::spawn_reader(id, opened.reader, mtx.clone());
    }
    let motion = std::thread::Builder::new()
        .name("motion".into())
        .spawn(move || core.run())
        .map_err(|e| e.to_string())?;
    let started = now();
    let r = (|| -> Result<(), String> {
        for mcu in 0..printer.mcus.len() {
            printer.identify(mcu)?;
            printer.clock_sync(mcu)?;
        }
        for mcu in 0..printer.mcus.len() {
            printer.connect(mcu)?;
        }
        printer.setup_motion();
        printer.query_stepper_positions()?;
        eprintln!("ready ({:.2} s)", (now() - started) as f64 / 1e9);
        let mut gm = gcode::GcodeMove::default();
        let run_line = |p: &mut Printer, gm: &mut gcode::GcodeMove, line: &str| {
            let t0 = now();
            match p.run_gcode(gm, line) {
                Ok(s) => {
                    if !s.is_empty() {
                        println!("{s}");
                    }
                    println!("ok {} ({:.2} s)", line.trim(), (now() - t0) as f64 / 1e9);
                }
                Err(e) => println!("!! {e}"),
            }
        };
        for c in commands {
            run_line(&mut printer, &mut gm, c);
        }
        if let Some(f) = file {
            let text = std::fs::read_to_string(f).map_err(|e| format!("{f}: {e}"))?;
            let t0 = now();
            let mut n = 0;
            for (k, line) in text.lines().enumerate() {
                match printer.run_gcode(&mut gm, line) {
                    Ok(s) => {
                        if !s.is_empty() {
                            println!("{s}");
                        }
                    }
                    Err(e) => {
                        println!("!! {f}:{}: {e}", k + 1);
                        break;
                    }
                }
                n += 1;
            }
            printer.wait_moves();
            println!(
                "printed {f}: {n} lines in {:.1} s, print_stall={}",
                (now() - t0) as f64 / 1e9,
                printer.th.print_stall
            );
        }
        if use_stdin {
            let (ltx, lrx) = channel::<String>();
            std::thread::spawn(move || {
                for line in std::io::stdin().lock().lines() {
                    let Ok(line) = line else { break };
                    if ltx.send(line).is_err() {
                        break;
                    }
                }
            });
            loop {
                printer.idle_tasks();
                match lrx.try_recv() {
                    Ok(line) => run_line(&mut printer, &mut gm, &line),
                    Err(std::sync::mpsc::TryRecvError::Empty) => printer.pause(mkl_time::ms(20)),
                    Err(_) => break,
                }
            }
        }
        printer.wait_moves();
        Ok(())
    })();
    print_cpu(now() - started);
    let _ = mtx.send(MotionIn::Cmd(ToMotion::Quit));
    let _ = motion.join();
    r
}

/// The processor time each thread used (Linux: /proc/self/task).
fn print_cpu(wall: u64) {
    #[cfg(target_os = "linux")]
    {
        let Ok(dir) = std::fs::read_dir("/proc/self/task") else {
            return;
        };
        let mut parts = Vec::new();
        for e in dir.flatten() {
            let name = std::fs::read_to_string(e.path().join("comm")).unwrap_or_default();
            let name = name.trim();
            // schedstat: nanoseconds on a processor
            let Ok(ss) = std::fs::read_to_string(e.path().join("schedstat")) else {
                continue;
            };
            let ns: f64 = ss.split_whitespace().next().and_then(|x| x.parse().ok()).unwrap_or(0.);
            let name = if name == "microklippy" { "planning" } else { name };
            parts.push(format!("{name} {:.1} ms", ns / 1e6));
        }
        eprintln!("cpu over {:.1} s: {}", wall as f64 / 1e9, parts.join(", "));
    }
}
