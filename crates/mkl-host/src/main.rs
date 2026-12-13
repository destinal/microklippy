#![recursion_limit = "256"]
// microklippy: a Klipper host without Python. Takes klippy.py's command line
// (printer.cfg, -l LOG, -a SOCKET), so that a vendor's start script can run
// it in Klippy's place, and keeps the desktop options of the bench.
//
// Copyright (C) 2026 the microklippy authors. Large parts follow Klipper
// (https://www.klipper3d.org, Copyright (C) 2016-2024 Kevin O'Connor
// <kevin@koconnor.net>); each file says which. This program is free
// software: you can redistribute it and/or modify it under the terms of the
// GNU General Public License version 3.

mod adxl345;
mod api;
mod bed_mesh;
mod bltouch;
mod clock;
mod configfile;
mod creality;
mod exclude_object;
mod gcode;
mod gcode_move;
mod heaters;
mod homing;
mod klippy;
mod lending;
mod log;
mod macros;
mod manual_probe;
mod motion;
mod msgs;
mod objects;
#[cfg(feature = "phase-correction")]
mod phase_correction;
#[cfg(not(feature = "phase-correction"))]
#[path = "phase_correction_off.rs"]
mod phase_correction;
mod pid_calibrate;
mod port;
mod printer;
mod probe;
mod prtouch;
mod prtouch_cal;
mod query_endstops;
mod resonance;
mod resonance_v014;
mod respond;
mod safe_z_home;
mod save_variables;
mod shaper_calibrate;
mod status;
mod tmc;
mod tmc_regs;
mod toolhead;
mod tuning_tower;
mod vsd;
mod wirelog;

use clock::now;
use creality::Profile;
use klippy::{ExitReason, StartArgs, State};
use mkl_config::Config;
use mkl_time::{ms, HOST_HZ};
use motion::{MotionCore, MotionIn};
use msgs::*;
use printer::Printer;
use std::io::BufRead;
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};

const USAGE: &str = "usage: microklippy PRINTER.CFG [options]
  -l FILE, --logfile FILE   the log (klippy.py's -l)
  -a PATH, --api-server PATH  the API socket (klippy.py's -a)
  --profile ID         the vendor profile (otherwise chosen from the firmware)
  --allow-unported     skip sections whose module is not ported yet (the pilot's development mode)
  --python-path PATH   what `info` reports as python_path: the Python that Klipper's service ran
                       (Moonraker's update manager takes Klipper's virtualenv from it)
  --serial NAME=PORT   the board NAME's line instead of printer.cfg's serial:
                       unix:PATH (a Unix socket), tcp:HOST:PORT, or a device
  --log FILE           every message on the lines, decoded, to FILE
  -c COMMAND           a G-code command to run once ready (may be repeated)
  --file FILE          then print FILE (G-code), as virtual_sdcard does: line by line, stopping at an error
  --stdin              then read G-code lines from standard input
  --exit               leave once the commands have run (the default without -a or --stdin)
  -v, -I FILE, -o FILE, -d FILE   accepted for klippy.py's command line, ignored
More options may be given in microklippy.args beside the program.
";

struct Args {
    config: String,
    logfile: Option<String>,
    apiserver: Option<String>,
    profile: Option<String>,
    allow_unported: bool,
    serial: Vec<(String, String)>,
    wirelog: Option<String>,
    commands: Vec<String>,
    file: Option<String>,
    use_stdin: bool,
    /// klippy.py's path, when a start script passes it
    klippy_py: Option<String>,
    python_path: Option<String>,
}

fn parse_args() -> Args {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // more options from microklippy.args beside the program (a vendor's start script passes
    // only Klippy's own)
    if let Some(dir) = std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.to_path_buf())) {
        if let Ok(extra) = std::fs::read_to_string(dir.join("microklippy.args")) {
            args.extend(extra.split_whitespace().map(|s| s.to_string()));
        }
    }
    let mut a = Args {
        config: String::new(),
        logfile: None,
        apiserver: None,
        profile: None,
        allow_unported: false,
        serial: Vec::new(),
        wirelog: None,
        commands: Vec::new(),
        file: None,
        use_stdin: false,
        klippy_py: None,
        python_path: None,
    };
    let mut i = 0;
    let need = |i: usize| -> String {
        match args.get(i) {
            Some(v) => v.clone(),
            None => {
                eprint!("{USAGE}");
                std::process::exit(2);
            }
        }
    };
    while i < args.len() {
        match args[i].as_str() {
            "-l" | "--logfile" => {
                i += 1;
                a.logfile = Some(need(i));
            }
            "-a" | "--api-server" => {
                i += 1;
                a.apiserver = Some(need(i));
            }
            "--profile" => {
                i += 1;
                a.profile = Some(need(i));
            }
            "--allow-unported" => a.allow_unported = true,
            "--python-path" => {
                i += 1;
                a.python_path = Some(need(i));
            }
            "--serial" => {
                i += 1;
                let v = need(i);
                let Some((n, p)) = v.split_once('=') else {
                    eprint!("{USAGE}");
                    std::process::exit(2);
                };
                a.serial.push((n.to_string(), p.to_string()));
            }
            "--log" => {
                i += 1;
                a.wirelog = Some(need(i));
            }
            "-c" => {
                i += 1;
                a.commands.push(need(i));
            }
            "--stdin" => a.use_stdin = true,
            "--file" => {
                i += 1;
                a.file = Some(need(i));
            }
            "--exit" | "-v" => {}
            "-I" | "-o" | "-d" => i += 1,
            "-h" | "--help" => {
                print!("{USAGE}");
                std::process::exit(0);
            }
            // klippy.py's own path, which a start script may pass first (Klipper's systemd
            // service runs `python $KLIPPER_ARGS`, and KLIPPER_ARGS begins with it)
            s if s.ends_with("klippy.py") => a.klippy_py = Some(s.to_string()),
            s if a.config.is_empty() && !s.starts_with('-') => a.config = s.to_string(),
            s => {
                eprintln!("unknown option {s}\n{USAGE}");
                std::process::exit(2);
            }
        }
        i += 1;
    }
    if a.config.is_empty() {
        eprint!("{USAGE}");
        std::process::exit(2);
    }
    a
}

/// What `info` reports as klipper_path where the profile names none. Moonraker reserves that
/// folder (no uploads into it) and serves its config/ and docs/; an empty path made it reserve
/// every file, so uploads failed. As Klippy: the folder above klippy/ when the start script names
/// klippy.py (Klipper's own checkout, still installed beside microklippy), else the folder that
/// holds this program.
fn klipper_path(klippy_py: Option<&str>) -> String {
    let from_script = klippy_py
        .map(std::path::Path::new)
        .and_then(|p| p.parent())
        .and_then(|d| d.parent())
        .filter(|d| !d.as_os_str().is_empty() && d.is_dir());
    let dir = match from_script {
        Some(d) => Some(d.to_path_buf()),
        None => std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.to_path_buf())),
    };
    dir.map(|d| d.display().to_string()).unwrap_or_default()
}

fn main() {
    clock::init();
    let args = parse_args();
    log::init(args.logfile.as_deref());
    // the release build aborts on a panic: write it and what was logged before into the log
    let default_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        klog!("{info}");
        log::flush();
        default_hook(info);
    }));
    klog!(
        "Starting microklippy {} (pid {})",
        env!("CARGO_PKG_VERSION"),
        std::process::id()
    );
    let mut start_reason = "startup".to_string();
    loop {
        let r = run_once(&args, &start_reason);
        klog!("Restarting printer: {r:?}");
        match r {
            ExitReason::Exit => break,
            ExitReason::ErrorExit => {
                log::flush();
                std::process::exit(1)
            }
            ExitReason::Restart => start_reason = "restart".into(),
            ExitReason::FirmwareRestart => start_reason = "firmware_restart".into(),
        }
    }
    log::flush();
}

fn read_config(path: &str) -> Result<(Config, String), String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("Unable to open config file {path}: {e}"))?;
    let cfg = configfile::parse_with_includes(&text, path)?;
    Ok((cfg, text))
}

fn run_once(args: &Args, start_reason: &str) -> ExitReason {
    let (mtx, mrx) = channel::<MotionIn>();
    let (ptx, prx) = channel::<FromMotion>();
    let shared = Arc::new(Mutex::new(Shared::default()));
    let api = match &args.apiserver {
        Some(path) => match api::ApiServer::start(path, ptx.clone()) {
            Ok(s) => Some(s),
            Err(e) => {
                klog!("API server {path}: {e}");
                return ExitReason::ErrorExit;
            }
        },
        None => None,
    };
    let (cfg, text, cfg_err) = match read_config(&args.config) {
        Ok((c, t)) => (c, t, None),
        Err(e) => (Config::default(), String::new(), Some(e)),
    };
    let mut profile = Profile::choose(args.profile.as_deref(), &text);
    if profile.klipper_path.is_empty() {
        profile.klipper_path = klipper_path(args.klippy_py.as_deref());
    }
    klog!("Profile: {} ({})", profile.id, profile.reason);
    let mut p = Printer::new(cfg, mtx.clone(), prx, shared.clone(), profile);
    p.kx.args = StartArgs {
        config_file: args.config.clone(),
        log_file: args.logfile.clone(),
        apiserver: args.apiserver.clone(),
        start_reason: start_reason.to_string(),
        software_version: format!("microklippy-{} ({})", env!("CARGO_PKG_VERSION"), p.profile.id),
        cpu_info: cpu_info(),
        python_path: args
            .python_path
            .clone()
            .unwrap_or_else(|| std::env::current_exe().map(|p| p.display().to_string()).unwrap_or_default()),
    };
    p.echo_output = args.apiserver.is_none();
    p.allow_unported = args.allow_unported;
    let m = p.msg_startup();
    p.set_state(State::Startup, &m);
    let desktop = !args.commands.is_empty() || args.file.is_some() || args.use_stdin;
    if let Some(e) = cfg_err {
        // the commands Klippy has before it reads its configuration (RESTART among them), so
        // that a fixed printer.cfg can be reloaded
        let _ = p.register_base_commands();
        p.config_error_state(&e);
        return finish(p, None, mtx, api, desktop);
    }
    if let Err(e) = p.build(&args.serial) {
        klog!("Config error: {e}");
        p.config_error_state(&e);
        return finish(p, None, mtx, api, desktop);
    }
    if !p.kx.skipped.is_empty() {
        klog!("Sections not ported yet, skipped: {}", p.kx.skipped.join(", "));
    }
    // the boards' lines (serialhdl: retried until the connect timeout)
    let mut opened = Vec::new();
    for i in 0..p.mcus.len() {
        let (serial, baud, name) = (p.mcus[i].serial.clone(), p.mcus[i].baud, p.mcus[i].name.clone());
        let start = now();
        loop {
            match port::open(&serial, baud) {
                Ok(o) => {
                    opened.push(o);
                    break;
                }
                Err(e) => {
                    if now() - start > 50 * HOST_HZ || p.kx.exit.is_some() {
                        let msg = format!("mcu '{name}': Unable to open serial port: {e}");
                        p.mcu_connect_error_state(&msg);
                        return finish(p, None, mtx, api, desktop);
                    }
                    klog!("mcu '{name}': unable to open {serial}: {e}; retrying");
                    p.pause(HOST_HZ);
                }
            }
        }
    }
    let names: Vec<String> = p.mcus.iter().map(|m| m.name.clone()).collect();
    let wlog = match &args.wirelog {
        Some(path) => match wirelog::WireLog::create(path, names.clone()) {
            Ok(l) => Some(l),
            Err(e) => {
                klog!("{path}: {e}");
                None
            }
        },
        None => None,
    };
    p.self_sender = Some(ptx.clone());
    let mut core = MotionCore::new(mrx, ptx, shared.clone(), wlog);
    for (i, o) in opened.into_iter().enumerate() {
        let id = core.add_board(&names[i], o.writer);
        port::spawn_reader(id, o.reader, mtx.clone());
    }
    let motion = std::thread::Builder::new()
        .name("motion".into())
        .spawn(move || core.run())
        .ok();
    // klippy:mcu_identify, klippy:connect, klippy:ready
    let r = (|| -> Result<(), String> {
        for mcu in 0..p.mcus.len() {
            p.identify(mcu)?;
            p.clock_sync(mcu)?;
        }
        p.mcu_sensors_identified()?;
        p.tmc_identify();
        for mcu in 0..p.mcus.len() {
            p.connect(mcu)?;
        }
        p.setup_motion();
        p.tmc_connect();
        // bltouch's klippy:connect: Klippy registers it with the section, before the steppers' own
        // (their position queries)
        p.bltouch_connect();
        p.query_stepper_positions()?;
        // phase_correction: its motors' drivers, its profile
        p.phase_correction_connect()?;
        // bed_mesh's klippy:connect
        p.bed_mesh_connect()?;
        Ok(())
    })();
    if let Err(e) = r {
        klog!("MCU error during connect: {e}");
        if p.kx.exit.is_none() {
            p.mcu_connect_error_state(&e);
        }
        return finish(p, motion, mtx, api, desktop);
    }
    p.ready();
    // the desktop's commands
    for c in &args.commands {
        p.queue_script(c.clone(), None);
    }
    if let Some(f) = &args.file {
        match std::fs::read_to_string(f) {
            Ok(t) => p.queue_script(t, None),
            Err(e) => klog!("{f}: {e}"),
        }
    }
    if args.use_stdin {
        let tx = p.stdin_sender();
        std::thread::spawn(move || {
            for line in std::io::stdin().lock().lines() {
                let Ok(line) = line else { break };
                if tx.send(FromMotion::Stdin(line)).is_err() {
                    break;
                }
            }
        });
    }
    if desktop && args.apiserver.is_none() && !args.use_stdin {
        while p.run_pending() {}
        p.wait_moves();
        p.request_exit(ExitReason::Exit);
    }
    finish(p, motion, mtx, api, desktop)
}

/// Serves until an exit is requested, then restarts the boards if asked and stops.
fn finish(
    mut p: Printer,
    motion: Option<std::thread::JoinHandle<()>>,
    mtx: std::sync::mpsc::Sender<MotionIn>,
    api: Option<api::ApiServer>,
    desktop: bool,
) -> ExitReason {
    let r = if p.kx.exit.is_some() {
        p.kx.exit.unwrap()
    } else if desktop && p.kx.args.apiserver.is_none() && !p.is_ready() {
        ExitReason::ErrorExit
    } else {
        p.main_loop()
    };
    if r == ExitReason::FirmwareRestart && motion.is_some() {
        p.firmware_restart_mcus();
    }
    // klippy:disconnect: gcode's handler tells the output subscribers (Creality's screen shows it as
    // error 3000); the clients' writer threads get a moment to send it before the sockets close
    if api.is_some() {
        p.respond_info("Klipper state: Disconnect", false);
        std::thread::sleep(std::time::Duration::from_millis(100));
    }
    let started = clock::now();
    let _ = mtx.send(MotionIn::Cmd(ToMotion::Quit));
    if let Some(m) = motion {
        let _ = m.join();
    }
    drop(api);
    let _ = started;
    let _ = ms(0);
    r
}

fn cpu_info() -> String {
    let n = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1);
    let model = std::fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("model name") || l.starts_with("cpu model"))
                .and_then(|l| l.split_once(':').map(|(_, v)| v.trim().to_string()))
        })
        .unwrap_or_default();
    format!("{n} core {model}")
}

impl Printer {
    /// klippy:ready: the timers, the state, "Klipper state: Ready".
    fn ready(&mut self) {
        self.kx.is_printer_ready = true;
        // gcode_move's klippy:ready: the position through the move transform
        self.reset_last_position();
        let t = now();
        if !self.obj.heater_fans.is_empty() {
            self.register_timer(Printer::heater_fans_timer, 0, t);
        }
        if self.obj.idle.is_some() {
            self.obj.idle.as_mut().unwrap().state = "Idle".into();
            self.register_timer(Printer::idle_timer, 0, t + ms(500));
        }
        if self.cr.fan_feedback.is_some() {
            self.register_timer(Printer::fan_feedback_timer, 0, t + HOST_HZ);
        }
        self.register_timer(toolhead_timer, 0, t);
        // temperature_host: its sensors read each second
        for i in 0..self.obj.sensors.len() {
            if matches!(self.obj.sensors[i].kind, objects::SensorKind::Host { .. }) {
                self.register_timer(Printer::host_temp_timer, i, t);
            }
        }
        if !self.tmc.drivers.is_empty() {
            self.register_timer(Printer::tmc_check_timer, 0, t + HOST_HZ);
        }
        self.delayed_ready();
        let m = self.msg_ready();
        self.set_state(State::Ready, &m);
        self.respond_info("Klipper state: Ready", false);
    }

    /// klippy:firmware_restart: each board restarted through its reset command.
    fn firmware_restart_mcus(&mut self) {
        for m in 0..self.mcus.len() {
            if self.mcus[m].freq <= 0. {
                continue;
            }
            let d = self.mcus[m].dict.clone();
            let name = self.mcus[m].name.clone();
            if d.lookup_command("reset").is_ok() {
                klog!("Attempting MCU '{name}' reset command");
                let _ = self.send_text(m, "reset");
            } else if d.lookup_command("config_reset").is_ok() {
                klog!("Attempting MCU '{name}' config_reset command");
                // the board's shutdown reply is expected now
                self.mcus[m].is_shutdown = true;
                let _ = self.send_text(m, "emergency_stop");
                self.pause(ms(15));
                let _ = self.send_text(m, "config_reset");
            } else {
                klog!("Unable to issue reset command on MCU '{name}'");
            }
            self.pause(ms(15));
        }
    }

    pub fn stdin_sender(&self) -> std::sync::mpsc::Sender<FromMotion> {
        self.self_sender.clone().expect("sender")
    }
}

/// The toolhead's flush and priming timers.
fn toolhead_timer(p: &mut Printer, _arg: usize, t: u64) -> u64 {
    p.idle_tasks();
    t + ms(50)
}
