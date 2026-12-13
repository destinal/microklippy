// The planning core's view of the printer: the objects printer.cfg makes,
// the configuration each board is sent, and the conversation with the
// motion core.
//
// The objects, their order and the commands they configure follow
// Klipper's klippy/mcu.py, klippy/stepper.py, klippy/extras/heaters.py,
// klippy/extras/fan.py, klippy/extras/stepper_enable.py,
// klippy/extras/adc_temperature.py and klippy/kinematics (Copyright (C)
// 2016-2024 Kevin O'Connor <kevin@koconnor.net>), GPLv3, so that a board
// receives the same configuration from microklippy as from Klipper.

use crate::clock::now;
use crate::creality::{Creality, Profile};
use crate::gcode::Gcode;
use crate::klippy::{Klippy, State};
use crate::klog;
use crate::macros::Macros;
use crate::motion::MotionIn;
use crate::msgs::*;
use crate::objects::{AdcOwner, Objects};
use crate::wirelog::WireLog;
use mkl_config::pins::{parse_pin, Aliases};
use mkl_config::thermistor::{builtin, Thermistor};
use mkl_config::Config;
use mkl_motion::itersolve::Kin;
use mkl_motion::lookahead::{Limits, LookAhead};
use mkl_motion::trapq::{mm64_to_pos, Pos};
use mkl_proto::{Dictionary, Msg};
use mkl_time::{ms, HOST_HZ};
use std::collections::VecDeque;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub type PResult<T> = Result<T, String>;

/// zlib's CRC-32, as Klipper checks a board's configuration with.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xedb8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

/// Python's int(x): towards zero.
fn pyint(x: f64) -> i64 {
    x as i64
}

#[derive(Debug, Clone, Copy)]
pub enum Cb {
    Stepper(usize),
    DigitalOut(usize),
    Pwm(usize),
    Adc(usize),
    Endstop(usize),
    Trsync(usize),
    /// An SPI device's bus set-up (bus.MCU_SPI.build_config()).
    Spi(usize),
    /// A filament sensor's buttons (MCU_buttons).
    Buttons(usize),
    /// A TMC UART line (config_tmcuart).
    TmcUart(usize),
    /// prtouch's step object on the main board, and its pressure object on the bed board.
    PrtouchStep,
    PrtouchPres,
}

pub struct Mcu {
    pub name: String,
    pub board: BoardId,
    pub dict: Arc<Dictionary>,
    pub freq: f64,
    pub oid_count: u32,
    pub callbacks: Vec<Cb>,
    pub config_cmds: Vec<String>,
    pub restart_cmds: Vec<String>,
    pub init_cmds: Vec<String>,
    pub reserved_move_slots: usize,
    pub max_stepper_error: f64,
    pub aliases: Aliases,
    pub serial: String,
    pub baud: u32,
    pub move_count: usize,
    /// restart_method: "command" (reset or config_reset), or by the serial line
    #[allow(dead_code)] // as configured
    pub restart_method: String,
    pub is_shutdown: bool,
}

impl Mcu {
    fn create_oid(&mut self) -> u8 {
        self.oid_count += 1;
        (self.oid_count - 1) as u8
    }

    pub fn create_oid_pub(&mut self) -> u8 {
        self.create_oid()
    }

    pub fn resolve_pin(&self, p: &str) -> PResult<String> {
        self.pin(p)
    }

    /// seconds_to_clock(): int(time * CLOCK_FREQ).
    pub fn seconds_to_clock(&self, s: f64) -> i64 {
        pyint(s * self.freq)
    }

    /// The pin a configuration names, with aliases resolved.
    fn pin(&self, p: &str) -> PResult<String> {
        Ok(self.aliases.resolve(p)?.to_string())
    }
}

pub struct StepperObj {
    pub name: String,
    pub mcu: usize,
    pub oid: u8,
    pub step_pin: String,
    pub dir_pin: String,
    pub invert_step: bool,
    pub invert_dir: bool,
    pub rotation_distance: f64,
    pub steps_per_rotation: i64,
    pub step_pulse_duration: Option<f64>,
    /// stepping on both edges (a TMC driver's dedge, where the board can)
    pub step_both_edge: bool,
    pub axis: usize,
    /// Its position from the toolhead's (cartesian: an axis; CoreXY: x + y or x - y; an extruder).
    pub kin: Kin,
    pub enable: Option<usize>,
    /// Index in the motion core's steppers.
    pub motion: usize,
}

impl StepperObj {
    pub fn step_dist(&self) -> f64 {
        self.rotation_distance / self.steps_per_rotation as f64
    }

    pub fn rd_pm(&self) -> i64 {
        mm64_to_pos(self.rotation_distance)
    }
}

pub struct DigitalOutObj {
    pub mcu: usize,
    pub pin: String,
    pub invert: bool,
    pub start_value: bool,
    pub shutdown_value: bool,
    pub max_duration: f64,
    pub oid: Option<u8>,
    pub queue: Queue,
    pub shared_enable: bool,
    /// Index of the motion core's enable pin.
    pub motion: usize,
    /// static_digital_output: set once at configuration, no oid
    pub is_static: bool,
}

#[allow(dead_code)] // mcu: for several boards (phase 2)
pub struct PwmObj {
    pub mcu: usize,
    pub pin: String,
    pub invert: bool,
    pub cycle_time: f64,
    pub hardware: bool,
    pub start_value: f64,
    pub shutdown_value: f64,
    pub max_duration: f64,
    pub oid: Option<u8>,
    pub queue: Queue,
    pub last_clock: u64,
    pub pwm_max: f64,
    /// set by the motion core (a fan or an output pin), not by the planning core
    pub motion_fan: bool,
    /// a digital output_pin driven through the same path (on_ticks 0 or 1)
    pub digital: bool,
}

pub struct AdcObj {
    pub mcu: usize,
    pub pin: String,
    pub sample_time: f64,
    pub sample_count: i64,
    pub min_sample: f64,
    pub max_sample: f64,
    pub range_check_count: i64,
    pub report_time: f64,
    pub oid: Option<u8>,
    pub inv_max_adc: f64,
    pub report_clock: i64,
    /// Last reading (0..1) and the object it feeds.
    pub last_value: f64,
    pub owner: AdcOwner,
}

pub struct EndstopObj {
    pub mcu: usize,
    pub pin: String,
    pub pullup: i32,
    pub invert: bool,
    pub oid: u8,
    pub trsyncs: Vec<usize>,
    pub name: String,
    pub rest_ticks: i64,
    /// a TMC driver's virtual endstop (StallGuard on its DIAG pin)
    pub tmc: Option<usize>,
}

pub struct TrsyncObj {
    pub mcu: usize,
    pub oid: u8,
    pub queue: Queue,
    pub steppers: Vec<usize>,
}

pub struct HeaterObj {
    pub name: String,
    #[allow(dead_code)] // the sensor's ADC, as configured
    pub adc: usize,
    pub pwm: usize,
    pub sensor: Thermistor,
    /// Creality's adc_temperature temp_offset_flag: a piecewise correction of the reading
    pub temp_offset_flag: bool,
    pub min_temp: f64,
    pub max_temp: f64,
    pub target: f64,
    pub last_temp: f64,
    /// heaters.Heater's control and state (heaters.rs)
    pub ctl: crate::heaters::HeaterCtl,
}

/// extruder.PrinterExtruder's limits and ExtruderStepper's pressure advance.
pub struct ExtruderCfg {
    pub nozzle_diameter: f64,
    pub filament_area: f64,
    pub max_extrude_ratio: f64,
    pub max_e_velocity: f64,
    pub max_e_accel: f64,
    pub max_e_dist: f64,
    pub instant_corner_v: f64,
    pub pressure_advance: f64,
    pub smooth_time: f64,
}

/// input_shaper.InputShaperParams of one axis.
#[derive(Clone, Default)]
pub struct ShaperAxis {
    pub kind: String,
    pub freq: f64,
    pub damping_ratio: f64,
}

pub struct Rail {
    pub steppers: Vec<usize>,
    pub endstops: Vec<(usize, String)>,
    pub position_endstop: f64,
    pub position_min: f64,
    pub position_max: f64,
    pub homing_speed: f64,
    pub second_homing_speed: f64,
    pub homing_retract_speed: f64,
    pub homing_retract_dist: f64,
    pub homing_positive_dir: bool,
}

/// The toolhead's planning half (the motion core keeps the timeline).
#[allow(dead_code)] // the limits as configured: SET_VELOCITY_LIMIT (phase 2)
pub struct ToolheadPlan {
    pub commanded_pos: [Pos; 4],
    pub lim: Limits,
    pub max_velocity: f64,
    pub max_accel: f64,
    pub square_corner_velocity: f64,
    pub min_cruise_ratio: f64,
    pub lookahead: LookAhead,
    pub special_queuing_state: &'static str,
    pub need_check_pause: Option<u64>,
    pub check_stall_time: u64,
    pub print_stall: u64,
    pub max_z_velocity: f64,
    pub max_z_accel: f64,
    /// Axis limits (min, max) in mm; min > max: not homed.
    pub limits: [(f64, f64); 3],
    /// When the lookahead must be flushed (the priming and flush timers).
    pub priming_at: Option<u64>,
    /// max_accel_to_decel as requested (v0.11's toolhead; the ratio follows from it)
    pub max_accel_to_decel: f64,
    /// Creality's square_corner_max_velocity: the cap on SET_VELOCITY_LIMIT's value
    pub max_scv: f64,
    /// the print time of the last moves handed to the motion core (see planned_print_time())
    pub planned_pt: u64,
}

pub struct Printer {
    pub cfg: Config,
    pub mcus: Vec<Mcu>,
    pub steppers: Vec<StepperObj>,
    pub douts: Vec<DigitalOutObj>,
    pub pwms: Vec<PwmObj>,
    pub adcs: Vec<AdcObj>,
    pub endstops: Vec<EndstopObj>,
    pub trsyncs: Vec<TrsyncObj>,
    pub heaters: Vec<HeaterObj>,
    pub rails: Vec<Rail>,
    pub extruder_stepper: Option<usize>,
    pub corexy: bool,
    pub ext: Option<ExtruderCfg>,
    /// [input_shaper]: x and y
    pub shapers: Option<[ShaperAxis; 2]>,
    /// Fan speeds waiting for the end of a move in the look-ahead (its tag).
    pub move_callbacks: std::collections::HashMap<u32, Vec<(usize, f32)>>,
    /// [gcode_arcs] resolution: G2/G3 accepted
    pub arc_resolution: Option<f64>,
    pub next_move_tag: u32,
    pub th: ToolheadPlan,
    // talking to motion
    pub to_motion: Sender<MotionIn>,
    pub from_motion: Receiver<FromMotion>,
    pub shared: Arc<Mutex<Shared>>,
    inbox: VecDeque<FromMotion>,
    /// counts messages put into the inbox (a nested wait may have kept one an outer wait wants)
    inbox_epoch: u64,
    next_notify: u64,
    next_token: u64,
    next_queue: usize,
    pub triggered: Option<u8>,
    pub drip_done: Option<bool>,
    pub shutdown: Option<String>,
    pub log: Option<Arc<Mutex<WireLog>>>,
    /// The last homing move's steppers: (stepper, start position, trigger position).
    pub homing_positions: Vec<(usize, i64, i64)>,
    pub last_query_receive: u64,
    // Klippy's objects (the K1C pilot)
    pub kx: Klippy,
    pub profile: Profile,
    pub gcode: Gcode,
    pub gm: crate::gcode_move::GcodeMove,
    pub gm_saved: std::collections::HashMap<String, crate::gcode_move::GcodeMove>,
    pub macros: Macros,
    pub obj: Objects,
    pub cr: Creality,
    /// [fan]: the part fan (index into obj.fans)
    pub part_fan: Option<usize>,
    /// G-code output to standard output too (the desktop's -c/--file/--stdin use)
    pub echo_output: bool,
    /// Sections this build does not port yet: skipped instead of refused (the pilot's dev mode).
    pub allow_unported: bool,
    /// The planning core's own inbox (for standard input's lines).
    pub self_sender: Option<Sender<FromMotion>>,
    /// configfile's status, kept while no further option is read
    pub cfg_status_cache: Option<(usize, mkl_jinja::Value)>,
    pub tmc: crate::tmc::Tmc,
    pub force_move_enabled: bool,
    pub homing_override: Option<crate::homing::HomingOverride>,
    pub safe_z_home: Option<crate::safe_z_home::SafeZHome>,
    /// query_endstops' last_query: (name, triggered)
    pub query_endstops_last: Vec<(String, bool)>,
    /// Steppers lent to a module (stepper-lending.md).
    pub lent: Option<crate::lending::LentState>,
    pub probe: Option<crate::probe::Probe>,
    pub prtouch: Option<crate::prtouch::Prtouch>,
    /// [z_compensate] (the Nebula Pad line's automatic Z offset and nozzle clean)
    pub z_compensate: Option<crate::prtouch::ZCompensate>,
    pub bltouch: Option<crate::bltouch::BlTouch>,
    /// The motors that are on (the motion core's stepper indices), from its reports.
    pub motors_on: std::collections::BTreeSet<usize>,
    /// [bed_mesh] (its move transform is gcode_move's when present)
    pub bed_mesh: Option<Box<crate::bed_mesh::BedMesh>>,
    /// [virtual_sdcard]
    pub vsd: Option<Box<crate::vsd::VirtualSd>>,
    /// [exclude_object]
    pub exclude: Option<Box<crate::exclude_object::ExcludeObject>>,
    /// tuning_tower (always loaded, as Klippy's toolhead does)
    pub tuning: crate::tuning_tower::TuningTower,
    pub manual_probe: Option<crate::manual_probe::ManualProbe>,
    /// configfile's autosave: options staged for SAVE_CONFIG, by section (status_save_pending)
    pub cfg_pending: Vec<(String, Vec<(String, String)>)>,
    /// configfile's status_remove_sections
    pub cfg_remove_sections: Vec<String>,
    /// [adxl345] chips, their SPI devices and clients; [resonance_tester]
    pub accel: crate::adxl345::Accel,
    /// [phase_correction]
    pub pc: Option<Box<crate::phase_correction::PhaseCorrection>>,
    /// its steppers' names until the steppers exist (klippy:connect)
    #[cfg_attr(not(feature = "phase-correction"), allow(dead_code))]
    pub pc_pending_names: Vec<String>,
    /// the last stroke's displacement spectrum (Hz, um), for the verification's figures
    #[cfg_attr(not(feature = "phase-correction"), allow(dead_code))]
    pub pc_last_spec: Vec<(f64, f64)>,
}

impl Printer {
    pub fn new(
        cfg: Config,
        to_motion: Sender<MotionIn>,
        from_motion: Receiver<FromMotion>,
        shared: Arc<Mutex<Shared>>,
        profile: Profile,
    ) -> Self {
        let lim = Limits::new(100., 1000., 5., 0.5);
        let mut lookahead = LookAhead::new();
        lookahead.set_flush_time(2.0); // BUFFER_TIME_HIGH
        Printer {
            cfg,
            mcus: Vec::new(),
            steppers: Vec::new(),
            douts: Vec::new(),
            pwms: Vec::new(),
            adcs: Vec::new(),
            endstops: Vec::new(),
            trsyncs: Vec::new(),
            heaters: Vec::new(),
            rails: Vec::new(),
            extruder_stepper: None,
            corexy: false,
            ext: None,
            shapers: None,
            move_callbacks: std::collections::HashMap::new(),
            arc_resolution: None,
            next_move_tag: 1,
            th: ToolheadPlan {
                commanded_pos: [0; 4],
                lim,
                max_velocity: 100.,
                max_accel: 1000.,
                square_corner_velocity: 5.,
                min_cruise_ratio: 0.5,
                lookahead,
                special_queuing_state: "NeedPrime",
                need_check_pause: None,
                check_stall_time: 0,
                print_stall: 0,
                max_z_velocity: 100.,
                max_z_accel: 1000.,
                limits: [(1.0, -1.0); 3],
                priming_at: None,
                max_accel_to_decel: 500.,
                max_scv: f64::INFINITY,
                planned_pt: 0,
            },
            to_motion,
            from_motion,
            shared,
            inbox: VecDeque::new(),
            inbox_epoch: 0,
            next_notify: 1,
            next_token: 1,
            next_queue: 1,
            triggered: None,
            drip_done: None,
            shutdown: None,
            log: None,
            homing_positions: Vec::new(),
            last_query_receive: 0,
            kx: Klippy::default(),
            profile,
            gcode: Gcode::default(),
            gm: crate::gcode_move::GcodeMove::default(),
            gm_saved: std::collections::HashMap::new(),
            macros: Macros::default(),
            obj: Objects::default(),
            cr: Creality::default(),
            part_fan: None,
            echo_output: false,
            allow_unported: false,
            self_sender: None,
            cfg_status_cache: None,
            tmc: crate::tmc::Tmc::default(),
            force_move_enabled: false,
            homing_override: None,
            safe_z_home: None,
            query_endstops_last: Vec::new(),
            lent: None,
            probe: None,
            prtouch: None,
            z_compensate: None,
            bltouch: None,
            motors_on: std::collections::BTreeSet::new(),
            bed_mesh: None,
            vsd: None,
            exclude: None,
            tuning: Default::default(),
            manual_probe: None,
            cfg_pending: Vec::new(),
            cfg_remove_sections: Vec::new(),
            accel: Default::default(),
            pc: None,
            pc_pending_names: Vec::new(),
            pc_last_spec: Vec::new(),
        }
    }

    /// toolhead.ToolHead()'s limits from [printer]: v0.14's minimum_cruise_ratio on the
    /// mainline profile, v0.11's max_accel_to_decel on the Creality profiles.
    fn setup_toolhead(&mut self) -> PResult<()> {
        let cfg = &self.cfg;
        let max_velocity = cfg.get_f64("printer", "max_velocity", None)?;
        let max_accel = cfg.get_f64("printer", "max_accel", None)?;
        let (a2d, min_cruise_ratio) = if self.profile.creality {
            let a2d = match cfg.get_opt_f64("printer", "minimum_cruise_ratio")? {
                Some(r) => max_accel * (1. - r),
                None => cfg.get_f64("printer", "max_accel_to_decel", Some(max_accel * 0.5))?,
            };
            (a2d, 1. - (a2d / max_accel).min(1.))
        } else {
            let mcr = crate::bed_mesh::cfg_float(cfg, "printer", "minimum_cruise_ratio", Some(0.5), Some(0.), None, None)?;
            if mcr >= 1. {
                return Err("Option 'minimum_cruise_ratio' in section 'printer' must be below 1.0".into());
            }
            (max_accel * (1. - mcr), mcr)
        };
        let mut scv = cfg.get_f64("printer", "square_corner_velocity", Some(5.))?;
        if self.profile.creality {
            let cap = cfg.get_f64("printer", "square_corner_max_velocity", Some(200.))?;
            self.th.max_scv = cap;
            scv = scv.min(cap);
        }
        let max_z_velocity = cfg.get_f64("printer", "max_z_velocity", Some(max_velocity))?;
        let max_z_accel = cfg.get_f64("printer", "max_z_accel", Some(max_accel))?;
        let _ = cfg.get("printer", "kinematics");
        self.th.lim = Limits::new(max_velocity as f32, max_accel as f32, scv as f32, min_cruise_ratio as f32);
        self.th.max_velocity = max_velocity;
        self.th.max_accel = max_accel;
        self.th.square_corner_velocity = scv;
        self.th.min_cruise_ratio = min_cruise_ratio;
        // the look-ahead of the profile's base: v0.11's on the Creality profiles
        self.th.max_accel_to_decel = a2d;
        self.th.lookahead.set_v014(!self.profile.creality);
        self.th.max_z_velocity = max_z_velocity;
        self.th.max_z_accel = max_z_accel;
        Ok(())
    }

    // ------------------------------------------------------------------
    // the motion core

    pub fn motion(&self, c: ToMotion) {
        let _ = self.to_motion.send(MotionIn::Cmd(c));
    }

    pub fn note(&self, text: &str) {
        if let Some(l) = &self.log {
            l.lock().unwrap().note(now(), text);
        }
    }

    pub fn alloc_queue_pub(&mut self, mcu: usize) -> Queue {
        self.alloc_queue(mcu)
    }

    fn alloc_queue(&mut self, mcu: usize) -> Queue {
        let id = self.next_queue;
        self.next_queue += 1;
        self.motion(ToMotion::AllocQueue {
            board: self.mcus[mcu].board,
            id,
        });
        Queue::Own(id)
    }

    /// Handles what needs no waiter; returns messages someone may wait for.
    fn route(&mut self, m: FromMotion) -> Option<FromMotion> {
        match &m {
            FromMotion::Msg { board, msg, .. } => match msg.name() {
                "analog_in_state" => {
                    self.handle_analog(*board, msg);
                    None
                }
                "buttons_state" => {
                    self.handle_buttons_state(*board, msg);
                    None
                }
                "fan_status" => {
                    self.handle_fan_status(*board, msg);
                    None
                }
                // (Klipper v0.14's bulk sensors report sensor_bulk_data)
                "adxl345_data" | "sensor_bulk_data" => {
                    let (b, mm) = (*board, msg.clone());
                    self.adxl345_data(b, &mm);
                    None
                }
                "stats" => None,
                "debug_prtouch" | "result_run_step_prtouch" | "result_run_pres_prtouch" | "result_read_pres_prtouch" => {
                    let (b, mm) = (*board, msg.clone());
                    if self.prtouch_handle(b, &mm) {
                        None
                    } else {
                        Some(m)
                    }
                }
                "starting" => {
                    let b = *board;
                    if let Some(m) = self.mcus.iter().find(|x| x.board == b) {
                        if !m.is_shutdown && self.kx.state == State::Ready {
                            let n = m.name.clone();
                            self.invoke_shutdown(&format!("MCU '{n}' spontaneous restart"));
                        }
                    }
                    None
                }
                "shutdown" | "is_shutdown" => {
                    self.handle_mcu_shutdown(*board, msg);
                    None
                }
                "#output" => {
                    klog!("mcu: {}", msg.to_text());
                    None
                }
                _ => Some(m),
            },
            FromMotion::Triggered { reason } => {
                self.triggered = Some(*reason);
                None
            }
            FromMotion::DripDone { triggered } => {
                self.drip_done = Some(*triggered);
                None
            }
            FromMotion::Warning(w) => {
                klog!("warning: {w}");
                None
            }
            FromMotion::Error(e) => {
                let e = e.clone();
                self.motion_error(&e);
                None
            }
            FromMotion::StepperEnable { stepper, on, print_time } => {
                let (s, o, t) = (*stepper, *on, *print_time);
                if o {
                    self.motors_on.insert(s);
                } else {
                    self.motors_on.remove(&s);
                }
                self.tmc_stepper_enable(s, o, t);
                None
            }
            FromMotion::Stdin(line) => {
                let l = line.clone();
                self.queue_script(l, None);
                None
            }
            FromMotion::Api(_) => {
                if let FromMotion::Api(ev) = m {
                    self.handle_api(ev);
                }
                None
            }
            _ => Some(m),
        }
    }

    /// Waits until `want` takes a message (or the time runs out); other
    /// messages are handled or kept for later waiters.
    pub fn wait_for<T>(&mut self, timeout: u64, mut want: impl FnMut(&mut Self, &FromMotion) -> Option<T>) -> Option<T> {
        // first what is already in hand
        let mut i = 0;
        while i < self.inbox.len() {
            let m = self.inbox.remove(i).unwrap();
            if let Some(t) = want(self, &m) {
                return Some(t);
            }
            self.inbox.insert(i, m);
            i += 1;
        }
        let deadline = now() + timeout;
        loop {
            let seen = self.inbox_epoch;
            self.poll_events();
            // a wait nested in the events (a timer, a driver's set-up) may have put what this
            // wait wants into the inbox: look there again
            if self.inbox_epoch != seen {
                let mut i = 0;
                while i < self.inbox.len() {
                    let m = self.inbox.remove(i).unwrap();
                    if let Some(t) = want(self, &m) {
                        return Some(t);
                    }
                    self.inbox.insert(i, m);
                    i += 1;
                }
            }
            let t = now();
            if t >= deadline {
                return None;
            }
            if let Some(t) = want(self, &FromMotion::Error(String::new())) {
                return Some(t);
            }
            let wake = deadline.min(self.next_timer()).max(t + 1);
            let m = match self.from_motion.recv_timeout(Duration::from_nanos(wake - t)) {
                Ok(m) => m,
                Err(RecvTimeoutError::Timeout) => continue,
                Err(RecvTimeoutError::Disconnected) => return None,
            };
            let before = self.inbox_epoch;
            let Some(m) = self.route(m) else {
                // what route() ran may have waited itself (a TMC driver switched off by a
                // stepper-enable event): what it left in the inbox may be what this wait wants
                if self.inbox_epoch != before {
                    let mut i = 0;
                    while i < self.inbox.len() {
                        let m = self.inbox.remove(i).unwrap();
                        if let Some(t) = want(self, &m) {
                            return Some(t);
                        }
                        self.inbox.insert(i, m);
                        i += 1;
                    }
                }
                if let Some(t) = want(self, &FromMotion::Error(String::new())) {
                    // a routed message may be what the caller waits for (a trigger, a drip's end)
                    return Some(t);
                }
                continue;
            };
            if let Some(t) = want(self, &m) {
                return Some(t);
            }
            self.inbox.push_back(m);
            self.inbox_epoch += 1;
            if self.inbox.len() > 1000 {
                self.inbox.pop_front();
            }
        }
    }

    /// Lets time pass while handling what comes in.
    pub fn pause(&mut self, dt: u64) {
        let _ = self.wait_for(dt, |_, _| None::<()>);
        // keep the inbox from holding stale board messages; recent ones may be what a wait
        // that this pause is nested in still wants (queries match replies by send time)
        let old = now().saturating_sub(5 * HOST_HZ);
        self.inbox.retain(|m| match m {
            FromMotion::Msg { receive_time, .. } | FromMotion::Ack { receive_time, .. } => *receive_time >= old,
            _ => true,
        });
    }

    /// The motion core's state once everything sent before has been done.
    pub fn sync(&mut self, stepper_query: Option<(usize, u64)>) -> MotionState {
        let token = self.next_token;
        self.next_token += 1;
        self.motion(ToMotion::Sync { token, stepper_query });
        self.wait_for(10 * HOST_HZ, |_, m| match m {
            FromMotion::Reply { token: t, state } if *t == token => Some(*state),
            _ => None,
        })
        .unwrap_or_default()
    }

    pub fn send(&mut self, mcu: usize, data: Vec<u8>, min_clock: u64, req_clock: u64, queue: Queue) {
        let board = self.mcus[mcu].board;
        self.motion(ToMotion::Send {
            board,
            data,
            min_clock,
            req_clock,
            queue,
            notify: 0,
        });
    }

    /// Sends a command and waits until the board has acknowledged its block (it has the
    /// command): prtouch's stops, which the other board's next move must not overtake.
    pub fn send_acked(&mut self, mcu: usize, data: Vec<u8>, queue: Queue, timeout: u64) -> PResult<()> {
        let board = self.mcus[mcu].board;
        let notify = self.next_notify;
        self.next_notify += 1;
        self.motion(ToMotion::Send {
            board,
            data,
            min_clock: 0,
            req_clock: 0,
            queue,
            notify,
        });
        match self.wait_for(timeout, |_, m| match m {
            FromMotion::Ack { notify: n, .. } if *n == notify => Some(()),
            _ => None,
        }) {
            Some(()) => Ok(()),
            None => Err(format!("mcu '{}': no acknowledgement", self.mcus[mcu].name)),
        }
    }

    pub fn send_text(&mut self, mcu: usize, text: &str) -> PResult<()> {
        let data = self.mcus[mcu].dict.encode_text(text).map_err(|e| e.to_string())?;
        self.send(mcu, data, 0, 0, Queue::Default);
        Ok(())
    }

    /// Sends a command and waits for its response, retrying as
    /// serialhdl.SerialRetryCommand does.
    #[allow(clippy::too_many_arguments)]
    pub fn query(
        &mut self,
        mcu: usize,
        data: Vec<u8>,
        resp: &str,
        oid: Option<i64>,
        queue: Queue,
        min_clock: u64,
        req_clock: u64,
    ) -> PResult<Msg> {
        let board = self.mcus[mcu].board;
        let mut retries = 5;
        let mut delay = ms(10);
        // SerialRetryCommand: a reply counts when the block it acknowledges was sent after the
        // first try (its #sent_time >= min_query_time), so the answer to an earlier try still
        // does. Not its receive time: that is dated back by the reply's own time on the wire,
        // and a board that answers faster than that (a simulated one) seems to answer early.
        let first_sent = now();
        // what each try saw, logged if no reply is found in the end
        let mut trace: Vec<String> = Vec::new();
        loop {
            let notify = self.next_notify;
            self.next_notify += 1;
            let sent_at = now();
            self.motion(ToMotion::Send {
                board,
                data: data.clone(),
                min_clock,
                req_clock,
                queue,
                notify,
            });
            let resp_s = resp.to_string();
            let matches = |b: BoardId, msg: &Msg, st: u64| {
                b == board && msg.name() == resp_s && st >= first_sent && oid.is_none_or(|o| msg.int("oid") == o)
            };
            let unmatched = |msg: &Msg, rt: u64, st: u64| {
                format!(
                    "unmatched {} oid={} rt={:+.3}ms st={:+.3}ms",
                    msg.name(),
                    msg.int("oid"),
                    (rt as f64 - sent_at as f64) / 1e6,
                    (st as f64 - sent_at as f64) / 1e6
                )
            };
            let mut found: Option<(Msg, u64)> = None;
            // until the command is acknowledged; the answer usually comes in the same block. A
            // command held back until its min_clock (a TMC write at the end of queued moves) is
            // waited for that long first: Klippy's raw_send_wait_ack() has no time limit at all.
            let mut wait = 5 * HOST_HZ;
            if min_clock > 0 {
                let due = self.clock_to_print_time(mcu, min_clock);
                let est = self.est_print_time(now());
                wait += due.saturating_sub(est).min(3600 * HOST_HZ);
            }
            trace.push(format!("try sent_at={:.6}", sent_at as f64 / 1e9));
            let acked = self.wait_for(wait, |_, m| match m {
                FromMotion::Ack {
                    notify: n, receive_time, ..
                } if *n == notify => {
                    trace.push(format!("ack +{:.3}ms", (*receive_time as f64 - sent_at as f64) / 1e6));
                    Some(())
                }
                FromMotion::Msg {
                    board: b,
                    msg,
                    sent_time,
                    receive_time,
                } if matches(*b, msg, *sent_time) => {
                    if found.is_none() {
                        found = Some((msg.clone(), *receive_time));
                    }
                    None
                }
                FromMotion::Msg {
                    board: b,
                    msg,
                    sent_time,
                    receive_time,
                } if *b == board && msg.name() == resp && *receive_time + ms(100) >= first_sent => {
                    trace.push(unmatched(msg, *receive_time, *sent_time));
                    None
                }
                _ => None,
            });
            if acked.is_none() {
                return Err(format!("Timeout on wait for '{resp}' response"));
            }
            if found.is_none() {
                // what arrived with the acknowledgement is already queued
                found = self.wait_for(ms(2), |_, m| match m {
                    FromMotion::Msg {
                        board: b,
                        msg,
                        sent_time,
                        receive_time,
                    } if matches(*b, msg, *sent_time) => Some((msg.clone(), *receive_time)),
                    FromMotion::Msg {
                        board: b,
                        msg,
                        sent_time,
                        receive_time,
                    } if *b == board && msg.name() == resp && *receive_time + ms(100) >= first_sent => {
                        trace.push(unmatched(msg, *receive_time, *sent_time));
                        None
                    }
                    _ => None,
                });
            }
            if found.is_none() {
                // SerialRetryCommand: the reply may still come during the retry delay
                found = self.wait_for(delay, |_, m| match m {
                    FromMotion::Msg {
                        board: b,
                        msg,
                        sent_time,
                        receive_time,
                    } if matches(*b, msg, *sent_time) => Some((msg.clone(), *receive_time)),
                    FromMotion::Msg {
                        board: b,
                        msg,
                        sent_time,
                        receive_time,
                    } if *b == board && msg.name() == resp && *receive_time + ms(100) >= first_sent => {
                        trace.push(unmatched(msg, *receive_time, *sent_time));
                        None
                    }
                    _ => None,
                });
            }
            if let Some((m, rt)) = found {
                self.last_query_receive = rt;
                return Ok(m);
            }
            if retries == 0 {
                crate::klog!(
                    "query '{resp}' failed: {}; inbox {} messages",
                    trace.join(", "),
                    self.inbox.len()
                );
                return Err(format!("Unable to obtain '{resp}' response"));
            }
            retries -= 1;
            delay *= 2;
        }
    }

    pub fn query_text(&mut self, mcu: usize, text: &str, resp: &str, oid: Option<i64>) -> PResult<Msg> {
        let data = self.mcus[mcu].dict.encode_text(text).map_err(|e| e.to_string())?;
        self.query(mcu, data, resp, oid, Queue::Default, 0, 0)
    }

    // ------------------------------------------------------------------
    // time

    /// estimated_print_time() of the main board at host tick t.
    pub fn est_print_time(&self, t: u64) -> u64 {
        let s = self.shared.lock().unwrap();
        match s.est {
            Some(e) if s.mcu_freq > 0 => {
                let clock = e.clock_at(t).max(0) as u128;
                (clock * HOST_HZ as u128 / s.mcu_freq as u128) as u64
            }
            _ => 0,
        }
    }

    /// print_time_to_clock(): a secondary board's through its clock fitted to the main board's.
    pub fn print_time_to_clock(&self, mcu: usize, pt: u64) -> u64 {
        let b = self.mcus[mcu].board;
        if b > 0 && b < MAX_BOARDS {
            let map = self.shared.lock().unwrap().maps[b];
            if map.num > 1 || map.c0 > 0 {
                return map.clock(pt);
            }
        }
        (pt as u128 * self.mcus[mcu].freq as u128 / HOST_HZ as u128) as u64
    }

    pub fn clock_to_print_time(&self, mcu: usize, clock: u64) -> u64 {
        let b = self.mcus[mcu].board;
        if b > 0 && b < MAX_BOARDS {
            let map = self.shared.lock().unwrap().maps[b];
            if map.num > 1 || map.c0 > 0 {
                return map.time(clock);
            }
        }
        (clock as u128 * HOST_HZ as u128 / self.mcus[mcu].freq as u128) as u64
    }

    pub fn clock32_to_clock64(&self, mcu: usize, clock32: u32) -> u64 {
        // near the clock the board has now
        let b = self.mcus[mcu].board;
        let est = if b < MAX_BOARDS {
            self.shared.lock().unwrap().ests[b]
        } else {
            None
        };
        let last = match est {
            Some(e) => e.clock_at(now()).max(0) as u64,
            None => self.print_time_to_clock(mcu, self.est_print_time(now())),
        };
        let diff = clock32.wrapping_sub(last as u32) as i32 as i64;
        (last as i64 + diff) as u64
    }

    // ------------------------------------------------------------------
    // building the objects (Klippy._read_config's order)

    pub fn build(&mut self, serial_override: &[(String, String)]) -> PResult<()> {
        // [mcu] and [mcu NAME]
        let mut mcu_sections: Vec<String> = vec!["mcu".to_string()];
        for s in self.cfg.prefix_sections("mcu ") {
            mcu_sections.push(s.name.clone());
        }
        if !self.cfg.has_section("mcu") {
            return Err(self.cx("key140", "Section 'mcu' must be specified", &["mcu"], None));
        }
        if mcu_sections.len() > MAX_BOARDS {
            return Err(format!("microklippy drives at most {MAX_BOARDS} boards"));
        }
        for (i, sec) in mcu_sections.iter().enumerate() {
            let name = sec.strip_prefix("mcu ").unwrap_or(sec).to_string();
            let mut serial = self.cfg.get_str(sec, "serial")?;
            if let Some((_, o)) = serial_override.iter().find(|(n, _)| *n == name) {
                serial = o.clone();
            }
            // the Linux host MCU's pseudo-terminal has no speed
            let host_mcu = serial.starts_with("/tmp/klipper_host_") || serial.starts_with("/dev/rpmsg_");
            let baud = if host_mcu {
                0
            } else {
                self.cfg.get_i64(sec, "baud", Some(250000))? as u32
            };
            let max_stepper_error = self.cfg.get_f64(sec, "max_stepper_error", Some(0.000025))?;
            let restart_method = if host_mcu {
                "command".to_string()
            } else {
                self.cfg.get(sec, "restart_method").unwrap_or("").to_string()
            };
            let _ = self.cfg.get(sec, "canbus_uuid");
            self.mcus.push(Mcu {
                name,
                board: i,
                dict: Arc::new(Dictionary::default_messages()),
                freq: 0.,
                oid_count: 0,
                callbacks: Vec::new(),
                config_cmds: Vec::new(),
                restart_cmds: Vec::new(),
                init_cmds: Vec::new(),
                reserved_move_slots: 0,
                max_stepper_error,
                aliases: Aliases::default(),
                serial,
                baud,
                move_count: 0,
                restart_method,
                is_shutdown: false,
            });
        }
        // board_pins aliases apply to every object, wherever the section is
        if let Some(a) = self.cfg.get("board_pins", "aliases") {
            let a = a.to_string();
            for m in self.mcus.iter_mut() {
                m.aliases.add(&a)?;
            }
            let _ = self.cfg.get("board_pins", "mcu");
        }
        self.register_base_commands()?;
        // sections in file order (klippy._read_config): each loads its module
        let names: Vec<String> = self.cfg.sections.iter().map(|s| s.name.clone()).collect();
        for name in &names {
            self.load_section(name)?;
        }
        // the toolhead: limits, kinematics, then the extruder
        self.setup_toolhead()?;
        let kin = self.cfg.get_str("printer", "kinematics")?;
        match kin.as_str() {
            "cartesian" => {}
            "corexy" => self.corexy = true,
            _ => return Err(format!("microklippy supports cartesian and corexy kinematics, not '{kin}'")),
        }
        for (axis, n) in ["x", "y", "z"].iter().enumerate() {
            self.lookup_rail(&format!("stepper_{n}"), axis)?;
        }
        // the probe's LookupZSteppers (klippy:mcu_identify)
        self.probe_add_z_steppers();
        if self.corexy {
            // corexy.py: each endstop stops both belts' steppers
            let xs = self.rails[0].steppers.clone();
            let ys = self.rails[1].steppers.clone();
            if let (Some(&(ex, _)), Some(&(ey, _))) = (self.rails[0].endstops.first(), self.rails[1].endstops.first()) {
                let tx = self.endstops[ex].trsyncs[0];
                let ty = self.endstops[ey].trsyncs[0];
                self.trsyncs[tx].steppers.extend(ys);
                self.trsyncs[ty].steppers.extend(xs);
            }
        }
        if self.cfg.has_section("extruder") {
            self.setup_heater("extruder")?;
            let s = self.printer_stepper("extruder", 3)?;
            self.extruder_stepper = Some(s);
            self.setup_extruder()?;
        }
        self.register_core_commands()?;
        self.load_tuning_tower()?;
        self.register_configfile_commands()?;
        self.register_heater_commands()?;
        self.register_pid_calibrate()?;
        self.macros_connect()?;
        // configfile.check_unused_options(): listed (Klippy refuses them; the pilot skips modules)
        let unused = self.cfg.unused();
        if !unused.is_empty() {
            let skipped = &self.kx.skipped;
            let left: Vec<String> = unused
                .iter()
                .filter(|(s, _)| !skipped.iter().any(|k| k == s) && !s.starts_with("include"))
                .map(|(s, k)| format!("[{s}] {k}"))
                .collect();
            if !left.is_empty() {
                klog!("options not read: {}", left.join(", "));
            }
        }
        Ok(())
    }

    /// One section's module (klippy.load_object()); Ok(()) also for sections without one.
    fn load_section(&mut self, name: &str) -> PResult<()> {
        let module = name.split_whitespace().next().unwrap_or("");
        let prefixed = name.contains(' ');
        match (module, prefixed) {
            ("mcu" | "printer" | "board_pins" | "include" | "extruder" | "stepper_x" | "stepper_y" | "stepper_z", _) => {}
            ("heater_bed", false) => {
                self.setup_heater(name)?;
                if self.profile.creality {
                    let _ = self.cfg.get_f64(name, "max_temp", None)?;
                }
            }
            ("verify_heater", true) => {}
            ("fan", false) => self.load_fan(name)?,
            ("heater_fan", true) => self.load_heater_fan(name)?,
            ("fan_generic", true) => self.load_fan_generic(name)?,
            ("temperature_fan", true) => self.load_temperature_fan(name)?,
            ("temperature_sensor", true) => self.load_temperature_sensor(name)?,
            ("output_pin", true) => self.load_output_pin(name)?,
            ("multi_pin", true) => self.load_multi_pin(name)?,
            ("static_digital_output", true) => self.load_static_digital_output(name)?,
            ("duplicate_pin_override", false) => {
                let _ = self.cfg.get(name, "pins");
            }
            ("filament_switch_sensor", true) => self.load_filament_sensor(name)?,
            ("tmc2209", true) => self.load_tmc2209(name)?,
            ("tmc2208", true) => self.load_tmc2208(name)?,
            ("force_move", false) => {
                let on = self.cfg.get_bool(name, "enable_force_move", Some(false))?.unwrap_or(false);
                self.register_command(
                    "FORCE_MOVE",
                    crate::homing::cmd_force_move,
                    false,
                    Some("Manually move a stepper; invalidates kinematics"),
                )?;
                if on {
                    self.register_command(
                        "SET_KINEMATIC_POSITION",
                        crate::homing::cmd_set_kinematic_position,
                        false,
                        Some("Force a low-level kinematic position"),
                    )?;
                }
                self.force_move_enabled = on;
            }
            ("homing_override", false) => self.load_homing_override(name)?,
            ("safe_z_home", false) => self.load_safe_z_home(name)?,
            ("prtouch_v2", false) if self.prtouch_handover() => self.load_prtouch(name)?,
            ("prtouch_v2", false) if self.profile.nebula => self.load_prtouch_ke(name)?,
            ("z_compensate", false) if self.profile.nebula && self.prtouch.is_some() => self.load_z_compensate(name)?,
            ("bltouch", false) => self.load_bltouch(name)?,
            ("probe", false) => self.load_probe_section(name)?,
            // [prtouch default]: the saved version prtouch's check_bed_mesh compares (get_prefix_sections)
            ("prtouch", true) if self.prtouch_handover() => {
                let _ = self.cfg.get(name, "version");
            }
            ("bed_mesh", false) => self.load_bed_mesh(name)?,
            // [bed_mesh NAME]: stored profiles, read by [bed_mesh]'s ProfileManager
            ("bed_mesh", true) if self.cfg.has_section("bed_mesh") => {}
            ("idle_timeout", false) => self.load_idle_timeout(name)?,
            ("gcode_macro", true) => self.load_gcode_macro(name)?,
            ("delayed_gcode", true) => self.load_delayed_gcode(name)?,
            ("input_shaper", false) => {
                self.setup_input_shaper()?;
                self.register_input_shaper_extras()?;
            }
            ("adxl345", _) => self.load_adxl345(name)?,
            ("resonance_tester", false) if self.profile.creality => self.load_resonance_tester(name)?,
            ("resonance_tester", false) => self.load_resonance_tester_v014(name)?,
            #[cfg(feature = "phase-correction")]
            ("phase_correction", false) => self.load_phase_correction(name)?,
            ("gcode_arcs", false) => self.arc_resolution = Some(self.cfg.get_f64("gcode_arcs", "resolution", Some(1.))?),
            ("display_status", false) => self.load_display_status()?,
            ("virtual_sdcard", false) => self.load_virtual_sdcard(name)?,
            ("pause_resume", false) => self.load_pause_resume(name)?,
            ("exclude_object", false) => self.load_exclude_object()?,
            ("custom_macro", false) if self.profile.creality => self.load_custom_macro(name)?,
            ("fan_feedback", false) if self.profile.creality => self.load_fan_feedback(name)?,
            ("bl24c16f", _) if self.profile.creality => self.load_bl24c16f(name)?,
            ("respond", false) => self.load_respond(name)?,
            ("save_variables", false) => self.load_save_variables(name)?,
            ("force_move" | "firmware_retraction" | "skew_correction", _) if !self.allow_unported => {
                return Err(self.unported(name));
            }
            _ => {
                if self.allow_unported {
                    klog!("microklippy: section [{name}] is not ported yet; skipped");
                    self.kx.skipped.push(name.to_string());
                } else {
                    return Err(self.unported(name));
                }
            }
        }
        Ok(())
    }

    fn unported(&self, name: &str) -> String {
        let module = name.split_whitespace().next().unwrap_or("");
        format!("Section [{name}] needs the module {module}, which microklippy does not have yet")
    }

    fn load_display_status(&mut self) -> PResult<()> {
        self.obj.display_status = Some(crate::objects::DisplayStatus::default());
        self.register_command(
            "M117",
            |p, g| {
                let msg = g.raw_params();
                if let Some(d) = p.obj.display_status.as_mut() {
                    d.message = if msg.is_empty() { None } else { Some(msg) };
                }
                Ok(())
            },
            false,
            None,
        )?;
        self.register_command(
            "SET_DISPLAY_TEXT",
            |p, g| {
                let msg = g.get_raw("MSG").map(|s| s.to_string());
                if let Some(d) = p.obj.display_status.as_mut() {
                    d.message = msg;
                }
                Ok(())
            },
            false,
            Some("Set or clear the display message"),
        )?;
        self.register_command(
            "M73",
            |p, g| {
                if let Some(v) = g.get_opt_float(p, "P")? {
                    if let Some(d) = p.obj.display_status.as_mut() {
                        d.progress = Some((v / 100.).clamp(0., 1.));
                        d.expire_progress = now() + 5 * HOST_HZ;
                    }
                }
                Ok(())
            },
            false,
            None,
        )?;
        Ok(())
    }

    /// extruder.PrinterExtruder and ExtruderStepper's settings.
    fn setup_extruder(&mut self) -> PResult<()> {
        let sec = "extruder";
        let nozzle = self.cfg.get_f64(sec, "nozzle_diameter", None)?;
        let filament_diameter = self.cfg.get_f64(sec, "filament_diameter", None)?;
        let filament_area = std::f64::consts::PI * (filament_diameter * 0.5).powi(2);
        let def_max_cross_section = 4.0 * nozzle * nozzle;
        let def_max_extrude_ratio = def_max_cross_section / filament_area;
        let max_cross_section = self
            .cfg
            .get_f64(sec, "max_extrude_cross_section", Some(def_max_cross_section))?;
        let (max_velocity, max_accel) = (self.th.max_velocity, self.th.max_accel);
        let pressure_advance = self.cfg.get_f64(sec, "pressure_advance", Some(0.))?;
        let smooth_time = self.cfg.get_f64(sec, "pressure_advance_smooth_time", Some(0.040))?;
        if !(smooth_time > 0. && smooth_time <= 0.200) {
            return Err("pressure_advance_smooth_time in [extruder] must be above 0 and at most 0.2".into());
        }
        self.ext = Some(ExtruderCfg {
            nozzle_diameter: nozzle,
            filament_area,
            max_extrude_ratio: max_cross_section / filament_area,
            max_e_velocity: self
                .cfg
                .get_f64(sec, "max_extrude_only_velocity", Some(max_velocity * def_max_extrude_ratio))?,
            max_e_accel: self
                .cfg
                .get_f64(sec, "max_extrude_only_accel", Some(max_accel * def_max_extrude_ratio))?,
            max_e_dist: self.cfg.get_f64(sec, "max_extrude_only_distance", Some(50.))?,
            instant_corner_v: self.cfg.get_f64(sec, "instantaneous_corner_velocity", Some(1.))?,
            pressure_advance,
            smooth_time,
        });
        Ok(())
    }

    /// [input_shaper]: input_shaper.InputShaperParams for x and y.
    fn setup_input_shaper(&mut self) -> PResult<()> {
        if !self.profile.creality {
            return self.setup_input_shaper_v014();
        }
        let sec = "input_shaper";
        let kind = self.cfg.get("input_shaper", "shaper_type").unwrap_or("mzv").to_lowercase();
        let mut axes = Vec::new();
        for a in ["x", "y"] {
            let kind = self
                .cfg
                .get(sec, &format!("shaper_type_{a}"))
                .map(|k| k.to_lowercase())
                .unwrap_or(kind.clone());
            if mkl_motion::shaper_defs::v011::shaper(&kind, 50.0, 0.1).is_none() {
                return Err(format!("Unsupported shaper type: {kind}"));
            }
            axes.push(ShaperAxis {
                kind,
                freq: self.cfg.get_f64(sec, &format!("shaper_freq_{a}"), Some(0.))?,
                damping_ratio: self.cfg.get_f64(sec, &format!("damping_ratio_{a}"), Some(0.1))?,
            });
        }
        self.shapers = Some([axes[0].clone(), axes[1].clone()]);
        Ok(())
    }

    /// Klipper v0.14's InputShaperParams (the mainline profile): the shaper type as written,
    /// "name(args)" included, the damping ratio up to the shaper's largest, the shaper made
    /// once to check it. A shaper the step generation cannot take (more than ten pulses) is
    /// Klippy's "Failed to configure shaper(s)" at connect, a config error as this is.
    fn setup_input_shaper_v014(&mut self) -> PResult<()> {
        use mkl_motion::shaper_defs::v014;
        let sec = "input_shaper";
        let default = self.cfg.get(sec, "shaper_type").unwrap_or("mzv").to_string();
        let mut axes = Vec::new();
        let mut failed = Vec::new();
        for a in ["x", "y"] {
            let kind = self
                .cfg
                .get(sec, &format!("shaper_type_{a}"))
                .map(str::to_string)
                .unwrap_or(default.clone());
            let Some(scfg) = v014::get_shaper_cfg(&kind) else {
                return Err(format!("Unsupported shaper type: {kind}"));
            };
            let damping_ratio = crate::bed_mesh::cfg_float(
                &self.cfg,
                sec,
                &format!("damping_ratio_{a}"),
                Some(0.1),
                Some(0.),
                Some(scfg.max_damping_ratio),
                None,
            )?;
            let freq = crate::bed_mesh::cfg_float(&self.cfg, sec, &format!("shaper_freq_{a}"), Some(0.), Some(0.), None, None)?;
            if freq != 0. {
                match v014::init_shaper(&kind, freq, damping_ratio) {
                    Err(e) => return Err(format!("Failed to initialize shaper: {e}")),
                    Ok(Some((am, t))) if mkl_motion::itersolve::Pulses::new(&am, &t).is_none() => {
                        failed.push(format!("shaper_{a}"))
                    }
                    _ => {}
                }
            }
            axes.push(ShaperAxis {
                kind,
                freq,
                damping_ratio,
            });
        }
        if !failed.is_empty() {
            return Err(format!(
                "Failed to configure shaper(s) {} with given parameters",
                failed.join(", ")
            ));
        }
        self.shapers = Some([axes[0].clone(), axes[1].clone()]);
        Ok(())
    }

    /// A shaper's amplitudes and times: Klipper v0.14's definitions on the mainline profile,
    /// v0.11's on the Creality profiles. None for an unknown type or one that fails to initialize.
    pub fn shaper_defs(&self, kind: &str, freq: f64, damping_ratio: f64) -> Option<mkl_motion::shaper_defs::Shaper> {
        if self.profile.creality {
            mkl_motion::shaper_defs::v011::shaper(kind, freq, damping_ratio)
        } else {
            mkl_motion::shaper_defs::v014::init_shaper(kind, freq, damping_ratio)
                .ok()
                .flatten()
        }
    }

    pub fn mcu_of(&self, chip: &str) -> PResult<usize> {
        self.mcus
            .iter()
            .position(|m| m.name == chip)
            .ok_or_else(|| format!("Unknown pin chip name '{chip}'"))
    }

    pub fn setup_digital_out(&mut self, pin_desc: &str, share_enable: bool) -> PResult<usize> {
        let p = parse_pin(pin_desc, true, false)?;
        let mcu = self.mcu_of(&p.chip)?;
        if share_enable {
            if let Some(i) = self
                .douts
                .iter()
                .position(|d| d.shared_enable && d.mcu == mcu && d.pin == p.pin)
            {
                return Ok(i);
            }
        }
        self.douts.push(DigitalOutObj {
            mcu,
            pin: p.pin,
            invert: p.invert,
            start_value: p.invert,
            shutdown_value: p.invert,
            max_duration: 2.,
            oid: None,
            queue: Queue::Default,
            shared_enable: share_enable,
            motion: 0,
            is_static: false,
        });
        let i = self.douts.len() - 1;
        self.mcus[mcu].callbacks.push(Cb::DigitalOut(i));
        Ok(i)
    }

    pub fn setup_pwm(&mut self, pin_desc: &str) -> PResult<usize> {
        let p = parse_pin(pin_desc, true, false)?;
        let mcu = self.mcu_of(&p.chip)?;
        self.pwms.push(PwmObj {
            mcu,
            pin: p.pin,
            invert: p.invert,
            cycle_time: 0.100,
            hardware: false,
            start_value: if p.invert { 1. } else { 0. },
            shutdown_value: if p.invert { 1. } else { 0. },
            max_duration: 2.,
            oid: None,
            queue: Queue::Default,
            last_clock: 0,
            pwm_max: 0.,
            motion_fan: false,
            digital: false,
        });
        let i = self.pwms.len() - 1;
        self.mcus[mcu].callbacks.push(Cb::Pwm(i));
        Ok(i)
    }

    pub fn setup_adc(&mut self, pin_desc: &str) -> PResult<usize> {
        let p = parse_pin(pin_desc, false, false)?;
        let mcu = self.mcu_of(&p.chip)?;
        self.adcs.push(AdcObj {
            mcu,
            pin: p.pin,
            sample_time: 0.,
            sample_count: 0,
            min_sample: 0.,
            max_sample: 1.,
            range_check_count: 0,
            report_time: 0.,
            oid: None,
            inv_max_adc: 0.,
            report_clock: 0,
            last_value: 0.,
            owner: AdcOwner::None,
        });
        let i = self.adcs.len() - 1;
        self.mcus[mcu].callbacks.push(Cb::Adc(i));
        Ok(i)
    }

    /// heaters.setup_heater(): the sensor, then the heater's pin.
    fn setup_heater(&mut self, sec: &str) -> PResult<usize> {
        let sensor_type = self.cfg.get_str(sec, "sensor_type")?;
        let params = builtin(&sensor_type).ok_or_else(|| format!("Unknown temperature sensor '{sensor_type}'"))?;
        let pullup = self.cfg.get_f64(sec, "pullup_resistor", Some(4700.))?;
        let inline = self.cfg.get_f64(sec, "inline_resistor", Some(0.))?;
        let sensor = Thermistor::new(pullup, inline, params);
        let sensor_pin = self.cfg.get_str(sec, "sensor_pin")?;
        let adc = self.setup_adc(&sensor_pin)?;
        // adc_temperature: report every 0.3 s, 8 samples 1 ms apart, range checked 4 times
        self.adcs[adc].report_time = 0.300;
        let min_temp = self.cfg.get_f64(sec, "min_temp", None)?;
        let max_temp = self.cfg.get_f64(sec, "max_temp", None)?;
        let a = [sensor.calc_adc(min_temp), sensor.calc_adc(max_temp)];
        {
            let o = &mut self.adcs[adc];
            o.sample_time = 0.001;
            o.sample_count = 8;
            o.min_sample = a[0].min(a[1]);
            o.max_sample = a[0].max(a[1]);
            o.range_check_count = 4;
        }
        let ctl = crate::heaters::HeaterCtl::from_config(&mut self.cfg, sec, min_temp, max_temp, self.profile.creality)?;
        self.adcs[adc].owner = AdcOwner::Heater(self.heaters.len());
        let heater_pin = self.cfg.get_str(sec, "heater_pin")?;
        let pwm = self.setup_pwm(&heater_pin)?;
        let cycle = self.cfg.get_f64(sec, "pwm_cycle_time", Some(0.100))?;
        self.pwms[pwm].cycle_time = cycle;
        self.pwms[pwm].max_duration = if self.profile.creality {
            crate::heaters::MAX_HEAT_TIME
        } else {
            crate::heaters::MAX_HEAT_TIME_V014
        };
        self.obj.sensor_order.push(sec.to_string());
        let temp_offset_flag = self.profile.creality && self.cfg.get_bool(sec, "temp_offset_flag", Some(false))?.unwrap_or(false);
        self.heaters.push(HeaterObj {
            temp_offset_flag,
            name: sec.to_string(),
            adc,
            pwm,
            sensor,
            min_temp,
            max_temp,
            target: 0.,
            last_temp: 0.,
            ctl,
        });
        Ok(self.heaters.len() - 1)
    }

    /// stepper.PrinterStepper(): the stepper, then its enable pin.
    fn printer_stepper(&mut self, sec: &str, axis: usize) -> PResult<usize> {
        let step = parse_pin(&self.cfg.get_str(sec, "step_pin")?, true, false)?;
        let dir = parse_pin(&self.cfg.get_str(sec, "dir_pin")?, true, false)?;
        let rotation_distance = self.cfg.get_f64(sec, "rotation_distance", None)?;
        let microsteps = self.cfg.get_i64(sec, "microsteps", None)?;
        let full_steps = self.cfg.get_i64(sec, "full_steps_per_rotation", Some(200))?;
        if full_steps % 4 != 0 {
            return Err(format!("full_steps_per_rotation invalid in section '{sec}'"));
        }
        // stepper.parse_gear_ratio(): "64:20" or "80:20, 48:16" multiply the rotation distance
        let mut rotation_distance = rotation_distance;
        if let Some(gr) = self.cfg.get(sec, "gear_ratio").map(|s| s.to_string()) {
            let mut ratio = 1.;
            for part in gr.split(',').map(|x| x.trim()).filter(|x| !x.is_empty()) {
                let (a, b) = part
                    .split_once(':')
                    .ok_or_else(|| format!("Unable to parse gear_ratio in section '{sec}'"))?;
                let (a, b): (f64, f64) = (
                    a.trim()
                        .parse()
                        .map_err(|_| format!("Unable to parse gear_ratio in section '{sec}'"))?,
                    b.trim()
                        .parse()
                        .map_err(|_| format!("Unable to parse gear_ratio in section '{sec}'"))?,
                );
                ratio *= a / b;
            }
            rotation_distance /= ratio;
        }
        let step_pulse_duration = self.cfg.get_opt_f64(sec, "step_pulse_duration")?;
        let mcu = self.mcu_of(&step.chip)?;
        if dir.chip != step.chip {
            return Err("Stepper dir pin must be on same mcu as step pin".into());
        }
        let oid = self.mcus[mcu].create_oid();
        self.steppers.push(StepperObj {
            name: sec.to_string(),
            mcu,
            oid,
            step_pin: step.pin,
            dir_pin: dir.pin,
            invert_step: step.invert,
            step_both_edge: false,
            invert_dir: dir.invert,
            rotation_distance,
            steps_per_rotation: full_steps * microsteps,
            step_pulse_duration,
            axis,
            kin: match (axis, self.corexy) {
                (0, true) => Kin::CoreXyPlus,
                (1, true) => Kin::CoreXyMinus,
                (3, _) => Kin::Extruder { pa: 0.0, hst: 0.0 },
                (a, _) => Kin::Axis(a),
            },
            enable: None,
            motion: 0,
        });
        let si = self.steppers.len() - 1;
        self.mcus[mcu].callbacks.push(Cb::Stepper(si));
        // stepper_enable.register_stepper()
        if let Some(en) = self.cfg.get(sec, "enable_pin").map(|s| s.to_string()) {
            let d = self.setup_digital_out(&en, true)?;
            self.douts[d].max_duration = 0.;
            self.steppers[si].enable = Some(d);
        }
        Ok(si)
    }

    /// stepper.PrinterRail() for one axis.
    fn lookup_rail(&mut self, sec: &str, axis: usize) -> PResult<()> {
        if !self.cfg.has_section(sec) {
            return Err(format!("Section '{sec}' must be specified"));
        }
        // Klipper v0.11 makes the stepper, then its endstop; v0.14's PrinterRail looks the endstop
        // up first (the board's object ids follow that order)
        let first = if self.profile.creality {
            Some(self.printer_stepper(sec, axis)?)
        } else {
            None
        };
        let endstop_pin = self.cfg.get_str(sec, "endstop_pin")?;
        let p = parse_pin(&endstop_pin, true, true)?;
        // probe:z_virtual_endstop: the probe's own endstop (PrinterProbe.setup_pin())
        if p.chip == "probe" {
            if p.pin != "z_virtual_endstop" {
                return Err("Probe virtual endstop only useful as endstop pin".into());
            }
            if p.invert || p.pullup != 0 {
                return Err("Can not pullup/invert probe virtual endstop".into());
            }
            let Some((ei, pe)) = self.probe_endstop() else {
                return Err("Unknown pin chip name 'probe'".into());
            };
            let si = match first {
                Some(s) => s,
                None => self.printer_stepper(sec, axis)?,
            };
            return self.finish_rail(sec, si, ei, Some(pe));
        }
        let mut tmc_drv = None;
        let p = if p.pin == "virtual_endstop" {
            match self.tmc_by_chip(&p.chip) {
                Some(d) => {
                    // TMCVirtualPinHelper.setup_pin(): an endstop on the driver's DIAG pin
                    let Some(diag) = self.tmc.drivers[d].diag_pin.clone() else {
                        return Err("tmc virtual endstop requires diag pin config".into());
                    };
                    tmc_drv = Some(d);
                    parse_pin(&diag, true, true)?
                }
                None => return Err(format!("Unknown pin chip name '{}'", p.chip)),
            }
        } else {
            p
        };
        let ei = self.new_endstop(&p, sec.trim_start_matches("stepper_"), tmc_drv)?;
        let si = match first {
            Some(s) => s,
            None => self.printer_stepper(sec, axis)?,
        };
        let ti = self.endstops[ei].trsyncs[0];
        self.trsyncs[ti].steppers.push(si);
        self.finish_rail(sec, si, ei, None)
    }

    /// mcu.setup_pin('endstop', ...): an MCU_endstop and its trsync (no steppers yet).
    pub fn setup_endstop(&mut self, pin_desc: &str, name: &str) -> PResult<usize> {
        let p = parse_pin(pin_desc, true, true)?;
        self.new_endstop(&p, name, None)
    }

    fn new_endstop(&mut self, p: &mkl_config::pins::PinParams, name: &str, tmc: Option<usize>) -> PResult<usize> {
        let mcu = self.mcu_of(&p.chip)?;
        // MCU_endstop: its oid, then its trsync's
        let oid = self.mcus[mcu].create_oid();
        self.endstops.push(EndstopObj {
            mcu,
            pin: p.pin.clone(),
            pullup: p.pullup,
            invert: p.invert,
            oid,
            trsyncs: Vec::new(),
            name: name.to_string(),
            rest_ticks: 0,
            tmc,
        });
        let ei = self.endstops.len() - 1;
        self.mcus[mcu].callbacks.push(Cb::Endstop(ei));
        let toid = self.mcus[mcu].create_oid();
        let q = self.alloc_queue(mcu);
        self.trsyncs.push(TrsyncObj {
            mcu,
            oid: toid,
            queue: q,
            steppers: Vec::new(),
        });
        let ti = self.trsyncs.len() - 1;
        self.mcus[mcu].callbacks.push(Cb::Trsync(ti));
        self.endstops[ei].trsyncs.push(ti);
        Ok(ei)
    }

    /// The rest of stepper.PrinterRail(): positions and homing settings. `probe_pe`: the
    /// probe's position_endstop (its z_offset) for a probe:z_virtual_endstop.
    fn finish_rail(&mut self, sec: &str, si: usize, ei: usize, probe_pe: Option<f64>) -> PResult<()> {
        let position_endstop = match probe_pe {
            Some(v) => v,
            None => self.cfg.get_f64(sec, "position_endstop", None)?,
        };
        let position_min = self.cfg.get_f64(sec, "position_min", Some(0.))?;
        let position_max = self.cfg.get_f64(sec, "position_max", None)?;
        if position_endstop < position_min || position_endstop > position_max {
            return Err(format!(
                "position_endstop in section '{sec}' must be between position_min and position_max"
            ));
        }
        let homing_speed = self.cfg.get_f64(sec, "homing_speed", Some(5.0))?;
        let second_homing_speed = self.cfg.get_f64(sec, "second_homing_speed", Some(homing_speed / 2.))?;
        let homing_retract_speed = self.cfg.get_f64(sec, "homing_retract_speed", Some(homing_speed))?;
        let homing_retract_dist = self.cfg.get_f64(sec, "homing_retract_dist", Some(5.))?;
        let positive_dir = match self.cfg.get_bool(sec, "homing_positive_dir", None)? {
            Some(v) => v,
            None => {
                let axis_len = position_max - position_min;
                if position_endstop <= position_min + axis_len / 4. {
                    false
                } else if position_endstop >= position_max - axis_len / 4. {
                    true
                } else {
                    return Err(format!("Unable to infer homing_positive_dir in section '{sec}'"));
                }
            }
        };
        if self.cfg.has_section(&format!("{sec}1")) {
            return Err(format!("[{sec}1]: several steppers on one axis are not supported yet"));
        }
        self.rails.push(Rail {
            steppers: vec![si],
            endstops: vec![(ei, self.endstops[ei].name.clone())],
            position_endstop,
            position_min,
            position_max,
            homing_speed,
            second_homing_speed,
            homing_retract_speed,
            homing_retract_dist,
            homing_positive_dir: positive_dir,
        });
        Ok(())
    }

    // ------------------------------------------------------------------
    // connecting: identify, clock sync, configuration (mcu.py)

    pub fn identify(&mut self, mcu: usize) -> PResult<()> {
        let mut data: Vec<u8> = Vec::new();
        let start = now();
        loop {
            let text = format!("identify offset={} count=40", data.len());
            let cmd = Dictionary::default_messages().encode_text(&text).map_err(|e| e.to_string())?;
            let r = self.query(mcu, cmd, "identify_response", None, Queue::Default, 0, 0);
            let m = match r {
                Ok(m) => m,
                Err(e) => {
                    if now() - start > 50 * HOST_HZ || self.kx.exit.is_some() {
                        return Err(format!("mcu '{}': Timeout on connect ({e})", self.mcus[mcu].name));
                    }
                    continue;
                }
            };
            if m.int("offset") as usize == data.len() {
                let d = m.bytes("data");
                if d.is_empty() {
                    break;
                }
                data.extend_from_slice(d);
            }
        }
        let dict = Dictionary::from_identify(&data).map_err(|e| e.to_string())?;
        let dict = Arc::new(dict);
        let m = &mut self.mcus[mcu];
        m.freq = dict.constant_f64("CLOCK_FREQ").ok_or("no CLOCK_FREQ")?;
        m.dict = dict.clone();
        self.motion(ToMotion::SetDictionary {
            board: self.mcus[mcu].board,
            dict: dict.clone(),
        });
        eprintln!(
            "Loaded MCU '{}' {} commands ({} / {})",
            self.mcus[mcu].name,
            dict.commands.len() + dict.responses.len(),
            dict.version,
            dict.build_versions
        );
        let consts: Vec<String> = dict.constants.iter().map(|(k, v)| format!("{k}={v}")).collect();
        eprintln!("MCU '{}' config: {}", self.mcus[mcu].name, consts.join(" "));
        Ok(())
    }

    pub fn clock_sync(&mut self, mcu: usize) -> PResult<()> {
        let board = self.mcus[mcu].board;
        self.motion(ToMotion::StartClockSync { board });
        self.wait_for(10 * HOST_HZ, |_, m| match m {
            FromMotion::ClockSynced { board: b } if *b == board => Some(()),
            _ => None,
        })
        .ok_or_else(|| format!("mcu '{}': clock sync timed out", self.mcus[mcu].name))
    }

    /// The config callbacks in registration order (each object's _build_config()).
    fn build_config(&mut self, mcu: usize) -> PResult<()> {
        let cbs = self.mcus[mcu].callbacks.clone();
        for cb in cbs {
            match cb {
                Cb::Stepper(i) => {
                    let m = &self.mcus[mcu];
                    let s = &self.steppers[i];
                    let dur = s.step_pulse_duration.unwrap_or(0.000002);
                    let ticks = m.seconds_to_clock(dur);
                    let invert_step: i32 = if s.step_both_edge { -1 } else { s.invert_step as i32 };
                    let cmd = format!(
                        "config_stepper oid={} step_pin={} dir_pin={} invert_step={} step_pulse_ticks={}",
                        s.oid,
                        m.pin(&s.step_pin)?,
                        m.pin(&s.dir_pin)?,
                        invert_step,
                        ticks
                    );
                    let restart = format!("reset_step_clock oid={} clock=0", s.oid);
                    let m = &mut self.mcus[mcu];
                    m.config_cmds.push(cmd);
                    m.restart_cmds.push(restart);
                }
                Cb::DigitalOut(i) if self.douts[i].is_static => {
                    let pin = self.mcus[mcu].pin(&self.douts[i].pin)?;
                    let v = self.douts[i].start_value as i32;
                    self.mcus[mcu]
                        .config_cmds
                        .push(format!("set_digital_out pin={pin} value={v}"));
                }
                Cb::DigitalOut(i) => {
                    let d = &self.douts[i];
                    if d.max_duration != 0. && d.start_value != d.shutdown_value {
                        return Err("Pin with max duration must have start value equal to shutdown value".into());
                    }
                    let mdur = self.mcus[mcu].seconds_to_clock(d.max_duration);
                    if mdur >= 1 << 31 {
                        return Err("Digital pin max duration too large".into());
                    }
                    let pin = self.mcus[mcu].pin(&d.pin)?;
                    let (sv, shv) = (d.start_value, d.shutdown_value);
                    let m = &mut self.mcus[mcu];
                    m.reserved_move_slots += 1;
                    let oid = m.create_oid();
                    m.config_cmds.push(format!(
                        "config_digital_out oid={oid} pin={pin} value={} default_value={} max_duration={mdur}",
                        sv as i32, shv as i32
                    ));
                    m.restart_cmds
                        .push(format!("update_digital_out oid={oid} value={}", sv as i32));
                    self.douts[i].oid = Some(oid);
                    let q = self.alloc_queue(mcu);
                    self.douts[i].queue = q;
                }
                Cb::Pwm(i) if self.pwms[i].digital => {
                    // MCU_digital_out of a plain output_pin
                    let q = self.alloc_queue(mcu);
                    let pin = self.mcus[mcu].pin(&self.pwms[i].pin)?;
                    let (sv, shv) = (self.pwms[i].start_value >= 0.5, self.pwms[i].shutdown_value >= 0.5);
                    let m = &mut self.mcus[mcu];
                    m.reserved_move_slots += 1;
                    let oid = m.create_oid();
                    m.config_cmds.push(format!(
                        "config_digital_out oid={oid} pin={pin} value={} default_value={} max_duration=0",
                        sv as i32, shv as i32
                    ));
                    m.restart_cmds
                        .push(format!("update_digital_out oid={oid} value={}", sv as i32));
                    let p = &mut self.pwms[i];
                    p.oid = Some(oid);
                    p.queue = q;
                    p.pwm_max = 1.;
                }
                Cb::TmcUart(u) => self.tmc_uart_config(u)?,
                Cb::PrtouchStep => self.prtouch_build_step_config()?,
                Cb::PrtouchPres => self.prtouch_build_pres_config()?,
                Cb::Buttons(i) => {
                    // MCU_buttons._build_config()
                    let oid = self.mcus[mcu].create_oid();
                    let pin = self.mcus[mcu].pin(&self.obj.filament[i].pin)?;
                    let (pullup, invert) = (self.obj.filament[i].pullup, self.obj.filament[i].invert);
                    let slot = self.mcus[mcu].seconds_to_clock(oid as f64 * 0.01);
                    let est = self.est_print_time(now());
                    let t = (est as f64 / HOST_HZ as f64 + 1.5) as i64;
                    let clock = self.print_time_to_clock(mcu, t as u64 * HOST_HZ) as i64 + slot;
                    let rest_ticks = self.mcus[mcu].seconds_to_clock(0.002);
                    let m = &mut self.mcus[mcu];
                    m.config_cmds.push(format!("config_buttons oid={oid} button_count=1"));
                    m.init_cmds
                        .push(format!("buttons_add oid={oid} pos=0 pin={pin} pull_up={pullup}"));
                    m.init_cmds.push(format!(
                        "buttons_query oid={oid} clock={clock} rest_ticks={rest_ticks} retransmit_count=50 invert={}",
                        invert as i32
                    ));
                    self.obj.filament[i].oid = Some(oid);
                    self.obj.filament[i].ack_count = 0;
                }
                Cb::Pwm(i) => {
                    let q = self.alloc_queue(mcu);
                    let est = self.est_print_time(now());
                    let last_clock = self.print_time_to_clock(mcu, est + ms(200));
                    let p = &self.pwms[i];
                    if p.max_duration != 0. && p.start_value != p.shutdown_value {
                        return Err("Pin with max duration must have start value equal to shutdown value".into());
                    }
                    let m = &self.mcus[mcu];
                    let cycle_ticks = m.seconds_to_clock(p.cycle_time);
                    let mdur = m.seconds_to_clock(p.max_duration);
                    if mdur >= 1 << 31 {
                        return Err("PWM pin max duration too large".into());
                    }
                    if p.hardware {
                        return Err("hardware PWM is not supported yet".into());
                    }
                    if p.shutdown_value != 0. && p.shutdown_value != 1. {
                        return Err("shutdown value must be 0.0 or 1.0 on soft pwm".into());
                    }
                    if cycle_ticks >= 1 << 31 {
                        return Err("PWM pin cycle time too large".into());
                    }
                    let pin = m.pin(&p.pin)?;
                    let (sv, shv) = (p.start_value, p.shutdown_value);
                    let m = &mut self.mcus[mcu];
                    m.reserved_move_slots += 1;
                    let oid = m.create_oid();
                    m.config_cmds.push(format!(
                        "config_digital_out oid={oid} pin={pin} value={} default_value={} max_duration={mdur}",
                        (sv >= 1.0) as i32,
                        (shv >= 0.5) as i32
                    ));
                    m.config_cmds
                        .push(format!("set_digital_out_pwm_cycle oid={oid} cycle_ticks={cycle_ticks}"));
                    let svalue = pyint(sv * cycle_ticks as f64 + 0.5);
                    m.init_cmds
                        .push(format!("queue_digital_out oid={oid} clock={last_clock} on_ticks={svalue}"));
                    let p = &mut self.pwms[i];
                    p.oid = Some(oid);
                    p.queue = q;
                    p.last_clock = last_clock;
                    p.pwm_max = cycle_ticks as f64;
                }
                Cb::Adc(i) => {
                    if self.adcs[i].sample_count == 0 {
                        continue;
                    }
                    let oid = self.mcus[mcu].create_oid();
                    let pin = self.mcus[mcu].pin(&self.adcs[i].pin)?;
                    // get_query_slot()
                    let slot = self.mcus[mcu].seconds_to_clock(oid as f64 * 0.01);
                    let est = self.est_print_time(now());
                    let t = (est as f64 / HOST_HZ as f64 + 1.5) as i64; // int(estimated_print_time + 1.5)
                    let clock = self.print_time_to_clock(mcu, t as u64 * HOST_HZ) as i64 + slot;
                    let m = &self.mcus[mcu];
                    let a = &self.adcs[i];
                    let sample_ticks = m.seconds_to_clock(a.sample_time);
                    let mcu_adc_max = m.dict.constant_f64("ADC_MAX").ok_or("no ADC_MAX")?;
                    let max_adc = a.sample_count as f64 * mcu_adc_max;
                    let report_clock = m.seconds_to_clock(a.report_time);
                    let min_sample = pyint(a.min_sample * max_adc).clamp(0, 0xffff);
                    let max_sample = (a.max_sample * max_adc).ceil().clamp(0., 0xffff as f64) as i64;
                    // Klipper v0.14's form batches readings (bytes_per_report; one 16-bit reading here,
                    // as MCU_adc with batch_num 1), the older one reports each value
                    let batched = m
                        .dict
                        .commands
                        .get("query_analog_in")
                        .is_some_and(|c| c.params.iter().any(|p| p.name == "bytes_per_report"));
                    let cmd = if batched {
                        format!(
                            "query_analog_in oid={oid} clock={clock} sample_ticks={sample_ticks} sample_count={} rest_ticks={report_clock} bytes_per_report=2 min_value={min_sample} max_value={max_sample} range_check_count={}",
                            a.sample_count, a.range_check_count
                        )
                    } else {
                        format!(
                            "query_analog_in oid={oid} clock={clock} sample_ticks={sample_ticks} sample_count={} rest_ticks={report_clock} min_value={min_sample} max_value={max_sample} range_check_count={}",
                            a.sample_count, a.range_check_count
                        )
                    };
                    let m = &mut self.mcus[mcu];
                    m.config_cmds.push(format!("config_analog_in oid={oid} pin={pin}"));
                    m.init_cmds.push(cmd);
                    let a = &mut self.adcs[i];
                    a.oid = Some(oid);
                    a.inv_max_adc = 1.0 / max_adc;
                    a.report_clock = report_clock;
                }
                Cb::Endstop(i) => {
                    let e = &self.endstops[i];
                    let pin = self.mcus[mcu].pin(&e.pin)?;
                    let cmd = format!("config_endstop oid={} pin={pin} pull_up={}", e.oid, e.pullup);
                    let restart = format!(
                        "endstop_home oid={} clock=0 sample_ticks=0 sample_count=0 rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0",
                        e.oid
                    );
                    let m = &mut self.mcus[mcu];
                    m.config_cmds.push(cmd);
                    m.restart_cmds.push(restart);
                }
                Cb::Trsync(i) => {
                    let oid = self.trsyncs[i].oid;
                    let m = &mut self.mcus[mcu];
                    m.config_cmds.push(format!("config_trsync oid={oid}"));
                    m.restart_cmds.push(format!(
                        "trsync_start oid={oid} report_clock=0 report_ticks=0 expire_reason=0"
                    ));
                }
                Cb::Spi(i) => self.spi_build_config(i),
            }
        }
        let count = self.mcus[mcu].oid_count;
        self.mcus[mcu].config_cmds.insert(0, format!("allocate_oids count={count}"));
        Ok(())
    }

    /// _send_get_config()
    fn send_get_config(&mut self, mcu: usize) -> PResult<Msg> {
        let params = self.query_text(mcu, "get_config", "config", None)?;
        let name = self.mcus[mcu].name.clone();
        if self.mcus[mcu].is_shutdown {
            let why = self.shutdown.clone().unwrap_or_default();
            return Err(self.cx(
                "key300",
                &format!("MCU '{name}' error during config: {why}"),
                &[&name, &why],
                None,
            ));
        }
        if params.int("is_shutdown") != 0 {
            return Err(self.cx(
                "key298",
                &format!("Can not update MCU {name} config as it is shutdown"),
                &[&name],
                Some(format!("Can not update MCU '{name}' config as it is shutdown")),
            ));
        }
        Ok(params)
    }

    /// _check_restart(): an automated FIRMWARE_RESTART, unless this start is one already.
    fn check_restart(&mut self, mcu: usize, reason: &str) -> PResult<()> {
        if self.kx.args.start_reason == "firmware_restart" {
            return Ok(());
        }
        let name = self.mcus[mcu].name.clone();
        klog!("Attempting automated MCU '{name}' restart: {reason}");
        self.request_exit(crate::klippy::ExitReason::FirmwareRestart);
        self.pause(2 * HOST_HZ);
        Err(self.cx("key295", &format!("Attempt MCU '{name}' restart failed"), &[&name], None))
    }

    /// mcu._connect(): get_config, the configuration if needed, the move queue.
    pub fn connect(&mut self, mcu: usize) -> PResult<()> {
        let name = self.mcus[mcu].name.clone();
        let mut params = self.send_get_config(mcu)?;
        self.build_config(mcu)?;
        let text = self.mcus[mcu].config_cmds.join("\n");
        let crc = crc32(text.as_bytes());
        klog!(
            "MCU '{}' config CRC {crc} ({} commands, {} oids)",
            name,
            self.mcus[mcu].config_cmds.len(),
            self.mcus[mcu].oid_count
        );
        self.mcus[mcu].config_cmds.push(format!("finalize_config crc={crc}"));
        if params.int("is_config") == 0 {
            klog!("Sending MCU '{name}' printer configuration...");
            let cmds = self.mcus[mcu].config_cmds.clone();
            for c in &cmds {
                self.send_config_text(mcu, c)?;
            }
            let init = self.mcus[mcu].init_cmds.clone();
            for c in &init {
                self.send_config_text(mcu, c)?;
            }
            params = self.send_get_config(mcu)?;
            if params.int("is_config") == 0 {
                return Err(self.cx("key299", &format!("Unable to configure MCU '{name}'"), &[&name], None));
            }
        } else {
            if self.kx.args.start_reason == "firmware_restart" {
                return Err(self.cx("key301", &format!("Failed automated reset of MCU '{name}'"), &[&name], None));
            }
            if params.int("crc") as u32 != crc {
                self.check_restart(mcu, "CRC mismatch")?;
                return Err(self.cx("key296", &format!("MCU '{name}' CRC does not match config"), &[&name], None));
            }
            // (Klipper v0.14's query_adxl345 has no clock: the bulk sensor form)
            let bulk_adxl = self.mcus[mcu]
                .dict
                .commands
                .get("query_adxl345")
                .is_some_and(|c| !c.params.iter().any(|p| p.name == "clock"));
            let cmds: Vec<String> = self.mcus[mcu]
                .restart_cmds
                .iter()
                .chain(self.mcus[mcu].init_cmds.iter())
                .map(|c| {
                    if bulk_adxl && c.starts_with("query_adxl345 ") {
                        c.replace(" clock=0", "")
                    } else {
                        c.clone()
                    }
                })
                .collect();
            for c in &cmds {
                self.send_config_text(mcu, c)?;
            }
        }
        let move_count = params.int("move_count") as usize;
        let reserved = self.mcus[mcu].reserved_move_slots;
        if move_count < reserved {
            return Err(self.cx("key302", &format!("Too few moves available on MCU '{name}'"), &[&name], None));
        }
        self.mcus[mcu].move_count = move_count;
        self.motion(ToMotion::SetMoveCount {
            board: self.mcus[mcu].board,
            moves: move_count - reserved,
        });
        klog!("Configured MCU '{name}' ({move_count} moves)");
        Ok(())
    }

    /// A configuration command; a pin the board does not have is a configuration error.
    fn send_config_text(&mut self, mcu: usize, text: &str) -> PResult<()> {
        match self.mcus[mcu].dict.encode_text(text) {
            Ok(data) => {
                self.send(mcu, data, 0, 0, Queue::Default);
                Ok(())
            }
            Err(mkl_proto::dict::Error::Enumeration { enumeration, value }) if enumeration == "pin" => {
                let name = self.mcus[mcu].name.clone();
                Err(self.cx(
                    "key297",
                    &format!("Pin '{value}' is not a valid pin name on mcu '{name}'"),
                    &[&value, &name],
                    None,
                ))
            }
            Err(e) => Err(format!("MCU '{}': {e} ({text})", self.mcus[mcu].name)),
        }
    }

    /// _handle_shutdown(): the board's reason, with Creality's keys in that profile.
    pub fn handle_mcu_shutdown(&mut self, board: BoardId, msg: &Msg) {
        let Some(mi) = self.mcus.iter().position(|x| x.board == board) else {
            return;
        };
        if self.mcus[mi].is_shutdown || self.kx.exit.is_some() {
            return;
        }
        self.mcus[mi].is_shutdown = true;
        let name = self.mcus[mi].name.clone();
        let id = msg.int("static_string_id");
        let why = self.mcus[mi]
            .dict
            .enum_name("static_string_id", id)
            .map(|s| s.to_string())
            .unwrap_or_else(|| msg.to_text());
        klog!("MCU '{name}' {}: {why}", msg.name());
        let prefix = if msg.name() == "is_shutdown" {
            format!("Previous MCU '{name}' shutdown: ")
        } else {
            format!("MCU '{name}' shutdown: ")
        };
        let help = error_help(&why);
        if !self.profile.creality {
            self.invoke_shutdown(&format!("{prefix}{why}{help}"));
            return;
        }
        let mut m = why.clone();
        let mut key = "";
        match why.as_str() {
            "Timer too close" => key = "key90",
            "Missed scheduling of next " => key = "key91",
            "ADC out of range" => {
                key = "key92";
                let r = |x: f64| (x * 100.).round() / 100.;
                let fmt = |x: f64| mkl_jinja::pyfmt::float_repr(r(x));
                if let Ok(h) = self.heater_index("extruder") {
                    let t = self.heaters[h].ctl.smoothed_temp;
                    if t < 0. {
                        m.push_str(&format!(" extruder_temp:{}", fmt(t)));
                        key = "key509";
                    } else if t > 500. {
                        m.push_str(&format!(" extruder_temp:{}", fmt(t)));
                        key = "key515";
                    }
                }
                if let Ok(h) = self.heater_index("heater_bed") {
                    let t = self.heaters[h].ctl.smoothed_temp;
                    if t < 0. {
                        m.push_str(&format!(" heater_bed_temp:{}", fmt(t)));
                        key = "key510";
                    } else if t > 500. {
                        m.push_str(&format!(" heater_bed_temp:{}", fmt(t)));
                        key = "key516";
                    }
                }
                for (sname, lo, hi) in [
                    ("temperature_sensor chamber_temp", "key511", "key517"),
                    ("temperature_sensor mcu_temp", "key512", "key518"),
                ] {
                    if let Some(s) = self.obj.sensors.iter().find(|s| s.name == sname) {
                        let label = if sname.ends_with("chamber_temp") {
                            "chamber_temp"
                        } else {
                            "mcu_temp"
                        };
                        if s.last_temp < 0. {
                            m.push_str(&format!(" {label}:{}", fmt(s.last_temp)));
                            key = lo;
                        } else if s.last_temp > 500. {
                            m.push_str(&format!(" {label}:{}", fmt(s.last_temp)));
                            key = hi;
                        }
                    }
                }
            }
            "Rescheduled timer in the past" => key = "key93",
            "Command request" => key = "key94",
            _ => {}
        }
        let text = format!(r#"{{"code": "{key}", "msg":"{prefix}{m}{help}", "values": []}}"#);
        if ["key510", "key516", "key511", "key517"].contains(&key) {
            // Creality: these only report, the printer goes on
            self.mcus[mi].is_shutdown = false;
            self.respond_info(&text, true);
            return;
        }
        self.invoke_shutdown(&text);
    }

    /// An error from the motion core (a lost board, a step compression error): shutdown.
    pub fn motion_error(&mut self, e: &str) {
        if self.kx.exit.is_some() {
            // the boards are being restarted or let go: a line closing is expected
            klog!("while exiting: {e}");
            return;
        }
        if self.profile.creality && e.starts_with("Lost communication with MCU '") {
            let name = e
                .trim_start_matches("Lost communication with MCU '")
                .split('\'')
                .next()
                .unwrap_or("");
            let key = match name {
                "nozzle_mcu" => "key561",
                "leveling_mcu" => "key562",
                "rpi" => "key563",
                _ => "key560",
            };
            let m = format!(r#"{{"code":"{key}","msg":"Lost communication with MCU '{name}'"}}"#);
            self.invoke_shutdown(&m);
            return;
        }
        self.invoke_shutdown(e);
    }

    /// Hands the motion core its steppers and enable pins.
    pub fn setup_motion(&mut self) {
        let mut enable_index = std::collections::HashMap::new();
        let fan_enables: Vec<usize> = self.obj.fans.iter().filter_map(|f| f.enable).collect();
        for (i, d) in self.douts.iter_mut().enumerate() {
            if !d.shared_enable && !fan_enables.contains(&i) {
                continue;
            }
            let idx = enable_index.len();
            enable_index.insert(i, idx);
            d.motion = idx;
            let _ = self.to_motion.send(MotionIn::Cmd(ToMotion::AddEnable(EnableSetup {
                board: self.mcus[d.mcu].board,
                oid: d.oid.unwrap_or(0),
                invert: d.invert,
                queue: d.queue,
            })));
        }
        for (i, s) in self.steppers.iter_mut().enumerate() {
            s.motion = i;
            let m = &self.mcus[s.mcu];
            let setup = StepperSetup {
                board: m.board,
                oid: s.oid,
                kin: s.kin,
                rd_pm: mm64_to_pos(s.rotation_distance),
                spr: s.steps_per_rotation,
                invert_dir: s.invert_dir,
                max_error_ticks: m.seconds_to_clock(m.max_stepper_error) as u32,
                enable: s.enable.and_then(|d| enable_index.get(&d).copied()),
            };
            let _ = self.to_motion.send(MotionIn::Cmd(ToMotion::AddStepper(setup)));
        }
        for (i, f) in self.obj.fans.iter_mut().enumerate() {
            f.motion = i;
            let p = &self.pwms[f.pwm];
            let m = &self.mcus[p.mcu];
            let more = f
                .more_pwms
                .iter()
                .map(|&q| {
                    (
                        self.mcus[self.pwms[q].mcu].board,
                        self.pwms[q].oid.unwrap_or(0),
                        self.pwms[q].queue,
                        self.pwms[q].last_clock,
                    )
                })
                .collect();
            let setup = FanSetup {
                board: m.board,
                oid: p.oid.unwrap_or(0),
                queue: p.queue,
                pwm_max: p.pwm_max,
                invert: p.invert,
                max_power: f.max_power as f32,
                off_below: f.off_below as f32,
                kick_start: mkl_time::secs(f.kick_start_time),
                last_clock: p.last_clock,
                more,
                enable: f.enable.and_then(|d| enable_index.get(&d).copied()),
            };
            let _ = self.to_motion.send(MotionIn::Cmd(ToMotion::AddFan(setup)));
        }
        // klippy:connect: the pressure advance and the input shapers as configured
        if let Some(e) = &self.ext {
            let (pa, st) = (e.pressure_advance, e.smooth_time);
            self.set_pressure_advance(pa, st);
        }
        if self.shapers.is_some() {
            // (a shaper the step generation cannot take was refused with the config)
            let _ = self.update_input_shaping();
        }
    }

    /// _set_pressure_advance()
    pub fn set_pressure_advance(&mut self, pa: f64, smooth_time: f64) {
        self.flush_step_generation();
        if let Some(e) = &mut self.ext {
            e.pressure_advance = pa;
            e.smooth_time = smooth_time;
        }
        self.motion(ToMotion::SetPressureAdvance {
            pa: pa as f32,
            smooth_time: smooth_time as f32,
        });
    }

    /// input_shaper._update_input_shaping(): the axes whose shaper the step generation could
    /// not take (they run unshaped), as Klippy names them (shaper_x).
    pub fn update_input_shaping(&mut self) -> Vec<String> {
        self.flush_step_generation();
        let Some(sh) = self.shapers.clone() else { return Vec::new() };
        let mut failed = Vec::new();
        for (axis, a) in sh.iter().enumerate() {
            let pulses = if a.freq == 0. {
                mkl_motion::itersolve::Pulses::default()
            } else {
                let (am, t) = self.shaper_defs(&a.kind, a.freq, a.damping_ratio).unwrap_or_default();
                mkl_motion::itersolve::Pulses::new(&am, &t).unwrap_or_else(|| {
                    failed.push(format!("shaper_{}", ["x", "y"][axis]));
                    Default::default()
                })
            };
            self.motion(ToMotion::SetShaper { axis, pulses });
        }
        failed
    }

    /// stepper._query_mcu_position() for every stepper (klippy:connect).
    pub fn query_stepper_positions(&mut self) -> PResult<()> {
        for i in 0..self.steppers.len() {
            self.query_mcu_position(i)?;
        }
        Ok(())
    }

    pub fn query_mcu_position(&mut self, i: usize) -> PResult<()> {
        let (mcu, oid, invert) = (self.steppers[i].mcu, self.steppers[i].oid, self.steppers[i].invert_dir);
        let data = self.mcus[mcu]
            .dict
            .encode_text(&format!("stepper_get_position oid={oid}"))
            .map_err(|e| e.to_string())?;
        let m = self.query(mcu, data, "stepper_position", Some(oid as i64), Queue::Default, 0, 0)?;
        let receive_time = self.last_receive_time(&m);
        let mut last_pos = m.int("pos");
        if invert {
            last_pos = -last_pos;
        }
        let pt = self.est_print_time(receive_time);
        let clock = self.print_time_to_clock(mcu, pt);
        self.motion(ToMotion::StepperLastPosition {
            stepper: self.steppers[i].motion,
            clock,
            pos: last_pos,
        });
        // stepper:sync_mcu_position
        self.tmc_sync_mcu_pos(i)
    }

    fn last_receive_time(&self, _m: &Msg) -> u64 {
        self.last_query_receive
    }

    // ------------------------------------------------------------------
    // temperatures

    fn handle_analog(&mut self, board: BoardId, msg: &Msg) {
        let oid = msg.int("oid") as u8;
        let Some(ai) = self
            .adcs
            .iter()
            .position(|a| a.oid == Some(oid) && self.mcus[a.mcu].board == board)
        else {
            return;
        };
        // (Klipper v0.14: "values", 16-bit readings, the last one at next_clock less a report interval)
        let raw = if msg.fmt.params.iter().any(|p| p.name == "values") {
            let b = msg.bytes("values");
            if b.len() < 2 {
                return;
            }
            u16::from_le_bytes([b[b.len() - 2], b[b.len() - 1]]) as f64
        } else {
            msg.int("value") as f64
        };
        let v = raw * self.adcs[ai].inv_max_adc;
        self.adcs[ai].last_value = v;
        // the reading's time: next_clock less the report interval (MCU_adc._handle_analog_in_state),
        // then adc_temperature's sampling time
        let mcu = self.adcs[ai].mcu;
        let next_clock = self.clock32_to_clock64(mcu, msg.int("next_clock") as u32);
        let read_clock = next_clock.saturating_sub(self.adcs[ai].report_clock as u64);
        let read_time = self.clock_to_print_time(mcu, read_clock)
            + mkl_time::secs(self.adcs[ai].sample_time * self.adcs[ai].sample_count as f64);
        match self.adcs[ai].owner {
            AdcOwner::Heater(h) => {
                let mut temp = self.heaters[h].sensor.calc_temp(v);
                if self.heaters[h].temp_offset_flag {
                    temp = creality_temp_offset(temp);
                }
                self.temperature_callback(h, read_time, temp);
            }
            AdcOwner::None => {}
            o => self.adc_temperature(o, read_time, v),
        }
    }

    /// heaters._get_temp(): "B:25.0 /0.0 T0:25.0 /0.0" (sorted by G-code id).
    pub fn temperatures(&self) -> String {
        if !self.kx.is_printer_ready {
            return "T:0".into();
        }
        let mut out: Vec<(String, String)> = Vec::new();
        for (i, h) in self.heaters.iter().enumerate() {
            let id = match h.name.as_str() {
                "extruder" => "T0".to_string(),
                "heater_bed" => "B".to_string(),
                _ => continue,
            };
            let (cur, target) = self.heater_get_temp(i);
            out.push((id.clone(), format!("{id}:{cur:.1} /{target:.1}")));
        }
        out.sort();
        if out.is_empty() {
            return "T:0".into();
        }
        out.into_iter().map(|(_, s)| s).collect::<Vec<_>>().join(" ")
    }
}

/// mcu.py's Common_MCU_errors: the hint after a board's shutdown reason.
pub fn error_help(msg: &str) -> &'static str {
    const H: [(&[&str], &str); 5] = [
        (&["Timer too close"], "\nThis often indicates the host computer is overloaded. Check\nfor other processes consuming excessive CPU time, high swap\nusage, disk errors, overheating, unstable voltage, or\nsimilar system problems on the host computer."),
        (&["Missed scheduling of next "], "\nThis is generally indicative of an intermittent\ncommunication failure between micro-controller and host."),
        (&["ADC out of range"], "\nThis generally occurs when a heater temperature exceeds\nits configured min_temp or max_temp."),
        (&["Rescheduled timer in the past", "Stepper too far in past"], "\nThis generally occurs when the micro-controller has been\nrequested to step at a rate higher than it is capable of\nobtaining."),
        (&["Command request"], "\nThis generally occurs in response to an M112 G-Code command\nor in response to an internal error in the host software."),
    ];
    for (prefixes, help) in H {
        if prefixes.iter().any(|p| msg.starts_with(p)) {
            return help;
        }
    }
    ""
}

/// Creality's adc_temperature.py with temp_offset_flag (the KE's heater_bed): readings between
/// 40 and 118.4 C stretched piecewise (52 reads as 50, 84.4 as 80). Stock leaves a reading of
/// exactly 40.0 undefined (an internal error); it is kept as read here.
fn creality_temp_offset(t: f64) -> f64 {
    let vpt = [40., 52., 84.4, 118.4];
    if t > vpt[0] && t < vpt[1] {
        (t - vpt[0]) * (10. / (vpt[1] - vpt[0])) + vpt[0]
    } else if t >= vpt[1] && t < vpt[2] {
        (t - vpt[1]) * (30. / (vpt[2] - vpt[1])) + 50.
    } else if t >= vpt[2] {
        (t - vpt[2]) * (30. / (vpt[3] - vpt[2])) + 80.
    } else {
        t
    }
}

#[cfg(test)]
mod tests {
    use super::crc32;

    #[test]
    fn crc32_is_zlibs() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    }
}
