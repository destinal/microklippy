// What the planning core and the motion core say to each other. Motion
// never waits for planning: it only reads its input queue and answers.

use mkl_motion::trapq::Pos;
use mkl_proto::{Dictionary, Msg};
use std::sync::Arc;

pub type BoardId = usize;

/// Which of a board's command queues a command goes on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Queue {
    /// The default queue (configuration, queries).
    Default,
    /// A queue of its own, allocated with AllocQueue (an object's commands).
    Own(usize),
}

/// A planned move handed to motion, without its start time (motion places it).
#[derive(Debug, Clone, Copy)]
pub struct PlannedMove {
    pub accel_t: f32,
    pub cruise_t: f32,
    pub decel_t: f32,
    pub start_pos: [Pos; 3],
    pub axes_r: [f32; 3],
    pub start_v: f32,
    pub cruise_v: f32,
    pub accel: f32,
    pub kinematic: bool,
}

#[derive(Debug, Clone)]
pub struct StepperSetup {
    pub board: BoardId,
    pub oid: u8,
    pub axis: usize,
    pub rd_pm: i64,
    pub spr: i64,
    pub invert_dir: bool,
    pub max_error_ticks: u32,
    /// Index into the enable pins (EnableSetup) sent before.
    pub enable: Option<usize>,
}

#[derive(Debug, Clone)]
pub struct EnableSetup {
    pub board: BoardId,
    pub oid: u8,
    pub invert: bool,
    pub queue: Queue,
}

#[derive(Debug, Clone)]
pub struct TrsyncSetup {
    pub board: BoardId,
    pub oid: u8,
    pub queue: Queue,
    pub clock: u64,
    pub expire_clock: u64,
    pub expire_ticks: u64,
    pub min_extend_ticks: u64,
}

/// Planning to motion.
pub enum ToMotion {
    /// A board's dictionary is known: its line speed and receive window apply.
    SetDictionary {
        board: BoardId,
        dict: Arc<Dictionary>,
    },
    /// get_uptime and the first get_clock queries; ClockSynced when done.
    StartClockSync {
        board: BoardId,
    },
    AllocQueue {
        board: BoardId,
        id: usize,
    },
    Send {
        board: BoardId,
        data: Vec<u8>,
        min_clock: u64,
        req_clock: u64,
        queue: Queue,
        notify: u64,
    },
    AddEnable(EnableSetup),
    AddStepper(StepperSetup),
    /// The board's move queue size less the slots other objects reserve.
    SetMoveCount {
        board: BoardId,
        moves: usize,
    },
    /// stepcompress_set_last_position() after stepper_get_position.
    StepperLastPosition {
        stepper: usize,
        clock: u64,
        pos: i64,
    },
    /// note_homing_end(): steps flushed, step clock reset, reset_step_clock queued.
    StepperHomingEnd {
        stepper: usize,
        reset_cmd: Vec<u8>,
    },
    /// toolhead.set_position(): every stepper's commanded position, keeping its board position.
    SetPosition {
        pos: [Pos; 3],
    },
    /// _process_moves(): place moves on the timeline; `calc_print_time` when the
    /// toolhead was idle; `drip`: a homing move given out in small pieces.
    ProcessMoves {
        moves: Vec<PlannedMove>,
        calc_print_time: bool,
        drip: bool,
    },
    /// get_last_move_time()'s _calc_print_time() part.
    CalcPrintTime,
    /// dwell(): advance the print time.
    Dwell {
        delay: u64,
    },
    /// flush_step_generation()
    FlushStepGeneration,
    /// The background flush on or off (off during a drip move).
    BackgroundFlush(bool),
    /// Homing: the trigger synchronisation of every board taking part.
    TrsyncStart {
        trsyncs: Vec<TrsyncSetup>,
        reason_host: u8,
    },
    SetHomeEndTime {
        clock: u64,
    },
    TrsyncStop,
    MotorOff,
    /// Answered with Reply carrying the motion state, once everything before it is done.
    Sync {
        token: u64,
        stepper_query: Option<(usize, u64)>,
    },
    Quit,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MotionState {
    pub print_time: u64,
    /// For the stepper asked about: commanded position (pm), board position
    /// (steps) and its board position at the asked clock.
    pub commanded_pos: i64,
    pub mcu_pos: i64,
    pub past_mcu_pos: i64,
}

/// Motion to planning. (The send and receive times go with every answer, as
/// Klipper's #sent_time and #receive_time do; not every user reads them.)
#[allow(dead_code)]
pub enum FromMotion {
    Msg {
        board: BoardId,
        msg: Msg,
        sent_time: u64,
        receive_time: u64,
    },
    Ack {
        board: BoardId,
        notify: u64,
        sent_time: u64,
        receive_time: u64,
    },
    ClockSynced {
        board: BoardId,
    },
    /// The homing trigger fired (trsync_state can_trigger=0) or the board
    /// reported a communication timeout.
    Triggered {
        reason: u8,
    },
    /// A drip move ended: reached its end, or was stopped by a trigger.
    DripDone {
        triggered: bool,
    },
    Reply {
        token: u64,
        state: MotionState,
    },
    Error(String),
    /// Something to tell the user that does not stop the printer.
    Warning(String),
}

/// What the motion core shares for reading without a round trip.
#[derive(Debug, Clone, Copy, Default)]
pub struct Shared {
    /// The main board's clock estimate is valid.
    pub synced: bool,
    pub est: Option<mkl_time::ClockEstimate>,
    pub mcu_freq: u64,
    pub print_time: u64,
    pub last_flush_time: u64,
}
