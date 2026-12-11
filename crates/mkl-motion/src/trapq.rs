// Trapezoid motion queue: each move split into its acceleration, cruise and
// deceleration parts, each a segment with constant acceleration.
//
// Follows Klipper's klippy/chelper/trapq.c (Copyright (C) 2018-2021 Kevin
// O'Connor <kevin@koconnor.net>), GPLv3. Time is host ticks; positions at a
// segment's start are integers (pm, 1e-9 mm); everything within a segment is
// float32 relative to its start.

use alloc::collections::VecDeque;

/// Positions in picometres of travel (1e-9 mm), as i64.
pub type Pos = i64;
pub const PM_PER_MM: f32 = 1.0e9;

pub fn mm_to_pos(mm: f32) -> Pos {
    libm::roundf(mm * 1000.0) as i64 * 1_000_000
}

/// mm as an exact fixed-point position (for configuration and G-code values parsed as f64 text).
pub fn mm64_to_pos(mm: f64) -> Pos {
    let v = mm * 1e9;
    if v >= 0.0 {
        (v + 0.5) as i64
    } else {
        (v - 0.5) as i64
    }
}

pub fn pos_to_mm(p: Pos) -> f32 {
    (p as f64 / 1e9) as f32
}

/// One part of a move with constant acceleration.
#[derive(Debug, Clone, Copy)]
pub struct Segment {
    /// Print time of its start, host ticks.
    pub print_time: u64,
    /// Its length, host ticks.
    pub move_t: u64,
    /// Its length in seconds (float32, relative).
    pub move_t_s: f32,
    pub start_v: f32,
    pub half_accel: f32,
    pub start_pos: [Pos; 3],
    pub axes_r: [f32; 3],
    /// Where it starts less where the segment before it ended, mm: nothing but where a position
    /// was set anew (input shaping looks across segments by differences, and needs no
    /// conversion from integers for that)
    pub jump: [f32; 3],
}

impl Segment {
    pub fn end_time(&self) -> u64 {
        self.print_time + self.move_t
    }

    /// Distance along the move after `t` seconds.
    pub fn distance(&self, t: f32) -> f32 {
        (self.start_v + self.half_accel * t) * t
    }

    /// Where it ends, as trapq.append() places the next part.
    pub fn end_pos(&self) -> [Pos; 3] {
        let d = self.distance(self.move_t_s);
        core::array::from_fn(|a| self.start_pos[a] + (self.axes_r[a] * d * PM_PER_MM) as i64)
    }

    /// Seconds into the segment at which `d` mm along it is reached.
    pub fn time_at_distance(&self, d: f32) -> f32 {
        if d <= 0.0 {
            return 0.0;
        }
        // d = v0 t + ha t^2 -> t = 2d / (v0 + sqrt(v0^2 + 4 ha d)), stable for ha -> 0
        let disc = self.start_v * self.start_v + 4.0 * self.half_accel * d;
        if disc <= 0.0 {
            // past the point where a deceleration stops: the stopping time
            return if self.half_accel < 0.0 {
                -self.start_v / (2.0 * self.half_accel)
            } else {
                self.move_t_s
            };
        }
        let den = self.start_v + libm::sqrtf(disc);
        if den <= 0.0 {
            return self.move_t_s;
        }
        2.0 * d / den
    }

    /// The axis position (pm) at `t` seconds in.
    pub fn position(&self, axis: usize, t: f32) -> Pos {
        self.start_pos[axis] + (self.axes_r[axis] * self.distance(t) * PM_PER_MM) as i64
    }
}

/// A move as the planner hands it on: start time, the three parts' lengths
/// and the geometry.
#[derive(Debug, Clone, Copy)]
pub struct TrapMove {
    pub print_time: u64,
    pub accel_t: f32,
    pub cruise_t: f32,
    pub decel_t: f32,
    pub start_pos: [Pos; 3],
    pub axes_r: [f32; 3],
    pub start_v: f32,
    pub cruise_v: f32,
    pub accel: f32,
}

/// Seconds (float32, a move's part) to host ticks, to the nearest microsecond's thousandth.
pub fn part_ticks(s: f32) -> u64 {
    if s <= 0.0 {
        return 0;
    }
    // split so that a few seconds keep nanosecond resolution in float32
    let whole_ms = libm::floorf(s * 1000.0);
    let rest = s - whole_ms / 1000.0;
    whole_ms as u64 * 1_000_000 + libm::roundf(rest * 1.0e9).max(0.0) as u64
}

impl TrapMove {
    pub fn total_ticks(&self) -> u64 {
        part_ticks(self.accel_t) + part_ticks(self.cruise_t) + part_ticks(self.decel_t)
    }
}

#[derive(Debug, Default)]
pub struct TrapQ {
    pub segments: VecDeque<Segment>,
    /// Finished segments kept for looking back (stepper positions in the past).
    pub history: VecDeque<Segment>,
}

/// The longest piece a move's part is kept in (host ticks): 0.5 s.
const MAX_SEGMENT: u64 = 500_000_000;

/// The longest null segment put in front of the first move (MAX_NULL_MOVE): positions
/// before a move are looked up within it (input shaping, pressure advance).
const MAX_NULL_MOVE: u64 = 1_000_000_000;

impl TrapQ {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a segment, with a null segment (standing still) in front of it where
    /// time has passed since the last one (trapq_add_move()).
    fn add(&mut self, mut seg: Segment) {
        let prev_end = self.segments.back().map(|s| s.end_time());
        let end_pos = self.segments.back().map(|s| s.end_pos());
        let gap_from = match prev_end {
            Some(e) if e < seg.print_time => Some(e),
            Some(_) => None,
            // (the queue is empty: a null segment of at most a second)
            None if seg.print_time > MAX_NULL_MOVE => Some(seg.print_time - MAX_NULL_MOVE),
            None if seg.print_time > 0 => Some(0),
            None => None,
        };
        let jump = |at: &[Pos; 3]| -> [f32; 3] {
            match end_pos {
                Some(e) => core::array::from_fn(|a| (at[a] - e[a]) as f32 * (1.0 / PM_PER_MM)),
                None => [0.0; 3],
            }
        };
        if let Some(from) = gap_from {
            let move_t = seg.print_time - from;
            self.segments.push_back(Segment {
                print_time: from,
                move_t,
                move_t_s: move_t as f32 * 1.0e-9,
                start_v: 0.0,
                half_accel: 0.0,
                start_pos: seg.start_pos,
                axes_r: [0.0; 3],
                jump: jump(&seg.start_pos),
            });
            seg.jump = [0.0; 3];
        } else {
            seg.jump = jump(&seg.start_pos);
        }
        self.segments.push_back(seg);
    }

    /// Splits a move into its parts (trapq_append()). Returns its end time.
    pub fn append(&mut self, m: &TrapMove) -> u64 {
        let mut t = m.print_time;
        let mut pos = m.start_pos;
        let parts = [
            (m.accel_t, m.start_v, 0.5 * m.accel),
            (m.cruise_t, m.cruise_v, 0.0),
            (m.decel_t, m.cruise_v, -0.5 * m.accel),
        ];
        for (dur_s, v0, ha) in parts {
            if dur_s <= 0.0 {
                continue;
            }
            let ticks = part_ticks(dur_s);
            // a long part in pieces of at most MAX_SEGMENT: the same motion, each piece starting where
            // and as fast as the last ended, so that a time within one stays exact to tens of ns in
            // float32 (a part's own clock runs from its start)
            let pieces = ticks.div_ceil(MAX_SEGMENT).max(1);
            let mut done = 0u64;
            let mut v = v0;
            for k in 1..=pieces {
                let upto = ticks * k / pieces;
                let piece = upto - done;
                let piece_s = if pieces == 1 { dur_s } else { piece as f32 * 1.0e-9 };
                let seg = Segment {
                    print_time: t,
                    move_t: piece,
                    move_t_s: piece_s,
                    start_v: v,
                    half_accel: ha,
                    start_pos: pos,
                    axes_r: m.axes_r,
                    jump: [0.0; 3],
                };
                let d = seg.distance(piece_s);
                for (p, r) in pos.iter_mut().zip(m.axes_r) {
                    *p += (r * d * PM_PER_MM) as i64;
                }
                v += 2.0 * ha * piece_s;
                t += piece;
                done = upto;
                self.add(seg);
            }
        }
        t
    }

    /// Moves segments that ended before `free_time` to the history (those that moved;
    /// null segments are dropped), and drops history older than `clear_history_time`
    /// (trapq_finalize_moves()).
    pub fn finalize(&mut self, free_time: u64, clear_history_time: u64) {
        while let Some(s) = self.segments.front() {
            if s.end_time() > free_time {
                break;
            }
            let s = self.segments.pop_front().unwrap();
            if s.start_v != 0.0 || s.half_accel != 0.0 {
                self.history.push_back(s);
            }
        }
        // (the latest stays)
        while self.history.len() > 1 && self.history.front().is_some_and(|s| s.end_time() <= clear_history_time) {
            self.history.pop_front();
        }
    }

    /// Drops all pending segments (after a homing move stopped early).
    pub fn clear_pending(&mut self) {
        while let Some(s) = self.segments.pop_front() {
            if s.start_v != 0.0 || s.half_accel != 0.0 {
                self.history.push_back(s);
            }
        }
    }

    pub fn end_time(&self) -> u64 {
        self.segments.back().map(|s| s.end_time()).unwrap_or(0)
    }

    /// The segment that holds `time` seconds after segment `i`'s start (negative: before it),
    /// and the time into it; before the first or after the last, those, clamped to their ends
    /// (the trapq's sentinels: standing at the first's start, the last's end).
    pub fn locate(&self, mut i: usize, mut time: f32) -> (usize, f32) {
        while time < 0.0 {
            if i == 0 {
                return (0, 0.0);
            }
            i -= 1;
            time += self.segments[i].move_t_s;
        }
        loop {
            let s = &self.segments[i];
            if time <= s.move_t_s {
                return (i, time);
            }
            if i + 1 >= self.segments.len() {
                return (i, s.move_t_s);
            }
            time -= s.move_t_s;
            i += 1;
        }
    }
}
