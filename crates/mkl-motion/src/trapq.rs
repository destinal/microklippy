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
}

impl Segment {
    pub fn end_time(&self) -> u64 {
        self.print_time + self.move_t
    }

    /// Distance along the move after `t` seconds.
    pub fn distance(&self, t: f32) -> f32 {
        (self.start_v + self.half_accel * t) * t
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

impl TrapQ {
    pub fn new() -> Self {
        Self::default()
    }

    /// Splits a move into its parts (trapq_append()). Returns its end time.
    pub fn append(&mut self, m: &TrapMove) -> u64 {
        let mut t = m.print_time;
        let mut pos = m.start_pos;
        let add = |q: &mut TrapQ, dur_s: f32, v0: f32, ha: f32, pos: &mut [Pos; 3], t: &mut u64| {
            if dur_s <= 0.0 {
                return;
            }
            let ticks = part_ticks(dur_s);
            let seg = Segment {
                print_time: *t,
                move_t: ticks,
                move_t_s: dur_s,
                start_v: v0,
                half_accel: ha,
                start_pos: *pos,
                axes_r: m.axes_r,
            };
            let d = seg.distance(dur_s);
            for (p, r) in pos.iter_mut().zip(m.axes_r) {
                *p += (r * d * PM_PER_MM) as i64;
            }
            *t += ticks;
            q.segments.push_back(seg);
        };
        add(self, m.accel_t, m.start_v, 0.5 * m.accel, &mut pos, &mut t);
        add(self, m.cruise_t, m.cruise_v, 0.0, &mut pos, &mut t);
        add(self, m.decel_t, m.cruise_v, -0.5 * m.accel, &mut pos, &mut t);
        t
    }

    /// Moves segments that ended before `free_time` to the history, and drops
    /// history older than `clear_history_time` (trapq_finalize_moves()).
    pub fn finalize(&mut self, free_time: u64, clear_history_time: u64) {
        while let Some(s) = self.segments.front() {
            if s.end_time() > free_time {
                break;
            }
            let s = self.segments.pop_front().unwrap();
            self.history.push_back(s);
        }
        while let Some(s) = self.history.front() {
            if s.end_time() > clear_history_time {
                break;
            }
            self.history.pop_front();
        }
    }

    /// Drops all pending segments (after a homing move stopped early).
    pub fn clear_pending(&mut self) {
        while let Some(s) = self.segments.pop_front() {
            self.history.push_back(s);
        }
    }

    pub fn end_time(&self) -> u64 {
        self.segments.back().map(|s| s.end_time()).unwrap_or(0)
    }
}
