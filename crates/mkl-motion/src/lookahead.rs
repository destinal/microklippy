// Moves and the look-ahead that picks their junction speeds.
//
// A port of Move and LookAheadQueue from Klipper's klippy/toolhead.py
// (Copyright (C) 2016-2025 Kevin O'Connor <kevin@koconnor.net>), GPLv3, in
// float32 relative to each move: Klipper v0.14's (`LookAhead::v014`, the
// mainline profile) and Klipper v0.11's, which the Creality profiles keep.
// The two plan the same squared-speed limits (v0.11's max_smoothed_v2 and
// smooth_delta_v2 are v0.14's max_mcr_start_v2 and mcr_delta_v2); v0.14
// changed the junction near a straight line or a reversal, added a limit on
// the next junction, flushes after 0.150 s of moves instead of 0.250 s and
// assigns the cruise speeds in a forward pass.

use crate::trapq::{Pos, PM_PER_MM};
use alloc::vec::Vec;
use libm::sqrtf;

/// Klipper v0.11's LOOKAHEAD_FLUSH_TIME.
pub const LOOKAHEAD_FLUSH_TIME: f32 = 0.250;
/// Klipper v0.14's.
pub const LOOKAHEAD_FLUSH_TIME_V014: f32 = 0.150;

/// The toolhead's limits a move is planned with.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    pub max_velocity: f32,
    pub max_accel: f32,
    pub junction_deviation: f32,
    pub max_accel_to_decel: f32,
}

impl Limits {
    /// toolhead._calc_junction_deviation()
    pub fn new(max_velocity: f32, max_accel: f32, square_corner_velocity: f32, min_cruise_ratio: f32) -> Self {
        let scv2 = square_corner_velocity * square_corner_velocity;
        Limits {
            max_velocity,
            max_accel,
            junction_deviation: scv2 * (core::f32::consts::SQRT_2 - 1.0) / max_accel,
            max_accel_to_decel: max_accel * (1.0 - min_cruise_ratio),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Move {
    pub start_pos: [Pos; 4],
    pub end_pos: [Pos; 4],
    pub accel: f32,
    pub junction_deviation: f32,
    pub is_kinematic_move: bool,
    pub axes_d: [f32; 4],
    pub move_d: f32,
    pub axes_r: [f32; 4],
    pub min_move_t: f32,
    pub max_start_v2: f32,
    pub max_cruise_v2: f32,
    pub delta_v2: f32,
    /// v0.14's max_mcr_start_v2 (v0.11: max_smoothed_v2)
    pub max_smoothed_v2: f32,
    /// v0.14's mcr_delta_v2 (v0.11: smooth_delta_v2)
    pub smooth_delta_v2: f32,
    /// v0.14: limit_next_junction_speed()'s limit
    pub next_junction_v2: f32,
    // set by set_junction()
    pub start_v: f32,
    pub cruise_v: f32,
    pub end_v: f32,
    pub accel_t: f32,
    pub cruise_t: f32,
    pub decel_t: f32,
    /// A caller's tag carried through (a homing move's id, ...).
    pub tag: u32,
}

impl Move {
    pub fn new(lim: &Limits, start_pos: [Pos; 4], end_pos: [Pos; 4], speed: f32) -> Self {
        let mut axes_d = [0f32; 4];
        for i in 0..4 {
            axes_d[i] = (end_pos[i] - start_pos[i]) as f32 / PM_PER_MM;
        }
        let mut velocity = speed.min(lim.max_velocity);
        let mut accel = lim.max_accel;
        let mut is_kin = true;
        let mut end_pos = end_pos;
        let mut move_d = sqrtf(axes_d[0] * axes_d[0] + axes_d[1] * axes_d[1] + axes_d[2] * axes_d[2]);
        let inv_move_d;
        if move_d < 0.000000001 {
            // extrude only
            end_pos[0] = start_pos[0];
            end_pos[1] = start_pos[1];
            end_pos[2] = start_pos[2];
            axes_d[0] = 0.0;
            axes_d[1] = 0.0;
            axes_d[2] = 0.0;
            move_d = axes_d[3].abs();
            inv_move_d = if move_d != 0.0 { 1.0 / move_d } else { 0.0 };
            accel = 99999999.9;
            velocity = speed;
            is_kin = false;
        } else {
            inv_move_d = 1.0 / move_d;
        }
        let axes_r = [
            axes_d[0] * inv_move_d,
            axes_d[1] * inv_move_d,
            axes_d[2] * inv_move_d,
            axes_d[3] * inv_move_d,
        ];
        Move {
            start_pos,
            end_pos,
            accel,
            junction_deviation: lim.junction_deviation,
            is_kinematic_move: is_kin,
            axes_d,
            move_d,
            axes_r,
            min_move_t: move_d / velocity,
            max_start_v2: 0.0,
            max_cruise_v2: velocity * velocity,
            delta_v2: 2.0 * move_d * accel,
            max_smoothed_v2: 0.0,
            smooth_delta_v2: 2.0 * move_d * lim.max_accel_to_decel,
            next_junction_v2: 999999999.9,
            start_v: 0.0,
            cruise_v: 0.0,
            end_v: 0.0,
            accel_t: 0.0,
            cruise_t: 0.0,
            decel_t: 0.0,
            tag: 0,
        }
    }

    pub fn limit_speed(&mut self, speed: f32, accel: f32) {
        let speed2 = speed * speed;
        if speed2 < self.max_cruise_v2 {
            self.max_cruise_v2 = speed2;
            self.min_move_t = self.move_d / speed;
        }
        self.accel = self.accel.min(accel);
        self.delta_v2 = 2.0 * self.move_d * self.accel;
        self.smooth_delta_v2 = self.smooth_delta_v2.min(self.delta_v2);
    }

    /// limit_next_junction_speed() (v0.14)
    pub fn limit_next_junction_speed(&mut self, speed: f32) {
        self.next_junction_v2 = self.next_junction_v2.min(speed * speed);
    }

    /// v0.14's calc_junction(); the extruder's limit is `extruder_v2` (no extruder: f32::MAX).
    pub fn calc_junction_v014(&mut self, prev: &Move, extruder_v2: f32) {
        if !self.is_kinematic_move || !prev.is_kinematic_move {
            return;
        }
        let mut max_start_v2 = self
            .max_cruise_v2
            .min(prev.max_cruise_v2)
            .min(prev.next_junction_v2)
            .min(prev.max_start_v2 + prev.delta_v2)
            .min(extruder_v2);
        // Find max velocity using "approximated centripetal velocity". The angle in double
        // precision from the moves' lengths, as Klipper has it: in single precision a reversal
        // (cos = 1) can come out a few 1e-8 short of it, and a junction speed of some
        // 0.04 mm/s where Klipper stops.
        let (a, p) = (&self.axes_d, &prev.axes_d);
        let dot = a[0] as f64 * p[0] as f64 + a[1] as f64 * p[1] as f64 + a[2] as f64 * p[2] as f64;
        let len = |d: &[f32; 4]| libm::sqrt(d[0] as f64 * d[0] as f64 + d[1] as f64 * d[1] as f64 + d[2] as f64 * d[2] as f64);
        let cos_theta = -dot / (len(a) * len(p));
        let sin_theta_d2 = libm::sqrt((0.5 * (1.0 - cos_theta)).max(0.0));
        let cos_theta_d2 = libm::sqrt((0.5 * (1.0 + cos_theta)).max(0.0));
        let one_minus_sin_theta_d2 = 1.0 - sin_theta_d2;
        if one_minus_sin_theta_d2 > 0.0 && cos_theta_d2 > 0.0 {
            let r_jd = sin_theta_d2 / one_minus_sin_theta_d2;
            let move_jd_v2 = (r_jd * self.junction_deviation as f64 * self.accel as f64) as f32;
            let pmove_jd_v2 = (r_jd * prev.junction_deviation as f64 * prev.accel as f64) as f32;
            // Approximated circle must contact moves no further than mid-move
            let quarter_tan_theta_d2 = 0.25 * sin_theta_d2 / cos_theta_d2;
            let move_centripetal_v2 = (self.delta_v2 as f64 * quarter_tan_theta_d2) as f32;
            let pmove_centripetal_v2 = (prev.delta_v2 as f64 * quarter_tan_theta_d2) as f32;
            max_start_v2 = max_start_v2
                .min(move_jd_v2)
                .min(pmove_jd_v2)
                .min(move_centripetal_v2)
                .min(pmove_centripetal_v2);
        }
        // Apply limits
        self.max_start_v2 = max_start_v2;
        self.max_smoothed_v2 = max_start_v2.min(prev.max_smoothed_v2 + prev.smooth_delta_v2);
    }

    /// Klipper v0.11's calc_junction(); the extruder's limit is `extruder_v2` (no extruder:
    /// f32::MAX).
    pub fn calc_junction(&mut self, prev: &Move, extruder_v2: f32) {
        if !self.is_kinematic_move || !prev.is_kinematic_move {
            return;
        }
        let a = &self.axes_r;
        let p = &prev.axes_r;
        let mut cos_theta = -(a[0] * p[0] + a[1] * p[1] + a[2] * p[2]);
        if cos_theta > 0.999999 {
            return;
        }
        cos_theta = cos_theta.max(-0.999999);
        let sin_theta_d2 = sqrtf(0.5 * (1.0 - cos_theta));
        let r_jd = sin_theta_d2 / (1.0 - sin_theta_d2);
        let tan_theta_d2 = sin_theta_d2 / sqrtf(0.5 * (1.0 + cos_theta));
        let move_centripetal_v2 = 0.5 * self.move_d * tan_theta_d2 * self.accel;
        let prev_centripetal_v2 = 0.5 * prev.move_d * tan_theta_d2 * prev.accel;
        self.max_start_v2 = (r_jd * self.junction_deviation * self.accel)
            .min(r_jd * prev.junction_deviation * prev.accel)
            .min(move_centripetal_v2)
            .min(prev_centripetal_v2)
            .min(extruder_v2)
            .min(self.max_cruise_v2)
            .min(prev.max_cruise_v2)
            .min(prev.max_start_v2 + prev.delta_v2);
        self.max_smoothed_v2 = self.max_start_v2.min(prev.max_smoothed_v2 + prev.smooth_delta_v2);
    }

    pub fn set_junction(&mut self, start_v2: f32, cruise_v2: f32, end_v2: f32) {
        let half_inv_accel = 0.5 / self.accel;
        let accel_d = (cruise_v2 - start_v2) * half_inv_accel;
        let decel_d = (cruise_v2 - end_v2) * half_inv_accel;
        let cruise_d = self.move_d - accel_d - decel_d;
        self.start_v = sqrtf(start_v2);
        self.cruise_v = sqrtf(cruise_v2);
        self.end_v = sqrtf(end_v2);
        self.accel_t = accel_d / ((self.start_v + self.cruise_v) * 0.5);
        self.cruise_t = cruise_d / self.cruise_v;
        self.decel_t = decel_d / ((self.end_v + self.cruise_v) * 0.5);
    }

    pub fn total_t(&self) -> f32 {
        self.accel_t + self.cruise_t + self.decel_t
    }
}

#[derive(Debug, Default)]
pub struct LookAhead {
    pub queue: Vec<Move>,
    pub junction_flush: f32,
    /// Klipper v0.14's look-ahead (else v0.11's)
    pub v014: bool,
}

impl LookAhead {
    pub fn new() -> Self {
        LookAhead {
            queue: Vec::new(),
            junction_flush: LOOKAHEAD_FLUSH_TIME,
            v014: false,
        }
    }

    /// Klipper v0.14's look-ahead (`true`) or v0.11's.
    pub fn set_v014(&mut self, v014: bool) {
        self.v014 = v014;
        self.junction_flush = self.flush_time();
    }

    fn flush_time(&self) -> f32 {
        if self.v014 {
            LOOKAHEAD_FLUSH_TIME_V014
        } else {
            LOOKAHEAD_FLUSH_TIME
        }
    }

    pub fn reset(&mut self) {
        self.queue.clear();
        self.junction_flush = self.flush_time();
    }

    /// toolhead.limit_next_junction_speed() (v0.14): on the last queued move.
    pub fn limit_next_junction_speed(&mut self, speed: f32) {
        if let Some(m) = self.queue.last_mut() {
            m.limit_next_junction_speed(speed);
        }
    }

    pub fn set_flush_time(&mut self, t: f32) {
        self.junction_flush = t;
    }

    /// Plans the queued moves' speeds and returns those that are final
    /// (LookAheadQueue.flush()); with `lazy`, only as far as they cannot change.
    pub fn flush(&mut self, lazy: bool) -> Vec<Move> {
        if self.v014 {
            return self.flush_v014(lazy);
        }
        self.junction_flush = LOOKAHEAD_FLUSH_TIME;
        let mut update_flush_count = lazy;
        let mut flush_count = self.queue.len();
        let mut delayed: Vec<(usize, f32, f32)> = Vec::new();
        let (mut next_end_v2, mut next_smoothed_v2, mut peak_cruise_v2) = (0f32, 0f32, 0f32);
        for i in (0..flush_count).rev() {
            let (delta_v2, smooth_delta_v2, max_start_v2, max_smoothed_v2, max_cruise_v2) = {
                let m = &self.queue[i];
                (
                    m.delta_v2,
                    m.smooth_delta_v2,
                    m.max_start_v2,
                    m.max_smoothed_v2,
                    m.max_cruise_v2,
                )
            };
            let reachable_start_v2 = next_end_v2 + delta_v2;
            let start_v2 = max_start_v2.min(reachable_start_v2);
            let reachable_smoothed_v2 = next_smoothed_v2 + smooth_delta_v2;
            let smoothed_v2 = max_smoothed_v2.min(reachable_smoothed_v2);
            if smoothed_v2 < reachable_smoothed_v2 {
                if smoothed_v2 + smooth_delta_v2 > next_smoothed_v2 || !delayed.is_empty() {
                    if update_flush_count && peak_cruise_v2 != 0.0 {
                        flush_count = i;
                        update_flush_count = false;
                    }
                    peak_cruise_v2 = max_cruise_v2.min((smoothed_v2 + reachable_smoothed_v2) * 0.5);
                    if !delayed.is_empty() {
                        if !update_flush_count && i < flush_count {
                            let mut mc_v2 = peak_cruise_v2;
                            for &(mi, ms_v2, me_v2) in delayed.iter().rev() {
                                mc_v2 = mc_v2.min(ms_v2);
                                self.queue[mi].set_junction(ms_v2.min(mc_v2), mc_v2, me_v2.min(mc_v2));
                            }
                        }
                        delayed.clear();
                    }
                }
                if !update_flush_count && i < flush_count {
                    let cruise_v2 = ((start_v2 + reachable_start_v2) * 0.5).min(max_cruise_v2).min(peak_cruise_v2);
                    self.queue[i].set_junction(start_v2.min(cruise_v2), cruise_v2, next_end_v2.min(cruise_v2));
                }
            } else {
                delayed.push((i, start_v2, next_end_v2));
            }
            next_end_v2 = start_v2;
            next_smoothed_v2 = smoothed_v2;
        }
        if update_flush_count || flush_count == 0 {
            return Vec::new();
        }
        self.queue.drain(..flush_count).collect()
    }

    /// Klipper v0.14's LookAheadQueue.flush(): a backward pass for the start speeds and the
    /// peak cruise speeds, then a forward pass that assigns each move's cruise speed.
    fn flush_v014(&mut self, lazy: bool) -> Vec<Move> {
        self.junction_flush = LOOKAHEAD_FLUSH_TIME_V014;
        let mut update_flush_count = lazy;
        let mut flush_count = self.queue.len();
        // (start_v2, cruise_v2 or None, next_start_v2)
        let mut junction_info: Vec<(f32, Option<f32>, f32)> = alloc::vec![(0.0, None, 0.0); flush_count];
        let (mut next_start_v2, mut next_mcr_start_v2, mut peak_cruise_v2) = (0f32, 0f32, 0f32);
        let mut pending_cv2_assign = 0usize;
        for i in (0..flush_count).rev() {
            let m = &self.queue[i];
            let reachable_start_v2 = next_start_v2 + m.delta_v2;
            let start_v2 = m.max_start_v2.min(reachable_start_v2);
            let mut cruise_v2 = None;
            pending_cv2_assign += 1;
            let reach_mcr_start_v2 = next_mcr_start_v2 + m.smooth_delta_v2;
            let mcr_start_v2 = m.max_smoothed_v2.min(reach_mcr_start_v2);
            if mcr_start_v2 < reach_mcr_start_v2 {
                // It's possible for this move to accelerate
                if mcr_start_v2 + m.smooth_delta_v2 > next_mcr_start_v2 || pending_cv2_assign > 1 {
                    // This move can both accel and decel, or this is a full accel move
                    // followed by a full decel move
                    if update_flush_count && peak_cruise_v2 != 0.0 {
                        flush_count = i + pending_cv2_assign;
                        update_flush_count = false;
                    }
                    peak_cruise_v2 = (mcr_start_v2 + reach_mcr_start_v2) * 0.5;
                }
                cruise_v2 = Some(
                    ((start_v2 + reachable_start_v2) * 0.5)
                        .min(m.max_cruise_v2)
                        .min(peak_cruise_v2),
                );
                pending_cv2_assign = 0;
            }
            junction_info[i] = (start_v2, cruise_v2, next_start_v2);
            next_start_v2 = start_v2;
            next_mcr_start_v2 = mcr_start_v2;
        }
        if update_flush_count || flush_count == 0 {
            return Vec::new();
        }
        // Traverse queue in forward direction to propagate cruise_v2
        let mut prev_cruise_v2 = 0f32;
        for (i, &(start_v2, cruise_v2, next_start_v2)) in junction_info.iter().enumerate().take(flush_count) {
            // A move that can't accelerate takes the previous one's cruise speed
            let cruise_v2 = cruise_v2.unwrap_or(prev_cruise_v2.min(start_v2));
            self.queue[i].set_junction(start_v2.min(cruise_v2), cruise_v2, next_start_v2.min(cruise_v2));
            prev_cruise_v2 = cruise_v2;
        }
        self.queue.drain(..flush_count).collect()
    }

    /// Adds a move; returns moves that became final (add_move()).
    pub fn add_move(&mut self, mut m: Move, extruder_v2: f32) -> Vec<Move> {
        if let Some(prev) = self.queue.last() {
            if self.v014 {
                m.calc_junction_v014(prev, extruder_v2);
            } else {
                m.calc_junction(prev, extruder_v2);
            }
            self.junction_flush -= m.min_move_t;
            self.queue.push(m);
            if self.junction_flush <= 0.0 {
                return self.flush(true);
            }
            return Vec::new();
        }
        self.queue.push(m);
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_move_is_a_trapezoid() {
        let lim = Limits::new(300.0, 3000.0, 5.0, 0.5);
        let mut la = LookAhead::new();
        let m = Move::new(&lim, [100_000_000_000, 0, 0, 0], [-200_000_000_000, 0, 0, 0], 50.0);
        assert!(la.add_move(m, f32::MAX).is_empty());
        let out = la.flush(false);
        assert_eq!(out.len(), 1);
        let m = &out[0];
        assert!((m.accel_t - 50.0 / 3000.0).abs() < 1e-6);
        assert!((m.cruise_v - 50.0).abs() < 1e-4);
        assert!((m.total_t() - (300.0 / 50.0 + 50.0 / 3000.0)).abs() < 1e-4);
    }

    /// Klipper v0.14's own Move and LookAheadQueue (toolhead.py, run on 400 mixed moves with
    /// an extruder of instant_corner_v 1: corners, straight runs, reversals, Z and
    /// extrude-only moves) give these speeds and times; f32 keeps the times to 1e-4 s and
    /// the speeds to 1e-3 mm/s.
    #[test]
    fn v014_matches_klipper() {
        let data = include_str!("../testdata/la_v014.txt");
        let mut lines = data.lines();
        let n: usize = lines.next().unwrap().parse().unwrap();
        let lim = Limits::new(300.0, 3000.0, 5.0, 0.5);
        let mut la = LookAhead::new();
        la.set_v014(true);
        let mut out = Vec::new();
        for _ in 0..n {
            let v: Vec<f64> = lines.next().unwrap().split(' ').map(|x| x.parse().unwrap()).collect();
            let mm = |x: f64| libm::round(x * PM_PER_MM as f64) as Pos;
            let start = [mm(v[0]), mm(v[1]), mm(v[2]), mm(v[3])];
            let end = [mm(v[0] + v[4]), mm(v[1] + v[5]), mm(v[2] + v[6]), mm(v[3] + v[7])];
            let m = Move::new(&lim, start, end, v[8] as f32);
            // the extruder's calc_junction()
            let ev2 = match la.queue.last() {
                Some(prev) if m.axes_r[3] != prev.axes_r[3] => {
                    let r = 1.0 / (m.axes_r[3] - prev.axes_r[3]).abs();
                    r * r
                }
                _ => m.max_cruise_v2,
            };
            out.extend(la.add_move(m, ev2));
        }
        out.extend(la.flush(false));
        assert_eq!(out.len(), n);
        for (i, m) in out.iter().enumerate() {
            let w: Vec<f32> = lines.next().unwrap().split(' ').map(|x| x.parse().unwrap()).collect();
            let got = [m.start_v, m.cruise_v, m.end_v, m.accel_t, m.cruise_t, m.decel_t];
            for k in 0..6 {
                // speeds near zero: a near-reversal's junction (sin(theta/2) ~ 1e-7) is below
                // f32's resolution
                let tol = if k < 3 { 1e-3 } else { 1e-4 } + 1e-4 * w[k].abs();
                assert!((got[k] - w[k]).abs() < tol, "move {i} value {k}: {} vs {}", got[k], w[k]);
            }
        }
    }
}
