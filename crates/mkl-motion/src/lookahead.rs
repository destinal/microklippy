// Moves and the look-ahead that picks their junction speeds.
//
// A port of Move and LookAheadQueue from Klipper's klippy/toolhead.py
// (Copyright (C) 2016-2024 Kevin O'Connor <kevin@koconnor.net>), GPLv3, in
// float32 relative to each move.

use crate::trapq::{Pos, PM_PER_MM};
use alloc::vec::Vec;
use libm::sqrtf;

pub const LOOKAHEAD_FLUSH_TIME: f32 = 0.250;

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
    pub max_smoothed_v2: f32,
    pub smooth_delta_v2: f32,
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

    /// The fastest junction with the previous move (calc_junction()); the
    /// extruder's limit is `extruder_v2` (no extruder: f32::MAX).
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
}

impl LookAhead {
    pub fn new() -> Self {
        LookAhead {
            queue: Vec::new(),
            junction_flush: LOOKAHEAD_FLUSH_TIME,
        }
    }

    pub fn reset(&mut self) {
        self.queue.clear();
        self.junction_flush = LOOKAHEAD_FLUSH_TIME;
    }

    pub fn set_flush_time(&mut self, t: f32) {
        self.junction_flush = t;
    }

    /// Plans the queued moves' speeds and returns those that are final
    /// (LookAheadQueue.flush()); with `lazy`, only as far as they cannot change.
    pub fn flush(&mut self, lazy: bool) -> Vec<Move> {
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

    /// Adds a move; returns moves that became final (add_move()).
    pub fn add_move(&mut self, mut m: Move, extruder_v2: f32) -> Vec<Move> {
        if let Some(prev) = self.queue.last() {
            m.calc_junction(prev, extruder_v2);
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
}
