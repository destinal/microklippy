// Step times for a stepper on a straight axis (cartesian X, Y, Z), solved
// from each move segment in float32 relative to the segment's start.
//
// Klipper's klippy/chelper/itersolve.c finds the same times by iteration in
// double precision; on a constant-acceleration segment of a linear axis
// they have a closed form, used here. A step is taken when the axis moves
// half a step past the last commanded step position, as in itersolve.c.

use crate::stepcompress::StepCompress;
use crate::trapq::{Pos, Segment, TrapQ};
use mkl_time::ClockMap;

/// A stepper's position: an anchor (pm) where it was last set, and the
/// whole steps taken since. Its step distance is rotation_distance (pm) over
/// steps per rotation, kept as integers so positions stay exact.
#[derive(Debug, Clone)]
pub struct StepperKin {
    pub axis: usize,
    pub rd_pm: i64,
    pub spr: i64,
    anchor: Pos,
    steps: i64,
    /// Print time steps have been generated up to.
    pub last_flush_time: u64,
    /// The board clock of a print time (the board's ClockMap).
    pub clock_map: ClockMap,
}

impl StepperKin {
    pub fn new(axis: usize, rd_pm: i64, spr: i64, clock_map: ClockMap) -> Self {
        StepperKin {
            axis,
            rd_pm,
            spr,
            anchor: 0,
            steps: 0,
            last_flush_time: 0,
            clock_map,
        }
    }

    pub fn step_dist_mm(&self) -> f32 {
        (self.rd_pm as f64 / self.spr as f64 / 1e9) as f32
    }

    /// Sets the commanded position (itersolve_set_position()).
    pub fn set_position(&mut self, pos: Pos) {
        self.anchor = pos;
        self.steps = 0;
    }

    /// The commanded position in pm (itersolve_get_commanded_pos()).
    pub fn commanded_pos(&self) -> Pos {
        self.anchor + (self.steps as i128 * self.rd_pm as i128 / self.spr as i128) as i64
    }

    /// The commanded position in steps relative to the anchor, and the anchor.
    pub fn commanded(&self) -> (Pos, i64) {
        (self.anchor, self.steps)
    }

    /// Where `pos` lies, in steps, from the last commanded step position.
    fn steps_from_commanded(&self, pos: Pos) -> f32 {
        let num = (pos - self.anchor) as i128 * self.spr as i128 - self.steps as i128 * self.rd_pm as i128;
        // num / rd_pm steps; keep the whole part exact
        let whole = num / self.rd_pm as i128;
        let frac = (num - whole * self.rd_pm as i128) as f32 / self.rd_pm as f32;
        whole as f32 + frac
    }

    /// Steps of one segment between print times `from` and `to` into `sc`.
    fn gen_segment(&mut self, seg: &Segment, from: u64, to: u64, sc: &mut StepCompress) -> Result<(), &'static str> {
        let r = seg.axes_r[self.axis];
        if r == 0.0 {
            return Ok(());
        }
        let start = from.max(seg.print_time);
        let end = to.min(seg.end_time());
        if end <= start {
            return Ok(());
        }
        let end_s = (end - seg.print_time) as f32 * 1.0e-9;
        let s0 = self.steps_from_commanded(seg.start_pos[self.axis]);
        let sd = self.rd_pm as f32 / self.spr as f32 * 1.0e-9; // mm a step
        let fwd = r > 0.0;
        let dist_per_step = sd / if fwd { r } else { -r };
        let mut j: i64 = 0;
        loop {
            // the next half-step boundary, in steps from the segment start's position
            let target = if fwd { j as f32 + 0.5 - s0 } else { j as f32 + 0.5 + s0 };
            let d = target * dist_per_step;
            let t = seg.time_at_distance(d);
            if t >= end_s || (d > 0.0 && seg.distance(seg.move_t_s) < d) {
                break;
            }
            let ticks = seg.print_time + (t * 1.0e9) as u64;
            if ticks >= end {
                break;
            }
            if ticks >= start || j > 0 || target > 0.0 {
                let clock = self.clock_map.clock(ticks);
                sc.append(fwd as u8, clock)?;
                if fwd {
                    self.steps += 1;
                } else {
                    self.steps -= 1;
                }
            }
            j += 1;
        }
        Ok(())
    }

    /// Generates the steps of `tq` up to print time `flush_time`
    /// (itersolve_generate_steps() for a linear axis).
    pub fn generate(&mut self, tq: &TrapQ, flush_time: u64, sc: &mut StepCompress) -> Result<(), &'static str> {
        let from = self.last_flush_time;
        self.last_flush_time = flush_time.max(from);
        for seg in tq.segments.iter() {
            if seg.end_time() <= from {
                continue;
            }
            if seg.print_time >= flush_time {
                break;
            }
            self.gen_segment(seg, from, flush_time, sc)?;
        }
        Ok(())
    }

    /// The print time of the first segment from the last flush up to
    /// `flush_time` that moves this stepper's axis (itersolve_check_active()).
    pub fn check_active(&self, tq: &TrapQ, flush_time: u64) -> Option<u64> {
        for seg in tq.segments.iter() {
            if seg.end_time() <= self.last_flush_time {
                continue;
            }
            if seg.axes_r[self.axis] != 0.0 {
                return Some(seg.print_time);
            }
            if flush_time <= seg.end_time() {
                return None;
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stepcompress::{StepCmd, StepCompress};
    use crate::trapq::{TrapMove, TrapQ};
    use alloc::vec::Vec;

    /// X's first homing move in the reference capture (Klipper v0.12 on a
    /// simulated Octopus): accel 3000 mm/s^2 to 50 mm/s, 80 steps/mm. Its
    /// first commands were 268973x1, 181576x3 add -27437, 115371x5 -7562,
    /// 80030x11 -2378, 55858x16 -875, then 45012 ...
    #[test]
    fn homing_acceleration_matches_klipper() {
        let freq = 180_000_000u64;
        let map = ClockMap::nominal(freq);
        let start = 7_837_743_844u64; // any print time
        let mut tq = TrapQ::new();
        let accel_t = 50.0f32 / 3000.0;
        let dist = 300.0f32;
        let accel_d = 0.5 * 50.0 * accel_t;
        let cruise_t = (dist - 2.0 * accel_d) / 50.0;
        tq.append(&TrapMove {
            print_time: start,
            accel_t,
            cruise_t,
            decel_t: accel_t,
            start_pos: [100_000_000_000, 0, 0],
            axes_r: [-1.0, 0.0, 0.0],
            start_v: 0.0,
            cruise_v: 50.0,
            accel: 3000.0,
        });
        let mut sk = StepperKin::new(0, 40_000_000_000, 3200, map);
        sk.set_position(100_000_000_000);
        sk.last_flush_time = start;
        let mut sc = StepCompress::new(0, 4500, 135_000);
        sk.generate(&tq, start + 100_000_000, &mut sc).unwrap();
        sc.flush(u64::MAX).unwrap();
        let cmds: Vec<(u32, u16, i16)> = sc
            .msg_queue
            .iter()
            .filter_map(|q| match q.cmd {
                StepCmd::QueueStep {
                    interval, count, add, ..
                } => Some((interval, count, add)),
                _ => None,
            })
            .collect();
        let first = cmds[0].0 as u64 - map.clock(start);
        assert!(
            first.abs_diff(367_423) <= 2,
            "first step {first} ticks after the move's start"
        );
        // the first interval depends on where the move starts within a clock tick
        assert!(cmds[1].0.abs_diff(268973) <= 1 && cmds[1].1 == 1);
        assert_eq!(
            &cmds[2..6],
            &[(181576, 3, -27437), (115371, 5, -7562), (80030, 11, -2378), (55858, 16, -875)]
        );
        assert_eq!(cmds[6].0, 45012);
    }
}
