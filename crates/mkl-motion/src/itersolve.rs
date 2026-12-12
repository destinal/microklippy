// Step times for any stepper: an iterative solver over the trapezoid queue,
// with the position of each kind of stepper - a cartesian axis, a CoreXY
// belt, an extruder with pressure advance - and input shaping around them.
//
// A port of Klipper's klippy/chelper/itersolve.c, kin_cartesian.c,
// kin_corexy.c, kin_extruder.c and kin_shaper.c (Copyright (C) 2018-2021
// Kevin O'Connor <kevin@koconnor.net>, Copyright (C) 2020 Dmitry Butyugin
// <dmbutyugin@google.com>), GPLv3. Klipper solves in double precision with
// absolute positions; here every position is float32 relative to a reference
// of the stepper's own (its commanded position, an integer) and every time is
// float32 relative to its segment's start, so float32 keeps sub-microsecond
// step times. The search (secant method, bracketing, bisection) is Klipper's;
// its tolerances are float32's.

use crate::phase::PhaseFilter;
use crate::stepcompress::StepCompress;
use crate::trapq::{Pos, Segment, TrapQ};
use mkl_time::ClockMap;

/// Where the steps go: the step compressor, or a recorder (tests, benchmarks).
pub trait StepSink {
    fn step_dir(&self) -> u8;
    fn append(&mut self, sdir: u8, clock: u64) -> Result<(), &'static str>;
    fn commit(&mut self) -> Result<(), &'static str>;
}

impl StepSink for StepCompress {
    fn step_dir(&self) -> u8 {
        StepCompress::step_dir(self)
    }
    fn append(&mut self, sdir: u8, clock: u64) -> Result<(), &'static str> {
        StepCompress::append(self, sdir, clock)
    }
    fn commit(&mut self) -> Result<(), &'static str> {
        StepCompress::commit(self)
    }
}

const SEEK_TIME_RESET: f32 = 0.000100;
/// A guess this close to the step position (mm) is the step.
const DIST_TOL: f32 = 0.000_000_5;
/// ... at any speed, this close (mm) is the step.
const DIST_TOL_FINE: f32 = 0.000_000_02;
/// The largest error in a step's time the distance tolerance may make (s).
const STEP_TIME_TOL: f32 = 0.000_000_05;
/// Smallest bracket (s), at least a few float32 steps of the time.
const TIME_TOL: f32 = 0.000_000_05;

/// The input shaper's pulses for one axis: (time offset s, amplitude), shifted so that
/// the shaper leaves constant velocity unchanged (init_shaper(), shift_pulses()).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pulses {
    pub n: usize,
    pub t: [f32; 5],
    pub a: [f32; 5],
}

impl Pulses {
    /// From a shaper's amplitudes and times as shaper_defs gives them (traditional order).
    pub fn new(a: &[f64], t: &[f64]) -> Option<Pulses> {
        let n = a.len();
        if n > 5 || t.len() != n {
            return None;
        }
        let mut p = Pulses::default();
        if n == 0 {
            return Some(p);
        }
        let sum: f64 = a.iter().sum();
        let mut pa = [0f64; 5];
        let mut pt = [0f64; 5];
        for i in 0..n {
            pa[n - i - 1] = a[i] / sum;
            pt[n - i - 1] = -t[i];
        }
        let ts: f64 = (0..n).map(|i| pa[i] * pt[i]).sum();
        for i in 0..n {
            p.a[i] = pa[i] as f32;
            p.t[i] = (pt[i] - ts) as f32;
        }
        p.n = n;
        Some(p)
    }

    fn pre_active(&self) -> f32 {
        if self.n == 0 {
            0.0
        } else {
            self.t[self.n - 1]
        }
    }

    fn post_active(&self) -> f32 {
        if self.n == 0 {
            0.0
        } else {
            -self.t[0]
        }
    }
}

/// What a stepper's position is made of.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kin {
    /// A cartesian axis (0, 1, 2): its coordinate.
    Axis(usize),
    /// CoreXY: x + y (stepper A) or x - y (B).
    CoreXyPlus,
    CoreXyMinus,
    /// An extruder on its own queue (axis 0 the filament, axis 1 the pressure advance flag),
    /// with pressure advance (s) and half its smoothing time (s; 0: off).
    Extruder {
        pa: f32,
        hst: f32,
    },
}

impl Kin {
    /// Its position for coordinates (itersolve_calc_position_from_coord()).
    pub fn from_coord(&self, c: [Pos; 3]) -> Pos {
        match self {
            Kin::Axis(a) => c[*a],
            Kin::CoreXyPlus => c[0] + c[1],
            Kin::CoreXyMinus => c[0] - c[1],
            Kin::Extruder { .. } => c[0],
        }
    }

    /// The axes it moves with (active_flags): x 1, y 2, z 4.
    fn active_flags(&self) -> u8 {
        match self {
            Kin::Axis(a) => 1 << a,
            Kin::CoreXyPlus | Kin::CoreXyMinus => 3,
            Kin::Extruder { .. } => 1,
        }
    }

    /// Its coefficients on x, y, z (a linear kinematics).
    fn coeffs(&self) -> [f32; 3] {
        match self {
            Kin::Axis(0) => [1.0, 0.0, 0.0],
            Kin::Axis(1) => [0.0, 1.0, 0.0],
            Kin::Axis(_) => [0.0, 0.0, 1.0],
            Kin::CoreXyPlus => [1.0, 1.0, 0.0],
            Kin::CoreXyMinus => [1.0, -1.0, 0.0],
            Kin::Extruder { .. } => [1.0, 0.0, 0.0],
        }
    }
}

/// A position difference (pm) in mm, float32. In two parts that each convert in hardware on a
/// 32-bit processor with a single-precision FPU (no 64-bit or double-precision helper).
fn rel_mm(p: Pos) -> f32 {
    let hi = (p >> 24) as i32;
    let lo = (p & 0xff_ffff) as i32;
    (hi as f32 * 16_777_216.0 + lo as f32) * 1.0e-9
}

/// Axis `a` at `t2` s less axis `a` at `t` s, both counted from segment `i`'s start (`t` within it),
/// across segments as far as `t2` reaches (before the first and after the last: standing there).
/// Input shaping takes its convolution from the current point with this: float32 then holds a
/// few milliseconds' travel, not two long distances that cancel (a CoreXY belt creeping while x
/// and y each travel tens of millimetres).
fn axis_delta(tq: &TrapQ, i: usize, t: f32, t2: f32, a: usize) -> f32 {
    // travel within a segment from one time to another
    let span = |m: &Segment, from: f32, to: f32| m.axes_r[a] * ((to - from) * (m.start_v + m.half_accel * (to + from)));
    let s = &tq.segments[i];
    if (0.0..=s.move_t_s).contains(&t2) {
        return span(s, t, t2);
    }
    let n = tq.segments.len();
    if t2 > s.move_t_s {
        let mut acc = span(s, t, s.move_t_s);
        let mut rem = t2 - s.move_t_s;
        let mut j = i;
        while j + 1 < n {
            let next = &tq.segments[j + 1];
            acc += next.jump[a];
            if rem <= next.move_t_s {
                return acc + span(next, 0.0, rem);
            }
            acc += span(next, 0.0, next.move_t_s);
            rem -= next.move_t_s;
            j += 1;
        }
        return acc;
    }
    let mut acc = span(s, t, 0.0);
    let mut back = -t2;
    let mut j = i;
    while j > 0 {
        let prev = &tq.segments[j - 1];
        acc -= tq.segments[j].jump[a];
        if back <= prev.move_t_s {
            return acc + span(prev, prev.move_t_s, prev.move_t_s - back);
        }
        acc += span(prev, prev.move_t_s, 0.0);
        back -= prev.move_t_s;
        j -= 1;
    }
    acc
}

// ---- pressure advance (kin_extruder.c)
//
// Klipper integrates over absolute times within a move; in float32 that
// loses the small difference of two large terms on a long move, so each
// interval is integrated here from its own start (u = t - start): the same
// integrals, arranged for float32.

/// The integral over `l` s of move m from `s0` s into it (m starts `base` mm from the reference)
/// of (t - time_offset) * pa_position(t), where `c` = s0 - time_offset (pa_move_integrate()'s
/// wgt_ext - time_offset * iext). Lengths and offsets come in relative, never as differences of
/// absolute times: in float32, t +- 0.02 s late in a long move would carry half a microsecond of
/// rounding into the window's edges, which the weighting multiplies into the position.
#[cfg(not(feature = "pa-absolute-form"))]
fn pa_move_integrate(m: &Segment, pa: f32, base: f32, s0: f32, l: f32, c: f32) -> f32 {
    if l <= 0.0 {
        return 0.0;
    }
    let pa = if m.axes_r[1] != 0.0 { pa } else { 0.0 };
    let ha = m.half_accel;
    let v0 = m.start_v + pa * 2.0 * ha;
    // at u = 0: the position with pressure advance, and its rate
    let b = base + pa * m.start_v + s0 * (v0 + ha * s0);
    let v = v0 + 2.0 * ha * s0;
    let iext = l * (b + l * (0.5 * v + l * (1.0 / 3.0) * ha));
    let iu = l * l * (0.5 * b + l * ((1.0 / 3.0) * v + l * 0.25 * ha));
    iu + c * iext
}

/// Klipper's own form, from absolute times (feature pa-absolute-form, for comparing the cost).
#[cfg(feature = "pa-absolute-form")]
fn pa_move_integrate(m: &Segment, pa: f32, base: f32, s0: f32, l: f32, c: f32) -> f32 {
    let (start, end, time_offset) = (s0, s0 + l, s0 - c);
    let pa = if m.axes_r[1] != 0.0 { pa } else { 0.0 };
    let base = base + pa * m.start_v;
    let start_v = m.start_v + pa * 2.0 * m.half_accel;
    let ha = m.half_accel;
    let integrate = |b: f32, v: f32, a: f32, s: f32, e: f32| {
        let (half_v, sixth_a) = (0.5 * v, (1.0 / 3.0) * a);
        e * (b + e * (half_v + e * sixth_a)) - s * (b + s * (half_v + s * sixth_a))
    };
    let integrate_time = |b: f32, v: f32, a: f32, s: f32, e: f32| {
        let (half_b, third_v, eighth_a) = (0.5 * b, (1.0 / 3.0) * v, 0.25 * a);
        e * e * (half_b + e * (third_v + e * eighth_a)) - s * s * (half_b + s * (third_v + s * eighth_a))
    };
    integrate_time(base, start_v, ha, start, end) - time_offset * integrate(base, start_v, ha, start, end)
}

/// Segment `j` of the queue, or past the last one the trapq's tail sentinel: standing at the
/// last one's end for ever.
fn seg_or_tail(tq: &TrapQ, j: usize) -> Segment {
    match tq.segments.get(j) {
        Some(s) => *s,
        None => {
            let last = tq.segments[tq.segments.len() - 1];
            let mut end = last.start_pos;
            end[0] += (last.axes_r[0] * last.distance(last.move_t_s) * 1.0e9) as i64;
            Segment {
                print_time: last.end_time(),
                move_t: u64::MAX / 4,
                move_t_s: f32::MAX,
                start_v: 0.0,
                half_accel: 0.0,
                start_pos: end,
                axes_r: [0.0; 3],
                jump: [0.0; 3],
            }
        }
    }
}

/// pa_range_integrate(): around `t` s into segment `i` (the tail at the queue's length), over +-hst.
fn pa_range_integrate(tq: &TrapQ, i: usize, t: f32, pa: f32, hst: f32) -> f32 {
    let m = seg_or_tail(tq, i);
    let start_base = m.start_pos[0];
    // this segment: the window's left half (from max(t - hst, 0)) and its right half (to t + hst)
    let left = hst.min(t);
    let mut res = pa_move_integrate(&m, pa, 0.0, t - left, left, hst - left);
    let right = hst.min(m.move_t_s - t);
    res -= pa_move_integrate(&m, pa, 0.0, t, right, -hst);
    // the segments before: what of the window lies before this one's start
    let mut back = hst - t;
    let mut p = i;
    while back > 0.0 && p > 0 {
        p -= 1;
        let prev = seg_or_tail(tq, p);
        let l = back.min(prev.move_t_s);
        let base = rel_mm(prev.start_pos[0] - start_base);
        res += pa_move_integrate(&prev, pa, base, prev.move_t_s - l, l, back - l);
        back -= prev.move_t_s;
    }
    // the segments after: what of it lies past this one's end
    let mut fwd = hst - (m.move_t_s - t);
    let mut n = i;
    while fwd > 0.0 {
        n += 1;
        let next = seg_or_tail(tq, n);
        let l = fwd.min(next.move_t_s);
        let base = rel_mm(next.start_pos[0] - start_base);
        res -= pa_move_integrate(&next, pa, base, 0.0, l, -fwd);
        fwd -= next.move_t_s;
    }
    res
}

/// Axis `a`'s velocity (mm/s) at `t` s from segment `i`'s start, across segments as far as `t`
/// reaches (before the first and after the last: standing still).
fn axis_velocity(tq: &TrapQ, i: usize, t: f32, a: usize) -> f32 {
    let vel = |m: &Segment, tt: f32| m.axes_r[a] * (m.start_v + 2.0 * m.half_accel * tt);
    let s = &tq.segments[i];
    if (0.0..=s.move_t_s).contains(&t) {
        return vel(s, t);
    }
    let n = tq.segments.len();
    if t > s.move_t_s {
        let mut rem = t - s.move_t_s;
        let mut j = i;
        while j + 1 < n {
            let next = &tq.segments[j + 1];
            if rem <= next.move_t_s {
                return vel(next, rem);
            }
            rem -= next.move_t_s;
            j += 1;
        }
        return 0.0;
    }
    let mut back = -t;
    let mut j = i;
    while j > 0 {
        let prev = &tq.segments[j - 1];
        if back <= prev.move_t_s {
            return vel(prev, prev.move_t_s - back);
        }
        back -= prev.move_t_s;
        j -= 1;
    }
    0.0
}

/// A stepper's kinematics: its kind, its input shaper (x, y), its step distance and the
/// state of its step generation.
#[derive(Debug, Clone)]
pub struct Stepper {
    pub kin: Kin,
    pub sx: Pulses,
    pub sy: Pulses,
    /// rotation distance (pm) over full steps per rotation: one step is rd_pm / spr.
    pub rd_pm: i64,
    pub spr: i64,
    anchor: Pos,
    steps: i64,
    pub last_flush_time: u64,
    last_move_time: u64,
    pub clock_map: ClockMap,
    /// A recent print time, its board clock and the fraction of a tick past it, exact: the clocks
    /// near it are counted from it at the board's rate (multiplications, no division).
    clock_ref: (u64, u64, u64),
    rate: u128,
    step_mm: f32,
    /// Phase correction (phase.rs): the motor's periodic error cancelled by step timing.
    pub phase: Option<alloc::boxed::Box<PhaseFilter>>,
}

impl Stepper {
    pub fn new(kin: Kin, rd_pm: i64, spr: i64, clock_map: ClockMap) -> Self {
        Stepper {
            kin,
            sx: Pulses::default(),
            sy: Pulses::default(),
            rd_pm,
            spr,
            anchor: 0,
            steps: 0,
            last_flush_time: 0,
            last_move_time: 0,
            clock_map,
            clock_ref: (u64::MAX, 0, 0),
            rate: clock_map.rate_q64(),
            step_mm: (rd_pm as f64 / spr as f64 / 1e9) as f32,
            phase: None,
        }
    }

    /// A new map from print time to the board's clock (a secondary board's clock is re-fitted to
    /// the main board's once a second, as Klipper's SecondarySync.calibrate_clock() does).
    pub fn set_clock_map(&mut self, map: ClockMap) {
        if map != self.clock_map {
            self.clock_map = map;
            self.rate = map.rate_q64();
            self.clock_ref = (u64::MAX, 0, 0);
        }
    }

    /// The reference for clocks from print time `t` on (refreshed if `t` is a second or more past it).
    fn clock_ref_for(&mut self, t: u64) -> (u64, u64, u64) {
        let (rt, _, _) = self.clock_ref;
        if t < rt || t - rt >= 1_000_000_000 {
            let (c, f) = self.clock_map.clock_frac(t);
            self.clock_ref = (t, c, f);
        }
        self.clock_ref
    }

    pub fn step_dist_mm(&self) -> f32 {
        self.step_mm
    }

    /// Sets the input shaper of an axis (input_shaper_set_shaper_params()); ignored on a
    /// stepper that does not move with that axis, or that is an extruder's.
    pub fn set_shaper(&mut self, axis: usize, p: Pulses) {
        if matches!(self.kin, Kin::Extruder { .. }) || self.kin.active_flags() & (1 << axis) == 0 {
            return;
        }
        match axis {
            0 => self.sx = p,
            1 => self.sy = p,
            _ => {}
        }
    }

    fn shaped(&self) -> bool {
        self.sx.n > 0 || self.sy.n > 0
    }

    /// How long before (pre) and after (post) a move this stepper may step (s).
    pub fn scan_window(&self) -> (f32, f32) {
        match self.kin {
            Kin::Extruder { hst, .. } => (hst, hst),
            _ => {
                let f = self.kin.active_flags();
                let (mut pre, mut post) = (0f32, 0f32);
                if f & 1 != 0 {
                    pre = pre.max(self.sx.pre_active());
                    post = post.max(self.sx.post_active());
                }
                if f & 2 != 0 {
                    pre = pre.max(self.sy.pre_active());
                    post = post.max(self.sy.post_active());
                }
                (pre, post)
            }
        }
    }

    /// The larger of the two (input_shaper_get_step_generation_window()).
    pub fn generation_window(&self) -> f32 {
        let (pre, post) = self.scan_window();
        pre.max(post)
    }

    /// Sets the commanded position from coordinates (itersolve_set_position()).
    pub fn set_position(&mut self, coord: [Pos; 3]) {
        self.anchor = self.kin.from_coord(coord);
        self.steps = 0;
    }

    /// Sets the commanded position itself.
    pub fn set_commanded(&mut self, pos: Pos) {
        self.anchor = pos;
        self.steps = 0;
    }

    pub fn commanded_pos(&self) -> Pos {
        if self.rd_pm % self.spr == 0 {
            // (a whole number of pm a step: no 128-bit division)
            return self.anchor + self.steps * (self.rd_pm / self.spr);
        }
        self.anchor + (self.steps as i128 * self.rd_pm as i128 / self.spr as i128) as i64
    }

    /// The stepper's position (mm) at `t` s into segment `i`, relative to `r`: the kinematics'
    /// (input shaping included), shifted by the phase correction where one is set.
    pub fn calc_position(&self, tq: &TrapQ, i: usize, t: f32, r: Pos) -> f32 {
        let pos = self.calc_inner(tq, i, t, r);
        match &self.phase {
            Some(f) if !f.mute && !matches!(self.kin, Kin::Extruder { .. }) => pos + f.shift(r, pos, self.velocity(tq, i, t)),
            _ => pos,
        }
    }

    /// The stepper's velocity (mm/s) at `t` s into segment `i`: the derivative of calc_inner()
    /// (input shaping included; not for an extruder).
    pub fn velocity(&self, tq: &TrapQ, i: usize, t: f32) -> f32 {
        let c = self.kin.coeffs();
        let s = &tq.segments[i];
        let tc = t.min(s.move_t_s);
        let mut v = 0.0f32;
        for (a, &ca) in c.iter().enumerate() {
            if ca == 0.0 {
                continue;
            }
            let p = match a {
                0 => Some(&self.sx),
                1 => Some(&self.sy),
                _ => None,
            };
            v += ca * match p {
                Some(p) if p.n > 0 => (0..p.n).map(|j| p.a[j] * axis_velocity(tq, i, t + p.t[j], a)).sum::<f32>(),
                _ if t > s.move_t_s => 0.0,
                _ => s.axes_r[a] * (s.start_v + 2.0 * s.half_accel * tc),
            };
        }
        v
    }

    /// The kinematics' position (mm) at `t` s into segment `i`, relative to `r`.
    fn calc_inner(&self, tq: &TrapQ, i: usize, t: f32, r: Pos) -> f32 {
        let s = &tq.segments[i];
        if let Kin::Extruder { pa, hst } = self.kin {
            if hst == 0.0 {
                return rel_mm(s.start_pos[0] - r) + s.distance(t.min(s.move_t_s));
            }
            // (past the last segment's end: in the tail sentinel)
            let (i, t) = if t > s.move_t_s && i + 1 == tq.segments.len() {
                (i + 1, t - s.move_t_s)
            } else {
                (i, t)
            };
            let m = seg_or_tail(tq, i);
            let area = pa_range_integrate(tq, i, t, pa, hst);
            return rel_mm(m.start_pos[0] - r) + area / (hst * hst);
        }
        let c = self.kin.coeffs();
        // the commanded position: its coefficients on the axes combined first, so that axes moving
        // against each other (a CoreXY belt) cancel before float32 rounds them
        let tc = t.min(s.move_t_s);
        let k: f32 = c.iter().zip(s.axes_r).map(|(ca, ra)| ca * ra).sum();
        let mut res = rel_mm(self.kin.from_coord(s.start_pos) - r) + k * s.distance(tc);
        if !self.shaped() {
            return res;
        }
        // input shaping: each shaped axis is the shaper's convolution of its motion; the pulses'
        // amplitudes add up to one, so it is the commanded position plus the pulses' differences
        // from it
        for (a, &ca) in c.iter().enumerate() {
            let p = match a {
                0 => &self.sx,
                1 => &self.sy,
                _ => continue,
            };
            if ca == 0.0 || p.n == 0 {
                continue;
            }
            let dv: f32 = (0..p.n).map(|j| p.a[j] * axis_delta(tq, i, tc, t + p.t[j], a)).sum();
            res += ca * dv;
        }
        res
    }

    fn check_active_seg(&self, s: &Segment) -> bool {
        let f = self.kin.active_flags();
        (f & 1 != 0 && s.axes_r[0] != 0.0) || (f & 2 != 0 && s.axes_r[1] != 0.0) || (f & 4 != 0 && s.axes_r[2] != 0.0)
    }

    /// The steps of segment `i` between print times `abs_start` and `abs_end`
    /// (itersolve_gen_steps_range()).
    fn gen_steps_range(
        &mut self,
        tq: &TrapQ,
        i: usize,
        abs_start: u64,
        abs_end: u64,
        tail: bool,
        sc: &mut impl StepSink,
    ) -> Result<(), &'static str> {
        let m = &tq.segments[i];
        let start = abs_start.saturating_sub(m.print_time) as f32 * 1.0e-9;
        let end = if tail {
            // (past the last segment's end: the trapq's tail sentinel, standing still)
            abs_end.saturating_sub(m.print_time) as f32 * 1.0e-9
        } else if abs_end >= m.end_time() {
            m.move_t_s
        } else {
            (abs_end.saturating_sub(m.print_time) as f32 * 1.0e-9).min(m.move_t_s)
        };
        let r = self.commanded_pos();
        // each step's clock from a reference near the segment, at the board's rate: what
        // ClockMap::clock gives, with multiplications only
        let (ref_t, ref_clock, ref_frac) = self.clock_ref_for(m.print_time);
        let base_dt = m.print_time - ref_t;
        let rate = self.rate;
        let step = self.step_dist_mm();
        let half_step = 0.5 * step;
        // (the steps of one range fit in 32 bits: a float conversion in hardware)
        let mut taken: i32 = 0;
        let mut sdir = sc.step_dir() != 0;
        let target_of = |taken: i32, sdir: bool| taken as f32 * step + if sdir { half_step } else { -half_step };
        let mut target = target_of(taken, sdir);
        let (mut og_t, mut og_p) = (start, 0f32);
        let (mut g_t, mut g_p) = (start, 0f32);
        let (mut is_dir_change, mut have_bracket, mut check_oscillate) = (false, false, false);
        let mut last_time = start;
        let mut low_time = start;
        let mut high_time = (start + SEEK_TIME_RESET).min(end);
        loop {
            let guess_dist = g_p - target;
            let og_dist = og_p - target;
            let mut next_time = (og_t * guess_dist - g_t * og_dist) / (guess_dist - og_dist);
            if !(next_time > low_time && next_time < high_time) {
                if have_bracket {
                    next_time = (low_time + high_time) * 0.5;
                    check_oscillate = false;
                } else if g_t >= end {
                    break;
                } else {
                    next_time = high_time;
                    high_time = (2.0 * high_time - last_time).min(end);
                }
            }
            og_t = g_t;
            og_p = g_p;
            g_t = next_time;
            g_p = self.calc_position(tq, i, next_time, r);
            let guess_dist = g_p - target;
            // close enough: within DIST_TOL and, at the speed the last two guesses show, within
            // STEP_TIME_TOL of the step's time (a slow stepper turns a small distance into a long time)
            // (|guess_dist| / speed <= STEP_TIME_TOL, without a division)
            let close = guess_dist.abs() <= DIST_TOL_FINE
                || (guess_dist.abs() <= DIST_TOL && guess_dist.abs() * (g_t - og_t).abs() <= STEP_TIME_TOL * (g_p - og_p).abs());
            if !close {
                let rel_dist = if sdir { guess_dist } else { -guess_dist };
                if rel_dist > 0.0 {
                    if have_bracket && og_t <= low_time {
                        if check_oscillate {
                            og_t = g_t;
                            og_p = g_p;
                        }
                        check_oscillate = true;
                    }
                    high_time = g_t;
                    have_bracket = true;
                } else if rel_dist < -(step + DIST_TOL) {
                    sdir = !sdir;
                    target = target_of(taken, sdir);
                    low_time = last_time;
                    high_time = g_t;
                    is_dir_change = true;
                    have_bracket = true;
                    check_oscillate = false;
                } else {
                    low_time = g_t;
                }
                let tol = TIME_TOL.max(high_time * 2.5e-7);
                if !have_bracket || high_time - low_time > tol {
                    if !is_dir_change && rel_dist >= -half_step {
                        sc.commit()?;
                    }
                    continue;
                }
            }
            // the step: submit it
            let dt = base_dt
                + if g_t < 4.0 {
                    (g_t * 1.0e9) as u32 as u64
                } else {
                    (g_t as f64 * 1.0e9) as u64
                };
            let clock = ref_clock + ((ref_frac as u128 + dt as u128 * rate) >> 64) as u64;
            sc.append(sdir as u8, clock)?;
            taken += if sdir { 1 } else { -1 };
            target = target_of(taken, sdir);
            let mut seek = (1.5 * (g_t - last_time)).max(TIME_TOL);
            if is_dir_change && seek > SEEK_TIME_RESET {
                seek = SEEK_TIME_RESET;
            }
            last_time = g_t;
            low_time = g_t;
            high_time = (g_t + seek).min(end);
            is_dir_change = false;
            have_bracket = false;
            check_oscillate = false;
        }
        self.steps += taken as i64;
        Ok(())
    }

    /// Generates the steps of `tq` up to print time `flush_time` (itersolve_generate_steps()).
    pub fn generate(&mut self, tq: &TrapQ, flush_time: u64, sc: &mut impl StepSink) -> Result<(), &'static str> {
        let last_flush_time = self.last_flush_time;
        self.last_flush_time = flush_time;
        let n = tq.segments.len();
        if n == 0 {
            return Ok(());
        }
        let (pre, post) = self.scan_window();
        let pre_t = (pre * 1.0e9) as u64;
        let post_t = (post * 1.0e9) as u64;
        let mut i = 0;
        while i < n && last_flush_time >= tq.segments[i].end_time() {
            i += 1;
        }
        let mut force_steps_time = self.last_move_time + post_t;
        let mut skip_count = 0usize;
        while i < n {
            let m = &tq.segments[i];
            let (move_start, move_end) = (m.print_time, m.end_time());
            if self.check_active_seg(m) {
                if skip_count > 0 && pre_t > 0 {
                    // the steps leading up to the stepper's activity
                    let abs_start = move_start.saturating_sub(pre_t).max(last_flush_time).max(force_steps_time);
                    let mut p = i - 1;
                    skip_count -= 1;
                    while skip_count > 0 && p > 0 && tq.segments[p].print_time > abs_start {
                        p -= 1;
                        skip_count -= 1;
                    }
                    while p < i {
                        self.gen_steps_range(tq, p, abs_start, flush_time, false, sc)?;
                        p += 1;
                    }
                }
                self.gen_steps_range(tq, i, last_flush_time, flush_time, false, sc)?;
                if move_end >= flush_time {
                    self.last_move_time = flush_time;
                    return Ok(());
                }
                skip_count = 0;
                self.last_move_time = move_end;
                force_steps_time = self.last_move_time + post_t;
            } else {
                if move_start < force_steps_time {
                    // the steps just past the stepper's activity
                    let abs_end = force_steps_time.min(flush_time);
                    self.gen_steps_range(tq, i, last_flush_time, abs_end, false, sc)?;
                    skip_count = 1;
                } else {
                    skip_count += 1;
                }
                if flush_time + pre_t <= move_end {
                    return Ok(());
                }
            }
            i += 1;
        }
        // the tail sentinel: steps just past the last segment's activity
        let last_end = tq.segments[n - 1].end_time();
        if last_end < force_steps_time {
            let abs_end = force_steps_time.min(flush_time);
            self.gen_steps_range(tq, n - 1, last_flush_time.max(last_end), abs_end, true, sc)?;
        }
        Ok(())
    }

    /// The print time of the first segment from the last flush up to `flush_time` that moves
    /// this stepper (itersolve_check_active()).
    pub fn check_active(&self, tq: &TrapQ, flush_time: u64) -> Option<u64> {
        for s in tq.segments.iter() {
            if s.end_time() <= self.last_flush_time {
                continue;
            }
            if self.check_active_seg(s) {
                return Some(s.print_time);
            }
            if flush_time <= s.end_time() {
                return None;
            }
        }
        None
    }
}

/// The input shapers of Klipper's klippy/extras/shaper_defs.py (Copyright (C) 2020-2021
/// Dmitry Butyugin <dmbutyugin@google.com>, GPLv3): amplitudes and times for a type, a
/// frequency and a damping ratio. None for an unknown type.
pub fn shaper(kind: &str, freq: f64, damping_ratio: f64) -> Option<(alloc::vec::Vec<f64>, alloc::vec::Vec<f64>)> {
    use alloc::vec;
    use libm::{exp, pow, sqrt};
    const SHAPER_VIBRATION_REDUCTION: f64 = 20.0;
    const PI: f64 = core::f64::consts::PI;
    let v_tol = 1.0 / SHAPER_VIBRATION_REDUCTION;
    let df = sqrt(1.0 - damping_ratio * damping_ratio);
    let k = exp(-damping_ratio * PI / df);
    let t_d = 1.0 / (freq * df);
    Some(match kind {
        "zv" => (vec![1.0, k], vec![0.0, 0.5 * t_d]),
        "zvd" => (vec![1.0, 2.0 * k, k * k], vec![0.0, 0.5 * t_d, t_d]),
        "mzv" => {
            let k = exp(-0.75 * damping_ratio * PI / df);
            let a1 = 1.0 - 1.0 / sqrt(2.0);
            let a2 = (sqrt(2.0) - 1.0) * k;
            let a3 = a1 * k * k;
            (vec![a1, a2, a3], vec![0.0, 0.375 * t_d, 0.75 * t_d])
        }
        "ei" => {
            let a1 = 0.25 * (1.0 + v_tol);
            let a2 = 0.5 * (1.0 - v_tol) * k;
            let a3 = a1 * k * k;
            (vec![a1, a2, a3], vec![0.0, 0.5 * t_d, t_d])
        }
        "2hump_ei" => {
            let v2 = v_tol * v_tol;
            let x = pow(v2 * (sqrt(1.0 - v2) + 1.0), 1.0 / 3.0);
            let a1 = (3.0 * x * x + 2.0 * x + 3.0 * v2) / (16.0 * x);
            let a2 = (0.5 - a1) * k;
            let a3 = a2 * k;
            let a4 = a1 * k * k * k;
            (vec![a1, a2, a3, a4], vec![0.0, 0.5 * t_d, t_d, 1.5 * t_d])
        }
        "3hump_ei" => {
            let k2 = k * k;
            let a1 = 0.0625 * (1.0 + 3.0 * v_tol + 2.0 * sqrt(2.0 * (v_tol + 1.0) * v_tol));
            let a2 = 0.25 * (1.0 - v_tol) * k;
            let a3 = (0.5 * (1.0 + v_tol) - 2.0 * a1) * k2;
            let a4 = a2 * k2;
            let a5 = a1 * k2 * k2;
            (vec![a1, a2, a3, a4, a5], vec![0.0, 0.5 * t_d, t_d, 1.5 * t_d, 2.0 * t_d])
        }
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stepcompress::{StepCmd, StepCompress};
    use crate::trapq::{TrapMove, TrapQ};
    use alloc::vec::Vec;

    fn homing_x() -> (TrapQ, u64) {
        let start = 7_837_743_844u64;
        let mut tq = TrapQ::new();
        let accel_t = 50.0f32 / 3000.0;
        let cruise_t = (300.0f32 - 50.0 * accel_t) / 50.0;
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
        (tq, start)
    }

    /// X's first homing acceleration in the reference capture (Klipper v0.12 on a simulated
    /// Octopus): 268973x1, 181576x3 add -27437, 115371x5 -7562, 80030x11 -2378, 55858x16 -875.
    #[test]
    fn homing_acceleration_matches_klipper() {
        let map = ClockMap::nominal(180_000_000);
        let (tq, start) = homing_x();
        let mut st = Stepper::new(Kin::Axis(0), 40_000_000_000, 3200, map);
        st.set_position([100_000_000_000, 0, 0]);
        st.last_flush_time = start;
        let mut sc = StepCompress::new(0, 4500, 135_000);
        st.generate(&tq, start + 100_000_000, &mut sc).unwrap();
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
        assert!(cmds[1].0.abs_diff(268973) <= 3 && cmds[1].1 == 1, "{cmds:?}");
        assert_eq!(
            &cmds[2..6],
            &[(181576, 3, -27437), (115371, 5, -7562), (80030, 11, -2378), (55858, 16, -875)]
        );
    }

    struct Rec(Vec<(u8, u64)>, u8);
    impl StepSink for Rec {
        fn step_dir(&self) -> u8 {
            self.1
        }
        fn append(&mut self, d: u8, c: u64) -> Result<(), &'static str> {
            self.0.push((d, c));
            self.1 = d;
            Ok(())
        }
        fn commit(&mut self) -> Result<(), &'static str> {
            Ok(())
        }
    }

    /// Input shaping leaves the number of steps of a whole move as it is, and a cruise as it is.
    #[test]
    fn shaping_keeps_the_steps_and_the_cruise() {
        let map = ClockMap::nominal(180_000_000);
        let (tq, start) = homing_x();
        let mut out = Vec::new();
        for kind in ["", "zv", "mzv", "ei", "2hump_ei", "3hump_ei"] {
            let mut st = Stepper::new(Kin::Axis(0), 40_000_000_000, 3200, map);
            if !kind.is_empty() {
                let (a, t) = shaper(kind, 50.0, 0.1).unwrap();
                st.set_shaper(0, Pulses::new(&a, &t).unwrap());
                // (Y's shaper does not touch X's stepper)
                st.set_shaper(1, Pulses::new(&a, &t).unwrap());
                assert_eq!(st.sy.n, 0);
            }
            st.set_position([100_000_000_000, 0, 0]);
            st.last_flush_time = start - 100_000_000;
            let mut rec = Rec(Vec::new(), 0);
            st.generate(&tq, start + 7 * 1_000_000_000, &mut rec).unwrap();
            assert_eq!(rec.0.len(), 24000, "{kind}");
            assert_eq!(st.commanded_pos(), 100_000_000_000 - 300_000_000_000);
            out.push(rec.0);
        }
        // in the middle of the cruise every shaper steps where the unshaped move does (within 1 us)
        for o in &out[1..] {
            for k in [10000, 12000, 14000] {
                assert!(o[k].1.abs_diff(out[0][k].1) <= 180, "{} vs {}", o[k].1, out[0][k].1);
            }
        }
    }

    /// A long extrusion at constant speed with pressure advance (a slicer's purge line: 4.8 s):
    /// in its cruise the steps come evenly. Built from absolute float32 times, the smoothing
    /// window's edges bent them by up to 41 us four seconds in.
    #[test]
    fn pressure_advance_stays_even_through_a_long_cruise() {
        let map = ClockMap::nominal(180_000_000);
        let mut tq = TrapQ::new();
        let start = 3_000_000_000u64;
        tq.append(&TrapMove {
            print_time: start,
            accel_t: 2.5 / 300.0,
            cruise_t: 4.78,
            decel_t: 2.5 / 300.0,
            start_pos: [0, 0, 0],
            axes_r: [1.0, 1.0, 0.0],
            start_v: 0.0,
            cruise_v: 2.5,
            accel: 300.0,
        });
        let mut st = Stepper::new(Kin::Extruder { pa: 0.04, hst: 0.02 }, 33_500_000_000, 3200, map);
        st.last_flush_time = start - 100_000_000;
        let mut rec = Rec(Vec::new(), 0);
        let mut flush = start;
        while flush < start + 6_000_000_000 {
            flush += 50_000_000;
            st.generate(&tq, flush, &mut rec).unwrap();
        }
        // 2.5 mm/s at 3200 / 33.5 mm steps: 753773 ticks of 180 MHz a step
        let even = 180_000_000.0 / (2.5 * 3200.0 / 33.5);
        for w in rec.0[100..rec.0.len() - 100].windows(2) {
            let d = (w[1].1 - w[0].1) as f64;
            assert!((d - even).abs() < 360.0, "a step {:.1} us off", (d - even) / 180.0);
        }
    }
}
