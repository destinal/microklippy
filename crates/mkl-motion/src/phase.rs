// Step-timing phase correction: a stepper's position shifted by the inverse of
// its motor's periodic error, so that the STEP pulses cancel the ripple of the
// motor's electrical cycle (harmonics H1, H2, H4 ... of four full steps).
//
//   position(t) = inner(t) + gain(|v|) * sum_h mag_h,dir(|v|) * sin(h*angle + pha_h,dir(|v|))
//   angle       = angle0 + k * (inner(t) - origin)            (electrical angle, rad)
//
// A port of phase_sk.c of klipper-phase-correction by tetsu97
// (https://github.com/tetsu97/klipper-phase-correction, v0.16.0, GPLv3), which
// follows Prusa's phase stepping (Prusa-Firmware-Buddy, GPLv3). The tables,
// the fades and the direction blend are the plugin's; the motor's velocity is
// the shaped motion's own derivative here (the plugin takes a backward
// difference over 20 us of the shaped position, which is the same but for a
// few microseconds around a change of acceleration).
//
// Floating point: float32, with the electrical angle reduced in integers first
// (the motor's position from its origin, modulo the electrical period, in pm).

use crate::trapq::Pos;
use alloc::vec::Vec;

/// Harmonic slots (the plugin's PS_MAXH).
pub const MAXH: usize = 8;
/// Speed points of a table (the plugin's PS_NSPD).
pub const NSPD: usize = 32;
const TWO_PI: f32 = core::f32::consts::TAU;
const LUT_BITS: u32 = 12;
const LUT_SIZE: usize = 1 << LUT_BITS;

/// One harmonic's correction over speed, one direction: (motor mm/s, magnitude mm, phase rad).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Table {
    pub points: Vec<(f32, f32, f32)>,
}

impl Table {
    /// Polar interpolation of the table at speed `av` (end values held).
    fn lookup(&self, av: f32) -> (f32, f32) {
        let t = &self.points;
        let n = t.len();
        if n == 0 {
            return (0.0, 0.0);
        }
        if n == 1 || av <= t[0].0 {
            return (t[0].1, t[0].2);
        }
        if av >= t[n - 1].0 {
            return (t[n - 1].1, t[n - 1].2);
        }
        // the first point at or above av (t[0] < av < t[n-1] here)
        let (mut j, mut hi) = (1usize, n - 1);
        while j < hi {
            let mid = (j + hi) / 2;
            if av > t[mid].0 {
                j = mid + 1;
            } else {
                hi = mid;
            }
        }
        let u = (av - t[j - 1].0) / (t[j].0 - t[j - 1].0);
        (t[j - 1].1 + u * (t[j].1 - t[j - 1].1), t[j - 1].2 + u * (t[j].2 - t[j - 1].2))
    }
}

/// A stepper's correction: its harmonics and tables, its angle reference and its fades.
#[derive(Debug, Clone, PartialEq)]
pub struct PhaseFilter {
    /// The harmonics, one per slot.
    pub harmonics: Vec<u8>,
    /// tables[dir][slot]: dir 0 the motor running backwards, 1 forwards.
    pub tables: [Vec<Table>; 2],
    /// The motor position (pm) at which the angle is `angle0`.
    pub origin: Pos,
    pub angle0: f32,
    /// rad per mm of motor travel, signed: the way the angle runs with the position.
    pub k: f32,
    /// The electrical period (pm): 2 pi / |k| in mm.
    pub period: Pos,
    /// Speeds (motor mm/s): zero below vmin, full from vfull; faded out from vfade0 to vfade1
    /// (none when vfade1 <= vfade0); the direction tables blended over +-vband.
    pub vmin: f32,
    pub vfull: f32,
    pub vfade0: f32,
    pub vfade1: f32,
    pub vband: f32,
    /// Homing and probing moves: no shift.
    pub mute: bool,
}

struct Lut([f32; LUT_SIZE + 1]);

fn lut() -> &'static Lut {
    // (built once; a static table needs no allocation and no lock on a single core)
    static mut TABLE: Lut = Lut([0.0; LUT_SIZE + 1]);
    static READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
    // SAFETY: the table is written once, with the same values by whoever writes it, before
    // READY is set; afterwards it is only read
    unsafe {
        let p = core::ptr::addr_of_mut!(TABLE);
        if !READY.load(core::sync::atomic::Ordering::Acquire) {
            for i in 0..=LUT_SIZE {
                (*p).0[i] = libm::sin(core::f64::consts::TAU * i as f64 / LUT_SIZE as f64) as f32;
            }
            READY.store(true, core::sync::atomic::Ordering::Release);
        }
        &*p
    }
}

/// sin(x) by a 4096-point table with linear interpolation (error below 3e-7 of the amplitude).
fn fast_sin(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    let u = x * (LUT_SIZE as f32 / TWO_PI);
    let f = libm::floorf(u);
    let i = (f as i64 & (LUT_SIZE as i64 - 1)) as usize;
    let fr = u - f;
    let t = &lut().0;
    t[i] + fr * (t[i + 1] - t[i])
}

fn smoothstep(u: f32) -> f32 {
    if u <= 0.0 {
        0.0
    } else if u >= 1.0 {
        1.0
    } else {
        u * u * (3.0 - 2.0 * u)
    }
}

impl PhaseFilter {
    /// The shift (mm) at motor position `r` (pm) + `rel` (mm) moving at `v` (motor mm/s, signed).
    pub fn shift(&self, r: Pos, rel: f32, v: f32) -> f32 {
        if self.mute {
            return 0.0;
        }
        let av = v.abs();
        // zero at standstill and below vmin, whatever the configuration (a NaN speed too)
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(av > self.vmin) || !av.is_finite() {
            return 0.0;
        }
        if self.vfade1 > self.vfade0 && av >= self.vfade1 {
            return 0.0;
        }
        let mut gain = 1.0;
        if self.vfull > self.vmin {
            gain = smoothstep((av - self.vmin) / (self.vfull - self.vmin));
        }
        if self.vfade1 > self.vfade0 {
            gain *= 1.0 - smoothstep((av - self.vfade0) / (self.vfade1 - self.vfade0));
        }
        if gain <= 0.0 {
            return 0.0;
        }
        let w = if self.vband > 0.0 {
            smoothstep((v + self.vband) / (2.0 * self.vband))
        } else if v > 0.0 {
            1.0
        } else {
            0.0
        };
        // the angle: the position from the origin modulo the period, exactly, then float32
        let p = self.period.max(1);
        let rem = (r - self.origin).rem_euclid(p);
        let rem_mm = (rem as f64 * 1e-9) as f32;
        let angle = self.angle0 + self.k * (rem_mm + rel);
        let mut s = 0.0f32;
        for (slot, &h) in self.harmonics.iter().enumerate() {
            let ha = h as f32 * angle;
            for d in 0..2 {
                let wd = if d == 1 { w } else { 1.0 - w };
                if wd <= 0.0 {
                    continue;
                }
                let Some(t) = self.tables[d].get(slot) else { continue };
                let (mag, pha) = t.lookup(av);
                if mag != 0.0 {
                    s += wd * mag * fast_sin(ha + pha);
                }
            }
        }
        gain * s
    }

    /// The tables at their limits (the plugin's helper refuses more).
    pub fn within_limits(&self) -> bool {
        self.harmonics.len() <= MAXH
            && self
                .tables
                .iter()
                .all(|d| d.len() <= MAXH && d.iter().all(|t| t.points.len() <= NSPD))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    fn filter() -> PhaseFilter {
        let t = |m: f32, p: f32| Table {
            points: vec![(10.0, m, p), (100.0, 2.0 * m, p + 0.5)],
        };
        PhaseFilter {
            harmonics: vec![1, 4],
            tables: [vec![t(0.001, 0.2), t(0.0005, -1.0)], vec![t(0.002, 0.3), t(0.0004, 1.0)]],
            origin: 0,
            angle0: 0.0,
            k: TWO_PI / 0.8,
            period: 800_000_000,
            vmin: 0.5,
            vfull: 2.4,
            vfade0: 105.0,
            vfade1: 125.0,
            vband: 2.4,
            mute: false,
        }
    }

    #[test]
    fn the_sine_table_is_close() {
        for i in 0..1000 {
            let x = -50.0 + i as f32 * 0.1;
            assert!((fast_sin(x) - libm::sinf(x)).abs() < 2e-5, "{x}");
        }
    }

    #[test]
    fn zero_at_standstill_and_when_muted() {
        let mut f = filter();
        assert_eq!(f.shift(123_456_789, 0.3, 0.0), 0.0);
        assert_eq!(f.shift(123_456_789, 0.3, 0.4), 0.0);
        assert!(f.shift(123_456_789, 0.3, 50.0) != 0.0);
        f.mute = true;
        assert_eq!(f.shift(123_456_789, 0.3, 50.0), 0.0);
    }

    #[test]
    fn the_shift_as_the_plugins_formula() {
        // forwards at 55 mm/s, well clear of the fades: the forward tables alone
        let f = filter();
        let (r, rel, v) = (1_234_567_890i64, 0.123f32, 55.0f32);
        let pos = (r as f64 * 1e-9) + rel as f64;
        let angle = (core::f64::consts::TAU / 0.8) * pos;
        let u = (55.0 - 10.0) / 90.0;
        let (m1, p1) = (0.002 + u * 0.002, 0.3 + u * 0.5);
        let (m4, p4) = (0.0004 + u * 0.0004, 1.0 + u * 0.5);
        let want = m1 * libm::sin(angle + p1) + m4 * libm::sin(4.0 * angle + p4);
        let got = f.shift(r, rel, v) as f64;
        assert!((got - want).abs() < 2e-7, "{got} {want}");
        // backwards: the other tables
        let back = f.shift(r, rel, -v) as f64;
        let (m1, p1) = (0.001 + u * 0.001, 0.2 + u * 0.5);
        let (m4, p4) = (0.0005 + u * 0.0005, -1.0 + u * 0.5);
        let want = m1 * libm::sin(angle + p1) + m4 * libm::sin(4.0 * angle + p4);
        assert!((back - want).abs() < 2e-7, "{back} {want}");
    }

    #[test]
    fn faded_out_above_the_top_speed() {
        let f = filter();
        assert_eq!(f.shift(0, 0.1, 130.0), 0.0);
        assert!(f.shift(0, 0.1, 110.0).abs() < f.shift(0, 0.1, 100.0).abs() + 1e-9);
    }
}
