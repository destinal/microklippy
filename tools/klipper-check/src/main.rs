// klipper-check: microklippy's step generation against Klipper's own
// (klippy/chelper, compiled from a Klipper checkout by build.rs), on the same
// planned moves: the number of steps of each stepper, their directions and
// their times, and what each costs on this computer.
//
//     KLIPPER_DIR=/path/to/klipper cargo run --release [-- --bench]
//
// Klipper's chelper is Copyright (C) 2016-2021 Kevin O'Connor
// <kevin@koconnor.net> and Dmitry Butyugin, GPLv3.

use mkl_motion::itersolve::{shaper, Kin, Pulses, StepSink, Stepper};
use mkl_motion::lookahead::{Limits, LookAhead, Move};
use mkl_motion::trapq::{mm64_to_pos, Pos, TrapMove, TrapQ};
use mkl_time::ClockMap;
use std::ffi::{c_char, c_void};
use std::time::Instant;

type P = *mut c_void;

extern "C" {
    fn trapq_alloc() -> P;
    #[allow(clippy::too_many_arguments)]
    fn trapq_append(
        tq: P,
        print_time: f64,
        accel_t: f64,
        cruise_t: f64,
        decel_t: f64,
        sx: f64,
        sy: f64,
        sz: f64,
        rx: f64,
        ry: f64,
        rz: f64,
        start_v: f64,
        cruise_v: f64,
        accel: f64,
    );
    fn trapq_finalize_moves(tq: P, print_time: f64, clear_history_time: f64);
    fn cartesian_stepper_alloc(axis: c_char) -> P;
    fn corexy_stepper_alloc(kind: c_char) -> P;
    fn extruder_stepper_alloc() -> P;
    fn extruder_set_pressure_advance(sk: P, pa: f64, smooth_time: f64);
    fn input_shaper_alloc() -> P;
    fn input_shaper_set_sk(sk: P, orig: P) -> i32;
    fn input_shaper_set_shaper_params(sk: P, axis: c_char, n: i32, a: *const f64, t: *const f64) -> i32;
    fn itersolve_set_trapq(sk: P, tq: P);
    fn itersolve_set_stepcompress(sk: P, sc: P, step_dist: f64);
    fn itersolve_set_position(sk: P, x: f64, y: f64, z: f64);
    fn itersolve_generate_steps(sk: P, flush_time: f64) -> i32;
    fn rec_alloc(freq: f64) -> P;
    fn rec_take(sc: P, clock: *mut u64, dir: *mut u8, max: usize) -> usize;
}

const FREQ: u64 = 180_000_000;
/// The largest step time difference allowed (Klipper's own step compression allows 25 us).
const LIMIT_US: f64 = 5.0;
const T0: u64 = 3_000_000_000; // the first move's print time, host ticks (3 s)

#[derive(Default)]
struct Rec(Vec<(u8, u64)>, u8);

impl StepSink for Rec {
    fn step_dir(&self) -> u8 {
        self.1
    }
    fn append(&mut self, sdir: u8, clock: u64) -> Result<(), &'static str> {
        self.0.push((sdir, clock));
        self.1 = sdir;
        Ok(())
    }
    fn commit(&mut self) -> Result<(), &'static str> {
        Ok(())
    }
}

/// A print-like path: perimeters of short segments around circles, straight infill, travels and
/// retractions, planned by microklippy's look-ahead. Moves with their print times (ticks).
fn planned(scale: usize) -> Vec<(u64, Move)> {
    let lim = Limits::new(300.0, 3000.0, 5.0, 0.5);
    let mut la = LookAhead::new();
    let mut out = Vec::new();
    let mut pos = [mm64_to_pos(100.0), mm64_to_pos(100.0), mm64_to_pos(0.2), 0];
    let e_per_mm = 0.033;
    let mut t = T0;
    let mut take = |moves: Vec<Move>, out: &mut Vec<(u64, Move)>| {
        for m in moves {
            out.push((t, m.clone()));
            t += mkl_motion::trapq::part_ticks(m.accel_t)
                + mkl_motion::trapq::part_ticks(m.cruise_t)
                + mkl_motion::trapq::part_ticks(m.decel_t);
        }
    };
    let mut go = |to: [f64; 3], e: f64, speed: f32, la: &mut LookAhead, out: &mut Vec<(u64, Move)>| {
        let mut end = pos;
        for a in 0..3 {
            end[a] = mm64_to_pos(to[a]);
        }
        end[3] = pos[3] + mm64_to_pos(e);
        let m = Move::new(&lim, pos, end, speed);
        if m.move_d == 0.0 {
            return;
        }
        let ev2 = if la.queue.last().is_some_and(|p| m.axes_r[3] != p.axes_r[3]) {
            let d = (m.axes_r[3] - la.queue.last().unwrap().axes_r[3]).abs();
            (1.0 / d) * (1.0 / d)
        } else {
            m.max_cruise_v2
        };
        pos = end;
        take(la.add_move(m, ev2), out);
    };
    let mut n = 0;
    while n < scale {
        for (cx, cy, r, speed) in [
            (100.0, 100.0, 20.0, 150.0f32),
            (110.0, 95.0, 6.0, 60.0),
            (90.0, 110.0, 35.0, 250.0),
        ] {
            let segs = (r * 12.0) as usize;
            go([cx + r, cy, 0.2], 0.0, 300.0, &mut la, &mut out);
            go([cx + r, cy, 0.2], 0.8, 30.0, &mut la, &mut out); // unretract
            for k in 1..=segs {
                let a = k as f64 / segs as f64 * std::f64::consts::TAU;
                let seg_len = 2.0 * std::f64::consts::PI * r / segs as f64;
                go(
                    [cx + r * a.cos(), cy + r * a.sin(), 0.2],
                    seg_len * e_per_mm,
                    speed,
                    &mut la,
                    &mut out,
                );
            }
            go([cx + r, cy, 0.2], -0.8, 30.0, &mut la, &mut out); // retract
        }
        // infill zig-zag
        for k in 0..20 {
            let y = 80.0 + k as f64 * 2.0;
            let (x0, x1) = if k % 2 == 0 { (80.0, 120.0) } else { (120.0, 80.0) };
            go([x0, y, 0.2], 0.0, 300.0, &mut la, &mut out);
            go([x1, y, 0.2], 40.0 * e_per_mm, 200.0, &mut la, &mut out);
        }
        go([100.0, 100.0, 0.4], 0.0, 10.0, &mut la, &mut out);
        n += 1;
    }
    take(la.flush(false), &mut out);
    out
}

struct Case {
    name: &'static str,
    kin: Kin,
    rd_mm: f64,
    sx: Option<(&'static str, f64)>,
    sy: Option<(&'static str, f64)>,
}

fn pulses(s: Option<(&str, f64)>) -> (Pulses, Vec<f64>, Vec<f64>) {
    match s {
        None => (Pulses::default(), vec![], vec![]),
        Some((k, f)) => {
            let (a, t) = shaper(k, f, 0.1).unwrap();
            (Pulses::new(&a, &t).unwrap(), a, t)
        }
    }
}

struct Outcome {
    mine: Vec<(u8, u64)>,
    klipper: Vec<(u8, u64)>,
    mine_ns: f64,
    klipper_ns: f64,
}

fn run(case: &Case, moves: &[(u64, Move)]) -> Outcome {
    let map = ClockMap::nominal(FREQ);
    let spr = 3200i64;
    let rd_pm = mm64_to_pos(case.rd_mm);
    let extruder = matches!(case.kin, Kin::Extruder { .. });
    // the moves into both queues: the toolhead's, or the extruder's (extruder.move())
    let mut tq = TrapQ::new();
    let ktq = unsafe { trapq_alloc() };
    let mut end_t = T0;
    for (t, m) in moves {
        let mut tm = TrapMove {
            print_time: *t,
            accel_t: m.accel_t,
            cruise_t: m.cruise_t,
            decel_t: m.decel_t,
            start_pos: [m.start_pos[0], m.start_pos[1], m.start_pos[2]],
            axes_r: [m.axes_r[0], m.axes_r[1], m.axes_r[2]],
            start_v: m.start_v,
            cruise_v: m.cruise_v,
            accel: m.accel,
        };
        if extruder {
            if m.axes_d[3] == 0.0 {
                continue;
            }
            let r = m.axes_r[3];
            let pa = r > 0.0 && (m.axes_d[0] != 0.0 || m.axes_d[1] != 0.0);
            tm.start_pos = [m.start_pos[3], 0, 0];
            tm.axes_r = [1.0, pa as u8 as f32, 0.0];
            tm.start_v = m.start_v * r;
            tm.cruise_v = m.cruise_v * r;
            tm.accel = m.accel * r;
        } else if !m.is_kinematic_move {
            continue;
        }
        end_t = tq.append(&tm);
        let mm = |p: Pos| p as f64 / 1e9;
        unsafe {
            trapq_append(
                ktq,
                *t as f64 / 1e9,
                tm.accel_t as f64,
                tm.cruise_t as f64,
                tm.decel_t as f64,
                mm(tm.start_pos[0]),
                mm(tm.start_pos[1]),
                mm(tm.start_pos[2]),
                tm.axes_r[0] as f64,
                tm.axes_r[1] as f64,
                tm.axes_r[2] as f64,
                tm.start_v as f64,
                tm.cruise_v as f64,
                tm.accel as f64,
            )
        };
    }
    let start = [moves[0].1.start_pos[0], moves[0].1.start_pos[1], moves[0].1.start_pos[2]];
    let start = if extruder { [moves[0].1.start_pos[3], 0, 0] } else { start };
    // the steppers
    let mut st = Stepper::new(case.kin, rd_pm, spr, map);
    let (px, ax, tx) = pulses(case.sx);
    let (py, ay, ty) = pulses(case.sy);
    st.set_shaper(0, px);
    st.set_shaper(1, py);
    st.set_position(start);
    let step_dist = case.rd_mm / spr as f64;
    let rec = unsafe { rec_alloc(FREQ as f64) };
    let sk = unsafe {
        let sk = match case.kin {
            Kin::Axis(a) => cartesian_stepper_alloc(b"xyz"[a] as c_char),
            Kin::CoreXyPlus => corexy_stepper_alloc(b'+' as c_char),
            Kin::CoreXyMinus => corexy_stepper_alloc(b'-' as c_char),
            Kin::Extruder { pa, hst } => {
                let sk = extruder_stepper_alloc();
                extruder_set_pressure_advance(sk, pa as f64, 2.0 * hst as f64);
                sk
            }
        };
        itersolve_set_trapq(sk, ktq);
        itersolve_set_stepcompress(sk, rec, step_dist);
        let mm = |p: Pos| p as f64 / 1e9;
        itersolve_set_position(sk, mm(start[0]), mm(start[1]), mm(start[2]));
        if case.sx.is_some() || case.sy.is_some() {
            let is = input_shaper_alloc();
            assert!(input_shaper_set_sk(is, sk) == 0);
            itersolve_set_trapq(is, ktq);
            itersolve_set_stepcompress(is, rec, step_dist);
            if case.sx.is_some() {
                input_shaper_set_shaper_params(is, b'x' as c_char, ax.len() as i32, ax.as_ptr(), tx.as_ptr());
            }
            if case.sy.is_some() {
                input_shaper_set_shaper_params(is, b'y' as c_char, ay.len() as i32, ay.as_ptr(), ty.as_ptr());
            }
            is
        } else {
            sk
        }
    };
    let mut buf_c = vec![0u64; 1 << 20];
    let mut buf_d = vec![0u8; 1 << 20];
    // flushed as the toolhead does, in pieces, the queue freed behind
    let mut mine = Rec::default();
    let mut klipper = Vec::new();
    let (mut mine_t, mut k_t) = (0f64, 0f64);
    // (both start where a toolhead's steppers would: flushed up to just before the first move)
    let mut flush = T0 - 500_000_000;
    st.generate(&tq, flush, &mut Rec::default()).unwrap();
    unsafe {
        itersolve_generate_steps(sk, flush as f64 / 1e9);
        rec_take(rec, buf_c.as_mut_ptr(), buf_d.as_mut_ptr(), buf_c.len());
    }
    let last = end_t + 500_000_000;
    while flush < last {
        flush = (flush + 50_000_000).min(last);
        let a = Instant::now();
        st.generate(&tq, flush, &mut mine).unwrap();
        mine_t += a.elapsed().as_secs_f64();
        let a = Instant::now();
        assert_eq!(unsafe { itersolve_generate_steps(sk, flush as f64 / 1e9) }, 0);
        k_t += a.elapsed().as_secs_f64();
        let n = unsafe { rec_take(rec, buf_c.as_mut_ptr(), buf_d.as_mut_ptr(), buf_c.len()) };
        klipper.extend((0..n).map(|i| (buf_d[i], buf_c[i])));
        let free = flush.saturating_sub(200_000_000);
        tq.finalize(free, 0);
        unsafe { trapq_finalize_moves(ktq, free as f64 / 1e9, 0.0) };
    }
    let n = mine.0.len().max(1) as f64;
    Outcome {
        mine_ns: mine_t * 1e9 / n,
        klipper_ns: k_t * 1e9 / klipper.len().max(1) as f64,
        mine: mine.0,
        klipper,
    }
}

/// Klipper's step+dir+step filter (stepcompress_append()): a step followed within 750 us by one
/// the other way cancels both - what reaches the board.
fn sds(steps: &[(u8, u64)]) -> Vec<(u8, u64)> {
    let window = FREQ * 750 / 1_000_000;
    let mut out = Vec::with_capacity(steps.len());
    let mut pending: Option<(u8, u64)> = None;
    for &(d, c) in steps {
        if let Some((pd, pc)) = pending {
            if d != pd && c.saturating_sub(pc) < window {
                pending = None;
                continue;
            }
            out.push((pd, pc));
        }
        pending = Some((d, c));
    }
    out.extend(pending);
    out
}

fn main() {
    let bench = std::env::args().any(|a| a == "--bench");
    let moves = planned(if bench { 20 } else { 2 });
    println!("{} moves planned", moves.len());
    let cases = [
        Case {
            name: "cartesian x",
            kin: Kin::Axis(0),
            rd_mm: 40.0,
            sx: None,
            sy: None,
        },
        Case {
            name: "cartesian y",
            kin: Kin::Axis(1),
            rd_mm: 40.0,
            sx: None,
            sy: None,
        },
        Case {
            name: "cartesian z",
            kin: Kin::Axis(2),
            rd_mm: 8.0,
            sx: None,
            sy: None,
        },
        Case {
            name: "cartesian x, zv 50 Hz",
            kin: Kin::Axis(0),
            rd_mm: 40.0,
            sx: Some(("zv", 50.0)),
            sy: None,
        },
        Case {
            name: "cartesian x, mzv 50 Hz",
            kin: Kin::Axis(0),
            rd_mm: 40.0,
            sx: Some(("mzv", 50.0)),
            sy: None,
        },
        Case {
            name: "cartesian y, ei 40 Hz",
            kin: Kin::Axis(1),
            rd_mm: 40.0,
            sx: None,
            sy: Some(("ei", 40.0)),
        },
        Case {
            name: "cartesian x, zvd 45 Hz",
            kin: Kin::Axis(0),
            rd_mm: 40.0,
            sx: Some(("zvd", 45.0)),
            sy: None,
        },
        Case {
            name: "cartesian x, 2hump_ei 50 Hz",
            kin: Kin::Axis(0),
            rd_mm: 40.0,
            sx: Some(("2hump_ei", 50.0)),
            sy: None,
        },
        Case {
            name: "cartesian y, 3hump_ei 60 Hz",
            kin: Kin::Axis(1),
            rd_mm: 40.0,
            sx: None,
            sy: Some(("3hump_ei", 60.0)),
        },
        Case {
            name: "corexy a",
            kin: Kin::CoreXyPlus,
            rd_mm: 40.0,
            sx: None,
            sy: None,
        },
        Case {
            name: "corexy b",
            kin: Kin::CoreXyMinus,
            rd_mm: 40.0,
            sx: None,
            sy: None,
        },
        Case {
            name: "corexy a, mzv 50 / ei 40 Hz",
            kin: Kin::CoreXyPlus,
            rd_mm: 40.0,
            sx: Some(("mzv", 50.0)),
            sy: Some(("ei", 40.0)),
        },
        Case {
            name: "corexy b, mzv 50 / ei 40 Hz",
            kin: Kin::CoreXyMinus,
            rd_mm: 40.0,
            sx: Some(("mzv", 50.0)),
            sy: Some(("ei", 40.0)),
        },
        Case {
            name: "extruder",
            kin: Kin::Extruder { pa: 0.0, hst: 0.0 },
            rd_mm: 33.5,
            sx: None,
            sy: None,
        },
        Case {
            name: "extruder, pa 0.04",
            kin: Kin::Extruder { pa: 0.04, hst: 0.02 },
            rd_mm: 33.5,
            sx: None,
            sy: None,
        },
        Case {
            name: "extruder, pa 0.4",
            kin: Kin::Extruder { pa: 0.4, hst: 0.02 },
            rd_mm: 33.5,
            sx: None,
            sy: None,
        },
    ];
    let mut bad = 0;
    println!(
        "{:<30} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8}",
        "stepper", "steps", "klipper", "dir diff", "max us", "p99.9 us", "ns/step", "klipper"
    );
    for c in &cases {
        let mut o = run(c, &moves);
        o.mine = sds(&o.mine);
        o.klipper = sds(&o.klipper);
        let same_n = o.mine.len() == o.klipper.len();
        let dirs = o.mine.iter().zip(&o.klipper).filter(|(a, b)| a.0 != b.0).count();
        let mut diffs: Vec<u64> = o.mine.iter().zip(&o.klipper).map(|(a, b)| a.1.abs_diff(b.1)).collect();
        diffs.sort_unstable();
        let at = |q: f64| diffs.get(((diffs.len() as f64 - 1.0) * q) as usize).copied().unwrap_or(0) as f64 / FREQ as f64 * 1e6;
        let us = at(1.0);
        println!(
            "{:<30} {:>8} {:>8} {:>8} {:>8.3} {:>8.3} {:>8.1} {:>8.1}",
            c.name,
            o.mine.len(),
            o.klipper.len(),
            dirs,
            us,
            at(0.999),
            o.mine_ns,
            o.klipper_ns
        );
        if !same_n || dirs > 0 || us > LIMIT_US {
            bad += 1;
            // where they part
            if let Some(i) = o
                .mine
                .iter()
                .zip(&o.klipper)
                .position(|(a, b)| a.0 != b.0 || a.1.abs_diff(b.1) > 1800)
            {
                let lo = i.saturating_sub(3);
                println!("    first difference at step {i}:");
                for k in lo..(i + 4).min(o.mine.len()).min(o.klipper.len()) {
                    println!("      {k}: mine {:?} klipper {:?}", o.mine[k], o.klipper[k]);
                }
            }
        }
    }
    if bad > 0 {
        println!("RESULT: {bad} stepper(s) differ");
        std::process::exit(1);
    }
    println!("RESULT: SAME (step counts and directions identical, times within {LIMIT_US} us)");
}
