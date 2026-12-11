// mkl-bench: what microklippy's motion core costs per step - the step
// solver (itersolve) and the step compressor - for each kind of stepper,
// with and without input shaping and pressure advance.
//
// On the desktop: `cargo run --release` times every case.
// On a board's processor, under QEMU's user-mode emulator, one case at a
// time: `mkl-bench CASE MODE` (MODE 0: planning only, 1: and step
// generation, 2: and step compression) exits after printing its counts, so
// that the instructions of each part are the difference between two runs
// (tools/count-insns.sh).
//
// This file is part of microklippy and may be distributed under the terms
// of the GNU GPLv3 license.
#![cfg_attr(target_os = "none", no_std, no_main)]
#![cfg_attr(target_arch = "xtensa", feature(asm_experimental_arch))]

extern crate alloc;

use alloc::vec::Vec;
use mkl_motion::itersolve::{shaper, Kin, Pulses, StepSink, Stepper};
use mkl_motion::lookahead::{Limits, LookAhead, Move};
use mkl_motion::stepcompress::StepCompress;
use mkl_motion::trapq::{mm64_to_pos, part_ticks, Pos, TrapMove, TrapQ};
use mkl_time::ClockMap;

const FREQ: u64 = 180_000_000;
const T0: u64 = 3_000_000_000;

/// Counts steps (and a checksum of their clocks) without keeping them.
struct Count {
    n: u64,
    sum: u64,
    dir: u8,
}

impl StepSink for Count {
    fn step_dir(&self) -> u8 {
        self.dir
    }
    fn append(&mut self, sdir: u8, clock: u64) -> Result<(), &'static str> {
        self.n += 1;
        self.sum = self.sum.wrapping_mul(31).wrapping_add(clock);
        self.dir = sdir;
        Ok(())
    }
    fn commit(&mut self) -> Result<(), &'static str> {
        Ok(())
    }
}

/// Into the step compressor (and counted).
struct Compress {
    sc: StepCompress,
    n: u64,
}

impl StepSink for Compress {
    fn step_dir(&self) -> u8 {
        self.sc.step_dir()
    }
    fn append(&mut self, sdir: u8, clock: u64) -> Result<(), &'static str> {
        self.n += 1;
        self.sc.append(sdir, clock)
    }
    fn commit(&mut self) -> Result<(), &'static str> {
        self.sc.commit()
    }
}

/// A print-like path planned by the look-ahead: perimeters of short segments around circles,
/// zig-zag infill, travels and retractions. (print time, move)
fn planned(scale: usize) -> Vec<(u64, Move)> {
    let lim = Limits::new(300.0, 3000.0, 5.0, 0.5);
    let mut la = LookAhead::new();
    let mut out = Vec::new();
    let mut pos = [mm64_to_pos(100.0), mm64_to_pos(100.0), mm64_to_pos(0.2), 0];
    let mut t = T0;
    let take = |moves: Vec<Move>, out: &mut Vec<(u64, Move)>, t: &mut u64| {
        for m in moves {
            out.push((*t, m.clone()));
            *t += part_ticks(m.accel_t) + part_ticks(m.cruise_t) + part_ticks(m.decel_t);
        }
    };
    let mut go = |to: [f32; 3], e: f32, speed: f32, la: &mut LookAhead, out: &mut Vec<(u64, Move)>, t: &mut u64| {
        let mut end = pos;
        for a in 0..3 {
            end[a] = mm64_to_pos(to[a] as f64);
        }
        end[3] = pos[3] + mm64_to_pos(e as f64);
        let m = Move::new(&lim, pos, end, speed);
        if m.move_d == 0.0 {
            return;
        }
        let ev2 = match la.queue.last() {
            Some(p) if m.axes_r[3] != p.axes_r[3] => {
                let d = (m.axes_r[3] - p.axes_r[3]).abs();
                (1.0 / d) * (1.0 / d)
            }
            _ => m.max_cruise_v2,
        };
        pos = end;
        let done = la.add_move(m, ev2);
        take(done, out, t);
    };
    let e_per_mm = 0.033f32;
    for _ in 0..scale {
        for (cx, cy, r, speed) in [(100.0f32, 100.0f32, 10.0f32, 150.0f32), (106.0, 97.0, 4.0, 60.0)] {
            let segs = (r * 12.0) as usize;
            go([cx + r, cy, 0.2], 0.0, 300.0, &mut la, &mut out, &mut t);
            go([cx + r, cy, 0.2], 0.8, 30.0, &mut la, &mut out, &mut t);
            for k in 1..=segs {
                let a = k as f32 / segs as f32 * core::f32::consts::TAU;
                let seg_len = 2.0 * core::f32::consts::PI * r / segs as f32;
                go(
                    [cx + r * libm::cosf(a), cy + r * libm::sinf(a), 0.2],
                    seg_len * e_per_mm,
                    speed,
                    &mut la,
                    &mut out,
                    &mut t,
                );
            }
            go([cx + r, cy, 0.2], -0.8, 30.0, &mut la, &mut out, &mut t);
        }
        for k in 0..6 {
            let y = 90.0 + k as f32 * 2.0;
            let (x0, x1) = if k % 2 == 0 { (90.0, 110.0) } else { (110.0, 90.0) };
            go([x0, y, 0.2], 0.0, 300.0, &mut la, &mut out, &mut t);
            go([x1, y, 0.2], 20.0 * e_per_mm, 200.0, &mut la, &mut out, &mut t);
        }
    }
    let rest = la.flush(false);
    take(rest, &mut out, &mut t);
    out
}

pub const CASES: [&str; 9] = [
    "cartesian x",
    "cartesian x, mzv 50 Hz",
    "cartesian x, ei 50 Hz",
    "cartesian x, 3hump_ei 50 Hz",
    "corexy a, mzv 50 / ei 40 Hz",
    "extruder",
    "extruder, pa 0.04",
    "extruder, pa 0.4",
    "cartesian x, mzv, + extruder pa 0.04",
];

fn pulses(kind: &str, f: f64) -> Pulses {
    let (a, t) = shaper(kind, f, 0.1).unwrap();
    Pulses::new(&a, &t).unwrap()
}

/// The steppers of a case.
fn steppers(case: usize) -> Vec<Stepper> {
    let map = ClockMap::nominal(FREQ);
    let xy = |kin| Stepper::new(kin, 40_000_000_000, 3200, map);
    let e = |pa: f32| {
        Stepper::new(
            Kin::Extruder {
                pa,
                hst: if pa > 0.0 { 0.02 } else { 0.0 },
            },
            33_500_000_000,
            3200,
            map,
        )
    };
    let mut v = match case {
        0..=3 => alloc::vec![xy(Kin::Axis(0))],
        4 => alloc::vec![xy(Kin::CoreXyPlus)],
        5 => alloc::vec![e(0.0)],
        6 => alloc::vec![e(0.04)],
        7 => alloc::vec![e(0.4)],
        _ => alloc::vec![xy(Kin::Axis(0)), e(0.04)],
    };
    match case {
        1 | 8 => v[0].set_shaper(0, pulses("mzv", 50.0)),
        2 => v[0].set_shaper(0, pulses("ei", 50.0)),
        3 => v[0].set_shaper(0, pulses("3hump_ei", 50.0)),
        4 => {
            v[0].set_shaper(0, pulses("mzv", 50.0));
            v[0].set_shaper(1, pulses("ei", 40.0));
        }
        _ => {}
    }
    v
}

/// Plans the moves, then (mode 1) generates the case's steps, (mode 2) and compresses them, as the
/// motion core does: flushed every 50 ms of print time, the queues freed behind. (moves, steps, checksum)
pub fn run(case: usize, mode: u32, scale: usize) -> (usize, u64, u64) {
    let moves = planned(scale);
    let mut tq = TrapQ::new();
    let mut eq = TrapQ::new();
    let mut end = T0;
    for (t, m) in &moves {
        let tm = TrapMove {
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
        if m.axes_d[3] != 0.0 {
            let r = m.axes_r[3];
            let pa = r > 0.0 && (m.axes_d[0] != 0.0 || m.axes_d[1] != 0.0);
            eq.append(&TrapMove {
                start_pos: [m.start_pos[3], 0, 0],
                axes_r: [1.0, pa as u8 as f32, 0.0],
                start_v: m.start_v * r,
                cruise_v: m.cruise_v * r,
                accel: m.accel * r,
                ..tm
            });
        }
        if m.is_kinematic_move {
            end = tq.append(&tm);
        }
    }
    if mode == 0 {
        return (moves.len(), 0, 0);
    }
    let mut sts = steppers(case);
    let start: [Pos; 4] = moves[0].1.start_pos;
    for s in sts.iter_mut() {
        let c = if matches!(s.kin, Kin::Extruder { .. }) {
            [start[3], 0, 0]
        } else {
            [start[0], start[1], start[2]]
        };
        s.set_position(c);
        s.last_flush_time = T0 - 500_000_000;
    }
    let (mut n, mut sum) = (0u64, 0u64);
    let mut counts: Vec<Count> = sts.iter().map(|_| Count { n: 0, sum: 0, dir: 0 }).collect();
    let mut comps: Vec<Compress> = sts
        .iter()
        .enumerate()
        .map(|(i, _)| Compress {
            sc: StepCompress::new(i as u8, 4500, 135_000),
            n: 0,
        })
        .collect();
    let mut flush = T0 - 500_000_000;
    let last = end + 500_000_000;
    while flush < last {
        flush = (flush + 50_000_000).min(last);
        for (i, s) in sts.iter_mut().enumerate() {
            let q = if matches!(s.kin, Kin::Extruder { .. }) { &eq } else { &tq };
            if mode == 1 {
                s.generate(q, flush, &mut counts[i]).unwrap();
            } else {
                s.generate(q, flush, &mut comps[i]).unwrap();
                let clock = ClockMap::nominal(FREQ).clock(flush);
                comps[i].sc.flush(clock).unwrap();
                sum = sum.wrapping_add(comps[i].sc.msg_queue.len() as u64);
                comps[i].sc.msg_queue.clear();
            }
        }
        let free = flush.saturating_sub(100_000_000);
        tq.finalize(free, 0);
        eq.finalize(free, 0);
    }
    for c in &counts {
        n += c.n;
        sum = sum.wrapping_add(c.sum);
    }
    for c in &comps {
        n += c.n;
    }
    (moves.len(), n, sum)
}

// ---- the desktop: every case timed

#[cfg(not(target_os = "none"))]
fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() >= 2 {
        let (m, n, s) = run(args[0].parse().unwrap(), args[1].parse().unwrap(), 1);
        println!("moves {m} steps {n} sum {s}");
        return;
    }
    let scale = 40;
    let best = |case: usize, mode: u32| {
        let mut b = f64::MAX;
        let mut r = (0, 0, 0);
        for _ in 0..5 {
            let t = std::time::Instant::now();
            r = run(case, mode, scale);
            b = b.min(t.elapsed().as_secs_f64());
        }
        (b, r)
    };
    let (plan, (moves, _, _)) = best(0, 0);
    println!(
        "{moves} moves planned ({:.0} ns a move, look-ahead and queues)",
        plan * 1e9 / moves as f64
    );
    println!(
        "{:<40} {:>9} {:>14} {:>16}",
        "case", "steps", "solver ns/step", "compressor ns/step"
    );
    for (case, name) in CASES.iter().enumerate() {
        let (g, (_, n, _)) = best(case, 1);
        let (c, _) = best(case, 2);
        println!(
            "{:<40} {:>9} {:>14.1} {:>16.1}",
            name,
            n,
            (g - plan) * 1e9 / n as f64,
            (c - g) * 1e9 / n as f64
        );
    }
}

// ---- a board's processor under QEMU's user-mode emulator: Linux's system calls, no library

#[cfg(target_os = "none")]
mod bare {
    use core::alloc::{GlobalAlloc, Layout};
    use core::sync::atomic::{AtomicUsize, Ordering};

    const HEAP: usize = 16 << 20;
    #[repr(align(16))]
    struct Heap([u8; HEAP]);
    static mut HEAP_MEM: Heap = Heap([0; HEAP]);
    static NEXT: AtomicUsize = AtomicUsize::new(0);

    /// Never frees: a run is short.
    struct Bump;
    unsafe impl GlobalAlloc for Bump {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            let base = core::ptr::addr_of_mut!(HEAP_MEM) as usize;
            let mut at = NEXT.load(Ordering::Relaxed);
            loop {
                let start = (base + at + l.align() - 1) & !(l.align() - 1);
                let next = start + l.size() - base;
                if next > HEAP {
                    return core::ptr::null_mut();
                }
                match NEXT.compare_exchange(at, next, Ordering::Relaxed, Ordering::Relaxed) {
                    Ok(_) => return start as *mut u8,
                    Err(n) => at = n,
                }
            }
        }
        unsafe fn dealloc(&self, _: *mut u8, _: Layout) {}
    }
    #[global_allocator]
    static A: Bump = Bump;

    #[cfg(target_arch = "riscv32")]
    pub fn syscall3(n: usize, a: usize, b: usize, c: usize) -> usize {
        let r;
        unsafe { core::arch::asm!("ecall", inlateout("a0") a => r, in("a1") b, in("a2") c, in("a7") n) };
        r
    }
    #[cfg(target_arch = "riscv32")]
    const SYS_WRITE: usize = 64;
    #[cfg(target_arch = "riscv32")]
    const SYS_EXIT: usize = 93;

    #[cfg(target_arch = "arm")]
    pub fn syscall3(n: usize, a: usize, b: usize, c: usize) -> usize {
        let r;
        // (r7 is the frame pointer: saved around the call)
        unsafe {
            core::arch::asm!("push {{r7}}", "mov r7, {n}", "svc 0", "pop {{r7}}", n = in(reg) n,
                             inlateout("r0") a => r, in("r1") b, in("r2") c)
        };
        r
    }
    #[cfg(target_arch = "arm")]
    const SYS_WRITE: usize = 4;
    #[cfg(target_arch = "arm")]
    const SYS_EXIT: usize = 1;

    // Xtensa Linux: the number in a2, the arguments in a6, a3, a4 (qemu-xtensa's user mode)
    #[cfg(target_arch = "xtensa")]
    pub fn syscall3(n: usize, a: usize, b: usize, c: usize) -> usize {
        let r;
        unsafe { core::arch::asm!("syscall", inlateout("a2") n => r, in("a6") a, in("a3") b, in("a4") c) };
        r
    }
    #[cfg(target_arch = "xtensa")]
    const SYS_WRITE: usize = 13;
    #[cfg(target_arch = "xtensa")]
    const SYS_EXIT: usize = 118;

    pub fn write(s: &[u8]) {
        syscall3(SYS_WRITE, 1, s.as_ptr() as usize, s.len());
    }

    pub fn exit(code: usize) -> ! {
        syscall3(SYS_EXIT, code, 0, 0);
        loop {}
    }

    pub fn num(mut v: u64, out: &mut [u8; 24]) -> &[u8] {
        let mut i = out.len();
        loop {
            i -= 1;
            out[i] = b'0' + (v % 10) as u8;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        &out[i..]
    }

    #[panic_handler]
    fn panic(_: &core::panic::PanicInfo) -> ! {
        write(b"panic\n");
        exit(101)
    }
}

/// The entry: argc and argv are on the stack (Linux's process start).
#[cfg(target_os = "none")]
#[no_mangle]
pub extern "C" fn entry(sp: *const usize) -> ! {
    let arg = |i: usize| -> usize {
        unsafe {
            let argc = *sp;
            if i >= argc {
                return 0;
            }
            let mut p = *sp.add(1 + i) as *const u8;
            let mut v = 0;
            while *p != 0 {
                v = v * 10 + (*p - b'0') as usize;
                p = p.add(1);
            }
            v
        }
    };
    let mut buf = [0u8; 24];
    bare::write(b"case ");
    bare::write(bare::num(arg(1) as u64, &mut buf));
    bare::write(b" mode ");
    bare::write(bare::num(arg(2) as u64, &mut buf));
    bare::write(b": ");
    let (m, n, s) = run(arg(1), arg(2) as u32, arg(3).max(1));
    for (label, v) in [(&b"moves "[..], m as u64), (&b" steps "[..], n), (&b" sum "[..], s)] {
        bare::write(label);
        bare::write(bare::num(v, &mut buf));
    }
    bare::write(b"\n");
    bare::exit(0)
}

#[cfg(all(target_os = "none", target_arch = "riscv32"))]
core::arch::global_asm!(
    ".section .text._start",
    ".global _start",
    "_start:",
    ".option push",
    ".option norelax",
    "la gp, __global_pointer$",
    ".option pop",
    "mv a0, sp",
    "andi sp, sp, -16",
    "call entry",
);

#[cfg(all(target_os = "none", target_arch = "arm"))]
core::arch::global_asm!(
    ".section .text._start",
    ".global _start",
    ".thumb_func",
    "_start:",
    "mov r0, sp",
    "bl entry",
);

#[cfg(all(target_os = "none", target_arch = "xtensa"))]
core::arch::global_asm!(
    ".section .text._start",
    ".global _start",
    ".align 4",
    "_start:",
    "mov a10, a1",
    "movi a0, 0",
    "call8 entry",
);
