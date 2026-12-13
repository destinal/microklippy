// Step compression: a list of step clocks into queue_step commands
// (interval, count, add) a board can run.
//
// A port of Klipper's klippy/chelper/stepcompress.c (Copyright (C) 2016-2021
// Kevin O'Connor <kevin@koconnor.net>), GPLv3. The arithmetic is unchanged
// so that the same step times give the same commands; the step times arrive
// as board clocks (u64) instead of print times in seconds.

use alloc::collections::VecDeque;
use alloc::vec::Vec;

/// Largest clock gap between two queued commands.
pub const CLOCK_DIFF_MAX: u64 = 3 << 28;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StepMove {
    pub interval: u32,
    pub count: u16,
    pub add: i16,
}

/// A command for the board's move queue, in the order it must be sent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StepCmd {
    QueueStep {
        oid: u8,
        interval: u32,
        count: u16,
        add: i16,
    },
    SetNextStepDir {
        oid: u8,
        dir: u8,
    },
    /// Any other command that must go out in order with the steps
    /// (reset_step_clock after homing), already encoded by the caller.
    Other(Vec<u8>),
}

#[derive(Debug, Clone)]
pub struct QueuedCmd {
    pub cmd: StepCmd,
    /// Non-zero: the command takes a slot of the board's move queue, freed at this clock.
    pub min_clock: u64,
    pub req_clock: u64,
}

#[derive(Debug, Clone, Copy)]
struct History {
    first_clock: u64,
    last_clock: u64,
    start_position: i64,
    step_count: i32,
    interval: i32,
    add: i32,
}

#[derive(Debug)]
pub struct StepCompress {
    pub oid: u8,
    max_error: u32,
    queue: Vec<u32>,
    queue_pos: usize,
    last_step_clock: u64,
    pub msg_queue: VecDeque<QueuedCmd>,
    sdir: i8,
    invert_sdir: bool,
    next_step_clock: u64,
    next_step_dir: u8,
    last_position: i64,
    history: VecDeque<History>, // newest first
    /// Clock span of the step+dir+step filter (SDS_FILTER_TIME of the board clock).
    sds_filter_ticks: u64,
    /// Every step as it is queued (after the step+dir+step filter, before compression), when
    /// asked for: (clock, direction) - for comparing step generation with another host's.
    pub record: Option<Vec<(u64, u8)>>,
}

fn idiv_up(n: i32, d: i32) -> i32 {
    if n >= 0 {
        (n + d - 1) / d
    } else {
        n / d
    }
}

fn idiv_down(n: i32, d: i32) -> i32 {
    if n >= 0 {
        n / d
    } else {
        (n - d + 1) / d
    }
}

#[derive(Clone, Copy)]
struct Points {
    minp: i32,
    maxp: i32,
}

const QUADRATIC_DEV: i32 = 11;

impl StepCompress {
    /// `max_error`: clock ticks a step may be early (max_stepper_error);
    /// `sds_filter_ticks`: 0.75 ms of the board's clock.
    pub fn new(oid: u8, max_error: u32, sds_filter_ticks: u64) -> Self {
        StepCompress {
            oid,
            max_error,
            queue: Vec::new(),
            queue_pos: 0,
            last_step_clock: 0,
            msg_queue: VecDeque::new(),
            sdir: -1,
            invert_sdir: false,
            next_step_clock: 0,
            next_step_dir: 0,
            last_position: 0,
            history: VecDeque::new(),
            sds_filter_ticks,
            record: None,
        }
    }

    /// The compression tolerance from now on (clock ticks a step may be early): Klipper's
    /// stepcompress_fill() with another max_error (phase correction keeps its steps within 2 us).
    pub fn set_max_error(&mut self, max_error: u32) {
        self.max_error = max_error;
    }

    pub fn max_error(&self) -> u32 {
        self.max_error
    }

    pub fn set_invert_sdir(&mut self, invert: bool) {
        if invert != self.invert_sdir {
            self.invert_sdir = invert;
            if self.sdir >= 0 {
                self.sdir ^= 1;
            }
        }
    }

    pub fn last_step_clock(&self) -> u64 {
        self.last_step_clock
    }

    pub fn step_dir(&self) -> u8 {
        self.next_step_dir
    }

    fn minmax_point(&self, idx: usize) -> Points {
        let lsc = self.last_step_clock as u32;
        let point = self.queue[idx].wrapping_sub(lsc);
        let prevpoint = if idx > self.queue_pos {
            self.queue[idx - 1].wrapping_sub(lsc)
        } else {
            0
        };
        let mut max_error = point.wrapping_sub(prevpoint) / 2;
        if max_error > self.max_error {
            max_error = self.max_error;
        }
        Points {
            minp: point.wrapping_sub(max_error) as i32,
            maxp: point as i32,
        }
    }

    fn compress_bisect_add(&self) -> StepMove {
        let qlast = self.queue.len().min(self.queue_pos + 65535);
        let point = self.minmax_point(self.queue_pos);
        let mut outer_mininterval = point.minp;
        let mut outer_maxinterval = point.maxp;
        let mut add: i32 = 0;
        let mut minadd: i32 = -0x8000;
        let mut maxadd: i32 = 0x7fff;
        let (mut bestinterval, mut bestcount, mut bestadd, mut bestreach) = (0i32, 1i32, 1i32, i32::MIN);
        let (mut zerointerval, mut zerocount) = (0i32, 0i32);
        loop {
            // the longest valid sequence with this 'add'
            let mut nextpoint;
            let mut nextmininterval = outer_mininterval;
            let mut nextmaxinterval = outer_maxinterval;
            let mut interval = nextmaxinterval;
            let mut nextcount: i32 = 1;
            loop {
                nextcount += 1;
                if self.queue_pos + nextcount as usize > qlast {
                    let count = nextcount - 1;
                    return StepMove {
                        interval: interval as u32,
                        count: count as u16,
                        add: add as i16,
                    };
                }
                nextpoint = self.minmax_point(self.queue_pos + nextcount as usize - 1);
                let nextaddfactor = nextcount.wrapping_mul(nextcount - 1) / 2;
                let c = add.wrapping_mul(nextaddfactor);
                if nextmininterval.wrapping_mul(nextcount) < nextpoint.minp.wrapping_sub(c) {
                    nextmininterval = idiv_up(nextpoint.minp.wrapping_sub(c), nextcount);
                }
                if nextmaxinterval.wrapping_mul(nextcount) > nextpoint.maxp.wrapping_sub(c) {
                    nextmaxinterval = idiv_down(nextpoint.maxp.wrapping_sub(c), nextcount);
                }
                if nextmininterval > nextmaxinterval {
                    break;
                }
                interval = nextmaxinterval;
            }
            // the best sequence so far?
            let count = nextcount - 1;
            let addfactor = count.wrapping_mul(count - 1) / 2;
            let reach = add.wrapping_mul(addfactor).wrapping_add(interval.wrapping_mul(count));
            if reach > bestreach || (reach == bestreach && interval > bestinterval) {
                bestinterval = interval;
                bestcount = count;
                bestadd = add;
                bestreach = reach;
                if add == 0 {
                    zerointerval = interval;
                    zerocount = count;
                }
                if count > 0x200 {
                    break;
                }
            }
            // could a greater or lesser add extend the sequence?
            let nextaddfactor = nextcount.wrapping_mul(nextcount - 1) / 2;
            let nextreach = add.wrapping_mul(nextaddfactor).wrapping_add(interval.wrapping_mul(nextcount));
            if nextreach < nextpoint.minp {
                minadd = add + 1;
                outer_maxinterval = nextmaxinterval;
            } else {
                maxadd = add - 1;
                outer_mininterval = nextmininterval;
            }
            if count > 1 {
                let errdelta = (self.max_error as i32).wrapping_mul(QUADRATIC_DEV) / count.wrapping_mul(count);
                if minadd < add - errdelta {
                    minadd = add - errdelta;
                }
                if maxadd > add + errdelta {
                    maxadd = add + errdelta;
                }
            }
            let c = outer_maxinterval.wrapping_mul(nextcount);
            if minadd.wrapping_mul(nextaddfactor) < nextpoint.minp.wrapping_sub(c) {
                minadd = idiv_up(nextpoint.minp.wrapping_sub(c), nextaddfactor);
            }
            let c = outer_mininterval.wrapping_mul(nextcount);
            if maxadd.wrapping_mul(nextaddfactor) > nextpoint.maxp.wrapping_sub(c) {
                maxadd = idiv_down(nextpoint.maxp.wrapping_sub(c), nextaddfactor);
            }
            if minadd > maxadd {
                break;
            }
            add = maxadd - (maxadd - minadd) / 4;
        }
        if zerocount + zerocount / 16 >= bestcount {
            return StepMove {
                interval: zerointerval as u32,
                count: zerocount as u16,
                add: 0,
            };
        }
        StepMove {
            interval: bestinterval as u32,
            count: bestcount as u16,
            add: bestadd as i16,
        }
    }

    fn check_line(&self, m: StepMove) -> Result<(), &'static str> {
        if m.count == 0 || (m.interval == 0 && m.add == 0 && m.count > 1) || m.interval >= 0x8000_0000 {
            return Err("stepcompress: invalid sequence");
        }
        let mut interval = m.interval;
        let mut p: u32 = 0;
        for i in 0..m.count as usize {
            let pt = self.minmax_point(self.queue_pos + i);
            p = p.wrapping_add(interval);
            if (p as i32) < pt.minp || (p as i32) > pt.maxp {
                return Err("stepcompress: point not in range");
            }
            if interval >= 0x8000_0000 {
                return Err("stepcompress: interval overflow");
            }
            interval = interval.wrapping_add(m.add as i32 as u32);
        }
        Ok(())
    }

    fn add_move(&mut self, first_clock: u64, m: StepMove) {
        let addfactor = (m.count as i32) * (m.count as i32 - 1) / 2;
        let ticks = (m.add as i32).wrapping_mul(addfactor) as u32 as u64 + m.interval as u64 * (m.count as u64 - 1);
        let ticks = ticks as u32;
        let last_clock = first_clock + ticks as u64;
        let mut req_clock = self.last_step_clock;
        if m.count == 1 && first_clock >= self.last_step_clock + CLOCK_DIFF_MAX {
            req_clock = first_clock;
        }
        self.msg_queue.push_back(QueuedCmd {
            cmd: StepCmd::QueueStep {
                oid: self.oid,
                interval: m.interval,
                count: m.count,
                add: m.add,
            },
            min_clock: self.last_step_clock,
            req_clock,
        });
        self.last_step_clock = last_clock;
        let step_count = if self.sdir != 0 { m.count as i32 } else { -(m.count as i32) };
        self.history.push_front(History {
            first_clock,
            last_clock,
            start_position: self.last_position,
            step_count,
            interval: m.interval as i32,
            add: m.add as i32,
        });
        self.last_position += step_count as i64;
    }

    fn queue_flush(&mut self, move_clock: u64) -> Result<(), &'static str> {
        if self.queue_pos >= self.queue.len() {
            return Ok(());
        }
        while self.last_step_clock < move_clock {
            let m = self.compress_bisect_add();
            self.check_line(m)?;
            self.add_move(self.last_step_clock + m.interval as u64, m);
            if self.queue_pos + m.count as usize >= self.queue.len() {
                self.queue.clear();
                self.queue_pos = 0;
                break;
            }
            self.queue_pos += m.count as usize;
        }
        Ok(())
    }

    fn flush_far(&mut self, abs_step_clock: u64) {
        let m = StepMove {
            interval: (abs_step_clock - self.last_step_clock) as u32,
            count: 1,
            add: 0,
        };
        self.add_move(abs_step_clock, m);
    }

    fn set_next_step_dir(&mut self, sdir: u8) -> Result<(), &'static str> {
        if self.sdir == sdir as i8 {
            return Ok(());
        }
        self.queue_flush(u64::MAX)?;
        self.sdir = sdir as i8;
        self.msg_queue.push_back(QueuedCmd {
            cmd: StepCmd::SetNextStepDir {
                oid: self.oid,
                dir: sdir ^ self.invert_sdir as u8,
            },
            min_clock: 0,
            req_clock: self.last_step_clock,
        });
        Ok(())
    }

    fn queue_append(&mut self) -> Result<(), &'static str> {
        if let Some(r) = self.record.as_mut() {
            r.push((self.next_step_clock, self.next_step_dir));
        }
        if self.next_step_dir as i8 != self.sdir {
            self.set_next_step_dir(self.next_step_dir)?;
        }
        let step_clock = self.next_step_clock;
        if step_clock >= self.last_step_clock + CLOCK_DIFF_MAX {
            // far in the future: queue_append_far()
            self.next_step_clock = 0;
            self.queue_flush(step_clock - CLOCK_DIFF_MAX + 1)?;
            if step_clock >= self.last_step_clock + CLOCK_DIFF_MAX {
                self.flush_far(step_clock);
                return Ok(());
            }
            self.queue.push(step_clock as u32);
            return Ok(());
        }
        if self.queue.len() - self.queue_pos > 65535 + 2000 {
            // no point in keeping more than 64K steps in memory
            let flush = self.queue[self.queue.len() - 65535].wrapping_sub(self.last_step_clock as u32);
            self.queue_flush(self.last_step_clock + flush as u64)?;
        }
        if self.queue_pos > 4096 && self.queue_pos * 2 > self.queue.len() {
            self.queue.drain(..self.queue_pos);
            self.queue_pos = 0;
        }
        self.queue.push(step_clock as u32);
        self.next_step_clock = 0;
        Ok(())
    }

    /// Adds a step at `step_clock` in direction `sdir` (1: positive).
    /// A step back within the step+dir+step filter's time takes back the
    /// pending one instead, as Klipper does.
    pub fn append(&mut self, sdir: u8, step_clock: u64) -> Result<(), &'static str> {
        if self.next_step_clock != 0 {
            if sdir != self.next_step_dir {
                let diff = step_clock as i64 - self.next_step_clock as i64;
                if diff < self.sds_filter_ticks as i64 {
                    self.next_step_clock = 0;
                    self.next_step_dir = sdir;
                    return Ok(());
                }
            }
            self.queue_append()?;
        }
        self.next_step_clock = step_clock;
        self.next_step_dir = sdir;
        Ok(())
    }

    /// Takes the pending step as final (no rollback).
    pub fn commit(&mut self) -> Result<(), &'static str> {
        if self.next_step_clock != 0 {
            return self.queue_append();
        }
        Ok(())
    }

    /// Turns the steps before `move_clock` into commands.
    pub fn flush(&mut self, move_clock: u64) -> Result<(), &'static str> {
        if self.next_step_clock != 0 && move_clock >= self.next_step_clock {
            self.queue_append()?;
        }
        self.queue_flush(move_clock)
    }

    /// After homing: everything flushed and the step clock set back.
    pub fn reset(&mut self, last_step_clock: u64) -> Result<(), &'static str> {
        self.flush(u64::MAX)?;
        self.last_step_clock = last_step_clock;
        self.sdir = -1;
        Ok(())
    }

    pub fn set_last_position(&mut self, clock: u64, last_position: i64) -> Result<(), &'static str> {
        self.flush(u64::MAX)?;
        self.last_position = last_position;
        self.history.push_front(History {
            first_clock: clock,
            last_clock: clock,
            start_position: last_position,
            step_count: 0,
            interval: 0,
            add: 0,
        });
        Ok(())
    }

    /// The step position the board had at `clock` (stepcompress_find_past_position).
    pub fn find_past_position(&self, clock: u64) -> i64 {
        let mut last_position = self.last_position;
        for hs in &self.history {
            if clock < hs.first_clock {
                last_position = hs.start_position;
                continue;
            }
            if clock >= hs.last_clock {
                return hs.start_position + hs.step_count as i64;
            }
            let interval = hs.interval;
            let add = hs.add;
            let ticks = (clock - hs.first_clock) as i32 + interval;
            let offset = if add == 0 {
                ticks / interval
            } else {
                // the quadratic formula, as Klipper does (in single precision here)
                let a = 0.5 * add as f32;
                let b = interval as f32 - 0.5 * add as f32;
                let c = -(ticks as f32);
                ((libm::sqrtf(b * b - 4.0 * a * c) - b) / (2.0 * a)) as i32
            };
            return if hs.step_count < 0 {
                hs.start_position - offset as i64
            } else {
                hs.start_position + offset as i64
            };
        }
        last_position
    }

    /// Forgets history that ended before `end_clock`.
    pub fn expire_history(&mut self, end_clock: u64) {
        while let Some(h) = self.history.back() {
            if h.last_clock > end_clock {
                break;
            }
            self.history.pop_back();
        }
    }

    /// Queues a command to go out in order with the steps.
    pub fn queue_msg(&mut self, data: Vec<u8>) -> Result<(), &'static str> {
        self.flush(u64::MAX)?;
        self.msg_queue.push_back(QueuedCmd {
            cmd: StepCmd::Other(data),
            min_clock: 0,
            req_clock: self.last_step_clock,
        });
        Ok(())
    }

    /// Queues a command that takes a move queue slot until `req_clock`.
    pub fn queue_mq_msg(&mut self, req_clock: u64, data: Vec<u8>) -> Result<(), &'static str> {
        self.flush(u64::MAX)?;
        self.msg_queue.push_back(QueuedCmd {
            cmd: StepCmd::Other(data),
            min_clock: req_clock,
            req_clock,
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constant_rate_is_one_command() {
        let mut sc = StepCompress::new(0, 4500, 135_000);
        sc.reset(1_000_000).unwrap();
        for i in 1..=100u64 {
            sc.append(1, 1_000_000 + i * 45_000).unwrap();
        }
        sc.flush(u64::MAX).unwrap();
        let cmds: Vec<_> = sc.msg_queue.iter().map(|q| q.cmd.clone()).collect();
        assert_eq!(cmds[0], StepCmd::SetNextStepDir { oid: 0, dir: 1 });
        assert_eq!(
            cmds[1],
            StepCmd::QueueStep {
                oid: 0,
                interval: 45_000,
                count: 100,
                add: 0
            }
        );
        assert_eq!(sc.find_past_position(1_000_000 + 50 * 45_000 + 10), 50);
    }
}
