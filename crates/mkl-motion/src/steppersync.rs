// Orders the step commands of all steppers on one board and keeps them
// within the board's move queue.
//
// A port of the steppersync part of Klipper's klippy/chelper/stepcompress.c
// (Copyright (C) 2016-2021 Kevin O'Connor <kevin@koconnor.net>), GPLv3.

use crate::stepcompress::{QueuedCmd, StepCompress};
use alloc::vec;
use alloc::vec::Vec;

const MAX_CLOCK: u64 = 0x7fff_ffff_ffff_ffff;

pub struct StepperSync {
    /// When each of the board's move queue slots becomes free (a binary heap).
    move_clocks: Vec<u64>,
}

impl StepperSync {
    /// `move_num`: the board's move_count less the slots other objects reserve.
    pub fn new(move_num: usize) -> Self {
        StepperSync {
            move_clocks: vec![0; move_num.max(1)],
        }
    }

    fn heap_replace(&mut self, req_clock: u64) {
        let mc = &mut self.move_clocks;
        let nmc = mc.len();
        let mut pos = 0;
        loop {
            let c1 = 2 * pos + 1;
            let c2 = 2 * pos + 2;
            let c2c = if c2 < nmc { mc[c2] } else { u64::MAX };
            let c1c = if c1 < nmc { mc[c1] } else { u64::MAX };
            if req_clock <= c1c && req_clock <= c2c {
                mc[pos] = req_clock;
                break;
            }
            if c1c < c2c {
                mc[pos] = c1c;
                pos = c1;
            } else {
                mc[pos] = c2c;
                pos = c2;
            }
        }
    }

    /// Flushes every stepper up to `move_clock` and returns their commands in
    /// the order to send, each with min_clock set to when the board will
    /// have a free move slot for it (steppersync_flush()).
    pub fn flush(&mut self, steppers: &mut [&mut StepCompress], move_clock: u64) -> Result<Vec<QueuedCmd>, &'static str> {
        for sc in steppers.iter_mut() {
            sc.flush(move_clock)?;
        }
        let mut out = Vec::new();
        loop {
            let mut best: Option<usize> = None;
            let mut req_clock = MAX_CLOCK;
            for (i, sc) in steppers.iter().enumerate() {
                if let Some(m) = sc.msg_queue.front() {
                    if m.req_clock < req_clock {
                        best = Some(i);
                        req_clock = m.req_clock;
                    }
                }
            }
            let Some(i) = best else { break };
            let qm_min = steppers[i].msg_queue.front().unwrap().min_clock;
            if qm_min != 0 && req_clock > move_clock {
                break;
            }
            let next_avail = self.move_clocks[0];
            if qm_min != 0 {
                // min_clock marks a move queue command and holds when its slot frees
                self.heap_replace(qm_min);
            }
            let mut qm = steppers[i].msg_queue.pop_front().unwrap();
            qm.min_clock = next_avail;
            out.push(qm);
        }
        Ok(out)
    }
}
