// Motion for microklippy: everything that must keep running while the
// planner, the G-code and the network wait. No floating point beyond
// float32, no time beyond 64-bit host ticks.
//
// Parts are ported from Klipper's klippy/chelper (Copyright (C) 2016-2021
// Kevin O'Connor <kevin@koconnor.net>), GPLv3; each file says which.
#![no_std]
extern crate alloc;

pub mod itersolve;
pub mod lookahead;
pub mod phase;
pub mod shaper_defs;
pub mod stepcompress;
pub mod stepgen;
pub mod steppersync;
pub mod trapq;
