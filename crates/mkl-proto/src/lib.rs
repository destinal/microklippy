// Klipper's MCU protocol: message blocks, parameter encoding and the data dictionary.
//
// Written from Klipper's klippy/msgproto.py and klippy/chelper/msgblock.c
// (Copyright (C) 2016-2024 Kevin O'Connor <kevin@koconnor.net>, GPLv3) and
// docs/Protocol.md. This file may be distributed under the terms of the GNU
// GPLv3 license.
#![no_std]
extern crate alloc;

pub mod block;
pub mod dict;
pub mod vlq;

pub use block::{crc16_ccitt, encode_block, BlockReader, MESSAGE_MAX, MESSAGE_MIN, MESSAGE_PAYLOAD_MAX};
pub use dict::{Dictionary, Error, Msg, MsgFormat, ParamType, Value};
