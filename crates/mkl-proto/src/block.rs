// Message blocks: length, sequence, payload, CRC16 and the sync byte.
//
// Derived from Klipper's klippy/chelper/msgblock.c (Copyright (C) 2016-2021
// Kevin O'Connor <kevin@koconnor.net>), GPLv3.

use alloc::vec::Vec;

pub const MESSAGE_MIN: usize = 5;
pub const MESSAGE_MAX: usize = 64;
pub const MESSAGE_HEADER_SIZE: usize = 2;
pub const MESSAGE_TRAILER_SIZE: usize = 3;
pub const MESSAGE_PAYLOAD_MAX: usize = MESSAGE_MAX - MESSAGE_MIN;
pub const MESSAGE_SEQ_MASK: u8 = 0x0f;
pub const MESSAGE_DEST: u8 = 0x10;
pub const MESSAGE_SYNC: u8 = 0x7e;

/// Klipper's CRC16-CCITT over the block's header and payload.
pub fn crc16_ccitt(buf: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in buf {
        let mut data = b ^ (crc & 0xff) as u8;
        data ^= (data & 0x0f) << 4;
        crc = (((data as u16) << 8) | (crc >> 8)) ^ ((data >> 4) as u16) ^ ((data as u16) << 3);
    }
    crc
}

/// A whole block around `payload` (at most MESSAGE_PAYLOAD_MAX bytes) with
/// sequence number `seq` (its low four bits are sent).
pub fn encode_block(seq: u64, payload: &[u8]) -> Vec<u8> {
    let len = payload.len() + MESSAGE_MIN;
    let mut out = Vec::with_capacity(len);
    out.push(len as u8);
    out.push(MESSAGE_DEST | (seq as u8 & MESSAGE_SEQ_MASK));
    out.extend_from_slice(payload);
    let crc = crc16_ccitt(&out);
    out.push((crc >> 8) as u8);
    out.push(crc as u8);
    out.push(MESSAGE_SYNC);
    out
}

/// Splits a byte stream into blocks, discarding noise up to the next sync
/// byte as msgblock_check() does.
#[derive(Default)]
pub struct BlockReader {
    buf: Vec<u8>,
    need_sync: bool,
    /// Bytes thrown away because they were not part of a valid block.
    pub invalid_bytes: u64,
}

impl BlockReader {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, data: &[u8]) {
        self.buf.extend_from_slice(data);
    }

    /// The next whole block (header to sync byte), if one is buffered.
    pub fn next_block(&mut self) -> Option<Vec<u8>> {
        loop {
            match self.check() {
                0 => return None,
                n if n > 0 => {
                    let n = n as usize;
                    let block: Vec<u8> = self.buf.drain(..n).collect();
                    return Some(block);
                }
                n => {
                    let n = (-n) as usize;
                    self.invalid_bytes += n as u64;
                    self.buf.drain(..n);
                }
            }
        }
    }

    fn check(&mut self) -> isize {
        let buf = &self.buf;
        if buf.len() < MESSAGE_MIN {
            return 0;
        }
        if !self.need_sync {
            let len = buf[0] as usize;
            let seq = buf[1];
            if (MESSAGE_MIN..=MESSAGE_MAX).contains(&len) && seq & !MESSAGE_SEQ_MASK == MESSAGE_DEST {
                if buf.len() < len {
                    return 0;
                }
                let crc = ((buf[len - 3] as u16) << 8) | buf[len - 2] as u16;
                if buf[len - 1] == MESSAGE_SYNC && crc == crc16_ccitt(&buf[..len - MESSAGE_TRAILER_SIZE]) {
                    return len as isize;
                }
            }
        }
        // discard up to and including the next sync byte
        match buf.iter().position(|&b| b == MESSAGE_SYNC) {
            Some(p) => {
                self.need_sync = false;
                -((p + 1) as isize)
            }
            None => {
                self.need_sync = true;
                -(buf.len() as isize)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identify_block_matches_klipper() {
        // the bytes Klipper sends for "identify offset=0 count=40" as the first block
        let b = encode_block(0, &[1, 0, 40]);
        assert_eq!(b[..5], [8, 0x10, 1, 0, 40]);
        assert_eq!(*b.last().unwrap(), MESSAGE_SYNC);
    }

    #[test]
    fn reader_skips_noise() {
        let mut r = BlockReader::new();
        let good = encode_block(3, &[5, 6, 7]);
        r.push(&[1, 2, 3, 0x7e]);
        r.push(&good);
        r.push(&good[..4]);
        assert_eq!(r.next_block().unwrap(), good);
        assert!(r.next_block().is_none());
        r.push(&good[4..]);
        assert_eq!(r.next_block().unwrap(), good);
        assert_eq!(r.invalid_bytes, 4);
    }

    #[test]
    fn ack_from_the_board() {
        // an empty block the board sends as an acknowledgement (seen: 05 10 9e 81 7e)
        let b = encode_block(0, &[]);
        assert_eq!(b, [5, 0x10, 0x9e, 0x81, 0x7e]);
    }
}
