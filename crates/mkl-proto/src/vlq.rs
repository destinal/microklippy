// Klipper's variable-length quantities (klippy/msgproto.py PT_uint32).
//
// Derived from Klipper (Copyright (C) 2016-2024 Kevin O'Connor), GPLv3.

use alloc::vec::Vec;

/// Appends `v` in Klipper's VLQ form: 7 bits a byte, high bit set on all but
/// the last, sign carried by bits 5 and 6 of the first byte.
#[allow(clippy::manual_range_contains)] // written as in Klipper
pub fn encode(out: &mut Vec<u8>, v: i64) {
    if v >= 0xc00_0000 || v < -0x400_0000 {
        out.push(((v >> 28) & 0x7f) as u8 | 0x80);
    }
    if v >= 0x18_0000 || v < -0x8_0000 {
        out.push(((v >> 21) & 0x7f) as u8 | 0x80);
    }
    if v >= 0x3000 || v < -0x1000 {
        out.push(((v >> 14) & 0x7f) as u8 | 0x80);
    }
    if v >= 0x60 || v < -0x20 {
        out.push(((v >> 7) & 0x7f) as u8 | 0x80);
    }
    out.push((v & 0x7f) as u8);
}

/// Reads one VLQ at `pos`. Returns the value (sign-extended) and the next
/// position, or None if the data ends inside it.
pub fn decode(s: &[u8], mut pos: usize) -> Option<(i64, usize)> {
    let mut c = *s.get(pos)?;
    pos += 1;
    let mut v = (c & 0x7f) as i64;
    if c & 0x60 == 0x60 {
        v |= -0x20;
    }
    while c & 0x80 != 0 {
        c = *s.get(pos)?;
        pos += 1;
        v = (v << 7) | (c & 0x7f) as i64;
    }
    Some((v, pos))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[allow(clippy::manual_range_contains)]
    fn round_trip() {
        for &v in &[
            0i64,
            1,
            0x1f,
            0x20,
            0x5f,
            0x60,
            -1,
            -0x20,
            -0x21,
            45000,
            -8000,
            3324072726,
            0x7fff_ffff,
            -0x8000_0000,
        ] {
            let mut out = Vec::new();
            encode(&mut out, v);
            let (d, n) = decode(&out, 0).unwrap();
            assert_eq!(n, out.len());
            if v > 0x7fff_ffff || v < -0x8000_0000 {
                continue;
            }
            // unsigned values above 2^31 come back as negative 32-bit numbers, as in Klipper
            assert_eq!(d as i32 as i64, v as i32 as i64, "{v}");
        }
    }

    #[test]
    fn klipper_bytes() {
        // identify offset=0 count=40: id 1, then 0, then 40
        let mut out = Vec::new();
        encode(&mut out, 1);
        encode(&mut out, 0);
        encode(&mut out, 40);
        assert_eq!(out, [1, 0, 40]);
        let mut out = Vec::new();
        encode(&mut out, 1000);
        assert_eq!(out, [0x87, 0x68]);
    }
}
