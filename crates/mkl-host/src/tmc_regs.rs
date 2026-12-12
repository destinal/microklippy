// The TMC2208/TMC2209 registers and their fields, and the field helper that
// packs and unpacks them.
//
// Follows Klipper's klippy/extras/tmc.py, tmc2208.py and tmc2209.py
// (Copyright (C) 2018-2019 Kevin O'Connor <kevin@koconnor.net>), GPLv3.

pub const REGISTERS: &[(&str, u8)] = &[
    ("GCONF", 0x00),
    ("GSTAT", 0x01),
    ("IFCNT", 0x02),
    ("SLAVECONF", 0x03),
    ("OTP_PROG", 0x04),
    ("OTP_READ", 0x05),
    ("IOIN", 0x06),
    ("FACTORY_CONF", 0x07),
    ("IHOLD_IRUN", 0x10),
    ("TPOWERDOWN", 0x11),
    ("TSTEP", 0x12),
    ("TPWMTHRS", 0x13),
    ("TCOOLTHRS", 0x14),
    ("VACTUAL", 0x22),
    ("SGTHRS", 0x40),
    ("SG_RESULT", 0x41),
    ("COOLCONF", 0x42),
    ("MSCNT", 0x6a),
    ("MSCURACT", 0x6b),
    ("CHOPCONF", 0x6c),
    ("DRV_STATUS", 0x6f),
    ("PWMCONF", 0x70),
    ("PWM_SCALE", 0x71),
    ("PWM_AUTO", 0x72),
];

pub const READ_REGISTERS: &[&str] = &[
    "GCONF",
    "GSTAT",
    "IFCNT",
    "OTP_READ",
    "IOIN",
    "FACTORY_CONF",
    "TSTEP",
    "MSCNT",
    "MSCURACT",
    "CHOPCONF",
    "DRV_STATUS",
    "PWMCONF",
    "PWM_SCALE",
    "PWM_AUTO",
    "SG_RESULT",
];

/// (register, field, mask) of the TMC2209.
pub const FIELDS: &[(&str, &str, u32)] = &[
    ("GCONF", "i_scale_analog", 0x01),
    ("GCONF", "internal_rsense", 0x01 << 1),
    ("GCONF", "en_spreadcycle", 0x01 << 2),
    ("GCONF", "shaft", 0x01 << 3),
    ("GCONF", "index_otpw", 0x01 << 4),
    ("GCONF", "index_step", 0x01 << 5),
    ("GCONF", "pdn_disable", 0x01 << 6),
    ("GCONF", "mstep_reg_select", 0x01 << 7),
    ("GCONF", "multistep_filt", 0x01 << 8),
    ("GCONF", "test_mode", 0x01 << 9),
    ("GSTAT", "reset", 0x01),
    ("GSTAT", "drv_err", 0x01 << 1),
    ("GSTAT", "uv_cp", 0x01 << 2),
    ("IFCNT", "ifcnt", 0xff),
    ("SLAVECONF", "senddelay", 0x0f << 8),
    ("OTP_PROG", "otpbit", 0x07),
    ("OTP_PROG", "otpbyte", 0x03 << 4),
    ("OTP_PROG", "otpmagic", 0xff << 8),
    ("OTP_READ", "otp_fclktrim", 0x1f),
    ("OTP_READ", "otp_ottrim", 0x01 << 5),
    ("OTP_READ", "otp_internalrsense", 0x01 << 6),
    ("OTP_READ", "otp_tbl", 0x01 << 7),
    ("OTP_READ", "otp_pwm_grad", 0x0f << 8),
    ("OTP_READ", "otp_pwm_autograd", 0x01 << 12),
    ("OTP_READ", "otp_tpwmthrs", 0x07 << 13),
    ("OTP_READ", "otp_pwm_ofs", 0x01 << 16),
    ("OTP_READ", "otp_pwm_reg", 0x01 << 17),
    ("OTP_READ", "otp_pwm_freq", 0x01 << 18),
    ("OTP_READ", "otp_iholddelay", 0x03 << 19),
    ("OTP_READ", "otp_ihold", 0x03 << 21),
    ("OTP_READ", "otp_en_spreadcycle", 0x01 << 23),
    ("IOIN", "enn", 0x01),
    ("IOIN", "ms1", 0x01 << 2),
    ("IOIN", "ms2", 0x01 << 3),
    ("IOIN", "diag", 0x01 << 4),
    ("IOIN", "pdn_uart", 0x01 << 6),
    ("IOIN", "step", 0x01 << 7),
    ("IOIN", "spread_en", 0x01 << 8),
    ("IOIN", "dir", 0x01 << 9),
    ("IOIN", "version", 0xff << 24),
    ("FACTORY_CONF", "fclktrim", 0x1f),
    ("FACTORY_CONF", "ottrim", 0x03 << 8),
    ("IHOLD_IRUN", "ihold", 0x1f),
    ("IHOLD_IRUN", "irun", 0x1f << 8),
    ("IHOLD_IRUN", "iholddelay", 0x0f << 16),
    ("TPOWERDOWN", "tpowerdown", 0xff),
    ("TSTEP", "tstep", 0xfffff),
    ("TPWMTHRS", "tpwmthrs", 0xfffff),
    ("TCOOLTHRS", "tcoolthrs", 0xfffff),
    ("VACTUAL", "vactual", 0xffffff),
    ("SGTHRS", "sgthrs", 0xff),
    ("SG_RESULT", "sg_result", 0x3ff),
    ("COOLCONF", "semin", 0x0f),
    ("COOLCONF", "seup", 0x03 << 5),
    ("COOLCONF", "semax", 0x0f << 8),
    ("COOLCONF", "sedn", 0x03 << 13),
    ("COOLCONF", "seimin", 0x01 << 15),
    ("MSCNT", "mscnt", 0x3ff),
    ("MSCURACT", "cur_a", 0x1ff),
    ("MSCURACT", "cur_b", 0x1ff << 16),
    ("CHOPCONF", "toff", 0x0f),
    ("CHOPCONF", "hstrt", 0x07 << 4),
    ("CHOPCONF", "hend", 0x0f << 7),
    ("CHOPCONF", "tbl", 0x03 << 15),
    ("CHOPCONF", "vsense", 0x01 << 17),
    ("CHOPCONF", "mres", 0x0f << 24),
    ("CHOPCONF", "intpol", 0x01 << 28),
    ("CHOPCONF", "dedge", 0x01 << 29),
    ("CHOPCONF", "diss2g", 0x01 << 30),
    ("CHOPCONF", "diss2vs", 0x01 << 31),
    ("DRV_STATUS", "otpw", 0x01),
    ("DRV_STATUS", "ot", 0x01 << 1),
    ("DRV_STATUS", "s2ga", 0x01 << 2),
    ("DRV_STATUS", "s2gb", 0x01 << 3),
    ("DRV_STATUS", "s2vsa", 0x01 << 4),
    ("DRV_STATUS", "s2vsb", 0x01 << 5),
    ("DRV_STATUS", "ola", 0x01 << 6),
    ("DRV_STATUS", "olb", 0x01 << 7),
    ("DRV_STATUS", "t120", 0x01 << 8),
    ("DRV_STATUS", "t143", 0x01 << 9),
    ("DRV_STATUS", "t150", 0x01 << 10),
    ("DRV_STATUS", "t157", 0x01 << 11),
    ("DRV_STATUS", "cs_actual", 0x1f << 16),
    ("DRV_STATUS", "stealth", 0x01 << 30),
    ("DRV_STATUS", "stst", 0x01 << 31),
    ("PWMCONF", "pwm_ofs", 0xff),
    ("PWMCONF", "pwm_grad", 0xff << 8),
    ("PWMCONF", "pwm_freq", 0x03 << 16),
    ("PWMCONF", "pwm_autoscale", 0x01 << 18),
    ("PWMCONF", "pwm_autograd", 0x01 << 19),
    ("PWMCONF", "freewheel", 0x03 << 20),
    ("PWMCONF", "pwm_reg", 0xf << 24),
    ("PWMCONF", "pwm_lim", 0xf << 28),
    ("PWM_SCALE", "pwm_scale_sum", 0xff),
    ("PWM_SCALE", "pwm_scale_auto", 0x1ff << 16),
    ("PWM_AUTO", "pwm_ofs_auto", 0xff),
    ("PWM_AUTO", "pwm_grad_auto", 0xff << 16),
];

pub const SIGNED_FIELDS: &[&str] = &["cur_a", "cur_b", "pwm_scale_auto"];

pub fn reg_addr(name: &str) -> Option<u8> {
    REGISTERS.iter().find(|(n, _)| *n == name).map(|(_, a)| *a)
}

/// FieldHelper: the register values to write, in the order they were first set.
#[derive(Debug, Clone, Default)]
pub struct Fields {
    pub registers: Vec<(String, u32)>,
}

fn find(field: &str) -> Option<(&'static str, u32)> {
    FIELDS.iter().find(|(_, f, _)| *f == field).map(|(r, _, m)| (*r, *m))
}

pub fn lookup_register(field: &str) -> Option<&'static str> {
    find(field).map(|(r, _)| r)
}

impl Fields {
    pub fn reg(&self, reg: &str) -> u32 {
        self.registers.iter().find(|(r, _)| r == reg).map(|(_, v)| *v).unwrap_or(0)
    }

    pub fn get_field(&self, field: &str, reg_value: Option<u32>) -> i64 {
        let Some((reg, mask)) = find(field) else { return 0 };
        let v = reg_value.unwrap_or_else(|| self.reg(reg));
        let fv = ((v & mask) >> mask.trailing_zeros()) as i64;
        if SIGNED_FIELDS.contains(&field) && ((v & mask) as u64) << 1 > mask as u64 {
            fv - (1i64 << (64 - fv.leading_zeros()))
        } else {
            fv
        }
    }

    /// set_field(): the register's new value (kept for the next init).
    pub fn set_field(&mut self, field: &str, value: i64) -> u32 {
        let Some((reg, mask)) = find(field) else { return 0 };
        let old = self.reg(reg);
        let new = (old & !mask) | (((value as u32) << mask.trailing_zeros()) & mask);
        if let Some(slot) = self.registers.iter_mut().find(|(r, _)| r == reg) {
            slot.1 = new;
        } else {
            self.registers.push((reg.to_string(), new));
        }
        new
    }

    pub fn max_value(field: &str) -> u32 {
        find(field).map(|(_, m)| m >> m.trailing_zeros()).unwrap_or(0)
    }

    /// pretty_format(): "NAME:      0000abcd field=value ...".
    pub fn pretty_format(&self, reg: &str, value: u32) -> String {
        let mut fields: Vec<(u32, &str)> = FIELDS
            .iter()
            .filter(|(r, _, _)| *r == reg)
            .map(|(_, f, m)| (*m, *f))
            .collect();
        fields.sort();
        let mut out = format!("{:<11} {:08x}", format!("{reg}:"), value);
        for (_, f) in fields {
            let v = self.get_field(f, Some(value));
            if v != 0 {
                out.push_str(&format!(" {f}={v}"));
            }
        }
        out
    }
}

/// tmc_uart's CRC-8 of a datagram.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in data {
        let mut b = b;
        for _ in 0..8 {
            if ((crc >> 7) ^ (b & 1)) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
            b >>= 1;
        }
    }
    crc
}

/// _add_serial_bits(): each byte with its start and stop bit, packed little-endian.
pub fn add_serial_bits(data: &[u8]) -> Vec<u8> {
    let mut out: u128 = 0;
    let mut pos: usize = 0;
    for &d in data {
        let b = ((d as u128) << 1) | 0x200;
        out |= b << pos;
        pos += 10;
    }
    (0..pos.div_ceil(8)).map(|i| ((out >> (i * 8)) & 0xff) as u8).collect()
}

pub fn encode_read(sync: u8, addr: u8, reg: u8) -> Vec<u8> {
    let mut msg = vec![sync, addr, reg];
    msg.push(crc8(&msg));
    add_serial_bits(&msg)
}

pub fn encode_write(sync: u8, addr: u8, reg: u8, val: u32) -> Vec<u8> {
    let mut msg = vec![
        sync,
        addr,
        reg,
        (val >> 24) as u8,
        (val >> 16) as u8,
        (val >> 8) as u8,
        val as u8,
    ];
    msg.push(crc8(&msg));
    add_serial_bits(&msg)
}

/// _decode_read(): the register value of a reply, if it checks out.
pub fn decode_read(reg: u8, data: &[u8]) -> Option<u32> {
    if data.len() != 10 {
        return None;
    }
    let mut mval: u128 = 0;
    for (i, &d) in data.iter().enumerate() {
        mval |= (d as u128) << (i * 8);
    }
    let val =
        ((((mval >> 31) & 0xff) << 24) | (((mval >> 41) & 0xff) << 16) | (((mval >> 51) & 0xff) << 8) | ((mval >> 61) & 0xff))
            as u32;
    if encode_write(0x05, 0xff, reg, val) != data {
        return None;
    }
    Some(val)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn datagram_round_trip() {
        let w = encode_write(0x05, 0xff, 0x6c, 0x1234_5678);
        assert_eq!(w.len(), 10);
        assert_eq!(decode_read(0x6c, &w), Some(0x1234_5678));
        assert_eq!(encode_read(0xf5, 3, 0x02).len(), 5);
    }

    #[test]
    fn fields() {
        let mut f = Fields::default();
        f.set_field("toff", 3);
        f.set_field("hstrt", 5);
        assert_eq!(f.reg("CHOPCONF"), 3 | (5 << 4));
        assert_eq!(f.get_field("hstrt", None), 5);
    }
}
