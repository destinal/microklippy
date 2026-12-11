// Time in microklippy: a 64-bit count of a fixed host tick, and each board's
// clock related to it by integer offsets and rates.
//
// The clock synchronisation is derived from Klipper's klippy/clocksync.py
// (Copyright (C) 2016-2018 Kevin O'Connor <kevin@koconnor.net>), GPLv3,
// rewritten in integer arithmetic.
#![no_std]

/// Host ticks per second. One tick is one nanosecond on every platform; a
/// port maps its own timer onto it.
pub const HOST_HZ: u64 = 1_000_000_000;

/// A point on a timeline, in host ticks.
pub type Tick = u64;

/// Seconds (a configuration value) to host ticks.
pub fn secs(s: f64) -> u64 {
    (s * HOST_HZ as f64 + 0.5) as u64
}

/// Milliseconds to host ticks.
pub const fn ms(n: u64) -> u64 {
    n * (HOST_HZ / 1000)
}

pub const fn us(n: u64) -> u64 {
    n * (HOST_HZ / 1_000_000)
}

/// A straight line between host ticks and a board's clock:
/// clock = c0 + (t - t0) * num / den, all in integers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockMap {
    pub t0: u64,
    pub c0: u64,
    pub num: u64,
    pub den: u64,
}

impl ClockMap {
    /// The map of a clock that counts `hz` per second from t = 0, clock = 0.
    pub const fn nominal(hz: u64) -> Self {
        ClockMap {
            t0: 0,
            c0: 0,
            num: hz,
            den: HOST_HZ,
        }
    }

    /// The board clock at host tick t (rounded down, as Klipper's int()).
    pub fn clock(&self, t: u64) -> u64 {
        if t >= self.t0 {
            self.c0 + ((t - self.t0) as u128 * self.num as u128 / self.den as u128) as u64
        } else {
            let d = ((self.t0 - t) as u128 * self.num as u128).div_ceil(self.den as u128) as u64;
            self.c0.saturating_sub(d)
        }
    }

    /// Board ticks a host tick, with 64 bits of fraction (`clock_frac` and this give later clocks
    /// with multiplications only, exactly as `clock` would).
    pub fn rate_q64(&self) -> u128 {
        ((self.num as u128) << 64) / self.den as u128
    }

    /// The board clock at host tick t (as `clock`) and the fraction of a tick past it (64 bits).
    /// Later clocks: clock + ((frac + dt * rate_q64) >> 64).
    pub fn clock_frac(&self, t: u64) -> (u64, u64) {
        if t < self.t0 {
            return (self.clock(t), 0);
        }
        let r = (t - self.t0) as u128 * self.num as u128;
        let den = self.den as u128;
        (self.c0 + (r / den) as u64, (((r % den) << 64) / den) as u64)
    }

    /// The host tick of a board clock (rounded to the nearest tick).
    pub fn time(&self, clock: u64) -> u64 {
        let half = self.num as u128 / 2;
        if clock >= self.c0 {
            self.t0 + (((clock - self.c0) as u128 * self.den as u128 + half) / self.num as u128) as u64
        } else {
            self.t0
                .saturating_sub((((self.c0 - clock) as u128 * self.den as u128 + half) / self.num as u128) as u64)
        }
    }

    /// A duration in host ticks as board clock ticks.
    pub fn ticks(&self, dt: u64) -> u64 {
        (dt as u128 * self.num as u128 / self.den as u128) as u64
    }

    /// Clock ticks per second, rounded.
    pub fn hz(&self) -> u64 {
        ((self.num as u128 * HOST_HZ as u128 + self.den as u128 / 2) / self.den as u128) as u64
    }
}

fn isqrt(v: u128) -> u128 {
    if v < 2 {
        return v;
    }
    // Newton's method from a power of two above the root
    let bits = 128 - v.leading_zeros();
    let mut x = 1u128 << bits.div_ceil(2);
    loop {
        let y = (x + v / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}

/// Klipper's estimate of a board's clock against host time: the clock at a
/// host instant, and the clock rate as a ratio of two integers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockEstimate {
    /// Host tick of the sample.
    pub t: u64,
    pub clock: i128,
    /// Clock ticks per host tick: num / den.
    pub num: i128,
    pub den: i128,
}

impl ClockEstimate {
    pub fn valid(&self) -> bool {
        self.num > 0 && self.den > 0
    }

    /// The board clock at host tick t.
    pub fn clock_at(&self, t: u64) -> i128 {
        if !self.valid() {
            return self.clock;
        }
        self.clock + (t as i128 - self.t as i128) * self.num / self.den
    }

    /// The host tick at which the board's clock reaches `clock`.
    pub fn time_of(&self, clock: i128) -> u64 {
        if !self.valid() {
            return self.t;
        }
        let dt = (clock - self.clock) * self.den / self.num;
        (self.t as i128 + dt).max(0) as u64
    }

    /// The measured clock rate in Hz.
    pub fn hz(&self) -> f64 {
        if !self.valid() {
            return 0.0;
        }
        self.num as f64 / self.den as f64 * HOST_HZ as f64
    }
}

// Fixed-point scale of the running averages.
const S: i128 = 1 << 16;
// Klipper's DECAY = 1/30
const DECAY_DIV: i128 = 30;
// RTT_AGE = .000010 / (60*60): the allowance grows 10 us an hour
const RTT_AGE_DIV: i128 = 360_000_000;
// TRANSMIT_EXTRA = .001 s
const TRANSMIT_EXTRA: u64 = 1_000_000;

/// What the transport needs to know when a board clock arrives (serialqueue's
/// clock_estimate: est_freq, conv_time, conv_clock, last_clock).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TransportEstimate {
    pub conv_time: u64,
    pub conv_clock: i128,
    pub num: i128,
    pub den: i128,
    pub last_clock: u64,
}

impl TransportEstimate {
    pub fn valid(&self) -> bool {
        self.num > 0 && self.den > 0
    }

    /// clock_from_time(): the board clock at host tick t.
    pub fn clock_at(&self, t: u64) -> i128 {
        self.conv_clock + (t as i128 - self.conv_time as i128) * self.num / self.den.max(1)
    }

    /// Host ticks for `clocks` board ticks.
    pub fn time_for(&self, clocks: i128) -> i128 {
        if !self.valid() {
            return 0;
        }
        clocks * self.den / self.num
    }
}

/// Clock synchronisation with one board: a decaying linear regression of the
/// board's clock against the host time its query was sent (clocksync.py).
#[derive(Debug, Clone)]
pub struct ClockSync {
    /// The board's nominal clock rate (CLOCK_FREQ) in Hz.
    pub mcu_freq: u64,
    pub last_clock: u64,
    min_half_rtt: i128,
    min_rtt_time: i128,
    time_avg: i128,  // ns * S
    clock_avg: i128, // ticks * S
    time_variance: i128,
    clock_covariance: i128,
    prediction_variance: i128,
    last_prediction_time: i128,
    est: ClockEstimate,
    transport: TransportEstimate,
    pub samples: u64,
    pub ignored: u64,
    pub resets: u64,
}

impl ClockSync {
    /// Starts from the board's uptime answer: `clock64` read when the query
    /// sent at `sent` came back.
    pub fn new(mcu_freq: u64, clock64: u64, sent: u64) -> Self {
        let pv = (mcu_freq as i128 / 1000) * (mcu_freq as i128 / 1000);
        ClockSync {
            mcu_freq,
            last_clock: clock64,
            min_half_rtt: i128::MAX / 4,
            min_rtt_time: 0,
            time_avg: sent as i128 * S,
            clock_avg: clock64 as i128 * S,
            time_variance: 0,
            clock_covariance: 0,
            prediction_variance: pv,
            last_prediction_time: 0,
            est: ClockEstimate {
                t: sent,
                clock: clock64 as i128,
                num: mcu_freq as i128,
                den: HOST_HZ as i128,
            },
            transport: TransportEstimate::default(),
            samples: 0,
            ignored: 0,
            resets: 0,
        }
    }

    /// Extends a 32-bit clock to 64 bits near the last one seen (clock32_to_clock64).
    pub fn clock32_to_clock64(&self, clock32: u32) -> u64 {
        let diff = (clock32.wrapping_sub(self.last_clock as u32)) as i32 as i64;
        (self.last_clock as i64 + diff) as u64
    }

    /// Forgets the outlier test's last prediction (the connect loop does this
    /// before each of its first queries).
    pub fn forget_prediction(&mut self) {
        self.last_prediction_time = -9999 * HOST_HZ as i128;
    }

    /// A clock answer: the 32-bit clock, the host tick its query was sent
    /// (0 if not known) and the tick the answer arrived.
    pub fn handle_clock(&mut self, clock32: u32, sent: u64, received: u64) {
        let delta = clock32.wrapping_sub(self.last_clock as u32) as u64;
        let clock = self.last_clock + delta;
        self.last_clock = clock;
        if sent == 0 {
            return;
        }
        self.samples += 1;
        let sent_i = sent as i128;
        let half_rtt = (received as i128 - sent_i) / 2;
        let aged_rtt = (sent_i - self.min_rtt_time) / RTT_AGE_DIV;
        if half_rtt < self.min_half_rtt + aged_rtt {
            self.min_half_rtt = half_rtt;
            self.min_rtt_time = sent_i;
        }
        // outliers
        let exp_clock = self.est_clock_scaled(sent) / S;
        let clock_diff = clock as i128 - exp_clock;
        let clock_diff2 = clock_diff * clock_diff;
        let limit = self.mcu_freq as i128 / 2000; // .000500 s of the clock
        if clock_diff2 > 25 * self.prediction_variance && clock_diff2 > limit * limit {
            if clock as i128 > exp_clock && sent_i < self.last_prediction_time + 10 * HOST_HZ as i128 {
                self.ignored += 1;
                return;
            }
            self.resets += 1;
            let f = self.mcu_freq as i128 / 1000;
            self.prediction_variance = f * f;
        } else {
            self.last_prediction_time = sent_i;
            self.prediction_variance = (self.prediction_variance + clock_diff2 / DECAY_DIV) * (DECAY_DIV - 1) / DECAY_DIV;
        }
        // the regression
        let diff_sent = sent_i * S - self.time_avg; // ns * S
        self.time_avg += diff_sent / DECAY_DIV;
        let ds = diff_sent / S;
        self.time_variance = (self.time_variance + ds * ds / DECAY_DIV) * (DECAY_DIV - 1) / DECAY_DIV;
        let diff_clock = clock as i128 * S - self.clock_avg;
        self.clock_avg += diff_clock / DECAY_DIV;
        let dc = diff_clock / S;
        self.clock_covariance = (self.clock_covariance + ds * dc / DECAY_DIV) * (DECAY_DIV - 1) / DECAY_DIV;
        if self.time_variance <= 0 || self.clock_covariance <= 0 {
            return;
        }
        let pred_stddev = isqrt(self.prediction_variance.max(0) as u128) as i128;
        let (num, den) = reduce(self.clock_covariance, self.time_variance);
        let time_avg = (self.time_avg / S) as u64;
        self.transport = TransportEstimate {
            conv_time: time_avg + TRANSMIT_EXTRA,
            conv_clock: self.clock_avg / S - 3 * pred_stddev,
            num,
            den,
            last_clock: clock,
        };
        self.est = ClockEstimate {
            t: (time_avg as i128 + self.min_half_rtt) as u64,
            clock: self.clock_avg / S,
            num,
            den,
        };
    }

    fn est_clock_scaled(&self, t: u64) -> i128 {
        // exp_clock = (sent_time - time_avg) * freq + clock_avg, with freq from the last estimate
        let dt = t as i128 * S - self.time_avg;
        self.clock_avg + dt * self.est.num / self.est.den
    }

    /// The board clock expected at host tick t (get_clock()).
    pub fn clock_at(&self, t: u64) -> u64 {
        self.est.clock_at(t).max(0) as u64
    }

    /// The host tick at which the board's clock reaches `clock` (estimate_clock_systime()).
    pub fn time_of(&self, clock: u64) -> u64 {
        self.est.time_of(clock as i128)
    }

    pub fn estimate(&self) -> ClockEstimate {
        self.est
    }

    pub fn transport_estimate(&self) -> TransportEstimate {
        self.transport
    }

    pub fn min_half_rtt(&self) -> u64 {
        self.min_half_rtt.clamp(0, u64::MAX as i128) as u64
    }

    pub fn prediction_stddev(&self) -> u64 {
        isqrt(self.prediction_variance.max(0) as u128) as u64
    }
}

/// num/den with both kept below 2^62 so later products fit in i128.
fn reduce(mut num: i128, mut den: i128) -> (i128, i128) {
    while num > (1 << 62) || den > (1 << 62) {
        num >>= 1;
        den >>= 1;
    }
    (num, den.max(1))
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    #[test]
    fn nominal_map_is_klippers_print_time() {
        let m = ClockMap::nominal(180_000_000);
        // print_time 10.0 s -> 1 800 000 000 ticks
        assert_eq!(m.clock(10 * HOST_HZ), 1_800_000_000);
        assert_eq!(m.time(1_800_000_000), 10 * HOST_HZ);
        assert_eq!(m.ticks(secs(0.000025)), 4500);
        assert_eq!(m.hz(), 180_000_000);
    }

    #[test]
    fn sync_follows_a_fast_clock() {
        // a board running 0.8 % fast with 50 us of jitter on the answers' timing
        let freq = 180_000_000u64;
        let real = 181_440_000f64;
        let mut t = 5 * HOST_HZ;
        let mut cs = ClockSync::new(freq, (t as f64 / 1e9 * real) as u64, t);
        let mut seed = 1u64;
        for i in 0..400 {
            t += if i < 8 { 50_000_000 } else { 983_900_000 };
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let jitter = (seed >> 40) % 50_000;
            let clock = ((t + 30_000 + jitter) as f64 / 1e9 * real) as u64;
            cs.handle_clock(clock as u32, t, t + 60_000 + jitter);
        }
        let hz = cs.estimate().hz();
        assert!((hz - real).abs() < 200.0, "{hz}");
        let want = (t as f64 / 1e9 * real) as i64;
        let got = cs.clock_at(t) as i64;
        assert!((got - want).abs() < 20_000, "{got} {want}");
    }

    #[test]
    fn clock32_extends() {
        let cs = ClockSync::new(180_000_000, 0x1_ffff_fff0, 0);
        assert_eq!(cs.clock32_to_clock64(0x0000_0010), 0x2_0000_0010);
        assert_eq!(cs.clock32_to_clock64(0xffff_ff00), 0x1_ffff_ff00);
    }
}
