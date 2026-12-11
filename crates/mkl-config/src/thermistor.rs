// Thermistors: Steinhart-Hart (or beta) between resistance and temperature,
// and the ADC values of a temperature range.
//
// A port of Klipper's klippy/extras/thermistor.py and the standard sensors of
// klippy/extras/temperature_sensors.cfg (Copyright (C) 2016-2021 Kevin
// O'Connor <kevin@koconnor.net>), GPLv3. These run once at configuration and
// use double precision, as Klipper does, so the limits match its own.

const KELVIN_TO_CELSIUS: f64 = -273.15;

#[derive(Debug, Clone, Copy)]
pub struct Thermistor {
    pub pullup: f64,
    pub inline_resistor: f64,
    c1: f64,
    c2: f64,
    c3: f64,
}

/// (t1, r1, t2, r2, t3, r3) of Klipper's built-in sensor types.
pub fn builtin(name: &str) -> Option<[f64; 6]> {
    Some(match name {
        "EPCOS 100K B57560G104F" => [25., 100000., 150., 1641.9, 250., 226.15],
        "ATC Semitec 104GT-2" => [20., 126800., 150., 1360., 300., 80.65],
        "ATC Semitec 104NT-4-R025H42G" => [25., 100000., 160., 1074., 300., 82.78],
        "Generic 3950" => [25., 100000., 150., 1770., 250., 230.],
        "SliceEngineering 450" => [25., 500000., 200., 3734., 400., 240.],
        "TDK NTCG104LH104JT1" => [25., 100000., 50., 31230., 125., 2066.],
        "NTC 100K MGB18-104F39050L32" => [25., 100000., 150., 1641.9, 250., 226.15],
        _ => return None,
    })
}

impl Thermistor {
    pub fn new(pullup: f64, inline_resistor: f64, p: [f64; 6]) -> Self {
        let mut t = Thermistor {
            pullup,
            inline_resistor,
            c1: 0.,
            c2: 0.,
            c3: 0.,
        };
        t.setup_coefficients(p);
        t
    }

    fn setup_coefficients(&mut self, p: [f64; 6]) {
        let [t1, r1, t2, r2, t3, r3] = p;
        let inv_t1 = 1. / (t1 - KELVIN_TO_CELSIUS);
        let inv_t2 = 1. / (t2 - KELVIN_TO_CELSIUS);
        let inv_t3 = 1. / (t3 - KELVIN_TO_CELSIUS);
        let ln_r1 = libm::log(r1);
        let ln_r2 = libm::log(r2);
        let ln_r3 = libm::log(r3);
        let (ln3_r1, ln3_r2, ln3_r3) = (ln_r1 * ln_r1 * ln_r1, ln_r2 * ln_r2 * ln_r2, ln_r3 * ln_r3 * ln_r3);
        let (inv_t12, inv_t13) = (inv_t1 - inv_t2, inv_t1 - inv_t3);
        let (ln_r12, ln_r13) = (ln_r1 - ln_r2, ln_r1 - ln_r3);
        let (ln3_r12, ln3_r13) = (ln3_r1 - ln3_r2, ln3_r1 - ln3_r3);
        self.c3 = (inv_t12 - inv_t13 * ln_r12 / ln_r13) / (ln3_r12 - ln3_r13 * ln_r12 / ln_r13);
        if self.c3 <= 0. {
            let beta = ln_r13 / inv_t13;
            self.setup_beta(t1, r1, beta);
            return;
        }
        self.c2 = (inv_t12 - self.c3 * ln3_r12) / ln_r12;
        self.c1 = inv_t1 - self.c2 * ln_r1 - self.c3 * ln3_r1;
    }

    pub fn setup_beta(&mut self, t1: f64, r1: f64, beta: f64) {
        let inv_t1 = 1. / (t1 - KELVIN_TO_CELSIUS);
        self.c3 = 0.;
        self.c2 = 1. / beta;
        self.c1 = inv_t1 - self.c2 * libm::log(r1);
    }

    /// The temperature of an ADC reading (0..1 of full scale).
    pub fn calc_temp(&self, adc: f64) -> f64 {
        let adc = adc.clamp(0.00001, 0.99999);
        let r = self.pullup * adc / (1.0 - adc);
        let ln_r = libm::log(r - self.inline_resistor);
        let inv_t = self.c1 + self.c2 * ln_r + self.c3 * ln_r * ln_r * ln_r;
        1.0 / inv_t + KELVIN_TO_CELSIUS
    }

    /// The ADC reading (0..1) of a temperature.
    pub fn calc_adc(&self, temp: f64) -> f64 {
        if temp <= KELVIN_TO_CELSIUS {
            return 1.;
        }
        let inv_t = 1. / (temp - KELVIN_TO_CELSIUS);
        let ln_r = if self.c3 != 0. {
            let y = (self.c1 - inv_t) / (2. * self.c3);
            let q = self.c2 / (3. * self.c3);
            let x = libm::sqrt(q * q * q + y * y);
            libm::pow(x - y, 1. / 3.) - libm::pow(x + y, 1. / 3.)
        } else {
            (inv_t - self.c1) / self.c2
        };
        let r = libm::exp(ln_r) + self.inline_resistor;
        r / (self.pullup + r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The limits Klipper sent for the Octopus's extruder (EPCOS, 0..250 C)
    /// and bed (ATC Semitec 104GT-2, 0..130 C), 8 samples of a 12-bit ADC.
    #[test]
    fn query_limits_match_klipper() {
        let max_adc = 8.0 * 4095.0;
        let lim = |name: &str, lo: f64, hi: f64| {
            let t = Thermistor::new(4700., 0., builtin(name).unwrap());
            let a = [t.calc_adc(lo), t.calc_adc(hi)];
            let (mn, mx) = (a[0].min(a[1]), a[0].max(a[1]));
            ((mn * max_adc) as i64, libm::ceil(mx * max_adc) as i64)
        };
        assert_eq!(lim("EPCOS 100K B57560G104F", 0., 250.), (1503, 32303));
        assert_eq!(lim("ATC Semitec 104GT-2", 0., 130.), (10757, 32331));
    }
}
