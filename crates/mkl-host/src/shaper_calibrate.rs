// Input shaper auto-calibration: the power spectral density of accelerometer
// samples (Welch's method, a Kaiser window), and the search for the shaper
// and frequency that leave the least vibration for the least smoothing.
//
// Follows Klipper's klippy/extras/shaper_calibrate.py and shaper_defs.py
// (Copyright (C) 2020-2021 Dmitry Butyugin <dmbutyugin@google.com>), GPLv3, as
// Creality ship them in the K1 firmware 1.3.3.46: the shapers to try come from
// the AUTOTUNE_SHAPERS macro's variable, and the low-memory path hands the
// samples to the firmware's own PSD program (resonance.rs). The maths here are
// numpy's, step for step: numpy's pairwise summation is kept where the order of
// additions can change a comparison.

pub const MIN_FREQ: f64 = 5.;
pub const MAX_FREQ: f64 = 200.;
pub const WINDOW_T_SEC: f64 = 0.5;
pub const MAX_SHAPER_FREQ: f64 = 150.;
pub const TEST_DAMPING_RATIOS: [f64; 3] = [0.075, 0.1, 0.15];
pub const SHAPER_VIBRATION_REDUCTION: f64 = 20.;
pub const DEFAULT_DAMPING_RATIO: f64 = 0.1;

/// shaper_defs.INPUT_SHAPERS: name and min_freq (projected max_accel ~= 1500), in order.
pub const INPUT_SHAPERS: [(&str, f64); 6] = [
    ("zv", 21.),
    ("mzv", 23.),
    ("zvd", 29.),
    ("ei", 29.),
    ("2hump_ei", 39.),
    ("3hump_ei", 48.),
];

pub const AUTOTUNE_SHAPERS: [&str; 5] = ["zv", "mzv", "ei", "2hump_ei", "3hump_ei"];

pub fn shaper_pulses(name: &str, freq: f64, damping_ratio: f64) -> Option<(Vec<f64>, Vec<f64>)> {
    mkl_motion::shaper_defs::v011::shaper(name, freq, damping_ratio)
}

// ---------------------------------------------------------------------
// numpy's helpers

/// numpy's pairwise summation (npy_pairwise_sum): eight accumulators for up to 128 values,
/// halves (at a multiple of eight) above that.
pub fn np_sum(a: &[f64]) -> f64 {
    let n = a.len();
    if n < 8 {
        let mut res = 0.;
        for &x in a {
            res += x;
        }
        res
    } else if n <= 128 {
        let mut r = [0f64; 8];
        r.copy_from_slice(&a[..8]);
        let mut i = 8;
        while i < n - (n % 8) {
            for j in 0..8 {
                r[j] += a[i + j];
            }
            i += 8;
        }
        let mut res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
        while i < n {
            res += a[i];
            i += 1;
        }
        res
    } else {
        let mut n2 = n / 2;
        n2 -= n2 % 8;
        np_sum(&a[..n2]) + np_sum(&a[n2..])
    }
}

pub fn np_mean(a: &[f64]) -> f64 {
    np_sum(a) / a.len() as f64
}

/// np.interp(x, xp, fp): linear, the end values outside.
pub fn np_interp(x: &[f64], xp: &[f64], fp: &[f64]) -> Vec<f64> {
    x.iter()
        .map(|&v| {
            if xp.is_empty() {
                return 0.;
            }
            if v <= xp[0] {
                return fp[0];
            }
            if v >= xp[xp.len() - 1] {
                return fp[fp.len() - 1];
            }
            // the last xp[j] <= v
            let j = xp.partition_point(|&q| q <= v) - 1;
            if xp[j] == v {
                return fp[j];
            }
            let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
            slope * (v - xp[j]) + fp[j]
        })
        .collect()
}

/// The modified Bessel function of order 0 (np.i0), by its power series (enough for |x| < 30).
fn bessel_i0(x: f64) -> f64 {
    let y = x * x / 4.;
    let mut term = 1.;
    let mut sum = 1.;
    let mut k = 1.;
    while term > sum * 1e-17 {
        term *= y / (k * k);
        sum += term;
        k += 1.;
    }
    sum
}

/// np.kaiser(m, beta)
pub fn kaiser(m: usize, beta: f64) -> Vec<f64> {
    if m == 1 {
        return vec![1.];
    }
    let alpha = (m as f64 - 1.) / 2.;
    let d = bessel_i0(beta);
    (0..m)
        .map(|n| {
            let r = (n as f64 - alpha) / alpha;
            bessel_i0(beta * (1. - r * r).max(0.).sqrt()) / d
        })
        .collect()
}

/// An in-place radix-2 FFT of complex values (re, im); n a power of two.
fn fft_inplace(re: &mut [f64], im: &mut [f64], tw: &[(f64, f64)]) {
    let n = re.len();
    // bit reversal
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let step = n / len;
        let half = len / 2;
        let mut i = 0;
        while i < n {
            for k in 0..half {
                let (wr, wi) = tw[k * step];
                let (ar, ai) = (re[i + k + half], im[i + k + half]);
                let xr = ar * wr - ai * wi;
                let xi = ar * wi + ai * wr;
                re[i + k + half] = re[i + k] - xr;
                im[i + k + half] = im[i + k] - xi;
                re[i + k] += xr;
                im[i + k] += xi;
            }
            i += len;
        }
        len <<= 1;
    }
}

/// np.fft.rfft of a real sequence of even, power-of-two length n: n/2 + 1 values.
pub struct Rfft {
    n: usize,
    /// e^(-2 pi i k / (n/2)) for the half-length complex transform
    tw_half: Vec<(f64, f64)>,
    /// e^(-2 pi i k / n) for the split
    tw: Vec<(f64, f64)>,
}

impl Rfft {
    pub fn new(n: usize) -> Self {
        assert!(n >= 2 && n.is_power_of_two());
        let h = n / 2;
        let tw_half = (0..h.max(1))
            .map(|k| {
                let a = -2. * core::f64::consts::PI * k as f64 / h as f64;
                (a.cos(), a.sin())
            })
            .collect();
        let tw = (0..h)
            .map(|k| {
                let a = -2. * core::f64::consts::PI * k as f64 / n as f64;
                (a.cos(), a.sin())
            })
            .collect();
        Rfft { n, tw_half, tw }
    }

    /// |X_k|^2 for k = 0..=n/2
    pub fn power(&self, x: &[f64], out: &mut [f64]) {
        let h = self.n / 2;
        let mut re: Vec<f64> = (0..h).map(|k| x[2 * k]).collect();
        let mut im: Vec<f64> = (0..h).map(|k| x[2 * k + 1]).collect();
        fft_inplace(&mut re, &mut im, &self.tw_half);
        // X_k = (Z_k + conj(Z_{h-k}))/2 - i e^(-2 pi i k/n) (Z_k - conj(Z_{h-k}))/2
        for k in 0..=h {
            let (zr, zi) = (re[k % h], im[k % h]);
            let (cr, ci) = (re[(h - k) % h], -im[(h - k) % h]);
            let (er, ei) = ((zr + cr) * 0.5, (zi + ci) * 0.5);
            let (or, oi) = ((zr - cr) * 0.5, (zi - ci) * 0.5);
            let (wr, wi) = if k < h { self.tw[k] } else { (-1., 0.) };
            // -i * w * o
            let (pr, pi) = (wr * or - wi * oi, wr * oi + wi * or);
            let (xr, xi) = (er + pi, ei - pr);
            out[k] = xr * xr + xi * xi;
        }
    }
}

/// ShaperCalibrate._psd(): Welch's algorithm with a Kaiser window (beta 6), windows of nfft
/// overlapping by half, each detrended by its mean.
pub fn psd(x: &[f64], fs: f64, nfft: usize) -> (Vec<f64>, Vec<f64>) {
    let window = kaiser(nfft, 6.);
    let w2: Vec<f64> = window.iter().map(|w| w * w).collect();
    let scale = 1.0 / np_sum(&w2);
    let overlap = nfft / 2;
    let step = nfft - overlap;
    let n_windows = if x.len() >= overlap { (x.len() - overlap) / step } else { 0 };
    let nf = nfft / 2 + 1;
    let fft = Rfft::new(nfft);
    // per frequency, the windows' values (to average as numpy does, along the windows)
    let mut res = vec![vec![0f64; n_windows]; nf];
    let mut seg = vec![0f64; nfft];
    let mut pw = vec![0f64; nf];
    for w in 0..n_windows {
        let s = &x[w * step..w * step + nfft];
        let mean = np_mean(s);
        for i in 0..nfft {
            seg[i] = window[i] * (s[i] - mean);
        }
        fft.power(&seg, &mut pw);
        for k in 0..nf {
            let mut v = pw[k] * (scale / fs);
            if k != 0 && k != nf - 1 {
                v *= 2.;
            }
            res[k][w] = v;
        }
    }
    let p: Vec<f64> = res.iter().map(|r| if r.is_empty() { f64::NAN } else { np_mean(r) }).collect();
    // np.fft.rfftfreq(nfft, 1. / fs)
    let val = 1.0 / (nfft as f64 * (1. / fs));
    let freqs = (0..nf).map(|i| i as f64 * val).collect();
    (freqs, p)
}

// ---------------------------------------------------------------------
// calibration data

#[derive(Clone, Debug)]
pub struct CalibrationData {
    pub freq_bins: Vec<f64>,
    pub psd_sum: Vec<f64>,
    pub psd_x: Vec<f64>,
    pub psd_y: Vec<f64>,
    pub psd_z: Vec<f64>,
    pub data_sets: usize,
}

impl CalibrationData {
    pub fn new(freq_bins: Vec<f64>, px: Vec<f64>, py: Vec<f64>, pz: Vec<f64>) -> Self {
        let sum = (0..px.len()).map(|i| px[i] + py[i] + pz[i]).collect();
        CalibrationData {
            freq_bins,
            psd_sum: sum,
            psd_x: px,
            psd_y: py,
            psd_z: pz,
            data_sets: 1,
        }
    }

    fn psds_mut(&mut self) -> [&mut Vec<f64>; 4] {
        [&mut self.psd_sum, &mut self.psd_x, &mut self.psd_y, &mut self.psd_z]
    }

    pub fn add_data(&mut self, other: &CalibrationData) {
        let joined = (self.data_sets + other.data_sets) as f64;
        let ds = self.data_sets as f64;
        let od = other.data_sets as f64;
        let bins = self.freq_bins.clone();
        let others = [&other.psd_sum, &other.psd_x, &other.psd_y, &other.psd_z];
        for (psd, o) in self.psds_mut().into_iter().zip(others) {
            let on: Vec<f64> = np_interp(&bins, &other.freq_bins, o).into_iter().map(|v| od * v).collect();
            for i in 0..psd.len() {
                psd[i] *= ds;
                psd[i] = (psd[i] + on[i]) * (1. / joined);
            }
        }
        self.data_sets += other.data_sets;
    }

    pub fn normalize_to_frequencies(&mut self) {
        let bins = self.freq_bins.clone();
        for psd in self.psds_mut() {
            for i in 0..psd.len() {
                // avoid dividing by zero
                psd[i] /= bins[i] + 0.1;
                // low-frequency noise out
                if bins[i] < MIN_FREQ {
                    psd[i] = 0.;
                }
            }
        }
    }
}

/// calc_freq_response(): samples (time, x, y, z) to their PSD per axis; None when there are
/// too few samples for one window.
pub fn calc_freq_response(data: &[[f64; 4]]) -> Option<CalibrationData> {
    let n = data.len();
    if n < 2 {
        return None;
    }
    let t = data[n - 1][0] - data[0][0];
    let sampling_freq = n as f64 / t;
    // round up to a power of two: 1 << int(fs * WINDOW_T_SEC - 1).bit_length()
    let v = (sampling_freq * WINDOW_T_SEC - 1.) as i64;
    let bits = if v == 0 { 0 } else { 64 - v.unsigned_abs().leading_zeros() };
    let m = 1usize << bits;
    if n <= m {
        return None;
    }
    let col = |c: usize| data.iter().map(|s| s[c]).collect::<Vec<f64>>();
    let (fx, px) = psd(&col(1), sampling_freq, m);
    let (_, py) = psd(&col(2), sampling_freq, m);
    let (_, pz) = psd(&col(3), sampling_freq, m);
    Some(CalibrationData::new(fx, px, py, pz))
}

// ---------------------------------------------------------------------
// fitting

#[derive(Clone, Debug)]
pub struct CalibrationResult {
    pub name: String,
    pub freq: f64,
    /// v0.14: the frequencies `vals` are given at (a 0.2 Hz grid); empty for v0.11's fit
    pub freq_bins: Vec<f64>,
    pub vals: Vec<f64>,
    pub vibrs: f64,
    pub smoothing: f64,
    pub score: f64,
    pub max_accel: f64,
}

/// _estimate_shaper(): the shaper's remaining vibration fraction at each test frequency.
fn estimate_shaper(a: &[f64], t: &[f64], damping_ratio: f64, test_freqs: &[f64]) -> Vec<f64> {
    let inv_d = 1. / np_sum(a);
    let tl = t[t.len() - 1];
    test_freqs
        .iter()
        .map(|&f| {
            let omega = 2. * core::f64::consts::PI * f;
            let damping = damping_ratio * omega;
            let omega_d = omega * (1. - damping_ratio * damping_ratio).sqrt();
            let mut s = 0.;
            let mut c = 0.;
            for i in 0..a.len() {
                let w = a[i] * (-damping * (tl - t[i])).exp();
                s += w * (omega_d * t[i]).sin();
                c += w * (omega_d * t[i]).cos();
            }
            (s * s + c * c).sqrt() * inv_d
        })
        .collect()
}

fn estimate_remaining_vibrations(a: &[f64], t: &[f64], dr: f64, freq_bins: &[f64], psd: &[f64]) -> (f64, Vec<f64>) {
    let vals = estimate_shaper(a, t, dr, freq_bins);
    let max = psd.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let thr = max / SHAPER_VIBRATION_REDUCTION;
    let rem: Vec<f64> = (0..psd.len()).map(|i| (vals[i] * psd[i] - thr).max(0.)).collect();
    let all: Vec<f64> = psd.iter().map(|p| (p - thr).max(0.)).collect();
    (np_sum(&rem) / np_sum(&all), vals)
}

/// _get_shaper_smoothing() (accel 5000, scv 5 by default)
pub fn shaper_smoothing(a: &[f64], t: &[f64], accel: f64, scv: f64) -> f64 {
    let half_accel = accel * 0.5;
    let mut sa = 0.;
    for &x in a {
        sa += x;
    }
    let inv_d = 1. / sa;
    let n = t.len();
    let mut ts = 0.;
    for i in 0..n {
        ts += a[i] * t[i];
    }
    ts *= inv_d;
    let mut offset_90 = 0.;
    let mut offset_180 = 0.;
    for i in 0..n {
        if t[i] >= ts {
            offset_90 += a[i] * (scv + half_accel * (t[i] - ts)) * (t[i] - ts);
        }
        offset_180 += a[i] * half_accel * (t[i] - ts) * (t[i] - ts);
    }
    offset_90 *= inv_d * 2f64.sqrt();
    offset_180 *= inv_d;
    offset_90.max(offset_180)
}

fn bisect(f: impl Fn(f64) -> bool) -> f64 {
    let mut left = 1.;
    let mut right = 1.;
    while !f(left) {
        right = left;
        left *= 0.5;
    }
    if right == left {
        while f(right) {
            right *= 2.;
        }
    }
    while right - left > 1e-8 {
        let middle = (left + right) * 0.5;
        if f(middle) {
            left = middle;
        } else {
            right = middle;
        }
    }
    left
}

/// find_shaper_max_accel(): the acceleration that keeps smoothing at 0.12.
pub fn find_shaper_max_accel(a: &[f64], t: &[f64]) -> f64 {
    bisect(|accel| shaper_smoothing(a, t, accel, 5.) <= 0.12)
}

/// np.arange(start, stop, step)
pub fn arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
    let n = ((stop - start) / step).ceil().max(0.) as usize;
    (0..n).map(|i| start + i as f64 * step).collect()
}

/// fit_shaper(): the best frequency of one shaper for the data.
pub fn fit_shaper(name: &str, min_freq: f64, data: &CalibrationData, max_smoothing: Option<f64>) -> CalibrationResult {
    let test_freqs = arange(min_freq, MAX_SHAPER_FREQ, 0.2);
    let mut freq_bins = Vec::new();
    let mut psd = Vec::new();
    for (i, &f) in data.freq_bins.iter().enumerate() {
        if f <= MAX_FREQ {
            freq_bins.push(f);
            psd.push(data.psd_sum[i]);
        }
    }
    let mut best: Option<usize> = None;
    let mut results: Vec<CalibrationResult> = Vec::new();
    for &test_freq in test_freqs.iter().rev() {
        let mut shaper_vibrations = 0.;
        let mut shaper_vals = vec![0f64; freq_bins.len()];
        let (a, t) = shaper_pulses(name, test_freq, DEFAULT_DAMPING_RATIO).unwrap_or_default();
        let smoothing = shaper_smoothing(&a, &t, 5000., 5.);
        if let (Some(ms), Some(b)) = (max_smoothing, best) {
            if smoothing > ms {
                return results[b].clone();
            }
        }
        for &dr in TEST_DAMPING_RATIOS.iter() {
            let (vibrations, vals) = estimate_remaining_vibrations(&a, &t, dr, &freq_bins, &psd);
            for i in 0..shaper_vals.len() {
                // np.maximum
                if vals[i] > shaper_vals[i] || vals[i].is_nan() {
                    shaper_vals[i] = vals[i];
                }
            }
            if vibrations > shaper_vibrations {
                shaper_vibrations = vibrations;
            }
        }
        let max_accel = find_shaper_max_accel(&a, &t);
        let score = smoothing * (shaper_vibrations.powf(1.5) + shaper_vibrations * 0.2 + 0.01);
        results.push(CalibrationResult {
            name: name.to_string(),
            freq: test_freq,
            freq_bins: Vec::new(),
            vals: shaper_vals,
            vibrs: shaper_vibrations,
            smoothing,
            score,
            max_accel,
        });
        let last = results.len() - 1;
        if best.is_none_or(|b| results[b].vibrs > results[last].vibrs) {
            best = Some(last);
        }
    }
    let Some(b) = best else {
        return CalibrationResult {
            name: name.to_string(),
            freq: 0.,
            freq_bins: Vec::new(),
            vals: Vec::new(),
            vibrs: 0.,
            smoothing: 0.,
            score: 0.,
            max_accel: 0.,
        };
    };
    // the 'optimal' one: not much worse than the best, with much less smoothing
    let mut selected = b;
    for (i, r) in results.iter().enumerate().rev() {
        if r.vibrs < results[b].vibrs * 1.1 && r.score < results[selected].score {
            selected = i;
        }
    }
    results.swap_remove(selected)
}

/// find_best_shaper()'s choice between the fitted shapers (in INPUT_SHAPERS order).
pub fn choose_best(fitted: &[CalibrationResult]) -> Option<usize> {
    let mut best: Option<usize> = None;
    for (i, s) in fitted.iter().enumerate() {
        let take = match best {
            None => true,
            Some(b) => {
                let bs = &fitted[b];
                s.score * 1.2 < bs.score || (s.score * 1.05 < bs.score && s.smoothing * 1.1 < bs.smoothing)
            }
        };
        if take {
            best = Some(i);
        }
    }
    best
}

/// Python's "%.3e": the exponent signed, at least two digits.
pub fn py_e3(v: f64) -> String {
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".into()
        } else if v > 0. {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    let s = format!("{v:.3e}");
    let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
    let (sign, digits) = match e.strip_prefix('-') {
        Some(d) => ('-', d),
        None => ('+', e),
    };
    format!("{m}e{sign}{digits:0>2}")
}

/// save_calibration_data(): the CSV the resonance commands write.
pub fn calibration_csv(data: &CalibrationData, shapers: &[CalibrationResult]) -> String {
    let mut out = String::from("freq,psd_x,psd_y,psd_z,psd_xyz");
    for s in shapers {
        out.push_str(&format!(",{}({:.1})", s.name, s.freq));
    }
    out.push('\n');
    for i in 0..data.freq_bins.len() {
        if data.freq_bins[i] >= MAX_FREQ {
            break;
        }
        out.push_str(&format!(
            "{:.1},{},{},{},{}",
            data.freq_bins[i],
            py_e3(data.psd_x[i]),
            py_e3(data.psd_y[i]),
            py_e3(data.psd_z[i]),
            py_e3(data.psd_sum[i])
        ));
        for s in shapers {
            out.push_str(&format!(",{:.3}", s.vals.get(i).copied().unwrap_or(0.)));
        }
        out.push('\n');
    }
    out
}

/// Klipper v0.14's shaper_calibrate.py (Copyright (C) 2020-2024 Dmitry Butyugin
/// <dmbutyugin@google.com>, GPLv3), for the mainline profile: data sets kept apart (one per
/// probe point and chip), the low frequencies tapered rather than cut, the square corner
/// velocity in the smoothing, the fit over each data set and the results on a 0.2 Hz grid,
/// v0.14's shapers. The PSD itself (calc_freq_response()) is the same in both versions.
pub mod v014 {
    use super::*;
    use mkl_motion::shaper_defs::v014 as defs;

    pub const AUTOTUNE_SHAPERS: [&str; 5] = ["zv", "mzv", "ei", "2hump_ei", "3hump_ei"];

    /// CalibrationData with its name; `sets` are the data sets add_data() joined to it.
    #[derive(Clone, Debug)]
    pub struct Data {
        pub name: String,
        pub d: CalibrationData,
        pub sets: Vec<Data>,
    }

    impl Data {
        pub fn new(name: &str, d: CalibrationData) -> Self {
            Data {
                name: name.to_string(),
                d,
                sets: Vec::new(),
            }
        }

        /// add_data(): the other's data sets kept as they are.
        pub fn add_data(&mut self, other: Data) {
            let Data { name, d, sets } = other;
            self.sets.push(Data::new(&name, d));
            self.sets.extend(sets);
        }

        /// get_datasets(): this one, then those added.
        pub fn datasets(&self) -> Vec<&Data> {
            let mut v = vec![self];
            v.extend(self.sets.iter());
            v
        }

        /// normalize_to_frequencies(): each PSD over (f + 0.1), and below 2 * MIN_FREQ tapered by
        /// exp(1 - (2 * MIN_FREQ / (f + 0.1))^2).
        pub fn normalize_to_frequencies(&mut self) {
            let bins = self.d.freq_bins.clone();
            for psd in self.d.psds_mut() {
                for (p, &f) in psd.iter_mut().zip(&bins) {
                    *p /= f + 0.1;
                }
                for (p, &f) in psd.iter_mut().zip(&bins) {
                    if f < 2. * MIN_FREQ {
                        let x = 2. * MIN_FREQ / (f + 0.1);
                        *p *= (-(x * x) + 1.).exp();
                    }
                }
            }
            for s in self.sets.iter_mut() {
                s.normalize_to_frequencies();
            }
        }
    }

    /// _get_shaper_smoothing() with v0.14's square corner velocity.
    pub fn smoothing(a: &[f64], t: &[f64], accel: f64, scv: f64) -> f64 {
        shaper_smoothing(a, t, accel, scv)
    }

    /// _bisect(): v0.14 gives 0 when even the smallest value fails.
    fn bisect(f: impl Fn(f64) -> bool) -> f64 {
        if !f(1e-9) {
            return 0.;
        }
        super::bisect(f)
    }

    /// find_shaper_max_accel()
    pub fn find_shaper_max_accel(a: &[f64], t: &[f64], scv: f64) -> f64 {
        bisect(|accel| smoothing(a, t, accel, scv) <= 0.12)
    }

    fn maximum_into(acc: &mut [f64], v: &[f64]) {
        for (x, &y) in acc.iter_mut().zip(v) {
            // np.maximum: a NaN wins
            if y > *x || y.is_nan() {
                *x = y;
            }
        }
    }

    /// fit_shaper() with v0.14's defaults (the frequencies from the shaper's min_freq to 150 Hz
    /// in 0.2 Hz steps, damping ratio 0.1, the test damping ratios 0.075, 0.1, 0.15): the
    /// selected result first, then every frequency's, highest frequency first.
    pub fn fit_shaper(
        name: &str,
        data: &Data,
        scv: f64,
        max_smoothing: Option<f64>,
        max_vibrations: Option<f64>,
        max_freq: Option<f64>,
    ) -> Vec<CalibrationResult> {
        let Some(cfg) = defs::get_shaper_cfg(name) else {
            return Vec::new();
        };
        let freq_end = MAX_SHAPER_FREQ;
        let freq_start = cfg.min_freq.min(freq_end - 1e-7);
        let test_freqs = arange(freq_start, freq_end, 0.2);
        let tmax = test_freqs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let max_freq = max_freq.filter(|&m| m != 0.).unwrap_or(MAX_FREQ).max(tmax);
        let sets = data.datasets();
        let mut min_freq = max_freq;
        for s in &sets {
            let m = s.d.freq_bins.iter().cloned().fold(f64::INFINITY, f64::min);
            min_freq = min_freq.min(m);
        }
        // each data set's bins up to max_freq
        let cut: Vec<(Vec<f64>, Vec<f64>)> = sets
            .iter()
            .map(|s| {
                let keep: Vec<usize> = (0..s.d.freq_bins.len()).filter(|&i| s.d.freq_bins[i] <= max_freq).collect();
                (
                    keep.iter().map(|&i| s.d.freq_bins[i]).collect(),
                    keep.iter().map(|&i| s.d.psd_sum[i]).collect(),
                )
            })
            .collect();
        let shaper_freq_bins = arange(min_freq, max_freq, 0.2);
        let mut best: Option<usize> = None;
        let mut results: Vec<CalibrationResult> = Vec::new();
        for &test_freq in test_freqs.iter().rev() {
            let mut shaper_vibrations = 0.;
            let (a, t) = defs::init_shaper(name, test_freq, DEFAULT_DAMPING_RATIO)
                .ok()
                .flatten()
                .unwrap_or_default();
            let shaper_smoothing = smoothing(&a, &t, 5000., scv);
            if let (Some(ms), Some(b)) = (max_smoothing.filter(|&m| m != 0.), best) {
                if shaper_smoothing > ms {
                    let mut out = vec![results[b].clone()];
                    out.extend(results);
                    return out;
                }
            }
            let max_accel = find_shaper_max_accel(&a, &t, scv);
            let mut all_vals = Vec::new();
            for (freq_bins, psd) in &cut {
                let mut shaper_vals = vec![0f64; freq_bins.len()];
                // the printer's damping ratio is unknown: the worst of the test ones
                for &dr in TEST_DAMPING_RATIOS.iter() {
                    let (vibrations, vals) = estimate_remaining_vibrations(&a, &t, dr, freq_bins, psd);
                    maximum_into(&mut shaper_vals, &vals);
                    if vibrations > shaper_vibrations {
                        shaper_vibrations = vibrations;
                    }
                }
                all_vals.push(shaper_vals);
            }
            let shaper_score = shaper_smoothing * (shaper_vibrations.powf(1.5) + shaper_vibrations * 0.2 + 0.01);
            let mut shaper_vals = vec![0f64; shaper_freq_bins.len()];
            for ((freq_bins, _), vals) in cut.iter().zip(&all_vals) {
                maximum_into(&mut shaper_vals, &np_interp(&shaper_freq_bins, freq_bins, vals));
            }
            results.push(CalibrationResult {
                name: name.to_string(),
                freq: test_freq,
                freq_bins: shaper_freq_bins.clone(),
                vals: shaper_vals,
                vibrs: shaper_vibrations,
                smoothing: shaper_smoothing,
                score: shaper_score,
                max_accel,
            });
            let last = results.len() - 1;
            if best.is_none_or(|b| results[b].vibrs > results[last].vibrs) {
                best = Some(last);
            }
        }
        let Some(b) = best else { return Vec::new() };
        // the 'optimal' one: not much worse than the best, with much less smoothing
        let mut selected = b;
        for (i, r) in results.iter().enumerate().rev() {
            let bv = results[b].vibrs;
            if r.vibrs < bv * 1.1 + 0.0005 && (r.score < results[selected].score || max_vibrations.is_some_and(|m| bv > m)) {
                selected = i;
            }
        }
        let mut out = vec![results[selected].clone()];
        out.extend(results);
        out
    }

    /// find_best_shaper()'s choice after one shaper's fit: the new best, and the shaper to
    /// report and keep for that type (fit[0], or a better result of its own fit).
    pub fn take_fit(
        best: Option<CalibrationResult>,
        mut fit: Vec<CalibrationResult>,
        max_vibrations: Option<f64>,
    ) -> (CalibrationResult, CalibrationResult) {
        let results = fit.split_off(1);
        let mut shaper = fit.remove(0);
        let mut best = match best {
            None => shaper.clone(),
            Some(b) => {
                if shaper.score * 1.2 < b.score
                    || (shaper.score * 1.05 < b.score && shaper.smoothing * 1.1 < b.smoothing)
                    || max_vibrations.is_some_and(|m| b.vibrs > m && shaper.vibrs < b.vibrs)
                {
                    shaper.clone()
                } else {
                    b
                }
            }
        };
        for s in results.into_iter().rev() {
            if s.vibrs < best.vibrs && s.smoothing < best.smoothing {
                shaper = s;
                best = shaper.clone();
            }
        }
        (best, shaper)
    }

    /// find_best_shaper()'s last word: a zv best gives way to the first other shaper with a
    /// tenth less vibration.
    pub fn final_choice(best: CalibrationResult, all: &[CalibrationResult]) -> CalibrationResult {
        if best.name == "zv" {
            if let Some(t) = all.iter().find(|t| t.name != "zv" && t.vibrs * 1.1 < best.vibrs) {
                return t.clone();
            }
        }
        best
    }

    /// The two lines find_best_shaper() logs for a fitted shaper.
    pub fn fitted_lines(s: &CalibrationResult) -> [String; 2] {
        [
            format!(
                "Fitted shaper '{}' frequency = {:.1} Hz (vibrations = {:.1}%, smoothing ~= {:.3})",
                s.name,
                s.freq,
                s.vibrs * 100.,
                s.smoothing
            ),
            format!(
                "To avoid too much smoothing with '{}', suggested max_accel <= {:.0} mm/sec^2",
                s.name,
                py_round(s.max_accel / 100.) * 100.
            ),
        ]
    }

    /// find_best_shaper() in one thread (calibrate_shaper.py's use): the best shaper and each
    /// type's, with the lines it logs.
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn find_best_shaper(
        data: &Data,
        scv: f64,
        max_smoothing: Option<f64>,
        max_vibrations: Option<f64>,
        max_freq: Option<f64>,
        logger: &mut dyn FnMut(String),
    ) -> Option<(CalibrationResult, Vec<CalibrationResult>)> {
        let mut best = None;
        let mut all = Vec::new();
        for name in AUTOTUNE_SHAPERS {
            let fit = fit_shaper(name, data, scv, max_smoothing, max_vibrations, max_freq);
            if fit.is_empty() {
                continue;
            }
            let (b, shaper) = take_fit(best, fit, max_vibrations);
            best = Some(b);
            for l in fitted_lines(&shaper) {
                logger(l);
            }
            all.push(shaper);
        }
        Some((final_choice(best?, &all), all))
    }

    /// Python 3's round(): halves to even.
    pub fn py_round(x: f64) -> f64 {
        let r = x.round();
        if (x - x.trunc()).abs() == 0.5 {
            2. * (x / 2.).round()
        } else {
            r
        }
    }

    fn escape_for_csv(name: &str) -> String {
        let n = name.replace('"', "\"\"");
        if n.contains(',') {
            format!("\"{n}\"")
        } else {
            n
        }
    }

    /// save_calibration_data()'s CSV: one data set's PSDs per axis, or each data set's sum over
    /// the shapers' grid; then each shaper's vals, by row number as v0.14 writes them.
    pub fn calibration_csv(data: &Data, shapers: &[CalibrationResult], max_freq: Option<f64>) -> String {
        let max_freq = max_freq.filter(|&m| m != 0.).unwrap_or(MAX_FREQ);
        let sets = data.datasets();
        let (freq_bins, psds): (Vec<f64>, Vec<Vec<f64>>) = if sets.len() > 1 {
            let fb = match shapers.first() {
                Some(s) => s.freq_bins.clone(),
                None => {
                    let mut min_freq = max_freq;
                    for s in &sets {
                        min_freq = min_freq.min(s.d.freq_bins.iter().cloned().fold(f64::INFINITY, f64::min));
                    }
                    arange(min_freq, max_freq, 0.2)
                }
            };
            let p = sets.iter().map(|s| np_interp(&fb, &s.d.freq_bins, &s.d.psd_sum)).collect();
            (fb, p)
        } else {
            let d = &data.d;
            (
                d.freq_bins.clone(),
                vec![d.psd_x.clone(), d.psd_y.clone(), d.psd_z.clone(), d.psd_sum.clone()],
            )
        };
        let mut out = String::from("freq,");
        if sets.len() > 1 {
            out.push_str(&sets.iter().map(|s| escape_for_csv(&s.name)).collect::<Vec<_>>().join(","));
        } else {
            out.push_str("psd_x,psd_y,psd_z,psd_xyz");
        }
        if !shapers.is_empty() {
            out.push_str(",shapers:");
            for s in shapers {
                out.push_str(&format!(",{}({:.1})", s.name, s.freq));
            }
        }
        out.push('\n');
        for (i, &f) in freq_bins.iter().enumerate() {
            if f >= max_freq {
                break;
            }
            out.push_str(&format!("{f:.1}"));
            for p in &psds {
                out.push(',');
                out.push_str(&py_e3(p[i]));
            }
            if !shapers.is_empty() {
                out.push(',');
                for s in shapers {
                    out.push_str(&format!(",{:.3}", s.vals.get(i).copied().unwrap_or(0.)));
                }
            }
            out.push('\n');
        }
        out
    }
}

#[cfg(test)]
mod tests {

    /// Klipper v0.14's scripts/calibrate_shaper.py on a raw accelerometer file (MKL_RAW;
    /// MKL_SCV, MKL_MAX_FREQ, MKL_CSV to write the calibration CSV): run by hand with
    /// `cargo test -- --ignored v014_calibrate_shaper_file --nocapture`.
    #[test]
    #[ignore]
    fn v014_calibrate_shaper_file() {
        let path = std::env::var("MKL_RAW").expect("MKL_RAW");
        let env_f = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<f64>().ok());
        let text = std::fs::read_to_string(&path).unwrap();
        let samples: Vec<[f64; 4]> = text
            .lines()
            .filter(|l| !l.starts_with('#') && !l.trim().is_empty())
            .map(|l| {
                let v: Vec<f64> = l.split(',').map(|x| x.trim().parse().unwrap()).collect();
                [v[0], v[1], v[2], v[3]]
            })
            .collect();
        let mut data = v014::Data::new(&path, calc_freq_response(&samples).unwrap());
        data.normalize_to_frequencies();
        println!("Processing resonances from {path}");
        let (best, all) = v014::find_best_shaper(
            &data,
            env_f("MKL_SCV").unwrap_or(5.),
            None,
            None,
            env_f("MKL_MAX_FREQ"),
            &mut |l| println!("{l}"),
        )
        .unwrap();
        println!("Recommended shaper is {} @ {:.1} Hz", best.name, best.freq);
        if let Ok(out) = std::env::var("MKL_CSV") {
            std::fs::write(out, v014::calibration_csv(&data, &all, env_f("MKL_MAX_FREQ"))).unwrap();
        }
    }
    use super::*;

    #[test]
    #[allow(clippy::needless_range_loop)] // the DFT's own sums
    fn rfft_matches_a_plain_dft() {
        let n = 64;
        let x: Vec<f64> = (0..n).map(|i| ((i * 7919) % 101) as f64 / 13. - 3.).collect();
        let mut out = vec![0.; n / 2 + 1];
        Rfft::new(n).power(&x, &mut out);
        for k in 0..=n / 2 {
            let (mut re, mut im) = (0., 0.);
            for (j, v) in x.iter().enumerate() {
                let a = -2. * core::f64::consts::PI * (k * j) as f64 / n as f64;
                re += v * a.cos();
                im += v * a.sin();
            }
            let p = re * re + im * im;
            assert!((out[k] - p).abs() <= 1e-9 * p.max(1.), "bin {k}: {} vs {p}", out[k]);
        }
    }

    #[test]
    fn kaiser_matches_numpy() {
        // np.kaiser(8, 6.)
        let want = [
            0.014873337104763207,
            0.19978195130647008,
            0.591312182347899,
            0.9454284905890261,
            0.9454284905890261,
            0.591312182347899,
            0.19978195130647008,
            0.014873337104763207,
        ];
        for (a, b) in kaiser(8, 6.).iter().zip(want) {
            assert!((a - b).abs() < 1e-15 * b.max(1e-3) * 10., "{a} vs {b}");
        }
    }

    #[test]
    fn pairwise_sum_order() {
        let v: Vec<f64> = (0..300).map(|i| 1. / (i as f64 + 1.)).collect();
        // numpy: np.sum(1/np.arange(1,301))
        assert_eq!(np_sum(&v), 6.282663880299504);
    }

    #[test]
    fn python_exponent_format() {
        assert_eq!(py_e3(1.23456e-5), "1.235e-05");
        assert_eq!(py_e3(0.), "0.000e+00");
        assert_eq!(py_e3(12345.), "1.234e+04");
        assert_eq!(py_e3(-2.5e100), "-2.500e+100");
    }

    /// A synthetic resonance test: the head swept along Y with a 48 Hz resonance, in the
    /// samples' own clock (3200 Hz, as the K1C's ADXL345), plus a little deterministic noise.
    pub fn synthetic_sweep() -> Vec<[f64; 4]> {
        let fs = 3200.;
        let n = (fs * 40.) as usize;
        let mut seed: u64 = 12345;
        let mut noise = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 33) as f64 / (1u64 << 31) as f64) - 0.5
        };
        (0..n)
            .map(|i| {
                let t = i as f64 / fs;
                // the sweep's frequency rises 5 -> 125 Hz over the 40 s
                let f = 5. + 3. * t;
                let phase = 2. * core::f64::consts::PI * (5. * t + 1.5 * t * t);
                let amp = 600. / (((f - 48.) / 4.).powi(2) + 1.) + 250. / (((f - 95.) / 6.).powi(2) + 1.) + 300.;
                let y = amp * phase.sin() + 300. * noise();
                let x = 0.1 * amp * phase.cos() + 30. * noise();
                let z = 9806.65 + 30. * noise();
                [100. + t, x, y, z]
            })
            .collect()
    }

    #[test]
    fn synthetic_resonance_fits_ei_near_its_peak() {
        let data = synthetic_sweep();
        let mut cd = calc_freq_response(&data).expect("enough samples");
        assert_eq!(cd.freq_bins.len(), 1025);
        assert!((cd.freq_bins[1] - 1.5625122071266184).abs() < 1e-12);
        assert!(
            (cd.psd_y[30] - 3003.97788675599).abs() < 1e-6 * 3003.98,
            "py[30] {}",
            cd.psd_y[30]
        );
        cd.normalize_to_frequencies();
        let r = fit_shaper("ei", 29., &cd, None);
        // reference: the same input through numpy (an independent script following
        // shaper_calibrate.py's formulas)
        assert!((r.freq - REF_EI_FREQ).abs() < 1e-9, "ei freq {}", r.freq);
        assert!((r.vibrs - REF_EI_VIBRS).abs() < 1e-9, "vibrs {}", r.vibrs);
        assert!((r.smoothing - REF_EI_SMOOTHING).abs() < 1e-12, "smoothing {}", r.smoothing);
        assert!((r.max_accel - REF_EI_MAX_ACCEL).abs() < 1e-3, "max_accel {}", r.max_accel);
        let all: Vec<CalibrationResult> = INPUT_SHAPERS
            .iter()
            .filter(|(n, _)| AUTOTUNE_SHAPERS.contains(n))
            .map(|(n, f)| fit_shaper(n, *f, &cd, None))
            .collect();
        let b = choose_best(&all).unwrap();
        assert_eq!(all[b].name, REF_BEST_NAME);
        assert!((all[b].freq - REF_BEST_FREQ).abs() < 1e-9);
    }

    // from the numpy reference run (the same signal through numpy's kaiser, rfft and means,
    // and shaper_calibrate.py's fitting formulas)
    const REF_EI_FREQ: f64 = 42.99999999999995;
    const REF_EI_VIBRS: f64 = 0.25757570639460303;
    const REF_EI_SMOOTHING: f64 = 0.17421725844609534;
    const REF_EI_MAX_ACCEL: f64 = 3443.975673538431;
    const REF_BEST_NAME: &str = "zv";
    const REF_BEST_FREQ: f64 = 52.79999999999988;
}
