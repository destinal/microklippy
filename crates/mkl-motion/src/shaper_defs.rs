// The input shapers: amplitudes and times for a shaper type, a frequency and
// a damping ratio, in two versions.
//
// `v011`: Klipper v0.11's klippy/extras/shaper_defs.py (Copyright (C)
// 2020-2021 Dmitry Butyugin <dmbutyugin@google.com>), which the Creality
// profiles keep.
//
// `v014`: Klipper v0.14's klippy/extras/shaper_defs.py (Copyright (C)
// 2020-2026 Dmitry Butyugin <dmbutyugin@google.com>), with the matrix
// helpers it uses from klippy/mathutil.py (Copyright (C) 2018-2019 Kevin
// O'Connor <kevin@koconnor.net>, Copyright (C) 2025-2026 Dmitry Butyugin),
// for the mainline profile: mzv generalised to n pulses over a given
// duration, ei, 2hump_ei and 3hump_ei fitted over the damping ratio, a
// largest damping ratio per shaper, and the "name(args)" form of a shaper
// type.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use libm::{cos, exp, pow, sin, sqrt};

const SHAPER_VIBRATION_REDUCTION: f64 = 20.0;
const PI: f64 = core::f64::consts::PI;

/// A shaper's amplitudes and times (traditional order: the first pulse at 0).
pub type Shaper = (Vec<f64>, Vec<f64>);

/// Klipper v0.11's shapers.
pub mod v011 {
    use super::*;

    /// Amplitudes and times for a type, a frequency and a damping ratio; None for an unknown type.
    pub fn shaper(kind: &str, freq: f64, damping_ratio: f64) -> Option<Shaper> {
        let v_tol = 1.0 / SHAPER_VIBRATION_REDUCTION;
        let df = sqrt(1.0 - damping_ratio * damping_ratio);
        let k = exp(-damping_ratio * PI / df);
        let t_d = 1.0 / (freq * df);
        Some(match kind {
            "zv" => (vec![1.0, k], vec![0.0, 0.5 * t_d]),
            "zvd" => (vec![1.0, 2.0 * k, k * k], vec![0.0, 0.5 * t_d, t_d]),
            "mzv" => {
                let k = exp(-0.75 * damping_ratio * PI / df);
                let a1 = 1.0 - 1.0 / sqrt(2.0);
                let a2 = (sqrt(2.0) - 1.0) * k;
                let a3 = a1 * k * k;
                (vec![a1, a2, a3], vec![0.0, 0.375 * t_d, 0.75 * t_d])
            }
            "ei" => {
                let a1 = 0.25 * (1.0 + v_tol);
                let a2 = 0.5 * (1.0 - v_tol) * k;
                let a3 = a1 * k * k;
                (vec![a1, a2, a3], vec![0.0, 0.5 * t_d, t_d])
            }
            "2hump_ei" => {
                let v2 = v_tol * v_tol;
                let x = pow(v2 * (sqrt(1.0 - v2) + 1.0), 1.0 / 3.0);
                let a1 = (3.0 * x * x + 2.0 * x + 3.0 * v2) / (16.0 * x);
                let a2 = (0.5 - a1) * k;
                let a3 = a2 * k;
                let a4 = a1 * k * k * k;
                (vec![a1, a2, a3, a4], vec![0.0, 0.5 * t_d, t_d, 1.5 * t_d])
            }
            "3hump_ei" => {
                let k2 = k * k;
                let a1 = 0.0625 * (1.0 + 3.0 * v_tol + 2.0 * sqrt(2.0 * (v_tol + 1.0) * v_tol));
                let a2 = 0.25 * (1.0 - v_tol) * k;
                let a3 = (0.5 * (1.0 + v_tol) - 2.0 * a1) * k2;
                let a4 = a2 * k2;
                let a5 = a1 * k2 * k2;
                (vec![a1, a2, a3, a4, a5], vec![0.0, 0.5 * t_d, t_d, 1.5 * t_d, 2.0 * t_d])
            }
            _ => return None,
        })
    }
}

/// Klipper v0.14's shapers.
pub mod v014 {
    use super::*;

    /// shaper_defs.InputShaperCfg: a shaper's name, its lowest frequency (projected max_accel
    /// ~= 1500) and the largest damping ratio it takes.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct ShaperCfg {
        pub name: &'static str,
        pub min_freq: f64,
        pub max_damping_ratio: f64,
    }

    /// shaper_defs.INPUT_SHAPERS, in order.
    pub const INPUT_SHAPERS: [ShaperCfg; 6] = [
        ShaperCfg {
            name: "zv",
            min_freq: 21.,
            max_damping_ratio: 0.99,
        },
        ShaperCfg {
            name: "mzv",
            min_freq: 23.,
            max_damping_ratio: 0.99,
        },
        ShaperCfg {
            name: "zvd",
            min_freq: 29.,
            max_damping_ratio: 0.99,
        },
        ShaperCfg {
            name: "ei",
            min_freq: 29.,
            max_damping_ratio: 0.4,
        },
        ShaperCfg {
            name: "2hump_ei",
            min_freq: 39.,
            max_damping_ratio: 0.3,
        },
        ShaperCfg {
            name: "3hump_ei",
            min_freq: 48.,
            max_damping_ratio: 0.2,
        },
    ];

    fn is_word(c: char) -> bool {
        c.is_alphanumeric() || c == '_'
    }

    /// re.match(r"(\w+)\s*\((.*)\)$", name): the name and the text between the brackets.
    fn split_args(name: &str) -> Option<(&str, &str)> {
        let w = name.find(|c: char| !is_word(c)).unwrap_or(name.len());
        if w == 0 {
            return None;
        }
        let rest = name[w..].trim_start();
        let inner = rest.strip_prefix('(')?;
        let inner = inner.strip_suffix('\n').unwrap_or(inner);
        let inner = inner.strip_suffix(')')?;
        if inner.contains('\n') {
            return None;
        }
        Some((&name[..w], inner))
    }

    /// get_shaper_cfg(): the shaper of a type (its name, or "name(args)").
    pub fn get_shaper_cfg(shaper_name: &str) -> Option<&'static ShaperCfg> {
        let name = split_args(shaper_name).map_or(shaper_name, |(n, _)| n);
        INPUT_SHAPERS.iter().find(|s| s.name == name)
    }

    /// A shaper's argument as parse_val() reads it: a float with a '.', otherwise an int.
    #[derive(Debug, Clone, Copy, PartialEq)]
    enum Arg {
        Int(i64),
        Float(f64),
    }

    impl Arg {
        fn f(self) -> f64 {
            match self {
                Arg::Int(i) => i as f64,
                Arg::Float(f) => f,
            }
        }
    }

    fn parse_val(s: &str) -> Result<Arg, String> {
        if s.contains('.') {
            s.parse::<f64>()
                .map(Arg::Float)
                .map_err(|_| format!("could not convert string to float: '{s}'"))
        } else {
            s.parse::<i64>()
                .map(Arg::Int)
                .map_err(|_| format!("invalid literal for int() with base 10: '{s}'"))
        }
    }

    /// re.findall(r"(?:(\w+)\s*=\s*)?\s*([\d.]+)", args): (name or "", value) pairs.
    fn find_args(args: &str) -> Vec<(&str, &str)> {
        let b = args.as_bytes();
        let n = b.len();
        let is_ws = |c: u8| c == b' ' || (b'\t'..=b'\r').contains(&c);
        let is_num = |c: u8| c.is_ascii_digit() || c == b'.';
        let skip_ws = |mut i: usize| {
            while i < n && is_ws(b[i]) {
                i += 1;
            }
            i
        };
        let num_end = |mut i: usize| {
            while i < n && is_num(b[i]) {
                i += 1;
            }
            i
        };
        let word_end = |i: usize| args[i..].char_indices().find(|&(_, c)| !is_word(c)).map_or(n, |(j, _)| i + j);
        let mut out = Vec::new();
        let mut i = 0;
        while i < n {
            if !args.is_char_boundary(i) {
                i += 1;
                continue;
            }
            // with a name: (\w+)\s*=\s*\s*([\d.]+)
            let we = word_end(i);
            if we > i {
                let j = skip_ws(we);
                if j < n && b[j] == b'=' {
                    let v = skip_ws(j + 1);
                    let ve = num_end(v);
                    if ve > v {
                        out.push((&args[i..we], &args[v..ve]));
                        i = ve;
                        continue;
                    }
                }
            }
            // without: \s*([\d.]+)
            let v = skip_ws(i);
            let ve = num_end(v);
            if ve > v {
                out.push(("", &args[v..ve]));
                i = ve;
                continue;
            }
            i += 1;
        }
        out
    }

    /// mathutil.mat_transp()
    fn mat_transp(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
        if a.is_empty() {
            return Vec::new();
        }
        (0..a[0].len()).map(|i| a.iter().map(|a_j| a_j[i]).collect()).collect()
    }

    /// sum(map(operator.mul, a, b)): over the shorter of the two, in order.
    fn dot(a: &[f64], b: &[f64]) -> f64 {
        let mut s = 0.;
        for (x, y) in a.iter().zip(b) {
            s += x * y;
        }
        s
    }

    /// mathutil.mat_mat_mul()
    fn mat_mat_mul(a: &[Vec<f64>], b: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
        if a[0].len() != b.len() {
            return None;
        }
        let bt = mat_transp(b);
        Some(a.iter().map(|a_i| bt.iter().map(|bt_j| dot(a_i, bt_j)).collect()).collect())
    }

    /// mathutil.mat_mul_transp(): a times its transpose.
    fn mat_mul_transp(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
        let mut res: Vec<Vec<f64>> = a
            .iter()
            .enumerate()
            .map(|(i, a_i)| a[..=i].iter().map(|a_j| dot(a_i, a_j)).collect())
            .collect();
        for i in 0..res.len() {
            let upper: Vec<f64> = res[i + 1..].iter().map(|res_j| res_j[i]).collect();
            res[i].extend(upper);
        }
        res
    }

    /// mathutil.gaussian_solve() (not underdetermined).
    fn gaussian_solve(a: &[Vec<f64>], rhs: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
        let mut res: Vec<Vec<f64>> = rhs.to_vec();
        let mut m: Vec<Vec<f64>> = a.to_vec();
        let rows_m = m.len();
        for i in (0..rows_m).rev() {
            // a pivot, and the rows swapped
            let mut j = 0;
            let mut best = f64::NEG_INFINITY;
            for (k, m_k) in m[..=i].iter().enumerate() {
                let v = m_k[i].abs();
                if v > best {
                    best = v;
                    j = k;
                }
            }
            if i != j {
                m.swap(i, j);
                res.swap(i, j);
            }
            // the i-th row scaled (and its last column dropped)
            if m[i][i].abs() < 1e-10 {
                return None;
            }
            let recipr = 1. / m[i][i];
            let m_i: Vec<f64> = m[i][..i].iter().map(|v| v * recipr).collect();
            let res_i: Vec<f64> = res[i].iter().map(|v| v * recipr).collect();
            m[i] = m_i.clone();
            res[i] = res_i.clone();
            // the last column zeroed in the rows before i, and removed
            for j in 0..i {
                let c = m[j][i];
                m[j] = m[j].iter().zip(&m_i).map(|(m_j_k, m_i_k)| m_j_k - c * m_i_k).collect();
                res[j] = res[j]
                    .iter()
                    .zip(&res_i)
                    .map(|(res_j_k, res_i_k)| res_j_k - c * res_i_k)
                    .collect();
            }
        }
        // the system with the lower-triangular matrix
        let mut rest = mat_transp(&res);
        if rest.is_empty() {
            return Some(res);
        }
        for rest_k in rest.iter_mut() {
            for i in 1..rows_m {
                let s = dot(&m[i], &rest_k[..i]);
                rest_k[i] -= s;
            }
        }
        Some(mat_transp(&rest))
    }

    /// mathutil.pseudo_inverse()
    fn pseudo_inverse(m: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
        let mt = mat_transp(m);
        let mtm = mat_mul_transp(&mt);
        gaussian_solve(&mtm, &mt)
    }

    /// get_mzv_coeffs()
    fn get_mzv_coeffs(n: i64, t: f64) -> Result<Shaper, String> {
        if n < 3 {
            return Err(format!("Too small n={n}, must be at least 3"));
        }
        let nf = n as f64;
        if nf <= 2. * t + 1. + 1e-7 {
            return Err(format!(
                "Too large t={t:.6} for n={n}, must be less than {:.6}",
                0.5 * (nf - 1.)
            ));
        }
        // the projected duration with n -> infinity, for the shaper's zeros
        let tau = t * (nf - 2.) / (nf - 2. * t - 1.);
        let tt: Vec<f64> = (0..n).map(|i| i as f64 * t / (nf - 1.)).collect();
        // sum(A) = 1, then the zeros (linearly dependent, so not over-constrained)
        let mut m = vec![vec![1.; n as usize]];
        let mut f = vec![1.];
        for i in 0..n - 1 {
            let w: Vec<f64> = tt.iter().map(|tj| 2. * PI * (1. + i as f64 / tau) * tj).collect();
            m.push(w.iter().map(|&w| cos(w)).collect());
            m.push(w.iter().map(|&w| sin(w)).collect());
            f.push(0.);
            f.push(0.);
        }
        let Some(m_inv) = pseudo_inverse(&m) else {
            return Err(format!("Ill-formed shaper with n={n}, t={t:.6}"));
        };
        let a = mat_mat_mul(&[f], &mat_transp(&m_inv))
            .map(|r| r[0].clone())
            .unwrap_or_default();
        if a.iter().any(|&a| a < -0.00001) {
            return Err(format!("Negative-valued shaper with n={n}, t={t:.6}"));
        }
        Ok((a, tt))
    }

    fn get_zv_shaper(shaper_freq: f64, damping_ratio: f64) -> Shaper {
        let df = sqrt(1. - damping_ratio * damping_ratio);
        let k = exp(-damping_ratio * PI / df);
        let t_d = 1. / (shaper_freq * df);
        (vec![1., k], vec![0., 0.5 * t_d])
    }

    fn get_zvd_shaper(shaper_freq: f64, damping_ratio: f64) -> Shaper {
        let df = sqrt(1. - damping_ratio * damping_ratio);
        let k = exp(-damping_ratio * PI / df);
        let t_d = 1. / (shaper_freq * df);
        (vec![1., 2. * k, k * k], vec![0., 0.5 * t_d, t_d])
    }

    fn get_mzv_shaper(shaper_freq: f64, damping_ratio: f64, n: i64, t: f64, tau: f64) -> Result<Shaper, String> {
        let nf = n as f64;
        let t = if tau == 0. && t == 0. {
            0.75
        } else if tau != 0. {
            // the shaper's duration from its projected duration with n -> infinity
            tau * (nf - 1.) / (nf + 2. * tau - 2.)
        } else {
            t
        };
        let (mut a, mut tt) = get_mzv_coeffs(n, t)?;
        // the damping
        let df = sqrt(1. - damping_ratio * damping_ratio);
        let k = exp(-2. * t * damping_ratio * PI / ((nf - 1.) * df));
        let t_d = 1. / (shaper_freq * df);
        let mut kp = k;
        for i in 1..n as usize {
            tt[i] *= t_d;
            a[i] *= kp;
            kp *= k;
        }
        Ok((a, tt))
    }

    fn get_ei_shaper(shaper_freq: f64, damping_ratio: f64, v_tol: f64) -> Shaper {
        let df = sqrt(1. - damping_ratio * damping_ratio);
        let t_d = 1. / (shaper_freq * df);
        let dr = damping_ratio;
        let a1 = (0.24968 + 0.24961 * v_tol) + ((0.80008 + 1.23328 * v_tol) + (0.49599 + 3.17316 * v_tol) * dr) * dr;
        let a3 = (0.25149 + 0.21474 * v_tol) + ((-0.83249 + 1.41498 * v_tol) + (0.85181 - 4.90094 * v_tol) * dr) * dr;
        let a2 = 1. - a1 - a3;
        let t2 = 0.4999
            + (((0.46159 + 8.57843 * v_tol) * v_tol)
                + (((4.26169 - 108.644 * v_tol) * v_tol) + ((1.75601 + 336.989 * v_tol) * v_tol) * dr) * dr)
                * dr;
        (vec![a1, a2, a3], vec![0., t2 * t_d, t_d])
    }

    /// _get_shaper_from_expansion_coeffs()
    fn from_expansion_coeffs(shaper_freq: f64, damping_ratio: f64, t: &[[f64; 4]], a: &[[f64; 4]]) -> Shaper {
        let tau = 1. / shaper_freq;
        let k = 4;
        let (mut tt, mut aa) = (Vec::new(), Vec::new());
        for i in 0..a.len() {
            let mut u = t[i][k - 1];
            let mut v = a[i][k - 1];
            for j in 0..k - 1 {
                u = u * damping_ratio + t[i][k - j - 2];
                v = v * damping_ratio + a[i][k - j - 2];
            }
            tt.push(u * tau);
            aa.push(v);
        }
        (aa, tt)
    }

    fn get_2hump_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> Shaper {
        let t = [
            [0., 0., 0., 0.],
            [0.49890, 0.16270, -0.54262, 6.16180],
            [0.99748, 0.18382, -1.58270, 8.17120],
            [1.49920, -0.09297, -0.28338, 1.85710],
        ];
        let a = [
            [0.16054, 0.76699, 2.26560, -1.22750],
            [0.33911, 0.45081, -2.58080, 1.73650],
            [0.34089, -0.61533, -0.68765, 0.42261],
            [0.15997, -0.60246, 1.00280, -0.93145],
        ];
        from_expansion_coeffs(shaper_freq, damping_ratio, &t, &a)
    }

    fn get_3hump_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> Shaper {
        let t = [
            [0., 0., 0., 0.],
            [0.49974, 0.23834, 0.44559, 12.4720],
            [0.99849, 0.29808, -2.36460, 23.3990],
            [1.49870, 0.10306, -2.01390, 17.0320],
            [1.99960, -0.28231, 0.61536, 5.40450],
        ];
        let a = [
            [0.11275, 0.76632, 3.29160, -1.44380],
            [0.23698, 0.61164, -2.57850, 4.85220],
            [0.30008, -0.19062, -2.14560, 0.13744],
            [0.23775, -0.73297, 0.46885, -2.08650],
            [0.11244, -0.45439, 0.96382, -1.46000],
        ];
        from_expansion_coeffs(shaper_freq, damping_ratio, &t, &a)
    }

    /// Binds a shaper's arguments to its parameters (the names after the frequency and the
    /// damping ratio, with their defaults), as a Python call does.
    fn bind(func: &str, params: &[(&str, Arg)], args_l: &[Arg], args_kv: &[(&str, Arg)]) -> Result<Vec<Arg>, String> {
        let np = params.len() + 2;
        if args_l.len() > params.len() {
            return Err(format!(
                "{func}() takes from 2 to {np} positional arguments but {} were given",
                args_l.len() + 2
            ));
        }
        let mut vals: Vec<Arg> = params.iter().map(|p| p.1).collect();
        vals[..args_l.len()].copy_from_slice(args_l);
        for (k, v) in args_kv {
            match params.iter().position(|p| p.0 == *k) {
                Some(i) if i < args_l.len() => return Err(format!("{func}() got multiple values for argument '{k}'")),
                Some(i) => vals[i] = *v,
                None => return Err(format!("{func}() got an unexpected keyword argument '{k}'")),
            }
        }
        Ok(vals)
    }

    /// init_shaper(): amplitudes and times for a shaper type (its name, or "name(args)"), a
    /// frequency and a damping ratio. Ok(None) for an unknown type; Err with the reason
    /// (Klipper's "Failed to initialize shaper: " goes before it).
    pub fn init_shaper(shaper_name: &str, shaper_freq: f64, damping_ratio: f64) -> Result<Option<Shaper>, String> {
        let (name, args) = match split_args(shaper_name) {
            Some((n, a)) => (n, a),
            None => (shaper_name, ""),
        };
        let mut args_l = Vec::new();
        let mut args_kv = Vec::new();
        for (k, v) in find_args(args) {
            let v = parse_val(v)?;
            if k.is_empty() {
                args_l.push(v);
            } else {
                args_kv.push((k, v));
            }
        }
        if !args_l.is_empty() && !args_kv.is_empty() {
            return Err("Mixing named and non-named shaper parameters is not supported".into());
        }
        let no_args = |func: &str| bind(func, &[], &args_l, &args_kv).map(|_| ());
        Ok(Some(match name {
            "zv" => {
                no_args("get_zv_shaper")?;
                get_zv_shaper(shaper_freq, damping_ratio)
            }
            "mzv" => {
                let p = [("n", Arg::Int(3)), ("t", Arg::Float(0.)), ("tau", Arg::Float(0.))];
                let v = bind("get_mzv_shaper", &p, &args_l, &args_kv)?;
                let n = match v[0] {
                    Arg::Int(n) => n,
                    Arg::Float(_) => return Err("'float' object cannot be interpreted as an integer".into()),
                };
                get_mzv_shaper(shaper_freq, damping_ratio, n, v[1].f(), v[2].f())?
            }
            "zvd" => {
                no_args("get_zvd_shaper")?;
                get_zvd_shaper(shaper_freq, damping_ratio)
            }
            "ei" => {
                let p = [("v_tol", Arg::Float(1. / SHAPER_VIBRATION_REDUCTION))];
                let v = bind("get_ei_shaper", &p, &args_l, &args_kv)?;
                get_ei_shaper(shaper_freq, damping_ratio, v[0].f())
            }
            "2hump_ei" => {
                no_args("get_2hump_ei_shaper")?;
                get_2hump_ei_shaper(shaper_freq, damping_ratio)
            }
            "3hump_ei" => {
                no_args("get_3hump_ei_shaper")?;
                get_3hump_ei_shaper(shaper_freq, damping_ratio)
            }
            _ => return Ok(None),
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Within `tol` of each other, relative to the larger (libm's exp, cos and sin may be an ulp
    /// from the C library's that Python uses).
    fn close(a: &[f64], b: &[f64], tol: f64) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tol * x.abs().max(y.abs()))
    }

    #[test]
    fn v014_shapers_match_klipper() {
        // Klipper v0.14's shaper_defs.py run on the same arguments (python3; repr of A and T)
        type Case<'a> = (&'a str, f64, f64, &'a [f64], &'a [f64]);
        let cases: [Case; 13] = [
            (
                "mzv",
                50.0,
                0.1,
                &[0.2928932188134524, 0.32687415041000684, 0.18239874354058666],
                &[0.0, 0.00753778361444409, 0.01507556722888818],
            ),
            (
                "ei",
                50.0,
                0.1,
                &[0.35488138, 0.45299809, 0.19212052999999998],
                &[0.0, 0.010144802972942825, 0.02010075630518424],
            ),
            (
                "2hump_ei",
                45.0,
                0.1,
                &[0.2586675, 0.36011950000000004, 0.27290311, 0.10882055],
                &[0.0, 0.01146456888888889, 0.022404582222222223, 0.03308725111111112],
            ),
            (
                "3hump_ei",
                52.0,
                0.05,
                &[0.159114525, 0.261722275, 0.28520218, 0.20201281249999997, 0.09194754999999999],
                &[
                    0.0,
                    0.009890961057692308,
                    0.019430911057692308,
                    0.02886437019230769,
                    0.03822497043269231,
                ],
            ),
            (
                "ei",
                40.0,
                0.3,
                &[0.57960202, 0.33208461, 0.08831336999999997],
                &[0.0, 0.0139712192272878, 0.026207120918047958],
            ),
            (
                "mzv(n=4, t=0.9)",
                50.0,
                0.1,
                &[
                    0.19098300562505272,
                    0.2556862503695368,
                    0.2115594281805411,
                    0.10818567384361166,
                ],
                &[0.0, 0.006030226891555272, 0.012060453783110544, 0.018090680674665818],
            ),
            (
                "mzv(5, 1.2)",
                40.0,
                0.05,
                &[
                    0.09980583678442373,
                    0.22206209786075856,
                    0.25859775776033134,
                    0.18386934823944326,
                    0.06842672219324143,
                ],
                &[
                    0.0,
                    0.007509392614826383,
                    0.015018785229652765,
                    0.022528177844479146,
                    0.03003757045930553,
                ],
            ),
            (
                "mzv(tau=0.8)",
                50.0,
                0.1,
                &[0.3691113215246353, 0.215549725241493, 0.25025810772802093],
                &[0.0, 0.0061848480939028444, 0.012369696187805689],
            ),
            (
                "2hump_ei",
                60.0,
                0.3,
                &[0.5613985, 0.2889665, 0.10581297, 0.044334849999999995],
                &[0.0, 0.01108738, 0.01884675666666667, 0.024932441666666666],
            ),
            (
                "3hump_ei",
                30.0,
                0.2,
                &[
                    0.3861276,
                    0.29498559999999996,
                    0.17723152000000003,
                    0.093218,
                    0.048434799999999986,
                ],
                &[
                    0.0,
                    0.02216692,
                    0.038357133333333335,
                    0.052500399999999996,
                    0.06703294666666666,
                ],
            ),
            (
                "zvd",
                33.0,
                0.2,
                &[1.0, 1.053241198660606, 0.27732925563900757],
                &[0.0, 0.015463950396358448, 0.030927900792716897],
            ),
            ("zv", 21.0, 0.5, &[1.0, 0.16303353482158048], &[0.0, 0.02749286996141075]),
            (
                "ei(v_tol=0.1)",
                50.0,
                0.1,
                &[0.37511486000000005, 0.41740318, 0.20748195999999997],
                &[0.0, 0.010252131674811205, 0.02010075630518424],
            ),
        ];
        for (name, f, dr, a, t) in cases {
            let (ra, rt) = v014::init_shaper(name, f, dr).unwrap().unwrap();
            assert!(close(&ra, a, 1e-14), "{name}: A {ra:?} vs {a:?}");
            assert!(close(&rt, t, 1e-15), "{name}: T {rt:?} vs {t:?}");
        }
    }

    #[test]
    fn v014_mzv_by_default_is_v011s() {
        let (a, t) = v014::init_shaper("mzv", 47., 0.12).unwrap().unwrap();
        let (a1, t1) = v011::shaper("mzv", 47., 0.12).unwrap();
        assert!(close(&a, &a1, 1e-12) && close(&t, &t1, 1e-15), "{a:?} {t:?} vs {a1:?} {t1:?}");
    }

    #[test]
    fn v014_names_and_errors() {
        assert_eq!(v014::get_shaper_cfg("mzv(n=4)").map(|s| s.name), Some("mzv"));
        assert_eq!(v014::get_shaper_cfg("ei").map(|s| s.max_damping_ratio), Some(0.4));
        assert!(v014::get_shaper_cfg("MZV").is_none());
        assert!(v014::init_shaper("foo", 50., 0.1).unwrap().is_none());
        let e = |s: &str| v014::init_shaper(s, 50., 0.1).unwrap_err();
        assert_eq!(e("mzv(n=2)"), "Too small n=2, must be at least 3");
        assert_eq!(
            e("mzv(n=3, t=1.0)"),
            "Too large t=1.000000 for n=3, must be less than 1.000000"
        );
        assert_eq!(
            e("mzv(4, t=0.9)"),
            "Mixing named and non-named shaper parameters is not supported"
        );
        assert_eq!(e("mzv(3, 0.2)"), "Negative-valued shaper with n=3, t=0.200000");
        // eleven pulses: more than the step generation takes (Pulses::new() refuses them)
        let (a, t) = v014::init_shaper("mzv(n=11)", 50., 0.1).unwrap().unwrap();
        assert_eq!(a.len(), 11);
        assert!(crate::itersolve::Pulses::new(&a, &t).is_none());
    }
}
