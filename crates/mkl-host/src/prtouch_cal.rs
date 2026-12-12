// prtouch's trigger computation (cal_tri_data and get_valid_ch): where in a
// touch's 32 pressure samples the nozzle met the bed, and how far Z had
// travelled at that moment. Pure arithmetic, kept apart from the module so it
// can be checked against stock's own logged waveforms.
//
// Clean-room: written from the prtouch specification (sections 6.1-6.3) only.

use std::f64::consts::PI;

/// One step record: the step MCU's tick (s) and the steps still to go.
#[derive(Debug, Clone, Copy, Default)]
pub struct StepRec {
    pub tick: f64,
    pub step: f64,
    pub index: i64,
}

/// One pressure sample: the bed MCU's tick (s) and the four gauges.
#[derive(Debug, Clone, Copy, Default)]
pub struct PresRec {
    pub tick: f64,
    pub ch: [f64; 4],
    pub index: i64,
}

/// get_valid_ch(): each gauge's distance from the probe point to its mesh corner, or the
/// "not triggered" mark for gauges whose bit is not set.
pub fn channel_scores(tri_chs: i64, pos: [f64; 2], mesh_min: [f64; 2], mesh_max: [f64; 2]) -> (usize, [f64; 4]) {
    let corners = [
        [mesh_min[0], mesh_min[1]],
        [mesh_max[0], mesh_min[1]],
        [mesh_min[0], mesh_max[1]],
        [mesh_max[0], mesh_max[1]],
    ];
    let none = invalid_score(mesh_max);
    let mut s = [none; 4];
    for (i, c) in corners.iter().enumerate() {
        if tri_chs & (1 << i) != 0 {
            s[i] = ((pos[0] - c[0]).powi(2) + (pos[1] - c[1]).powi(2)).sqrt();
        }
    }
    let mut best = 0;
    for i in 1..4 {
        if s[i] < s[best] {
            best = i;
        }
    }
    (best, s)
}

/// The score of a gauge that did not trigger.
pub fn invalid_score(mesh_max: [f64; 2]) -> f64 {
    mesh_max[0] * mesh_max[1] * 2.
}

/// Steps 2-4 of section 6.2: the outlier clamp, then the high-pass and low-pass filters.
/// `despike`: the Nebula Pad build's (pr_version 307, KE spec section 7) 3-sample de-spike
/// instead of the clamp.
pub fn filter(raw: &[f64], hftr_cut: f64, lftr_k1: f64, acq_ms: f64, despike: bool) -> Vec<f64> {
    let n = raw.len();
    if n == 0 {
        return Vec::new();
    }
    let mut d = raw.to_vec();
    if despike {
        // in place and in order: each sample takes the smallest in magnitude of itself and the
        // next two; the last two are left alone
        for i in 0..n.saturating_sub(2) {
            let d3 = [d[i].abs(), d[i + 1].abs(), d[i + 2].abs()];
            let mut k = 0;
            for j in 1..3 {
                if d3[j] < d3[k] {
                    k = j;
                }
            }
            d[i] = d[i + k];
        }
    } else {
        let mean = d.iter().sum::<f64>() / n as f64;
        let std = (d.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n as f64).sqrt();
        // the last two samples are never clamped; j=0 takes the last sample (Python's d[-1])
        for j in 0..n.saturating_sub(2) {
            if std > 0. && (d[j] - mean).abs() / std > 2. {
                d[j] = if j == 0 { d[n - 1] } else { d[j - 1] };
            }
        }
    }
    let rc = 1. / (2. * PI * hftr_cut);
    let dt = 1. / (1000. / acq_ms);
    let coff = rc / (rc + dt);
    let mut hp = vec![0.; n];
    for i in 1..n {
        hp[i] = (d[i] - d[i - 1] + hp[i - 1]) * coff;
    }
    for i in 1..n {
        hp[i] = hp[i - 1] * (1. - lftr_k1) + hp[i] * lftr_k1;
    }
    hp
}

/// Step 6: the knee of the filtered curve (the first minimum after tilting it by its slope).
pub fn knee(hp: &[f64]) -> usize {
    let n = hp.len();
    if n == 0 {
        return 0;
    }
    let lo = hp.iter().cloned().fold(f64::INFINITY, f64::min);
    let hi = hp.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    // Python divides by zero here; a flat curve has its knee at the start
    if hi == lo {
        return 0;
    }
    let v: Vec<f64> = hp.iter().map(|x| (x - lo) / (hi - lo)).collect();
    let angle = ((v[n - 1] - v[0]) / n as f64).atan();
    let (s, c) = ((-angle).sin(), (-angle).cos());
    let mut best = 0;
    let mut bv = f64::INFINITY;
    for (i, x) in v.iter().enumerate() {
        let r = i as f64 * s + x * c;
        if r < bv {
            bv = r;
            best = i;
        }
    }
    best
}

/// Step 7: the step count at the pressure trigger's time. Returns (step_tri_index, tri_step,
/// step_tri_tick); `step_t` are the step ticks relative to the step MCU's trigger time.
pub fn map_to_step(step_t: &[f64], step_d: &[f64], pres_tri_tick: f64, max_buf_len: usize) -> (usize, f64, f64) {
    let n = step_t.len();
    let mut j = max_buf_len - 1;
    for k in 0..n.saturating_sub(1) {
        // [inf] a record the step MCU never filled (step 0: the touch met the bed before 32
        // records were taken) opens no bracket. The specification's text would interpolate
        // from it; stock's logs (bench F3, F4, H2) show the final count instead.
        if step_d[k] == 0. {
            continue;
        }
        if step_t[k] <= pres_tri_tick && pres_tri_tick <= step_t[k + 1] {
            j = k;
            break;
        }
    }
    let j = j.min(n.saturating_sub(1));
    let tri_step = if j > 0 && j + 1 < n {
        step_d[j] + (step_d[j + 1] - step_d[j]) * (pres_tri_tick - step_t[j]) / (step_t[j + 1] - step_t[j])
    } else {
        step_d[j]
    };
    (j, tri_step, step_t[j])
}

/// One valid channel's result (section 6.2).
#[derive(Debug, Clone)]
pub struct ChanResult {
    pub filtered: Vec<f64>,
    pub pres_tri_index: usize,
    pub pres_tri_tick: f64,
    pub step_tri_index: usize,
    pub tri_step: f64,
    pub step_tri_tick: f64,
    pub cal_tri_z: f64,
    pub out_mm: f64,
}

pub struct CalInput<'a> {
    pub step_res: &'a [StepRec],
    pub pres_res: &'a [PresRec],
    pub step_tri_time: f64,
    pub pres_tri_time: f64,
    pub start_step: f64,
    pub start_pos_z: f64,
    pub oft_z: f64,
    pub mm_per_step: f64,
    pub hftr_cut: f64,
    pub lftr_k1: f64,
    pub acq_ms: f64,
    pub max_buf_len: usize,
    /// the Nebula Pad build's de-spike instead of the outlier clamp
    pub despike: bool,
}

/// cal_tri_data() for one channel.
pub fn channel(inp: &CalInput, ch: usize) -> ChanResult {
    let raw: Vec<f64> = inp.pres_res.iter().map(|p| p.ch[ch]).collect();
    let pres_t: Vec<f64> = inp.pres_res.iter().map(|p| p.tick - inp.pres_tri_time).collect();
    let step_t: Vec<f64> = inp.step_res.iter().map(|s| s.tick - inp.step_tri_time).collect();
    let step_d: Vec<f64> = inp.step_res.iter().map(|s| s.step).collect();
    let filtered = filter(&raw, inp.hftr_cut, inp.lftr_k1, inp.acq_ms, inp.despike);
    let pres_tri_index = knee(&filtered);
    let pres_tri_tick = pres_t.get(pres_tri_index).copied().unwrap_or(0.);
    let (step_tri_index, tri_step, step_tri_tick) = if step_t.is_empty() {
        (0, inp.start_step, 0.)
    } else {
        map_to_step(&step_t, &step_d, pres_tri_tick, inp.max_buf_len)
    };
    let cal_tri_z = (inp.start_step - tri_step) * inp.mm_per_step;
    let out_mm = inp.start_pos_z - cal_tri_z + inp.oft_z;
    ChanResult {
        filtered,
        pres_tri_index,
        pres_tri_tick,
        step_tri_index,
        tri_step,
        step_tri_tick,
        cal_tri_z,
        out_mm,
    }
}

/// print_ary(): "[v0, v1, ... ]" with `st` decimals and stock's trailing ", ".
pub fn print_ary(vals: &[f64], st: usize) -> String {
    let mut s = String::from("[");
    for v in vals {
        s.push_str(&format!("{v:.st$}, "));
    }
    s.push(']');
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    // C-g28's first coarse touch on the bench (stock, 1.3.3.46): channel 1's raw samples and
    // ticks, and what stock logged for it.
    const CH1: [f64; 32] = [
        -7., 12., -10., -5., 14., 37., -12., -3., -15., -22., -31., -19., 16., 2., 25., 4., 0., -19., 7., 4., 25., -27., -16.,
        15., 20., 30., 5., -2., -11., 198., 2273., 4317.,
    ];
    const CH1_FILTERED: [f64; 32] = [
        0., 9., -4., -1., 9., 17., -12., -6., -9., -9., -10., -1., 17., 6., 14., -1., -4., -12., 4., 3., 12., -17., -8., 11.,
        11., 12., -5., -8., -10., 95., 1075., 1756.,
    ];

    #[test]
    fn bench_touch_c_g28() {
        let f = filter(&CH1, 10., 0.85, 12., false);
        for (a, b) in f.iter().zip(CH1_FILTERED.iter()) {
            assert_eq!(format!("{a:.0}"), format!("{b:.0}"));
        }
        assert_eq!(format!("{:.3}", f[28]), "-9.513");
        assert_eq!(format!("{:.3}", f[31]), "1756.455");
        assert_eq!(knee(&f), 28);
        // the step records of that touch: ticks 4.621 .. 4.771 every 5 ms, then 4.773
        let mut st = Vec::new();
        let mut sd = Vec::new();
        for i in 0..32 {
            st.push(if i == 31 { 47730. } else { 46210. + 50. * i as f64 } / 10000. - 4.773);
            sd.push(if i == 31 { 181020. } else { 181504. - 16. * i as f64 });
        }
        // pressure trigger tick: sample 28 at 7.234 s, trigger time 7.273 s
        let (j, tri, t) = map_to_step(&st, &sd, 7.234 - 7.273, 32);
        assert_eq!(j, 22);
        assert_eq!(format!("{tri:.1}"), "181142.4");
        assert_eq!(format!("{t:.3}"), "-0.042");
        assert_eq!(format!("{:.3}", (195840. - tri) * 0.0015625), "22.965");
    }

    #[test]
    fn scores_c_g28() {
        let (best, s) = channel_scores(14, [103.914, 116.124], [5., 5.], [215., 215.]);
        assert_eq!(best, 2);
        assert_eq!(s[0], 92450.0);
        assert_eq!(format!("{:.3}", s[1]), "157.126");
        assert_eq!(format!("{:.3}", s[2]), "139.859");
    }

    fn tag_body(line: &str) -> Option<(&str, &str)> {
        // "[INFO] date [root] [module:func:line] [TAG] body"
        let r = line.find("[root] [")? + 8;
        let i = r + line[r..].find("] [")?;
        let rest = &line[i + 3..];
        let j = rest.find("] ")?;
        Some((&rest[..j], &rest[j + 2..]))
    }

    fn nums(s: &str) -> Vec<f64> {
        s.trim_matches(|c| c == '[' || c == ']' || c == ' ')
            .split(',')
            .filter_map(|x| x.trim().parse().ok())
            .collect()
    }

    fn kv(s: &str, k: &str) -> f64 {
        let i = s.find(&format!("{k}=")).unwrap() + k.len() + 1;
        s[i..].split([',', ' ']).next().unwrap().parse().unwrap()
    }

    /// Every touch of stock klippy.log windows (the logged raw samples, ticks and steps) run
    /// through this module and compared with what stock logged. The files are named in
    /// MKL_PRTOUCH_BENCH_LOGS (a path list); without it the test does nothing.
    #[test]
    fn bench_logs() {
        let Some(list) = std::env::var_os("MKL_PRTOUCH_BENCH_LOGS") else {
            return;
        };
        let (mut runs, mut runs_ok, mut touches, mut touches_ok) = (0, 0, 0, 0);
        for path in std::env::split_paths(&list) {
            let text = std::fs::read_to_string(&path).unwrap();
            // one touch: the lines from [VALID_CH] to [OUT_MMS]
            let mut block: Vec<(String, String)> = Vec::new();
            for line in text.lines() {
                let Some((tag, body)) = tag_body(line) else { continue };
                if tag == "VALID_CH" {
                    block.clear();
                }
                block.push((tag.to_string(), body.to_string()));
                if tag != "OUT_MMS" || block[0].0 != "VALID_CH" {
                    continue;
                }
                let get = |t: &str| block.iter().find(|(x, _)| x == t).map(|(_, b)| b.clone());
                let (Some(st), Some(sd), Some(pt)) = (get("STEP_TICK"), get("STEP_DATA"), get("PRES_TICK")) else {
                    continue;
                };
                let (st, sd, pt) = (nums(&st), nums(&sd), nums(&pt));
                let mut pres = vec![PresRec::default(); pt.len()];
                for (i, p) in pres.iter_mut().enumerate() {
                    p.tick = pt[i];
                }
                for (tag, b) in &block {
                    if tag == "SHOW_WAVE" {
                        let v = nums(b);
                        let ch = v[0] as usize;
                        for i in 0..pres.len() {
                            pres[i].ch[ch] = v[1 + i];
                        }
                    }
                }
                let steps: Vec<StepRec> = st
                    .iter()
                    .zip(&sd)
                    .map(|(t, s)| StepRec {
                        tick: *t,
                        step: *s,
                        index: 0,
                    })
                    .collect();
                let mut i = 0;
                let mut all = true;
                touches += 1;
                while i < block.len() {
                    if let Some(ch) = block[i].0.strip_prefix("CAL_TRI_DATA_FILTER_CH") {
                        let ch: usize = ch.parse().unwrap();
                        let logged = nums(&block[i].1);
                        let pm = &block[i + 1].1;
                        let sm = &block[i + 2].1;
                        let om = &block[i + 3].1;
                        let pti = kv(pm, "pres_tri_index") as usize;
                        let sti = kv(sm, "step_tri_index") as usize;
                        let inp = CalInput {
                            step_res: &steps,
                            pres_res: &pres,
                            step_tri_time: st[sti] - kv(sm, "step_tri_tick"),
                            pres_tri_time: pt[pti] - kv(pm, "pres_tri_tick"),
                            start_step: kv(sm, "start_step"),
                            start_pos_z: kv(om, "start_pos_z"),
                            oft_z: kv(om, "oft_z"),
                            mm_per_step: 0.0015625,
                            hftr_cut: 10.,
                            lftr_k1: 0.85,
                            acq_ms: 12.,
                            max_buf_len: 32,
                            despike: false,
                        };
                        let r = channel(&inp, ch);
                        let f_ok = r
                            .filtered
                            .iter()
                            .zip(&logged)
                            .all(|(a, b)| format!("{a:.0}") == format!("{b:.0}"))
                            && r.pres_tri_index == pti;
                        runs += 1;
                        runs_ok += f_ok as usize;
                        let z_ok =
                            (r.cal_tri_z - kv(om, "cal_tri_z")).abs() < 0.0021 && (r.out_mm - kv(om, "out_mm")).abs() < 0.0021;
                        if !f_ok || !z_ok {
                            eprintln!(
                                "{}: ch{ch} idx {} vs {pti}, cal_tri_z {:.3} vs {}",
                                path.display(),
                                r.pres_tri_index,
                                r.cal_tri_z,
                                kv(om, "cal_tri_z")
                            );
                        }
                        all &= f_ok && z_ok;
                        i += 4;
                    } else {
                        i += 1;
                    }
                }
                touches_ok += all as usize;
                block.clear();
            }
        }
        eprintln!("channel runs {runs_ok}/{runs}, touches {touches_ok}/{touches}");
        assert_eq!(runs, runs_ok);
        assert_eq!(touches, touches_ok);
    }

    /// The KE's first gauge touch of bench C-zauto (mkspec3): the raw samples stock logged as
    /// [PRES_CH0] and its [CAL_TRI_DATA_FILTER_CH0] waveform, knee at 28.
    #[test]
    fn ke_despike_bench_c_zauto() {
        let raw = [
            35., -21., -16., 30., -3., 39., 1., -15., 17., 36., 25., 37., 1., 33., 8., 26., -3., 27., 15., -12., -8., 4., -20.,
            -11., 14., 2., 35., 23., -14., 2230., 4517., 7105.,
        ];
        let logged = [
            0., 0., 6., 5., 5., 3., 2., -7., 10., 12., -4., -4., -2., 2., -4., -3., -2., -5., -2., 5., 4., 2., -6., 2., 2., 1.,
            -7., -5., -3., 1086., 1890., 2523.,
        ];
        let f = filter(&raw, 10., 0.85, 12., true);
        for (i, (a, b)) in f.iter().zip(logged.iter()).enumerate() {
            assert!((a - b).abs() <= 1., "sample {i}: {a} vs {b}");
        }
        assert_eq!(knee(&f), 28);
    }

    #[test]
    fn no_bracket_takes_final_count() {
        let st: Vec<f64> = (0..32).map(|i| -0.5 + 0.005 * i as f64).collect();
        let sd: Vec<f64> = (0..32).map(|i| 1000. - i as f64).collect();
        let (j, tri, _) = map_to_step(&st, &sd, 5.0, 32);
        assert_eq!((j, tri), (31, 969.));
    }
}
