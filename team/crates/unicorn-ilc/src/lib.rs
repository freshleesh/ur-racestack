//! Lap-to-lap learning (iterative learning control) of a curvature correction per raceline position (2026-12-08).
//!
//! The car drives the same raceline every lap, so most of its lateral error repeats at the same places (model errors:
//! slip, understeer, the map). After each lap the correction is moved against that lap's error:
//!
//! ```text
//! k(s) <- clip( smooth( k(s) - gain * e(s + lead) ), +-max )
//! ```
//!
//! `e` is the lap's mean lateral error per bin (left +), `lead` looks further along the line because a curvature
//! change shows in the lateral error only later, `smooth` is a centered moving average over the lap (closed). The
//! controller adds `k` to its feed-forward curvature at its preview point. Sim (team/tools/ctrl_id/sim.py, car with
//! the taped-tyre slip, controller with the normal one): gain 0.3, lead 1.5 m, smooth 1.0 m took the lap mean |e|
//! 4.6 -> 0.7 cm and max 17.8 -> 2.3 cm in 10 laps and stayed there for 15; gain 0.5 / lead 0.5 m or smooth 0.25 m
//! grew again.

#[derive(Clone, Debug)]
pub struct Params {
    pub ds: f64,
    pub gain: f64,
    pub lead_m: f64,
    /// Speed-dependent lead [s]: when > 0 and speed is provided via `push_v`, lead = clamp(v * lead_time, 0.8, 2.5) m.
    pub lead_time: f64,
    pub smooth_m: f64,
    pub max: f64,
    /// a lap is learned only when this share of its bins has a value (measured or filled)
    pub min_coverage: f64,
    /// empty bins up to this long between measured ones are filled linearly [m]
    pub fill_m: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { ds: 0.1, gain: 0.3, lead_m: 1.5, lead_time: 0.40, smooth_m: 1.0, max: 0.3, min_coverage: 0.9, fill_m: 0.5 }
    }
}

#[derive(Clone, Debug)]
pub struct LapStats {
    pub coverage: f64,
    pub mean_abs_e: f64,
    pub max_abs_e: f64,
    pub learned: bool,
    pub max_abs_k: f64,
}

#[derive(Clone, Debug)]
pub struct Ilc {
    pub p: Params,
    pub length: f64,
    /// bin spacing actually used (length / n)
    pub ds: f64,
    pub k: Vec<f64>,
    acc: Vec<f64>,
    v_acc: Vec<f64>,
    cnt: Vec<u32>,
    max_e: f64,
    s_prev: Option<f64>,
}

impl Ilc {
    pub fn new(length: f64, p: Params) -> Self {
        let n = ((length / p.ds).round() as usize).max(8);
        Self { ds: length / n as f64, length, k: vec![0.0; n], acc: vec![0.0; n], v_acc: vec![0.0; n], cnt: vec![0; n], max_e: 0.0, s_prev: None, p }
    }

    pub fn n(&self) -> usize {
        self.k.len()
    }

    fn bin(&self, s: f64) -> usize {
        ((s.rem_euclid(self.length) / self.ds) as usize).min(self.n() - 1)
    }

    /// One controller sample (position s along the line, lateral error e). Uses fixed `lead_m`.
    pub fn push(&mut self, s: f64, e: f64) -> Option<LapStats> {
        self.push_v(s, e, 0.0)
    }

    /// One controller sample with car speed `v` [m/s] for speed-dependent lead (`v * lead_time`).
    pub fn push_v(&mut self, s: f64, e: f64, v: f64) -> Option<LapStats> {
        let mut out = None;
        if let Some(sp) = self.s_prev {
            if sp - s > 0.5 * self.length {
                out = Some(self.lap_done());
            }
        }
        self.s_prev = Some(s);
        let b = self.bin(s);
        self.acc[b] += e;
        self.v_acc[b] += v.max(0.0);
        self.cnt[b] += 1;
        self.max_e = self.max_e.max(e.abs());
        out
    }

    /// Learn from the samples since the last lap (if it covered enough of the line) and start a new lap.
    pub fn lap_done(&mut self) -> LapStats {
        let n = self.n();
        let mut e: Vec<f64> = (0..n).map(|i| if self.cnt[i] > 0 { self.acc[i] / f64::from(self.cnt[i]) } else { f64::NAN }).collect();
        let mut v_bin: Vec<f64> = (0..n).map(|i| if self.cnt[i] > 0 { self.v_acc[i] / f64::from(self.cnt[i]) } else { f64::NAN }).collect();
        // empty bins between samples (at 6.5 m/s and 50 Hz the car moves 13 cm per sample, more than a 10 cm bin):
        // linear between the nearest filled neighbours (closed lap) when the gap is at most fill_m long
        let max_gap = (self.p.fill_m / self.ds).round() as usize;
        let filled: Vec<usize> = (0..n).filter(|&i| self.cnt[i] > 0).collect();
        let mut have = filled.len();
        if !filled.is_empty() {
            for (j, &a) in filled.iter().enumerate() {
                let b = filled[(j + 1) % filled.len()];
                let gap = (b + n - a) % n; // bins from a to b
                if gap > 1 && gap <= max_gap + 1 {
                    for k in 1..gap {
                        let i = (a + k) % n;
                        let frac = k as f64 / gap as f64;
                        e[i] = e[a] + (e[b] - e[a]) * frac;
                        v_bin[i] = v_bin[a] + (v_bin[b] - v_bin[a]) * frac;
                        have += 1;
                    }
                }
            }
        }
        let e: Vec<f64> = e.iter().map(|x| if x.is_finite() { *x } else { 0.0 }).collect();
        let v_bin: Vec<f64> = v_bin.iter().map(|x| if x.is_finite() { *x } else { 0.0 }).collect();
        let coverage = have as f64 / n as f64;
        let n_meas = self.cnt.iter().filter(|&&c| c > 0).count();
        let mean_abs_e = if n_meas > 0 {
            (0..n).filter(|&i| self.cnt[i] > 0).map(|i| e[i].abs()).sum::<f64>() / n_meas as f64
        } else {
            f64::NAN
        };
        let learned = coverage >= self.p.min_coverage;
        if learned {
            let raw: Vec<f64> = (0..n)
                .map(|i| {
                    let lm = if self.p.lead_time > 0.0 && v_bin[i] > 0.5 {
                        (v_bin[i] * self.p.lead_time).clamp(0.8, 2.5)
                    } else {
                        self.p.lead_m
                    };
                    let lead = (lm / self.ds).round() as usize;
                    self.k[i] - self.p.gain * e[(i + lead) % n]
                })
                .collect();
            let w = ((self.p.smooth_m / self.ds).round() as usize).max(1);
            let norm = (2 * w + 1) as f64;
            self.k = (0..n)
                .map(|i| {
                    let s: f64 = (0..=2 * w).map(|j| raw[(i + n + j - w) % n]).sum();
                    (s / norm).clamp(-self.p.max, self.p.max)
                })
                .collect();
        }
        let stats = LapStats {
            coverage,
            mean_abs_e,
            max_abs_e: self.max_e,
            learned,
            max_abs_k: self.k.iter().fold(0.0, |m: f64, x| m.max(x.abs())),
        };
        self.acc.iter_mut().for_each(|x| *x = 0.0);
        self.v_acc.iter_mut().for_each(|x| *x = 0.0);
        self.cnt.iter_mut().for_each(|x| *x = 0);
        self.max_e = 0.0;
        stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn learns_against_a_constant_error_and_respects_the_clip() {
        let mut ilc = Ilc::new(10.0, Params { min_coverage: 0.5, ..Default::default() });
        for lap in 0..3 {
            for i in 0..1000 {
                ilc.push(i as f64 * 0.01, 0.1);
            }
            let st = ilc.push(0.0, 0.1);
            assert!(st.is_some(), "lap {lap}");
        }
        assert!(ilc.k.iter().all(|&k| k < 0.0 && k >= -0.3));
        // car left of the line (e > 0) -> learn right (negative) curvature: 3 laps x 0.3 x 0.1
        assert!((ilc.k[50] + 0.09).abs() < 1e-9);
    }

    #[test]
    fn fast_samples_skipping_bins_still_learn() {
        // 0.13 m per sample over 0.1 m bins: about a quarter of the bins stay empty
        let mut ilc = Ilc::new(10.0, Params::default());
        let mut s = 0.0;
        while s < 10.0 {
            ilc.push(s, 0.1);
            s += 0.13;
        }
        let st = ilc.push(0.0, 0.1).unwrap();
        assert!(st.learned, "coverage {}", st.coverage);
        assert!(ilc.k.iter().all(|&k| (k + 0.03).abs() < 1e-9));
    }

    #[test]
    fn short_lap_is_not_learned() {
        let mut ilc = Ilc::new(10.0, Params::default());
        for i in 0..300 {
            ilc.push(7.0 + i as f64 * 0.01, 0.2);
        }
        let st = ilc.push(0.0, 0.0).unwrap();
        assert!(!st.learned && ilc.k.iter().all(|&k| k == 0.0));
    }
}
