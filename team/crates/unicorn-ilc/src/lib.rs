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

/// Lap-to-lap learning of a speed factor per raceline position (2026-12-22): the planned speed is multiplied by
/// `f(s)`. Where the car could not turn as asked (understeer: measured yaw rate below `us_ratio` of v * kappa_cmd
/// while the asked lateral acceleration is above `ay_min`; full drop at half the asked yaw rate) or ran wide
/// (|e| > `e_bad`, full drop at twice it), f drops by up to `gain_down` per lap, and the drop is spread `back_m` before that place (the braking has to start earlier). Where the lap was
/// clean (|e| < `e_ok` and no understeer), f rises by `gain_up` per lap. f stays within `f_min`..`f_max`.
#[derive(Clone, Debug)]
pub struct SpeedParams {
    pub ds: f64,
    pub gain_down: f64,
    pub gain_up: f64,
    pub f_min: f64,
    pub f_max: f64,
    pub us_ratio: f64,
    pub ay_min: f64,
    pub e_ok: f64,
    pub e_bad: f64,
    pub back_m: f64,
    pub smooth_m: f64,
    pub min_coverage: f64,
    pub fill_m: f64,
}

impl Default for SpeedParams {
    fn default() -> Self {
        Self {
            ds: 0.1,
            gain_down: 0.08,
            gain_up: 0.01,
            f_min: 0.8,
            f_max: 1.1,
            us_ratio: 0.85,
            ay_min: 1.5,
            e_ok: 0.05,
            e_bad: 0.15,
            back_m: 1.5,
            smooth_m: 1.0,
            min_coverage: 0.9,
            fill_m: 0.5,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SpeedLapStats {
    pub coverage: f64,
    pub learned: bool,
    /// share of bins that were slowed / sped up this lap
    pub down: f64,
    pub up: f64,
    pub f_min: f64,
    pub f_max: f64,
}

#[derive(Clone, Debug)]
pub struct SpeedIlc {
    pub p: SpeedParams,
    pub length: f64,
    pub ds: f64,
    /// the factor per bin
    pub f: Vec<f64>,
    e_abs: Vec<f64>,
    /// worst (lowest) yaw-rate ratio per bin while turning hard, 1 if none
    ratio: Vec<f64>,
    cnt: Vec<u32>,
    s_prev: Option<f64>,
}

impl SpeedIlc {
    pub fn new(length: f64, p: SpeedParams) -> Self {
        let n = ((length / p.ds).round() as usize).max(8);
        Self { ds: length / n as f64, length, f: vec![1.0; n], e_abs: vec![0.0; n], ratio: vec![1.0; n], cnt: vec![0; n], s_prev: None, p }
    }

    pub fn n(&self) -> usize {
        self.f.len()
    }

    /// One controller sample: position s, lateral error e, speed v, measured yaw rate, commanded curvature.
    /// Returns the lap's stats when s wrapped (a lap was done).
    pub fn push(&mut self, s: f64, e: f64, v: f64, yaw_rate: f64, kappa_cmd: f64) -> Option<SpeedLapStats> {
        let mut out = None;
        if let Some(sp) = self.s_prev {
            if sp - s > 0.5 * self.length {
                out = Some(self.lap_done());
            }
        }
        self.s_prev = Some(s);
        let b = ((s.rem_euclid(self.length) / self.ds) as usize).min(self.n() - 1);
        self.e_abs[b] = self.e_abs[b].max(e.abs());
        let asked = v * v * kappa_cmd;
        if asked.abs() > self.p.ay_min && v > 0.5 {
            // same sign as asked; turning less (or the other way) gives a ratio below 1
            let r = (yaw_rate * v) / asked;
            self.ratio[b] = self.ratio[b].min(r);
        }
        self.cnt[b] += 1;
        out
    }

    pub fn lap_done(&mut self) -> SpeedLapStats {
        let n = self.n();
        let p = self.p.clone();
        let seen: Vec<bool> = self.cnt.iter().map(|&c| c > 0).collect();
        // bins skipped at speed: covered when a measured bin is within fill_m on both sides
        let gap = (p.fill_m / self.ds).round() as usize;
        let near = |i: usize| (0..=gap).any(|k| seen[(i + n - k) % n]) && (0..=gap).any(|k| seen[(i + k) % n]);
        let coverage = (0..n).filter(|&i| seen[i] || near(i)).count() as f64 / n as f64;
        let learned = coverage >= p.min_coverage;
        let (mut down, mut up) = (0usize, 0usize);
        if learned {
            // severity per bin: 0 = clean, 1 = full gain_down
            let sev: Vec<f64> = (0..n)
                .map(|i| {
                    if !seen[i] {
                        return 0.0;
                    }
                    // full severity at half the asked yaw rate
                    let us = ((p.us_ratio - self.ratio[i]) / (p.us_ratio - 0.5)).max(0.0);
                    let wide = ((self.e_abs[i] - p.e_bad) / p.e_bad).max(0.0);
                    (us + wide).min(1.0)
                })
                .collect();
            // spread each drop back over back_m (worst wins)
            let back = (p.back_m / self.ds).round() as usize;
            let spread: Vec<f64> = (0..n).map(|i| (0..=back).map(|k| sev[(i + k) % n]).fold(0.0, f64::max)).collect();
            let raw: Vec<f64> = (0..n)
                .map(|i| {
                    if spread[i] > 0.0 {
                        down += 1;
                        self.f[i] * (1.0 - p.gain_down * spread[i])
                    } else if seen[i] && self.e_abs[i] < p.e_ok && self.ratio[i] >= p.us_ratio {
                        up += 1;
                        self.f[i] + p.gain_up
                    } else {
                        self.f[i]
                    }
                })
                .collect();
            let w = ((p.smooth_m / self.ds).round() as usize).max(1);
            let norm = (2 * w + 1) as f64;
            self.f = (0..n)
                .map(|i| ((0..=2 * w).map(|j| raw[(i + n + j - w) % n]).sum::<f64>() / norm).clamp(p.f_min, p.f_max))
                .collect();
        }
        let st = SpeedLapStats {
            coverage,
            learned,
            down: down as f64 / n as f64,
            up: up as f64 / n as f64,
            f_min: self.f.iter().copied().fold(f64::INFINITY, f64::min),
            f_max: self.f.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        };
        self.e_abs.iter_mut().for_each(|x| *x = 0.0);
        self.ratio.iter_mut().for_each(|x| *x = 1.0);
        self.cnt.iter_mut().for_each(|x| *x = 0);
        st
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

    /// One 10 m lap at 0.05 m steps: an understeering corner at s 6..7 m, clean elsewhere.
    fn speed_lap(ilc: &mut SpeedIlc) -> Option<SpeedLapStats> {
        let mut out = None;
        for i in 0..200 {
            let s = i as f64 * 0.05;
            let (k, yaw) = if (6.0..7.0).contains(&s) { (0.5, 0.5 * 3.0 * 0.7) } else { (0.0, 0.0) };
            if let Some(st) = ilc.push(s, 0.01, 3.0, yaw, k) {
                out = Some(st);
            }
        }
        out
    }

    #[test]
    fn speed_drops_before_understeer_and_rises_where_clean() {
        let mut ilc = SpeedIlc::new(10.0, SpeedParams::default());
        speed_lap(&mut ilc);
        for _ in 0..5 {
            assert!(speed_lap(&mut ilc).unwrap().learned);
        }
        let at = |s: f64| ilc.f[(s / ilc.ds) as usize];
        assert!(at(6.5) < 0.95, "corner slowed: {}", at(6.5));
        assert!(at(5.2) < 0.97, "and before it (braking earlier): {}", at(5.2));
        assert!(at(2.0) > 1.03 && at(2.0) <= 1.1, "clean part sped up within f_max: {}", at(2.0));
        assert!(ilc.f.iter().all(|&f| (0.8..=1.1).contains(&f)));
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
