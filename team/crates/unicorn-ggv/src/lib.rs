//! Online grip envelope (2026-12-23, the user's idea): the lateral acceleration the car can hold, per speed bin and
//! turn side, learned while driving, and the speed profile it allows on a raceline.
//!
//! Tracking error gate (2026-12-23 test: the limit rose while |e| stayed 12-15 cm): the limit only rises while the
//! car is within `e_ok` of its line, and a sample beyond `e_bad` counts as running out of grip like understeer.
//!
//! Understeer is judged against the car's own ratio at low load (2026-12-23 test: it turned at ~0.83 of the asked
//! curvature everywhere, also at 1.3 m/s^2, a steering / model offset, not grip; read as grip it sank the limit to the
//! 2.0 floor): `base` = running mean of a_y / asked while |asked| is below `low_load` x the limit; understeer =
//! ratio < `ok_lo` x base with |a_y| at least `near` x the limit; turning as asked = ratio >= `ok_lo` x base.
//!
//! Measurement (no accelerometer: nuc14's was unusable on 12-22): a_y = v * yaw rate; asked = v^2 * kappa of the
//! path ff follows at its preview point, `lag` earlier (bag_1797948123: the yaw follows it 120 ms later with corr 0.69;
//! ff's commanded curvature, feedback included, only 0.32 at 260 ms). The caller passes both. While the car turns as asked (ratio a_y / asked within `ok_lo..ok_hi`) at a_y above
//! `probe` x limit, the limit rises by `rise` per second (up to `max`): it has margin. When it understeers (ratio below
//! `ok_lo`) at an asked a_y above `ay_min`, the limit moves `fall` of the way per second towards `margin` x the a_y it
//! reached in that turn (a peak that decays by `peak_decay` m/s^2 per second: the reading at one instant of a slide is
//! lower than what the tyres held just before; on 12-22 the instant value pulled the limit to 2.1, below the 3+ the
//! car held every lap). Each sample updates its speed bin and, half as much, the two neighbours.

#[derive(Clone, Debug)]
pub struct Params {
    pub v_max: f64,
    pub dv: f64,
    pub init: f64,
    pub min: f64,
    pub max: f64,
    pub ay_min: f64,
    pub ok_lo: f64,
    pub ok_hi: f64,
    pub probe: f64,
    pub rise: f64,
    pub fall: f64,
    pub margin: f64,
    pub peak_decay: f64,
    pub low_load: f64,
    pub near: f64,
    /// time constant of the baseline ratio [s]
    pub base_tau: f64,
    pub e_ok: f64,
    pub e_bad: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { v_max: 10.0, dv: 0.5, init: 4.0, min: 2.0, max: 7.0, ay_min: 1.5, ok_lo: 0.85, ok_hi: 1.15, probe: 0.85, rise: 0.10, fall: 1.0, margin: 0.95, peak_decay: 2.0, low_load: 0.6, near: 0.75, base_tau: 5.0, e_ok: f64::INFINITY, e_bad: f64::INFINITY }
    }
}

#[derive(Clone, Debug)]
pub struct Envelope {
    pub p: Params,
    /// limit [m/s^2] per speed bin: left turns (a_y > 0), right turns
    pub left: Vec<f64>,
    pub right: Vec<f64>,
    pub n_ok: u64,
    pub n_us: u64,
    /// recent peak |a_y| per side (left, right)
    peak: (f64, f64),
    /// the car's usual a_y / asked at low load
    pub base: f64,
}

impl Envelope {
    pub fn new(p: Params) -> Self {
        let n = (p.v_max / p.dv).ceil() as usize + 1;
        Self { left: vec![p.init; n], right: vec![p.init; n], n_ok: 0, n_us: 0, peak: (0.0, 0.0), base: 1.0, p }
    }

    fn bin(&self, v: f64) -> usize {
        ((v.max(0.0) / self.p.dv).round() as usize).min(self.left.len() - 1)
    }

    /// The limit at speed v for a turn to the side of `sign` (+ left), linear between bins.
    pub fn limit(&self, v: f64, sign: f64) -> f64 {
        let t = if sign >= 0.0 { &self.left } else { &self.right };
        let x = (v.max(0.0) / self.p.dv).min((t.len() - 1) as f64);
        let i = x.floor() as usize;
        let j = (i + 1).min(t.len() - 1);
        t[i] + (t[j] - t[i]) * (x - i as f64)
    }

    /// One sample: speed, measured a_y (v * yaw rate), asked a_y (v^2 * path curvature, delayed), dt [s].
    pub fn update(&mut self, v: f64, ay: f64, asked: f64, dt: f64) {
        self.update_e(v, ay, asked, 0.0, dt)
    }

    /// As `update`, with the car's lateral error from its line [m] (the tracking gate).
    pub fn update_e(&mut self, v: f64, ay: f64, asked: f64, e: f64, dt: f64) {
        if v < 0.5 || dt <= 0.0 {
            return;
        }
        let d = self.p.peak_decay * dt;
        let side_peak = if ay >= 0.0 { &mut self.peak.0 } else { &mut self.peak.1 };
        *side_peak = ay.abs().max(*side_peak - d);
        let (pl, pr) = (self.peak.0, self.peak.1);
        if ay >= 0.0 {
            self.peak.1 = (pr - d).max(0.0);
        } else {
            self.peak.0 = (pl - d).max(0.0);
        }
        if asked.abs() < self.p.ay_min {
            return;
        }
        let ratio = ay / asked;
        let b = self.bin(v);
        let lim_here = self.limit(v, asked.signum());
        if asked.abs() < self.p.low_load * lim_here && ratio.is_finite() {
            let a = (dt / self.p.base_tau).min(1.0);
            self.base += (ratio.clamp(0.4, 1.3) - self.base) * a;
        }
        let rel = ratio / self.base.max(0.3);
        let wide = e.abs() > self.p.e_bad;
        let tight = e.abs() <= self.p.e_ok;
        let p = self.p.clone();
        let peak = if asked > 0.0 { self.peak.0 } else { self.peak.1 };
        let tab = if asked > 0.0 { &mut self.left } else { &mut self.right };
        let apply = |i: usize, w: f64, tab: &mut Vec<f64>| {
            if i >= tab.len() {
                return;
            }
            if (rel < p.ok_lo || wide) && ay.abs() >= p.near * tab[i] {
                let target = (p.margin * peak.max(ay.abs())).max(p.min);
                if target < tab[i] {
                    tab[i] += (target - tab[i]) * (p.fall * w * dt).min(1.0);
                }
            } else if tight && rel >= p.ok_lo && rel <= p.ok_hi && ay.abs() >= p.probe * tab[i] {
                tab[i] = (tab[i] + p.rise * w * dt).min(p.max);
            }
        };
        apply(b, 1.0, tab);
        if b > 0 {
            apply(b - 1, 0.5, tab);
        }
        apply(b + 1, 0.5, tab);
        if rel < p.ok_lo && ay.abs() >= p.near * lim_here {
            self.n_us += 1;
        } else if rel >= p.ok_lo && rel <= p.ok_hi {
            self.n_ok += 1;
        }
    }
}

/// Speed profile on a closed line (curvature per point, spacing ds) under the envelope: v <= sqrt(a_y limit / |k|)
/// (iterated, the limit depends on v), then acceleration `a_acc` forward and braking `a_brk` backward, each reduced
/// by the lateral share used (friction ellipse). Capped at `v_cap`.
pub fn speed_profile(kappa: &[f64], ds: f64, env: &Envelope, a_acc: f64, a_brk: f64, v_cap: f64) -> Vec<f64> {
    let n = kappa.len();
    let lat = |v: f64, k: f64| env.limit(v, k.signum());
    let mut v: Vec<f64> = kappa
        .iter()
        .map(|&k| {
            if k.abs() < 1e-4 {
                return v_cap;
            }
            let mut x = v_cap;
            for _ in 0..8 {
                x = (lat(x, k) / k.abs()).sqrt().min(v_cap);
            }
            x
        })
        .collect();
    let left = |vv: f64, k: f64| {
        let used = (vv * vv * k.abs() / lat(vv, k)).min(1.0);
        (1.0 - used * used).max(0.0).sqrt()
    };
    // two laps of each pass so the closing point settles
    for _ in 0..2 {
        for i in 0..n {
            let j = (i + 1) % n;
            let a = a_acc * left(v[i], kappa[i]);
            v[j] = v[j].min((v[i] * v[i] + 2.0 * a * ds).sqrt());
        }
        for i in (0..n).rev() {
            let j = (i + n - 1) % n;
            let a = a_brk * left(v[i], kappa[i]);
            v[j] = v[j].min((v[i] * v[i] + 2.0 * a * ds).sqrt());
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn falls_on_understeer_rises_with_margin() {
        let mut e = Envelope::new(Params::default());
        // 3 m/s left turn asking 4.5, getting 3.3: understeer
        for _ in 0..200 {
            e.update(3.0, 3.3, 4.5, 0.02);
        }
        let l = e.limit(3.0, 1.0);
        assert!(l < 3.4 && l > 3.0, "{l}");
        assert!((e.limit(3.0, -1.0) - 4.0).abs() < 1e-9, "right side untouched");
        // later it turns as asked at 3.1 (near the limit): rises, but only while 3.1 is within `probe` of the limit
        for _ in 0..500 {
            e.update(3.0, 3.1, 3.1, 0.02);
        }
        let l2 = e.limit(3.0, 1.0);
        assert!(l2 > l + 0.2 && l2 <= 3.1 / 0.85 + 0.01, "{l2}");
    }

    #[test]
    fn a_steady_ratio_offset_is_not_grip() {
        // the car always turns at 0.83 of the asked curvature, at low and medium load: no understeer
        let mut e = Envelope::new(Params::default());
        for i in 0..3000 {
            let asked = 1.6 + (i % 100) as f64 * 0.015; // 1.6 .. 3.1
            e.update(3.0, 0.83 * asked, asked, 0.02);
        }
        assert!(e.limit(3.0, 1.0) > 3.9, "{}", e.limit(3.0, 1.0));
        // then it really runs out at 3.1 while asked 4.8 (ratio 0.65, well below its usual 0.83)
        for _ in 0..300 {
            e.update(3.0, 3.1, 4.8, 0.02);
        }
        assert!(e.limit(3.0, 1.0) < 3.4, "{}", e.limit(3.0, 1.0));
    }

    #[test]
    fn profile_respects_the_limit() {
        let e = Envelope::new(Params { init: 3.5, ..Default::default() });
        let mut k = vec![0.0; 400];
        for x in k.iter_mut().skip(100).take(50) {
            *x = 0.5;
        }
        let v = speed_profile(&k, 0.1, &e, 4.0, 6.0, 9.0);
        let vc = v[120];
        assert!((vc * vc * 0.5 - 3.5).abs() < 0.05, "{vc}");
        assert!(v[300] > vc + 1.0);
    }
}
