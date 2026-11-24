//! Online identification of the steering actuation as a dead time plus a first-order lag
//! (`next` option `"delay_model":"lag"`; the default `"pure"` is the pure-delay fit of
//! [`crate::filter::SafetyFilter`], unchanged).
//!
//! Why: the pure-delay fit predicts the yaw rate one control period ahead with the nominal
//! vehicle model and explains every difference by the delay. A steering that lags instead
//! of being delayed (the Isaac physx car: a 75 ms first-order servo, no dead time), a yaw
//! gain below the model's (understeer, a steering map that turns less than commanded: the
//! real car turns 0.75 × the commanded angle) or a steering zero offset (the real car:
//! 2.5 deg right) then pushes the fit to an end of its range (2026-11-15-next-delay-id).
//!
//! Model, per candidate `(D, τ)`: the wheel angle follows the steering command issued `D`
//! control periods earlier through a first-order lag `τ` (exact discretisation, command
//! held over the period); `D` = 0..=`max_delay` periods, `τ` = 0..=2·`max_delay` periods.
//! Each candidate's wheel angle is simulated from the issued commands only. Its kinematic
//! yaw rate `v·tan(δ)/L` is compared with the measured yaw rate through a weighted
//! least-squares line `r = g·v·tan(δ)/L + b` with ~1 s exponential forgetting (as the pure
//! fit): `g` absorbs understeer and the steering map's gain, `b` the steering zero and the
//! gyro bias, so neither biases the timing. The residual of that fit is the candidate's
//! evidence, summed over the run (the actuation is a property of the car). The candidate
//! with the least evidence wins once 1 s of data at speed is in; the vehicle's own yaw
//! lag (tyres) is lumped into `τ`, not into `D`.
//!
//! What the driver uses: the dead time `D` (at least the platform's own one period) as its
//! actuation delay (pose projection, look-ahead, the safety filter's command queues); `τ`
//! and `g` are reported only. A lag needs no pose projection: its response starts at once.

/// Weighted sums `w, x, y, xx, xy, yy` of one candidate's fit.
#[derive(Debug, Clone, Copy, Default)]
struct Sums {
    w: f64,
    x: f64,
    y: f64,
    xx: f64,
    xy: f64,
    yy: f64,
}

impl Sums {
    fn add(&mut self, lam: f64, x: f64, y: f64) {
        self.w = lam * self.w + 1.0;
        self.x = lam * self.x + x;
        self.y = lam * self.y + y;
        self.xx = lam * self.xx + x * x;
        self.xy = lam * self.xy + x * y;
        self.yy = lam * self.yy + y * y;
    }

    /// `(residual, slope, intercept)` of the weighted least-squares line `y = g x + b`;
    /// without spread in `x` the residual is the whole spread of `y` (nothing explained).
    fn fit(&self) -> (f64, f64, f64) {
        if self.w <= 0.0 {
            return (0.0, f64::NAN, f64::NAN);
        }
        let cxx = self.xx - self.x * self.x / self.w;
        let cxy = self.xy - self.x * self.y / self.w;
        let cyy = (self.yy - self.y * self.y / self.w).max(0.0);
        if cxx <= 1e-12 * cyy.max(1e-30) {
            return (cyy, f64::NAN, f64::NAN);
        }
        let g = cxy / cxx;
        ((cyy - cxy * g).max(0.0), g, (self.y - g * self.x) / self.w)
    }
}

/// Dead time + first-order lag identification (see the module documentation).
#[derive(Debug, Clone)]
pub struct LagId {
    dt: f64,
    wheelbase: f64,
    max_delay: usize,
    /// Candidates `(D, τ)` [control periods].
    cands: Vec<(usize, usize)>,
    /// Per candidate: lag factor `exp(−dt/τ)` (0 for τ = 0).
    alpha: Vec<f64>,
    /// Per candidate: simulated wheel angle at the current tick.
    delta: Vec<f64>,
    sums: Vec<Sums>,
    evidence: Vec<f64>,
    /// Forgetting of the per-candidate fits (~1 s).
    lam: f64,
    n: usize,
    best: Option<usize>,
    /// Per-tick best dead time at the chosen lag, over the last second.
    inst_best: std::collections::VecDeque<usize>,
}

impl LagId {
    pub fn new(dt: f64, wheelbase: f64, max_delay: usize) -> Self {
        let mut cands = Vec::new();
        for d in 0..=max_delay {
            for tau in 0..=2 * max_delay {
                cands.push((d, tau));
            }
        }
        let alpha = cands
            .iter()
            .map(|&(_, tau)| if tau == 0 { 0.0 } else { (-1.0 / tau as f64).exp() })
            .collect();
        let nc = cands.len();
        Self {
            dt,
            wheelbase,
            max_delay,
            cands,
            alpha,
            delta: vec![0.0; nc],
            sums: vec![Sums::default(); nc],
            evidence: vec![0.0; nc],
            lam: (-dt / 1.0).exp(),
            n: 0,
            best: None,
            inst_best: std::collections::VecDeque::new(),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.dt, self.wheelbase, self.max_delay);
    }

    /// One control tick. `steer_hist(i)` is the steering command issued `i` ticks before
    /// the previous one (`steer_hist(0)` = the previous tick's command); `n_hist` how many
    /// there are. `v`, `yaw_rate`: measured at this tick.
    pub fn update(&mut self, steer_hist: impl Fn(usize) -> f64, n_hist: usize, v: f64, yaw_rate: f64) {
        if n_hist <= self.max_delay {
            return;
        }
        // The wheel angle over the period that just ended: the command issued D periods
        // before its end, through the lag.
        for (k, &(d, _)) in self.cands.iter().enumerate() {
            let u = steer_hist(d);
            self.delta[k] = u + (self.delta[k] - u) * self.alpha[k];
        }
        if v <= 1.0 {
            return;
        }
        let mut inst = vec![0.0; self.cands.len()];
        for k in 0..self.cands.len() {
            let x = v * self.delta[k].tan() / self.wheelbase;
            self.sums[k].add(self.lam, x, yaw_rate);
            let (res, g, b) = self.sums[k].fit();
            self.evidence[k] += res;
            let e = if g.is_finite() { yaw_rate - g * x - b } else { 0.0 };
            inst[k] = e * e;
        }
        self.n += 1;
        if self.n as f64 * self.dt >= 1.0 {
            let best = (0..self.cands.len())
                .min_by(|&a, &b| self.evidence[a].total_cmp(&self.evidence[b]))
                .unwrap_or(0);
            self.best = Some(best);
            // Jitter of the dead time: the per-tick best D at the chosen lag.
            let tau = self.cands[best].1;
            let d_now = (0..self.cands.len())
                .filter(|&k| self.cands[k].1 == tau)
                .min_by(|&a, &b| inst[a].total_cmp(&inst[b]))
                .map_or(0, |k| self.cands[k].0);
            self.inst_best.push_back(d_now);
            let win = (1.0 / self.dt).round() as usize;
            while self.inst_best.len() > win {
                self.inst_best.pop_front();
            }
        }
    }

    /// Identified dead time [control periods] (`None` before 1 s of data at speed).
    pub fn dead_time(&self) -> Option<usize> {
        self.best.map(|b| self.cands[b].0)
    }

    /// Identified lag [control periods].
    pub fn lag(&self) -> Option<usize> {
        self.best.map(|b| self.cands[b].1)
    }

    /// Gain of the identified candidate: measured yaw rate per kinematic yaw rate of the
    /// commanded steering (understeer and steering map), over the last ~1 s.
    pub fn gain(&self) -> f64 {
        self.best.map_or(f64::NAN, |b| self.sums[b].fit().1)
    }

    /// Central 80 % range of the per-tick best dead time over the last second.
    pub fn range(&self) -> Option<(usize, usize)> {
        if self.inst_best.is_empty() {
            return None;
        }
        let mut w: Vec<usize> = self.inst_best.iter().copied().collect();
        w.sort_unstable();
        let q = |f: f64| w[((w.len() - 1) as f64 * f).round() as usize];
        Some((q(0.1), q(0.9)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Kinematic car with a known actuator (dead time, lag, gain, zero offset), weaving.
    fn identify(d_true: usize, tau_s: f64, gain: f64, zero: f64) -> (usize, usize, f64) {
        let dt = 0.02;
        let l = 0.33;
        let mut id = LagId::new(dt, l, 4);
        let mut hist: Vec<f64> = Vec::new();
        let mut wheel: f64 = 0.0;
        let v = 4.0;
        let h = 0.001;
        for k in 0..1500 {
            let t = k as f64 * dt;
            let r = v * wheel.tan() / l;
            let n = hist.len();
            id.update(|i| hist[n - 1 - i], n, v, r);
            let u = 0.12 * (2.1 * t).sin() + 0.05 * (5.3 * t).sin();
            hist.push(u);
            // the actuator over the next period: the command issued d_true periods earlier
            let target = if hist.len() > d_true { hist[hist.len() - 1 - d_true] } else { 0.0 };
            for _ in 0..(dt / h).round() as usize {
                let a = if tau_s > 0.0 { 1.0 - (-h / tau_s).exp() } else { 1.0 };
                wheel += a * (gain * target + zero - wheel);
            }
        }
        (id.dead_time().unwrap(), id.lag().unwrap(), id.gain())
    }

    #[test]
    fn identifies_dead_time_and_lag() {
        assert_eq!(identify(3, 0.0, 1.0, 0.0).0, 3);
        let (d, tau, _) = identify(0, 0.06, 1.0, 0.0);
        assert_eq!((d, tau), (0, 3));
        // gain and zero offset do not move the timing
        let (d, tau, g) = identify(2, 0.02, 0.75, -0.043);
        assert_eq!((d, tau), (2, 1));
        assert!((g - 0.75).abs() < 0.05, "{g}");
    }
}
