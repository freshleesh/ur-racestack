//! Online steering gain: g = actual yaw rate / (v tan(delta(t - tau)) / L), low-passed, only when informative.

use std::collections::VecDeque;

#[derive(Debug, Clone)]
pub struct GainLearner {
    pub g: f64,
    pub tau: f64,
    pub l: f64,
    pub tc: f64,
    pub g_min: f64,
    pub g_max: f64,
    pub v_min: f64,
    pub k_min: f64,
    hist: VecDeque<(f64, f64)>,
    /// right-turn steering factor: right samples are learned as g_obs / right
    pub right: f64,
}

impl GainLearner {
    pub fn new(g0: f64, tau: f64, l: f64, g_min: f64, g_max: f64) -> Self {
        Self { g: g0, tau, l, tc: 2.0, g_min, g_max, v_min: 1.0, k_min: 0.15, hist: VecDeque::new(), right: 1.0 }
    }

    pub fn push_cmd(&mut self, t: f64, delta: f64) {
        if self.hist.len() == 200 {
            self.hist.pop_front();
        }
        self.hist.push_back((t, delta));
    }

    fn delayed_delta(&self, t: f64) -> Option<f64> {
        let target = t - self.tau;
        let mut best = None;
        for &(tt, d) in &self.hist {
            if tt <= target {
                best = Some(d);
            } else {
                break;
            }
        }
        best
    }

    /// `norm`: the speed table (learn g_obs / table(v), the multiplier), None = learn the gain itself.
    pub fn update(&mut self, t: f64, v: f64, yaw_rate: f64, dt: f64, frozen: bool, norm: Option<&dyn Fn(f64) -> f64>) -> f64 {
        let Some(d) = self.delayed_delta(t) else { return self.g };
        if frozen || v.abs() < self.v_min {
            return self.g;
        }
        let kgeo = d.tan() / self.l;
        if kgeo.abs() < self.k_min {
            return self.g;
        }
        let mut g_obs = yaw_rate / (v * kgeo);
        if let Some(f) = norm {
            g_obs /= f(v.abs());
        }
        if d < 0.0 && self.right > 0.0 {
            g_obs /= self.right;
        }
        if !(self.g_min <= g_obs && g_obs <= self.g_max) {
            return self.g;
        }
        let a = (dt / self.tc).min(1.0);
        self.g += a * (g_obs - self.g);
        self.g
    }
}
