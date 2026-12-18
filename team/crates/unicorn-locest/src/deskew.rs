//! ② The pose history of the dead reckoning, and the scan's beams moved to the time of its last beam: the lidar
//! turns while the car moves, so every beam is placed with the pose at its own time.

use crate::params::ScanParams;
use crate::{compose, inverse, wrap, Pose};

/// A scan as the estimator takes it: stamp of the first beam, time between beams, angles, ranges.
#[derive(Debug, Clone)]
pub struct Scan {
    pub t0: f64,
    pub dt_beam: f64,
    pub angle_min: f64,
    pub angle_inc: f64,
    pub ranges: Vec<f32>,
}

impl Scan {
    /// Time of the last beam (the time the deskewed points refer to).
    pub fn t_ref(&self, scan_dt: f64) -> f64 {
        self.t0 + scan_dt + self.dt_beam * (self.ranges.len().saturating_sub(1)) as f64
    }
}

/// (t, pose) after each prediction, the last 300-400.
#[derive(Debug, Clone, Default)]
pub struct History(pub Vec<(f64, Pose)>);

impl History {
    pub fn push(&mut self, t: f64, x: Pose) {
        self.0.push((t, x));
        if self.0.len() > 400 {
            self.0.drain(..100);
        }
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// The pose at t, linear between samples, clamped at both ends.
    pub fn pose_at(&self, t: f64) -> Pose {
        let h = &self.0;
        if t <= h[0].0 {
            return h[0].1;
        }
        let n = h.len();
        if t >= h[n - 1].0 {
            return h[n - 1].1;
        }
        let j = h.partition_point(|e| e.0 < t);
        let (a, b) = (h[j - 1], h[j]);
        let f = (t - a.0) / (b.0 - a.0);
        [a.1[0] + f * (b.1[0] - a.1[0]), a.1[1] + f * (b.1[1] - a.1[1]), wrap(a.1[2] + f * wrap(b.1[2] - a.1[2]))]
    }

    /// corr ⊕ pose for every sample from t_from on.
    pub fn correct_from(&mut self, corr: &Pose, t_from: f64) {
        for h in self.0.iter_mut() {
            if h.0 >= t_from {
                h.1 = compose(corr, &h.1);
            }
        }
    }
}

/// The beams in range (every beam_step-th) as points in base_link at the last beam's time t_ref: (t_ref, xs, ys).
/// `laser`: the lidar's mount in base_link.
pub fn scan_points(s: &Scan, laser: &Pose, hist: &History, p: &ScanParams) -> (f64, Vec<f64>, Vec<f64>) {
    let t0 = s.t0 + p.scan_dt;
    let n = s.ranges.len();
    let (lx, ly, lyaw) = (laser[0], laser[1], laser[2]);
    let mut idx = vec![];
    let (mut px, mut py) = (vec![], vec![]);
    for i in (0..n).step_by(p.beam_step.max(1)) {
        let r = f64::from(s.ranges[i]);
        if !(r.is_finite() && r > p.min_range && r < p.max_range) {
            continue;
        }
        let a = s.angle_min + s.angle_inc * i as f64 + lyaw;
        px.push(lx + r * a.cos());
        py.push(ly + r * a.sin());
        idx.push(i);
    }
    let t_ref = t0 + s.dt_beam * (n.saturating_sub(1)) as f64;
    if p.deskew && s.dt_beam > 0.0 && !idx.is_empty() {
        let xr_inv = inverse(&hist.pose_at(t_ref));
        let (tb0, tb1) = (t0 + s.dt_beam * idx[0] as f64, t0 + s.dt_beam * idx[idx.len() - 1] as f64);
        // the pose relative to t_ref at 6 knots over the scan, interpolated per beam (the angle as is, like the Python)
        let knots: Vec<f64> = (0..6).map(|k| tb0 + (tb1 - tb0) * k as f64 / 5.0).collect();
        let rel: Vec<Pose> = knots.iter().map(|&k| compose(&xr_inv, &hist.pose_at(k))).collect();
        for (j, &i) in idx.iter().enumerate() {
            let tb = t0 + s.dt_beam * i as f64;
            let q = knots.partition_point(|&k| k < tb).clamp(1, 5);
            let f = if knots[q] > knots[q - 1] { ((tb - knots[q - 1]) / (knots[q] - knots[q - 1])).clamp(0.0, 1.0) } else { 0.0 };
            let l = |a: usize| rel[q - 1][a] + f * (rel[q][a] - rel[q - 1][a]);
            let (rx, ry, ra) = (l(0), l(1), l(2));
            let (sr, cr) = ra.sin_cos();
            let (x, y) = (px[j], py[j]);
            px[j] = rx + cr * x - sr * y;
            py[j] = ry + sr * x + cr * y;
        }
    }
    (t_ref, px, py)
}
