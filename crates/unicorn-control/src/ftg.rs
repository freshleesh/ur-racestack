//! Follow-the-gap with disparity extension (`controller/ftg/ftg.py`).

use std::f64::consts::PI;
use unicorn_core::math::{np_argmin, np_clip};

const ULTRASTRAIGHTS_ANGLE: f64 = PI / 60.0;
const STRAIGHTS_ANGLE: f64 = PI / 18.0;
const MILD_CURVE_ANGLE: f64 = PI / 6.0;

#[derive(Debug, Clone)]
pub struct FtgParams {
    pub max_lidar_dist: f64,
    pub max_speed: f64,
    pub track_width: f64,
    pub front_fov_deg: f64,
    pub smooth_deg: f64,
    pub disp_thresh: f64,
    pub bubble_m: f64,
    pub steer_ema: f64,
    pub max_steer: f64,
    pub speed_scale: f64,
}

impl Default for FtgParams {
    /// Values from `stack_master/config/controller.yaml`.
    fn default() -> Self {
        Self {
            max_lidar_dist: 4.0,
            max_speed: 2.0,
            track_width: 2.0,
            front_fov_deg: 80.0,
            smooth_deg: 1.0,
            disp_thresh: 0.5,
            bubble_m: 0.3,
            steer_ema: 0.0,
            max_steer: 0.4,
            speed_scale: 1.0,
        }
    }
}

pub struct Ftg {
    pub params: FtgParams,
    steer_prev: Option<f64>,
    // Reusable buffers: this runs at the control rate on every scan.
    window: Vec<f64>,
    smoothed: Vec<f64>,
    free: Vec<bool>,
}

impl Ftg {
    pub fn new(params: FtgParams) -> Self {
        Self {
            params,
            steer_prev: None,
            window: Vec::new(),
            smoothed: Vec::new(),
            free: Vec::new(),
        }
    }

    /// Returns `(speed, steering_angle)`.
    pub fn process(&mut self, ranges: &[f64], angle_min: f64, angle_inc: f64) -> (f64, f64) {
        let p = self.params.clone();
        let n = ranges.len();
        let half_fov = (p.front_fov_deg / 2.0).to_radians();
        let i_lo = (((-half_fov - angle_min) / angle_inc).ceil() as i64).max(0) as usize;
        let i_hi =
            ((((half_fov - angle_min) / angle_inc).floor() as i64) + 1).clamp(0, n as i64) as usize;
        if i_hi < i_lo + 3 {
            return (self.speed_for(0.0), 0.0);
        }

        self.window.clear();
        self.window.extend(ranges[i_lo..i_hi].iter().map(|&r| {
            let v = if r.is_finite() { r } else { p.max_lidar_dist };
            np_clip(v, 0.0, p.max_lidar_dist)
        }));
        let base_angle = angle_min + i_lo as f64 * angle_inc;

        let w = ((p.smooth_deg.to_radians() / angle_inc).round_ties_even() as usize).max(1);
        let proc = if w > 1 {
            convolve_same_box(&self.window, w, &mut self.smoothed);
            &self.smoothed
        } else {
            &self.window
        };
        let len = proc.len();

        self.free.clear();
        self.free
            .extend(proc.iter().map(|&r| r >= p.track_width / 2.0));

        let bubble = |near: f64| -> usize {
            ((p.bubble_m.atan2(near.max(0.05)) / angle_inc).ceil()) as usize
        };
        for i in 0..len - 1 {
            let d = proc[i + 1] - proc[i];
            if d.abs() > p.disp_thresh {
                if d > 0.0 {
                    let b = bubble(proc[i]);
                    self.free[i + 1..(i + 1 + b).min(len)].fill(false);
                } else {
                    let b = bubble(proc[i + 1]);
                    self.free[(i + 1).saturating_sub(b)..i + 1].fill(false);
                }
            }
        }

        let (gl, gr) = largest_run(&self.free);
        let mid = if gr > gl {
            (gl + gr) / 2
        } else {
            // np.argmax: the first maximum.
            np_argmin(proc.iter().map(|&r| -r)).unwrap_or(0)
        };

        let raw = np_clip(
            base_angle + mid as f64 * angle_inc,
            -p.max_steer,
            p.max_steer,
        );
        let steer = match self.steer_prev {
            None => raw,
            Some(prev) => p.steer_ema * prev + (1.0 - p.steer_ema) * raw,
        };
        self.steer_prev = Some(steer);
        (self.speed_for(steer), steer)
    }

    fn speed_for(&self, steer: f64) -> f64 {
        let base = self.params.max_speed * self.params.speed_scale;
        let a = steer.abs();
        if a > MILD_CURVE_ANGLE {
            0.3 * base
        } else if a > STRAIGHTS_ANGLE {
            0.45 * base
        } else if a > ULTRASTRAIGHTS_ANGLE {
            0.8 * base
        } else {
            base
        }
    }
}

/// `np.convolve(x, np.ones(w)/w, 'same')`.
fn convolve_same_box(x: &[f64], w: usize, out: &mut Vec<f64>) {
    let n = x.len();
    let m = n.min(w);
    let full_len = n + w - 1;
    let offset = (m - 1) / 2;
    let out_len = n.max(w);
    out.clear();
    out.reserve(out_len);
    let coef = 1.0 / w as f64;
    for k in offset..(offset + out_len).min(full_len) {
        let lo = k.saturating_sub(w - 1);
        let hi = k.min(n - 1);
        let sum: f64 = x[lo..=hi].iter().map(|v| v * coef).sum();
        out.push(sum);
    }
}

/// Inclusive bounds of the first longest `true` run, or `(0, 0)` if there is none.
fn largest_run(mask: &[bool]) -> (usize, usize) {
    let (mut best_len, mut best) = (0, (0, 0));
    let mut start = None;
    for (i, &m) in mask.iter().chain(std::iter::once(&false)).enumerate() {
        match (m, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                if i - s > best_len {
                    best_len = i - s;
                    best = (s, i - 1);
                }
                start = None;
            }
            _ => {}
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn convolve_matches_numpy_same_mode() {
        // np.convolve([1,2,3,4,5], np.ones(3)/3, 'same') == [1, 2, 3, 4, 3]
        let mut out = Vec::new();
        convolve_same_box(&[1.0, 2.0, 3.0, 4.0, 5.0], 3, &mut out);
        for (a, b) in out.iter().zip([1.0, 2.0, 3.0, 4.0, 3.0]) {
            assert!((a - b).abs() < 1e-12);
        }
        // np.convolve([1,2,3,4], np.ones(2)/2, 'same') == [0.5, 1.5, 2.5, 3.5]
        convolve_same_box(&[1.0, 2.0, 3.0, 4.0], 2, &mut out);
        for (a, b) in out.iter().zip([0.5, 1.5, 2.5, 3.5]) {
            assert!((a - b).abs() < 1e-12);
        }
    }

    #[test]
    fn largest_run_picks_first_longest() {
        assert_eq!(largest_run(&[true, true, false, true, true]), (0, 1));
        assert_eq!(largest_run(&[false, true, true, true]), (1, 3));
        assert_eq!(largest_run(&[false, false]), (0, 0));
    }

    #[test]
    fn steers_towards_open_side() {
        let n = 1081;
        let inc = 4.7 / (n - 1) as f64;
        let angle_min = -2.35;
        // Wall on the right, open on the left.
        let ranges: Vec<f64> = (0..n)
            .map(|i| {
                if angle_min + i as f64 * inc < 0.1 {
                    0.5
                } else {
                    10.0
                }
            })
            .collect();
        let (speed, steer) = Ftg::new(FtgParams::default()).process(&ranges, angle_min, inc);
        assert!(steer > 0.0, "steer {steer}");
        assert!(speed > 0.0);
    }
}
