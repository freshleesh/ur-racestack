//! `FollowTheGap` of `virtual_perception/opponent_controller.py`.

use std::f64::consts::PI;

const PREPROCESS_CONV_SIZE: usize = 3;
const STRAIGHTS_STEERING_ANGLE: f64 = PI / 18.0;
const MILD_CURVE_ANGLE: f64 = PI / 6.0;
const ULTRASTRAIGHTS_ANGLE: f64 = PI / 60.0;
const MAX_STEER: f64 = 0.4;

#[derive(Debug, Clone)]
pub struct FollowTheGap {
    pub safety_radius: usize,
    pub max_lidar_dist: f64,
    pub range_offset: usize,
    pub track_width: f64,
    pub velocity: f64,
}

impl FollowTheGap {
    pub fn new(
        safety_radius: usize,
        max_lidar_dist: f64,
        range_offset: usize,
        track_width: f64,
    ) -> Self {
        Self {
            safety_radius,
            max_lidar_dist,
            range_offset,
            track_width,
            velocity: 0.0,
        }
    }

    pub fn set_vel(&mut self, v: f64) {
        self.velocity = v;
    }

    /// `np.nan_to_num`, `np.convolve(..., 'same')` with a box of 3, then `np.clip`.
    fn preprocess(&self, ranges: &[f64]) -> Vec<f64> {
        let body = if self.range_offset > 0 {
            let lo = self.range_offset.min(ranges.len());
            let hi = ranges.len().saturating_sub(self.range_offset).max(lo);
            &ranges[lo..hi]
        } else {
            ranges
        };
        let proc: Vec<f64> = body
            .iter()
            .map(|&r| {
                if r.is_nan() || r == f64::INFINITY {
                    self.max_lidar_dist
                } else if r == f64::NEG_INFINITY {
                    f64::MIN
                } else {
                    r
                }
            })
            .collect();
        if proc.is_empty() {
            return proc;
        }
        let k = 1.0 / PREPROCESS_CONV_SIZE as f64;
        let n = proc.len();
        let full_len = n + PREPROCESS_CONV_SIZE - 1;
        let out_len = n.max(PREPROCESS_CONV_SIZE);
        let skip = (full_len - out_len) / 2;
        let mut out = Vec::with_capacity(out_len);
        for i in skip..skip + out_len {
            let mut sum = 0.0;
            for p in &proc[i.saturating_sub(PREPROCESS_CONV_SIZE - 1)..=i.min(n - 1)] {
                sum += p * k;
            }
            out.push(unicorn_core::math::np_clip(sum, 0.0, self.max_lidar_dist));
        }
        out
    }

    fn safety_border(&self, ranges: &[f64]) -> Vec<f64> {
        let mut filtered = ranges.to_vec();
        let n = ranges.len() as i64;
        let radius = self.safety_radius as i64;
        let skip = (radius - 2).max(1);
        let mut i = 0i64;
        while i < n - 1 {
            if ranges[i as usize + 1] - ranges[i as usize] > 0.5 {
                for j in 0..radius {
                    if i + j < n {
                        let k = (i + j) as usize;
                        filtered[k] = py_min(filtered[k], ranges[i as usize]);
                    }
                }
                i += skip;
            }
            i += 1;
        }
        i = n - 1;
        while i > 0 {
            if ranges[i as usize - 1] - ranges[i as usize] > 0.5 {
                for j in 0..radius {
                    if i - j >= 0 {
                        let k = (i - j) as usize;
                        filtered[k] = py_min(filtered[k], ranges[i as usize]);
                    }
                }
                i -= skip;
            }
            i -= 1;
        }
        filtered
    }

    fn radius(&self, max_speed: f64) -> f64 {
        (self.track_width / 2.0 + 2.0 * (self.velocity / max_speed.max(1e-3))).min(5.0)
    }

    /// `(gap_left, gap_right)`, or `None` when nothing is open enough. Scans too short for the
    /// original's indexing (it raises) also give `None`.
    fn find_largest_gap(ranges: &[f64], radius: f64) -> Option<(usize, usize)> {
        let bin: Vec<i32> = ranges.iter().map(|&r| i32::from(r >= radius)).collect();
        if bin.iter().all(|&b| b == 0) || bin.len() < 3 {
            return None;
        }
        let mut diff: Vec<i32> = bin.windows(2).map(|w| (w[1] - w[0]).abs()).collect();
        let last = diff.len() - 1;
        diff[0] = 1;
        diff[last] = 1;
        let idx: Vec<usize> = diff
            .iter()
            .enumerate()
            .filter(|(_, &d)| d != 0)
            .map(|(i, _)| i)
            .collect();
        let (mut best, mut best_w) = (0usize, i64::MIN);
        for k in 0..idx.len() - 1 {
            let (lo, hi) = (idx[k], idx[k + 1]);
            let ones: i32 = bin[lo..hi].iter().sum();
            let high = ones as f64 / (hi - lo) as f64 > 0.5;
            let w = if high { (hi - lo) as i64 } else { 0 };
            if w > best_w {
                best_w = w;
                best = lo;
            }
        }
        if best_w <= 0 {
            return None;
        }
        Some((best, best + best_w as usize))
    }

    /// One scan to `(speed, steering_angle)`.
    pub fn process(
        &self,
        ranges: &[f64],
        angle_min: f64,
        angle_increment: f64,
        max_speed: f64,
    ) -> (f64, f64) {
        let proc = self.safety_border(&self.preprocess(ranges));
        let Some((gap_left, gap_right)) = Self::find_largest_gap(&proc, self.radius(max_speed))
        else {
            return (0.3 * max_speed, 0.0);
        };
        let gap_mid = (gap_left + gap_right) / 2;
        let beam_idx = gap_mid + self.range_offset;
        let theta = angle_min + beam_idx as f64 * angle_increment;
        let steer = unicorn_core::math::np_clip(theta, -MAX_STEER, MAX_STEER);
        let a = steer.abs();
        let speed = if a > MILD_CURVE_ANGLE {
            0.30 * max_speed
        } else if a > STRAIGHTS_STEERING_ANGLE {
            0.45 * max_speed
        } else if a > ULTRASTRAIGHTS_ANGLE {
            0.80 * max_speed
        } else {
            max_speed
        };
        (speed, steer)
    }
}

/// Python's `min(a, b)`: returns `a` unless `b < a`.
#[inline]
fn py_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
