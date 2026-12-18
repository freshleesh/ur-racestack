//! locest, UNICORN Racing's 2D localization (Rust port of team/ros/locest_ros, 2026-12-09; restructured 2026-12-18).
//!
//! The pose is kept in two pieces: X_O, the lidar odometry's pose in its own frame O (smooth, drifts slowly), and
//! T = map <- O (moved slowly by matching the lidar odometry's recent local map to the track-boundary curves).
//! Output pose = T ⊕ X_O. One pass, in the order the modules run:
//!
//! - [`pipeline`]   : what the node and the bag replay share: gyro bias while still, IMU / wheel / scan inputs, start.
//! - [`predict`]    : ① dead reckoning at IMU rate (yaw rate - gyro bias, speed) with its covariance.
//! - [`deskew`]     : ② the pose history; scan beams moved to the last beam's time.
//! - [`lo`]         : ③ lidar odometry: scan-to-local-map point-to-line ICP with a motion prior -> X_O.
//! - [`curve_match`]: ④ the local map as one rigid piece onto the curves (Gauss-Newton) -> a measurement of T.
//! - [`map_filter`] : ⑤ T as a slow random walk, Kalman-updated with that measurement.
//! - [`twostage`]   : ③-⑤ per scan, and the motion between two scans (gyro + LO or wheel speed).
//! - [`estimator`]  : the state the node publishes; runs ① per IMU sample and ②-⑤ per scan.
//! - [`field`]      : the curves as a 1 cm table of signed distance + normal; [`knn`]: nearest neighbours.
//! - [`params`]     : every `est.<name>` parameter, grouped by stage. [`laps`]: lap split of the output.
//!
//! The Python's `simple` mode (every scan matched to the curves directly), factor graph, submap refine, LO scale,
//! piece weights and LO prediction modes 2 / 3 are not here.

pub mod curve_match;
pub mod deskew;
pub mod estimator;
pub mod field;
pub mod knn;
pub mod laps;
pub mod lo;
pub mod map_filter;
pub mod params;
pub mod pipeline;
pub mod predict;
pub mod twostage;

pub use estimator::Estimator;
pub use field::CurveField;
pub use params::{Params, Val};
pub use pipeline::Pipeline;

/// (x, y, yaw) in metres and radians.
pub type Pose = [f64; 3];
/// 3x3 matrix (covariance / information of a pose).
pub type M3 = [[f64; 3]; 3];

pub use unicorn_mapper::math::{add, inv, mul, mv, tr};

/// Angle wrapped to [-pi, pi).
pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// a ⊕ b (SE(2) composition), angle wrapped.
pub fn compose(a: &Pose, b: &Pose) -> Pose {
    let (s, c) = a[2].sin_cos();
    [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])]
}

/// a⁻¹, so that compose(a, inverse(a)) = 0.
pub fn inverse(a: &Pose) -> Pose {
    let (s, c) = a[2].sin_cos();
    [-(c * a[0] + s * a[1]), s * a[0] - c * a[1], wrap(-a[2])]
}

/// A pose with its sine and cosine computed once, for moving many points with it.
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub x: f64,
    pub y: f64,
    pub s: f64,
    pub c: f64,
}

impl Frame {
    pub fn of(p: &Pose) -> Self {
        let (s, c) = p[2].sin_cos();
        Self { x: p[0], y: p[1], s, c }
    }

    /// A point given in this frame, in the parent frame.
    #[inline]
    pub fn apply(&self, px: f64, py: f64) -> (f64, f64) {
        (self.x + self.c * px - self.s * py, self.y + self.s * px + self.c * py)
    }

    /// d(n · (frame ⊕ p)) / d(x, y, yaw): the row of a point-to-line residual with normal n, for a point p in this frame.
    #[inline]
    pub fn jacobian(&self, nx: f64, ny: f64, px: f64, py: f64) -> [f64; 3] {
        let (s, c) = (self.s, self.c);
        [nx, ny, nx * (-s * px - c * py) + ny * (c * px - s * py)]
    }
}

/// a x = b for a 3x3 a.
pub fn solve3(a: &M3, b: &[f64; 3]) -> Option<[f64; 3]> {
    let i = inv(a)?;
    Some(mv(&i, b))
}

pub fn diag(d: [f64; 3]) -> M3 {
    [[d[0], 0.0, 0.0], [0.0, d[1], 0.0], [0.0, 0.0, d[2]]]
}

/// Weighted normal equations of a point-to-line fit: H += w JᵀJ, g += w J r.
#[derive(Debug, Clone, Copy, Default)]
pub struct Normal {
    pub h: M3,
    pub g: [f64; 3],
}

impl Normal {
    #[inline]
    pub fn add(&mut self, w: f64, j: &[f64; 3], r: f64) {
        for a in 0..3 {
            self.g[a] += w * j[a] * r;
            for b in 0..3 {
                self.h[a][b] += w * j[a] * j[b];
            }
        }
    }
}

/// Linear interpolation of a time series given by index -> (t, value), t ascending; clamped at both ends.
pub fn interp_by(n: usize, t_of: impl Fn(usize) -> f64, v_of: impl Fn(usize) -> f64, t: f64) -> f64 {
    if n == 0 {
        return 0.0;
    }
    if t <= t_of(0) {
        return v_of(0);
    }
    if t >= t_of(n - 1) {
        return v_of(n - 1);
    }
    // first index with t_i > t
    let (mut lo, mut hi) = (0usize, n);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if t_of(mid) <= t {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    let (a, b) = (lo - 1, lo);
    v_of(a) + (v_of(b) - v_of(a)) * (t - t_of(a)) / (t_of(b) - t_of(a))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_apply_is_compose() {
        let a = [1.0, -2.0, 0.7];
        let (x, y) = Frame::of(&a).apply(0.3, 0.4);
        let c = compose(&a, &[0.3, 0.4, 0.0]);
        assert_eq!((x, y), (c[0], c[1]));
        let i = compose(&a, &inverse(&a));
        assert!(i.iter().all(|v| v.abs() < 1e-12), "{i:?}");
    }

    #[test]
    fn interp_by_matches_partition_point() {
        let ts: Vec<f64> = (0..50).map(|i| i as f64 * 0.1 + if i % 7 == 0 { 0.03 } else { 0.0 }).collect();
        let vs: Vec<f64> = ts.iter().map(|t| (t * 3.0).sin()).collect();
        for k in -5..60 {
            let t = k as f64 * 0.0917;
            let want = if t <= ts[0] {
                vs[0]
            } else if t >= ts[49] {
                vs[49]
            } else {
                let i = ts.partition_point(|&x| x <= t);
                vs[i - 1] + (vs[i] - vs[i - 1]) * (t - ts[i - 1]) / (ts[i] - ts[i - 1])
            };
            assert_eq!(interp_by(50, |i| ts[i], |i| vs[i], t), want);
        }
    }
}
