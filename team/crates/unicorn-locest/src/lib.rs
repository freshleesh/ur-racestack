//! locest, UNICORN Racing's 2D localization: Rust port of team/ros/locest_ros (2026-12-09).
//!
//! - [`CurveField`]: signed distance (+ towards the track) and normal of the track-boundary curves (curves.npz).
//! - [`Estimator`]: prediction at IMU rate (yaw rate - gyro bias, wheel speed), per-beam deskew, and the scan update:
//!   `simple` = every scan matched to the curves (MAP Gauss-Newton with the prediction as prior), or
//!   `two` (default) = two-stage: lidar odometry on its own local map ([`lo`]) and that local map matched to the curves
//!   at every scan as one rigid piece, moving the map <- odometry transform slowly ([`twostage`]).
//! - [`laps`]: lap split of the estimated path.
//! Ported are the modes and options the car runs; the Python's factor graph (est.fg), submap refine, LO scale, piece
//! weights and LO prediction modes 2/3 are not (Params::unsupported names them).

pub mod estimator;
pub mod field;
pub mod knn;
pub mod laps;
pub mod lo;
pub mod twostage;

pub use estimator::{Estimator, Params};
pub use field::CurveField;

pub type Pose = [f64; 3];

pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// a ⊕ b (SE(2) composition), angle wrapped.
pub fn compose(a: &Pose, b: &Pose) -> Pose {
    let (s, c) = a[2].sin_cos();
    [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])]
}

pub fn inverse(a: &Pose) -> Pose {
    let (s, c) = a[2].sin_cos();
    [-(c * a[0] + s * a[1]), s * a[0] - c * a[1], wrap(-a[2])]
}

pub type M3 = [[f64; 3]; 3];

pub fn solve3(a: &M3, b: &[f64; 3]) -> Option<[f64; 3]> {
    let i = unicorn_mapper::math::inv(a)?;
    Some(unicorn_mapper::math::mv(&i, b))
}
