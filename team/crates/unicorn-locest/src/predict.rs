//! ① Dead reckoning: the car as a unicycle, yaw rate w and speed v integrated over dt at the midpoint heading, and the
//! covariance grown by speed-dependent noise. The estimator runs it per IMU sample; the two-stage odometry runs the
//! same step over the recorded samples between two scans.

use crate::{add, mul, tr, M3};

/// One unicycle step from heading `yaw`: returns the motion (dx, dy, dyaw) in the frame `yaw` is given in and grows
/// `cov` (P = F P Fᵀ + G diag(sd) Gᵀ dt). `sd`: noise variances along / across the car and of the yaw rate, per second.
pub fn step(yaw: f64, v: f64, w: f64, dt: f64, sd: [f64; 3], cov: &mut M3) -> [f64; 3] {
    let am = yaw + 0.5 * w * dt;
    let (s, c) = am.sin_cos();
    let f = [[1.0, 0.0, -v * s * dt], [0.0, 1.0, v * c * dt], [0.0, 0.0, 1.0]];
    let g = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
    let mut gsg = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            gsg[i][j] = (0..3).map(|k| g[i][k] * sd[k] * g[j][k]).sum::<f64>() * dt;
        }
    }
    *cov = add(&mul(&mul(&f, cov), &tr(&f)), &gsg);
    [v * c * dt, v * s * dt, w * dt]
}
