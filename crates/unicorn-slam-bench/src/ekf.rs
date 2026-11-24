//! Replica of the stack's `ekf_localization` (robot_localization `ekf_node`,
//! `stack_master/config/ekf_cartographer.yaml`): 2D mode, 100 Hz, fusing
//! - `/tracked_pose/odom` (Cartographer, via `pose_to_odom_node.py`): x, y, yaw with variance 0.01;
//! - `/vesc/odom`: vx and yaw rate, published with zero covariance, which robot_localization
//!   clamps to 1e-9.
//!
//! Model: robot_localization's omnidirectional constant-acceleration model restricted to the
//! plane, state [x, y, yaw, vx, vy, vyaw, ax, ay], with its default process noise (the yaml sets
//! none). Written from the published model, for the "Cartographer + EKF" comparison.
#![allow(clippy::needless_range_loop)] // 8x8 matrix arithmetic

use unicorn_slam::geometry::normalize_angle;
use unicorn_slam::Pose2;

const N: usize = 8;
type M = [[f64; N]; N];

/// robot_localization default `process_noise_covariance` diagonal for x, y, yaw, vx, vy, vyaw,
/// ax, ay (indices 0, 1, 5, 6, 7, 11, 12, 13 of its 15-state default).
const Q: [f64; N] = [0.05, 0.05, 0.06, 0.025, 0.025, 0.02, 0.01, 0.01];
const POSE_VAR: f64 = 0.01;
const TWIST_VAR: f64 = 1e-9;

pub struct Ekf {
    x: [f64; N],
    p: M,
    t: f64,
    init: bool,
}

fn eye(v: f64) -> M {
    let mut m = [[0.0; N]; N];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = v;
    }
    m
}

fn mul(a: &M, b: &M) -> M {
    let mut r = [[0.0; N]; N];
    for i in 0..N {
        for k in 0..N {
            if a[i][k] == 0.0 {
                continue;
            }
            for j in 0..N {
                r[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    r
}

fn transpose(a: &M) -> M {
    let mut r = [[0.0; N]; N];
    for i in 0..N {
        for j in 0..N {
            r[j][i] = a[i][j];
        }
    }
    r
}

impl Default for Ekf {
    fn default() -> Self {
        Self {
            x: [0.0; N],
            p: eye(1e-9),
            t: f64::NAN,
            init: false,
        }
    }
}

impl Ekf {
    pub fn predict(&mut self, t: f64) {
        if !self.init || t <= self.t {
            return;
        }
        let dt = t - self.t;
        self.t = t;
        let [x, y, yaw, vx, vy, w, ax, ay] = self.x;
        let (s, c) = yaw.sin_cos();
        let mut nx = self.x;
        nx[0] = x + (c * vx - s * vy) * dt + 0.5 * (c * ax - s * ay) * dt * dt;
        nx[1] = y + (s * vx + c * vy) * dt + 0.5 * (s * ax + c * ay) * dt * dt;
        nx[2] = normalize_angle(yaw + w * dt);
        nx[3] = vx + ax * dt;
        nx[4] = vy + ay * dt;
        let mut f = eye(1.0);
        f[0][2] = (-s * vx - c * vy) * dt + 0.5 * (-s * ax - c * ay) * dt * dt;
        f[0][3] = c * dt;
        f[0][4] = -s * dt;
        f[0][6] = 0.5 * c * dt * dt;
        f[0][7] = -0.5 * s * dt * dt;
        f[1][2] = (c * vx - s * vy) * dt + 0.5 * (c * ax - s * ay) * dt * dt;
        f[1][3] = s * dt;
        f[1][4] = c * dt;
        f[1][6] = 0.5 * s * dt * dt;
        f[1][7] = 0.5 * c * dt * dt;
        f[2][5] = dt;
        f[3][6] = dt;
        f[4][7] = dt;
        self.x = nx;
        let mut p = mul(&mul(&f, &self.p), &transpose(&f));
        for (i, q) in Q.iter().enumerate() {
            p[i][i] += q * dt;
        }
        self.p = p;
    }

    /// Scalar-sequential update of measured state indices (equivalent to the joint update for a
    /// diagonal measurement covariance).
    fn update(&mut self, idx: &[(usize, f64, f64)]) {
        for &(i, z, r) in idx {
            let mut innov = z - self.x[i];
            if i == 2 {
                innov = normalize_angle(innov);
            }
            let s = self.p[i][i] + r;
            let k: Vec<f64> = (0..N).map(|j| self.p[j][i] / s).collect();
            for j in 0..N {
                self.x[j] += k[j] * innov;
            }
            self.x[2] = normalize_angle(self.x[2]);
            let row: Vec<f64> = (0..N).map(|j| self.p[i][j]).collect();
            for a in 0..N {
                for b in 0..N {
                    self.p[a][b] -= k[a] * row[b];
                }
            }
        }
    }

    pub fn pose_measurement(&mut self, t: f64, p: Pose2) {
        if !self.init {
            self.x[0] = p.x;
            self.x[1] = p.y;
            self.x[2] = p.theta;
            self.t = t;
            self.init = true;
            return;
        }
        self.predict(t);
        self.update(&[
            (0, p.x, POSE_VAR),
            (1, p.y, POSE_VAR),
            (2, p.theta, POSE_VAR),
        ]);
    }

    pub fn twist_measurement(&mut self, t: f64, vx: f64, w: f64) {
        if !self.init {
            return;
        }
        self.predict(t);
        self.update(&[(3, vx, TWIST_VAR), (5, w, TWIST_VAR)]);
    }

    pub fn pose(&self) -> Pose2 {
        Pose2::new(self.x[0], self.x[1], self.x[2])
    }
}

/// Runs the EKF over pose measurements (`traj`, e.g. Cartographer's /tracked_pose) and the
/// dataset's wheel odometry; outputs the filtered pose at `freq` Hz (the yaml: 100 Hz).
pub fn run(traj: &[(f64, Pose2)], odom: &[crate::dataset::Odom], freq: f64) -> Vec<(f64, Pose2)> {
    let mut ev: Vec<(f64, u8, usize)> = traj.iter().enumerate().map(|(i, p)| (p.0, 0, i)).collect();
    ev.extend(odom.iter().enumerate().map(|(i, o)| (o.time, 1, i)));
    ev.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    let mut ekf = Ekf::default();
    let mut out = Vec::new();
    let mut next = f64::NAN;
    for (t, k, i) in ev {
        if ekf.init {
            while next <= t {
                ekf.predict(next);
                out.push((next, ekf.pose()));
                next += 1.0 / freq;
            }
        }
        match k {
            0 => ekf.pose_measurement(t, traj[i].1),
            _ => ekf.twist_measurement(t, odom[i].v, odom[i].w),
        }
        if next.is_nan() && ekf.init {
            next = t + 1.0 / freq;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn follows_constant_motion() {
        let traj: Vec<(f64, Pose2)> = (0..100)
            .map(|k| (k as f64 * 0.1, Pose2::new(k as f64 * 0.1, 0.0, 0.0)))
            .collect();
        let odom: Vec<crate::dataset::Odom> = (0..500)
            .map(|k| crate::dataset::Odom {
                time: k as f64 * 0.02,
                pose: Pose2::IDENTITY,
                v: 1.0,
                w: 0.0,
            })
            .collect();
        let out = run(&traj, &odom, 100.0);
        let last = out.iter().rev().find(|p| p.0 <= 9.0).unwrap();
        assert!((last.1.x - last.0).abs() < 0.05, "{:?}", last);
    }
}
