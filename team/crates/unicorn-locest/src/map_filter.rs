//! ⑤ T = map <- O as a slowly drifting state: a random walk between scans, and a Kalman update with each curve match,
//! whose noise is the match's own uncertainty plus the curve map's error. So T moves only a little per scan, and the
//! output T ⊕ X_O stays as smooth as the lidar odometry.

use crate::curve_match::Match;
use crate::params::MapFilterParams;
use crate::{add, inv, mul, mv, wrap, Pose, M3};

pub struct MapFilter {
    pub t: Pose,
    pub pt: M3,
    t_upd: f64,
}

impl MapFilter {
    pub fn new(t: Pose, pt: M3, now: f64) -> Self {
        Self { t, pt, t_upd: now }
    }

    /// The random walk since the last call: P_T += diag(q_xy², q_xy², q_yaw²) dt. Returns dt.
    pub fn predict(&mut self, now: f64, p: &MapFilterParams) -> f64 {
        let dt = (now - self.t_upd).max(1e-3);
        self.t_upd = now;
        let q = [p.q_xy * p.q_xy * dt, p.q_xy * p.q_xy * dt, p.q_yaw.to_radians().powi(2) * dt];
        for i in 0..3 {
            self.pt[i][i] += q[i];
        }
        dt
    }

    /// Kalman update with a match: R = H⁻¹ + map error, K = P (P + R)⁻¹, T += K (T_match - T), P = (I - K) P.
    /// `dt`: since the previous update (for a correlated map error, map_tau).
    pub fn update(&mut self, m: &Match, dt: f64, p: &MapFilterParams) {
        let n_corr = (p.map_tau / dt).max(1.0);
        let mut h = m.h;
        for q in 0..3 {
            h[q][q] += 1e-9;
        }
        let Some(mut rm) = inv(&h) else { return };
        rm[0][0] += p.map_xy * p.map_xy * n_corr;
        rm[1][1] += p.map_xy * p.map_xy * n_corr;
        rm[2][2] += p.map_yaw.to_radians().powi(2) * n_corr;
        let cur = self.t;
        let r = [m.t[0] - cur[0], m.t[1] - cur[1], wrap(m.t[2] - cur[2])];
        let Some(si) = inv(&add(&self.pt, &rm)) else { return };
        let kg = mul(&self.pt, &si);
        let dx = mv(&kg, &r);
        self.t = [cur[0] + dx[0], cur[1] + dx[1], wrap(cur[2] + dx[2])];
        let mut ikh = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                ikh[i][j] = if i == j { 1.0 } else { 0.0 } - kg[i][j];
            }
        }
        self.pt = mul(&ikh, &self.pt);
    }
}
