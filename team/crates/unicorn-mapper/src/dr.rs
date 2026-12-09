//! Dead reckoning at IMU rate from the start pose (origin): IMU yaw rate minus the gyro bias, wheel speed; the wheel
//! odometry's rotation is not used (as tools/loc_data/locest/mapper.py `DR`). Grows sample by sample (live mapping).

use crate::math::{Pose, M3};

#[derive(Debug, Clone, Copy)]
pub struct NoiseModel {
    pub sig_v0: f64,
    pub sig_vk: f64,
    pub sig_lat0: f64,
    pub sig_latk: f64,
    pub sig_w0: f64,
    pub sig_wk: f64,
}

#[derive(Default)]
pub struct DeadReckoning {
    pub bias: f64,
    t: Vec<f64>,
    w: Vec<f64>,
    v: Vec<f64>,
    dt: Vec<f64>,
    x: Vec<f64>,
    y: Vec<f64>,
    yaw: Vec<f64>,
}

impl DeadReckoning {
    pub fn new(bias: f64) -> Self {
        Self { bias, ..Default::default() }
    }

    /// One IMU sample: time, raw yaw rate about base z [rad/s], wheel speed at that time [m/s].
    pub fn push(&mut self, t: f64, w_raw: f64, v: f64) {
        let w = w_raw - self.bias;
        let (dt, x0, y0, a0) = match self.t.last() {
            Some(&tl) => ((t - tl).clamp(0.0, 0.1), *self.x.last().unwrap(), *self.y.last().unwrap(), *self.yaw.last().unwrap()),
            None => (0.0, 0.0, 0.0, 0.0),
        };
        if dt <= 0.0 && !self.t.is_empty() {
            return; // repeated or out-of-order stamp
        }
        let yaw = a0 + w * dt;
        let ym = yaw - 0.5 * w * dt;
        self.t.push(t);
        self.w.push(w);
        self.v.push(v);
        self.dt.push(dt);
        self.x.push(x0 + v * ym.cos() * dt);
        self.y.push(y0 + v * ym.sin() * dt);
        self.yaw.push(yaw);
    }

    pub fn t_end(&self) -> f64 {
        self.t.last().copied().unwrap_or(f64::NEG_INFINITY)
    }

    pub fn t_start(&self) -> f64 {
        self.t.first().copied().unwrap_or(f64::INFINITY)
    }

    /// Pose at `tq` (linear interpolation, clamped at the ends like np.interp; yaw not wrapped).
    pub fn pose(&self, tq: f64) -> Pose {
        let n = self.t.len();
        if n == 0 {
            return [0.0; 3];
        }
        let i = self.t.partition_point(|&t| t < tq);
        if i == 0 {
            return [self.x[0], self.y[0], self.yaw[0]];
        }
        if i >= n {
            return [self.x[n - 1], self.y[n - 1], self.yaw[n - 1]];
        }
        let f = (tq - self.t[i - 1]) / (self.t[i] - self.t[i - 1]).max(1e-12);
        let l = |a: &[f64]| a[i - 1] + f * (a[i] - a[i - 1]);
        [l(&self.x), l(&self.y), l(&self.yaw)]
    }

    /// Covariance of the motion ta -> tb in the frame at ta (the prediction noise model of the localizer).
    pub fn cov(&self, ta: f64, tb: f64, p: &NoiseModel) -> M3 {
        let i0 = self.t.partition_point(|&t| t < ta);
        let i1 = self.t.partition_point(|&t| t < tb).min(self.t.len().saturating_sub(1));
        let mut pm = [[0.0; 3]; 3];
        let mut x = [0.0f64; 3];
        for i in i0 + 1..=i1 {
            let (dt, v, w) = (self.dt[i], self.v[i], self.w[i]);
            let am = x[2] + 0.5 * w * dt;
            let (s, c) = am.sin_cos();
            let f = [[1.0, 0.0, -v * s * dt], [0.0, 1.0, v * c * dt], [0.0, 0.0, 1.0]];
            let g = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
            let sd = [
                (p.sig_v0 + p.sig_vk * v.abs()).powi(2),
                (p.sig_lat0 + p.sig_latk * v.abs()).powi(2),
                (p.sig_w0 + p.sig_wk * w.abs()).powi(2),
            ];
            let fpf = crate::math::mul(&crate::math::mul(&f, &pm), &crate::math::tr(&f));
            let mut gsg = [[0.0; 3]; 3];
            for a in 0..3 {
                for b in 0..3 {
                    gsg[a][b] = (0..3).map(|k| g[a][k] * sd[k] * g[b][k]).sum::<f64>() * dt;
                }
            }
            pm = crate::math::add(&fpf, &gsg);
            x = [x[0] + v * c * dt, x[1] + v * s * dt, x[2] + w * dt];
        }
        pm[0][0] += 1e-6;
        pm[1][1] += 1e-6;
        pm[2][2] += 1e-8;
        pm
    }
}
