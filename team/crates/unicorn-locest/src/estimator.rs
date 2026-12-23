//! The published state: ① per IMU sample (dead reckoning), and per scan ② deskew then ③-⑤ (two-stage), whose pose in
//! the map replaces the dead-reckoned one (state and recent history moved by the difference).

use crate::deskew::{scan_points, History, Scan};
use crate::field::CurveField;
use crate::params::Params;
use crate::twostage::{Inputs, TwoStage};
use crate::{compose, diag, inverse, predict, wrap, Pose, M3};
use std::sync::Arc;

/// One prediction's inputs, kept for the two-stage odometry: time, raw yaw rate, speed used, forward acceleration
/// (bias removed; NaN without one) and an outside speed hint (e.g. the speed command; NaN without one).
#[derive(Debug, Clone, Copy)]
pub struct Raw {
    pub t: f64,
    pub w: f64,
    pub v: f64,
    pub a: f64,
    pub h: f64,
    /// the wheel speed (the launch assist of two_odo 1)
    pub wheel: f64,
}

pub struct Estimator {
    pub f: Arc<CurveField>,
    pub p: Params,
    /// the lidar's mount in base_link
    pub laser: Pose,
    /// pose in the map and its covariance
    pub x: Pose,
    pub pm: M3,
    /// time of the last prediction
    pub t: Option<f64>,
    /// gyro bias [rad/s]
    pub b: f64,
    pub hist: History,
    /// the inputs of each prediction, for the two-stage odometry
    pub raw: Vec<Raw>,
    pub twost: Option<TwoStage>,
}

impl Estimator {
    pub fn new(f: Arc<CurveField>, laser: Pose, x0: Pose, b: f64, p: Params) -> Self {
        let p0 = &p.predict;
        let pm = diag([p0.p0_pos * p0.p0_pos, p0.p0_pos * p0.p0_pos, p0.p0_yaw.to_radians().powi(2)]);
        Self { f, p, laser, x: x0, pm, t: None, b, hist: History::default(), raw: vec![], twost: None }
    }

    /// ① One prediction: raw yaw rate about base z (the bias is removed here), speed, motor current (optional), forward
    /// acceleration without bias and a speed hint (both only recorded for the two-stage odometry; NaN when missing).
    pub fn predict(&mut self, t: f64, w_raw: f64, v: f64, i_motor: Option<f64>, a: f64, h: f64, wheel: f64) {
        let Some(t_prev) = self.t else {
            self.t = Some(t);
            self.hist.push(t, self.x);
            return;
        };
        let dt = t - t_prev;
        if dt <= 0.0 {
            return;
        }
        let dt = dt.min(0.1);
        let p = &self.p.predict;
        let v = match i_motor {
            Some(i) if p.wheel_cur => v / (1.0 + p.wheel_c0 + p.wheel_cp * i.max(0.0) + p.wheel_cn * i.min(0.0)),
            _ => v,
        };
        self.raw.push(Raw { t, w: w_raw, v, a, h, wheel });
        if self.raw.len() > 3000 {
            self.raw.drain(..1000);
        }
        let w = w_raw - self.b;
        let sd = [(p.sig_v0 + p.sig_vk * v.abs()).powi(2), (p.sig_lat0 + p.sig_latk * v.abs()).powi(2), (p.sig_w0 + p.sig_wk * w.abs()).powi(2)];
        let [x, y, yaw] = self.x;
        let d = predict::step(yaw, v, w, dt, sd, &mut self.pm);
        self.x = [x + d[0], y + d[1], wrap(yaw + d[2])];
        self.t = Some(t);
        self.hist.push(t, self.x);
    }

    /// ②-⑤ One scan. False if not used (no scans, too few points).
    pub fn update(&mut self, s: &Scan) -> bool {
        if !self.p.scan.use_scan || self.hist.is_empty() {
            return false;
        }
        let (t_ref, px, py) = scan_points(s, &self.laser, &self.hist, &self.p.scan);
        if px.len() < 30 {
            return false;
        }
        let x_pred = self.hist.pose_at(t_ref);
        // restart the two-stage after a gap of more than 0.5 s without scans
        if self.twost.as_ref().is_none_or(|ts| ts.last_t().is_some_and(|tl| t_ref - tl > 0.5)) {
            self.twost = Some(TwoStage::new(x_pred));
        }
        let ts = self.twost.as_mut().unwrap();
        let inp = Inputs { p: &self.p, f: &self.f, laser: &self.laser, raw: &self.raw, b: self.b };
        let (x_map, pt) = ts.scan(&inp, t_ref, &px, &py);
        self.apply_correction(&x_pred, &x_map, t_ref);
        self.pm = pt;
        true
    }

    /// Test hook: the whole estimate moved by `corr` (map frame), as a sudden localization error would.
    pub fn kick(&mut self, corr: &Pose) {
        self.x = compose(corr, &self.x);
        self.hist.correct_from(corr, f64::NEG_INFINITY);
        if let Some(ts) = self.twost.as_mut() {
            ts.kick(corr);
        }
    }

    /// Moves the state and the history after t_ref - 0.05 by the correction x_new ⊖ x_old found at t_ref.
    fn apply_correction(&mut self, x_old: &Pose, x_new: &Pose, t_ref: f64) {
        let corr = compose(x_new, &inverse(x_old));
        self.x = compose(&corr, &self.x);
        self.hist.correct_from(&corr, t_ref - 0.05);
    }
}
