//! The input handling the node and the bag replay share, so the replay checks exactly what the car runs:
//! before the start, the gyro bias from the still car; after it, per IMU sample the prediction, then every scan whose
//! last beam is now in the past.

use crate::deskew::Scan;
use crate::estimator::Estimator;
use crate::field::CurveField;
use crate::params::{Params, Val};
use crate::{interp_by, Pose};
use std::sync::Arc;
use std::time::Instant;

/// One scan update: used or not, how long it took [s], the map fit after it.
#[derive(Debug, Clone, Copy)]
pub struct Update {
    pub ok: bool,
    pub secs: f64,
    pub fit: f64,
}

/// The output after an IMU sample.
#[derive(Debug, Clone)]
pub struct Step {
    pub x: Pose,
    pub pm: crate::M3,
    /// the speed used (wheel or lidar odometry) and the yaw rate without bias
    pub v: f64,
    pub w: f64,
    pub updates: Vec<Update>,
}

pub struct Pipeline {
    pub p: Params,
    pub f: Arc<CurveField>,
    pub est: Option<Estimator>,
    /// the lidar's mount in base_link (x, y, yaw); the IMU's z row in base_link
    pub laser: Option<Pose>,
    pub rz: Option<[f64; 3]>,
    /// gyro bias [rad/s], known after bias_s of standing still
    pub bias: Option<f64>,
    pub bias_s: f64,
    still: Vec<(f64, f64)>,
    /// (t, wheel speed), the last 400
    wheel: Vec<(f64, f64)>,
    i_motor: Option<f64>,
    /// scans waiting for the IMU to pass their last beam, the last 20
    scans: std::collections::VecDeque<Scan>,
}

impl Pipeline {
    pub fn new(f: Arc<CurveField>, p: Params, bias_s: f64) -> Self {
        Self { p, f, est: None, laser: None, rz: None, bias: None, bias_s, still: vec![], wheel: vec![], i_motor: None, scans: Default::default() }
    }

    /// `est.<name>` on the parameters and the running estimate (from its next step).
    pub fn set_param(&mut self, name: &str, v: Val) -> Result<(), String> {
        let mut np = self.p.clone();
        np.set(name, v)?;
        if let Some(e) = self.est.as_mut() {
            e.p = np.clone();
        }
        self.p = np;
        Ok(())
    }

    pub fn on_wheel(&mut self, t: f64, v: f64) {
        self.wheel.push((t, v));
        if self.wheel.len() > 400 {
            self.wheel.remove(0);
        }
    }

    pub fn on_motor_current(&mut self, i: f64) {
        self.i_motor = Some(i);
    }

    pub fn on_scan(&mut self, s: Scan) {
        self.scans.push_back(s);
        if self.scans.len() > 20 {
            self.scans.pop_front();
        }
    }

    fn wheel_at(&self, t: f64) -> f64 {
        let o = &self.wheel;
        interp_by(o.len(), |i| o[i].0, |i| o[i].1, t)
    }

    /// Starts at x0 (needs the gyro bias and both mounts).
    pub fn start(&mut self, x0: Pose) -> Result<(), &'static str> {
        let Some(b) = self.bias else { return Err("no gyro bias yet (keep the car still)") };
        let (Some(laser), Some(_)) = (self.laser, self.rz) else { return Err("TF base_link -> laser / IMU frame not available yet") };
        self.est = Some(Estimator::new(self.f.clone(), laser, x0, b, self.p.clone()));
        self.scans.clear();
        Ok(())
    }

    /// The gyro bias: median yaw rate over the last bias_s while the wheels stand (|v| < 0.02 m/s).
    fn track_bias(&mut self, t: f64, w: f64, v: f64) {
        if v.abs() >= 0.02 {
            self.still.clear();
            return;
        }
        self.still.push((t, w));
        if self.still.len() > 2000 {
            self.still.remove(0);
        }
        if self.still[self.still.len() - 1].0 - self.still[0].0 >= self.bias_s {
            let mut ws: Vec<f64> = self.still.iter().filter(|q| q.0 > t - self.bias_s).map(|q| q.1).collect();
            ws.sort_by(f64::total_cmp);
            let n = ws.len();
            self.bias = Some(if n % 2 == 1 { ws[n / 2] } else { 0.5 * (ws[n / 2 - 1] + ws[n / 2]) });
        }
    }

    /// An IMU sample (angular velocity in the IMU frame). None before the mounts are known or before the start.
    pub fn on_imu(&mut self, t: f64, gyro: [f64; 3]) -> Option<Step> {
        let (Some(_), Some(rz)) = (self.laser, self.rz) else { return None };
        let w = rz[0] * gyro[0] + rz[1] * gyro[1] + rz[2] * gyro[2];
        let mut v = self.wheel_at(t);
        let Some(e) = self.est.as_mut() else {
            self.track_bias(t, w, v);
            return None;
        };
        if e.p.odo.mode == 1 {
            if let Some(ts) = e.twost.as_ref() {
                v = ts.lo_speed(); // no wheel: prediction and published speed = the lidar odometry's
            }
        }
        e.predict(t, w, v, self.i_motor);
        let mut updates = vec![];
        while let Some(sc) = self.scans.front() {
            if sc.t_ref(e.p.scan.scan_dt) > t {
                break;
            }
            let sc = self.scans.pop_front().unwrap();
            let c0 = Instant::now();
            let ok = e.update(&sc);
            let secs = c0.elapsed().as_secs_f64();
            updates.push(Update { ok, secs, fit: e.twost.as_ref().map_or(f64::NAN, |ts| ts.fit) });
        }
        Some(Step { x: e.x, pm: e.pm, v, w: w - e.b, updates })
    }
}
