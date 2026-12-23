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

/// One scan update: used or not, how long it took [s], the map fit after it, what constrained it.
#[derive(Debug, Clone, Copy)]
pub struct Update {
    pub ok: bool,
    pub secs: f64,
    pub fit: f64,
    pub diag: Option<ScanDiag>,
}

/// Per scan, split along / across the car's heading [m]: how well each part pins the position down (1 σ, from its
/// information with the yaw marginalized; NaN when that part was not used), and what the map match changed.
#[derive(Debug, Clone, Copy)]
pub struct ScanDiag {
    /// the car's heading in O (lidar odometry frame) and in the map
    pub yaw_o: f64,
    pub yaw_map: f64,
    /// ③ the scan against the local map alone, and the motion prior alone
    pub icp_along: f64,
    pub icp_across: f64,
    pub prior_along: f64,
    pub prior_across: f64,
    pub icp_used: usize,
    /// ④ the local map against the curves
    pub match_along: f64,
    pub match_across: f64,
    pub match_used: usize,
    /// ⑤ the change of T by this scan's update
    pub dt_along: f64,
    pub dt_across: f64,
}

/// 1 σ along u and across it of the (x, y) part of information h, yaw marginalized.
fn sigma_along(h: &crate::M3, yaw: f64) -> (f64, f64) {
    let mut a = *h;
    for i in 0..3 {
        a[i][i] += 1e-9;
    }
    let Some(c) = crate::inv(&a) else { return (f64::NAN, f64::NAN) };
    let (s, co) = yaw.sin_cos();
    let q = |ux: f64, uy: f64| (ux * ux * c[0][0] + 2.0 * ux * uy * c[0][1] + uy * uy * c[1][1]).max(0.0).sqrt();
    (q(co, s), q(-s, co))
}

impl ScanDiag {
    fn of(ts: &crate::twostage::TwoStage) -> Self {
        let yaw_o = ts.xo[2];
        let yaw_map = crate::wrap(ts.t_map().map_or(0.0, |t| t[2]) + yaw_o);
        let icp = &ts.lo.last;
        let (icp_along, icp_across) = if icp.used > 0 { sigma_along(&icp.h, yaw_o) } else { (f64::NAN, f64::NAN) };
        let (prior_along, prior_across) = sigma_along(&icp.prior, yaw_o);
        let (mut match_along, mut match_across, mut match_used, mut dt_along, mut dt_across) = (f64::NAN, f64::NAN, 0, 0.0, 0.0);
        if let (Some((m, t0)), Some(t1)) = (ts.last_match.as_ref(), ts.t_map()) {
            (match_along, match_across) = sigma_along(&m.h, yaw_map);
            match_used = m.used;
            let (s, c) = yaw_map.sin_cos();
            let (dx, dy) = (t1[0] - t0[0], t1[1] - t0[1]);
            (dt_along, dt_across) = (c * dx + s * dy, -s * dx + c * dy);
        }
        Self { yaw_o, yaw_map, icp_along, icp_across, prior_along, prior_across, icp_used: icp.used, match_along, match_across, match_used, dt_along, dt_across }
    }
}

/// The output after an IMU sample.
#[derive(Debug, Clone)]
pub struct Step {
    pub x: Pose,
    pub pm: crate::M3,
    /// the speed used (wheel or lidar odometry) and the yaw rate without bias
    pub v: f64,
    pub w: f64,
    /// forward acceleration without bias (NaN without one) and the speed hint (NaN without one)
    pub a: f64,
    pub h: f64,
    pub updates: Vec<Update>,
}

pub struct Pipeline {
    pub p: Params,
    pub f: Arc<CurveField>,
    pub est: Option<Estimator>,
    /// the lidar's mount in base_link (x, y, yaw); the IMU's z row in base_link
    pub laser: Option<Pose>,
    pub rz: Option<[f64; 3]>,
    /// the IMU's x row in base_link (forward acceleration), optional
    pub rx: Option<[f64; 3]>,
    /// gyro bias [rad/s], known after bias_s of standing still; forward acceleration bias [m/s²] from the same time
    pub bias: Option<f64>,
    pub accel_bias: Option<f64>,
    pub bias_s: f64,
    /// (t, yaw rate, forward acceleration) while standing
    still: Vec<(f64, f64, f64)>,
    /// (t, speed hint), the last 400
    hint: Vec<(f64, f64)>,
    /// (t, wheel speed), the last 400
    wheel: Vec<(f64, f64)>,
    i_motor: Option<f64>,
    /// scans waiting for the IMU to pass their last beam, the last 20
    scans: std::collections::VecDeque<Scan>,
}

impl Pipeline {
    pub fn new(f: Arc<CurveField>, p: Params, bias_s: f64) -> Self {
        Self { p, f, est: None, laser: None, rz: None, rx: None, bias: None, accel_bias: None, bias_s, still: vec![], hint: vec![], wheel: vec![], i_motor: None, scans: Default::default() }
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

    /// An outside speed hint (two_odo 3), e.g. the commanded speed.
    pub fn on_speed_hint(&mut self, t: f64, v: f64) {
        self.hint.push((t, v));
        if self.hint.len() > 400 {
            self.hint.remove(0);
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

    /// The wheel speed at t (interpolated).
    pub fn wheel_at(&self, t: f64) -> f64 {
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

    /// The gyro bias: median yaw rate over the last bias_s while the wheels stand (|v| < 0.02 m/s); the same for the
    /// forward acceleration.
    fn track_bias(&mut self, t: f64, w: f64, a: f64, v: f64) {
        if v.abs() >= 0.02 {
            self.still.clear();
            return;
        }
        self.still.push((t, w, a));
        if self.still.len() > 2000 {
            self.still.remove(0);
        }
        if self.still[self.still.len() - 1].0 - self.still[0].0 >= self.bias_s {
            let mut ws: Vec<f64> = self.still.iter().filter(|q| q.0 > t - self.bias_s).map(|q| q.1).collect();
            ws.sort_by(f64::total_cmp);
            let n = ws.len();
            self.bias = Some(if n % 2 == 1 { ws[n / 2] } else { 0.5 * (ws[n / 2 - 1] + ws[n / 2]) });
            let mut as_: Vec<f64> = self.still.iter().filter(|q| q.0 > t - self.bias_s && q.2.is_finite()).map(|q| q.2).collect();
            as_.sort_by(f64::total_cmp);
            self.accel_bias = as_.get(as_.len() / 2).copied();
        }
    }

    /// An IMU sample (angular velocity and, optionally, linear acceleration in the IMU frame). None before the mounts
    /// are known or before the start.
    pub fn on_imu(&mut self, t: f64, gyro: [f64; 3], accel: Option<[f64; 3]>) -> Option<Step> {
        let (Some(_), Some(rz)) = (self.laser, self.rz) else { return None };
        let w = rz[0] * gyro[0] + rz[1] * gyro[1] + rz[2] * gyro[2];
        let ax = match (self.rx, accel) {
            (Some(rx), Some(a)) => rx[0] * a[0] + rx[1] * a[1] + rx[2] * a[2],
            _ => f64::NAN,
        };
        let mut v = self.wheel_at(t);
        let h = if self.hint.is_empty() { f64::NAN } else { interp_by(self.hint.len(), |i| self.hint[i].0, |i| self.hint[i].1, t) };
        let Some(e) = self.est.as_mut() else {
            self.track_bias(t, w, ax, v);
            return None;
        };
        let wheel = v;
        if e.p.odo.mode != 0 {
            if let Some(ts) = e.twost.as_ref() {
                v = ts.lo_speed(); // no wheel: prediction and published speed = the lidar odometry's
                let od = &e.p.odo;
                if od.mode == 1 && od.launch_frac > 0.0 && wheel < od.launch_vmax {
                    v = v.max(od.launch_frac * wheel);
                }
            }
        }
        let a = ax - self.accel_bias.unwrap_or(f64::NAN);
        e.predict(t, w, v, self.i_motor, a, h, wheel);
        let mut updates = vec![];
        while let Some(sc) = self.scans.front() {
            if sc.t_ref(e.p.scan.scan_dt) > t {
                break;
            }
            let sc = self.scans.pop_front().unwrap();
            let c0 = Instant::now();
            let ok = e.update(&sc);
            let secs = c0.elapsed().as_secs_f64();
            let ts = e.twost.as_ref();
            updates.push(Update { ok, secs, fit: ts.map_or(f64::NAN, |ts| ts.fit), diag: ts.filter(|_| ok).map(ScanDiag::of) });
        }
        Some(Step { x: e.x, pm: e.pm, v, w: w - e.b, a, h, updates })
    }
}
