//! Passive online gain identification (`odom_calib/online_tuner_node.py`).

use super::calibrate::robust_linfit;
use super::util::interp;
use crate::numpy::{gradient, percentile, unwrap};
use crate::pitwall::Telemetry;
use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub struct OnlineTunerParams {
    pub wheelbase: f64,
    pub window_s: f64,
    pub publish_period: f64,
    pub max_stale: f64,
    pub v_min: f64,
    pub v_min_steer: f64,
    pub min_samples: usize,
    pub steer_excite_min: f64,
    pub ewma_alpha: f64,
}

impl Default for OnlineTunerParams {
    fn default() -> Self {
        Self {
            wheelbase: 0.33,
            window_s: 6.0,
            publish_period: 1.5,
            max_stale: 1.0,
            v_min: 0.5,
            v_min_steer: 0.8,
            min_samples: 40,
            steer_excite_min: 0.05,
            ewma_alpha: 0.4,
        }
    }
}

#[derive(Debug, Clone)]
pub struct OnlineVescTuner {
    p: OnlineTunerParams,
    odom: VecDeque<(f64, f64, f64, f64)>,
    core: VecDeque<(f64, f64)>,
    servo: VecDeque<(f64, f64)>,
    sg: Option<f64>,
    kg: Option<f64>,
    ko: Option<f64>,
}

fn ewma(alpha: f64, prev: Option<f64>, new: f64) -> f64 {
    prev.map_or(new, |p| (1.0 - alpha) * p + alpha * new)
}

impl OnlineVescTuner {
    pub fn new(p: OnlineTunerParams) -> Self {
        Self {
            p,
            odom: VecDeque::new(),
            core: VecDeque::new(),
            servo: VecDeque::new(),
            sg: None,
            kg: None,
            ko: None,
        }
    }

    /// Smoothed `(speed_to_erpm_gain, steering gain, steering offset)`.
    pub fn estimates(&self) -> (Option<f64>, Option<f64>, Option<f64>) {
        (self.sg, self.kg, self.ko)
    }

    /// Odometry callback. `yaw` from the pose quaternion; `t` is receipt time on the node clock.
    pub fn on_odom(&mut self, t: f64, vx: f64, vy: f64, wz: f64, yaw: f64) {
        self.odom.push_back((t, vx.hypot(vy).copysign(vx), wz, yaw));
        let cut = t - self.p.window_s;
        while self.odom.front().is_some_and(|r| r.0 < cut) {
            self.odom.pop_front();
        }
    }

    pub fn on_core(&mut self, t: f64, erpm: f64) {
        Self::push(&mut self.core, t, erpm, self.p.window_s);
    }

    pub fn on_servo(&mut self, t: f64, servo: f64) {
        Self::push(&mut self.servo, t, servo, self.p.window_s);
    }

    fn push(buf: &mut VecDeque<(f64, f64)>, t: f64, v: f64, window: f64) {
        buf.push_back((t, v));
        let cut = t - window;
        while buf.front().is_some_and(|r| r.0 < cut) {
            buf.pop_front();
        }
    }

    fn fresh(&self, len: usize, newest: Option<f64>, t_ref: f64) -> bool {
        len >= self.p.min_samples && newest.is_some_and(|t| t_ref - t <= self.p.max_stale)
    }

    /// `_on_tick`, every `publish_period`. Returns the `/pitwall/events` summary line, or `None`
    /// while warming up.
    pub fn on_tick(&mut self, t_ref: f64, tele: &mut dyn Telemetry) -> Option<String> {
        let odom_ok = self.fresh(self.odom.len(), self.odom.back().map(|r| r.0), t_ref);
        let core_ok = self.fresh(self.core.len(), self.core.back().map(|r| r.0), t_ref);
        if !odom_ok || !core_ok {
            return None;
        }
        let ot: Vec<f64> = self.odom.iter().map(|r| r.0).collect();
        let ov: Vec<f64> = self.odom.iter().map(|r| r.1).collect();
        let mut ow: Vec<f64> = self.odom.iter().map(|r| r.2).collect();
        let oyaw: Vec<f64> = self.odom.iter().map(|r| r.3).collect();
        let quiet = !ow.iter().any(|v| v.is_nan()) && ow.iter().all(|v| v.abs() < 1e-6);
        if quiet && ot.len() >= 3 {
            ow = gradient(&unwrap(&oyaw), &ot);
        }
        let (sg_r2, sg_n) = self.fit_speed(&ot, &ov);
        let (excite, sk_n, steer_ok) = self.fit_steer(t_ref, &ot, &ov, &ow);
        Some(self.publish(sg_r2, sg_n, excite, sk_n, steer_ok, tele))
    }

    fn fit_speed(&mut self, ot: &[f64], ov: &[f64]) -> (f64, usize) {
        let ct: Vec<f64> = self.core.iter().map(|r| r.0).collect();
        let v_at = interp(&ct, ot, ov);
        let (mut e, mut v) = (Vec::new(), Vec::new());
        for (r, &va) in self.core.iter().zip(&v_at) {
            if va.abs() > self.p.v_min {
                e.push(r.1);
                v.push(va);
            }
        }
        let n = e.len();
        if n < self.p.min_samples {
            return (0.0, n);
        }
        let fit = robust_linfit(&e, &v, false);
        if fit.slope.abs() <= 1e-12 {
            return (0.0, n);
        }
        self.sg = Some(ewma(self.p.ewma_alpha, self.sg, 1.0 / fit.slope));
        (fit.r2_in, n)
    }

    fn fit_steer(&mut self, t_ref: f64, ot: &[f64], ov: &[f64], ow: &[f64]) -> (f64, usize, bool) {
        if !self.fresh(self.servo.len(), self.servo.back().map(|r| r.0), t_ref) {
            return (0.0, 0, false);
        }
        let st: Vec<f64> = self.servo.iter().map(|r| r.0).collect();
        let v_at = interp(&st, ot, ov);
        let w_at = interp(&st, ot, ow);
        let (mut delta, mut sv) = (Vec::new(), Vec::new());
        for (i, r) in self.servo.iter().enumerate() {
            if v_at[i].abs() > self.p.v_min_steer {
                delta.push((w_at[i] * self.p.wheelbase / v_at[i]).atan());
                sv.push(r.1);
            }
        }
        let n = delta.len();
        if n < self.p.min_samples {
            return (0.0, n, false);
        }
        let excite = percentile(&delta, 95.0) - percentile(&delta, 5.0);
        if excite < self.p.steer_excite_min {
            return (excite, n, false);
        }
        let fit = robust_linfit(&delta, &sv, true);
        self.kg = Some(ewma(self.p.ewma_alpha, self.kg, fit.slope));
        self.ko = Some(ewma(self.p.ewma_alpha, self.ko, fit.intercept));
        (excite, n, true)
    }

    fn publish(
        &self,
        sg_r2: f64,
        sg_n: usize,
        excite: f64,
        sk_n: usize,
        steer_ok: bool,
        tele: &mut dyn Telemetry,
    ) -> String {
        if let Some(sg) = self.sg {
            tele.log("online_calib/speed_to_erpm_gain", sg);
            tele.log("online_calib/speed_fit_r2", sg_r2);
            tele.log("online_calib/speed_n", sg_n as f64);
        }
        if let (Some(kg), Some(ko)) = (self.kg, self.ko) {
            tele.log("online_calib/steering_angle_to_servo_gain", kg);
            tele.log("online_calib/steering_angle_to_servo_offset", ko);
            tele.log("online_calib/steer_excite_rad", excite);
            tele.log("online_calib/steer_n", sk_n as f64);
        }
        let sg = self
            .sg
            .map_or_else(|| "--".to_string(), |v| format!("{v:.1}"));
        let steer = match (self.kg, self.ko) {
            (Some(kg), Some(ko)) => {
                let held = if steer_ok { "" } else { " (held; drive turns)" };
                format!("gain={kg:.4} off={ko:.4}{held}")
            }
            _ => "waiting for turns".to_string(),
        };
        let line = format!("ONLINE erpm_gain={sg} | servo {steer}");
        tele.event(&line);
        line
    }
}
