//! Stanley lateral controller.
//!
//! Source: G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, S. Thrun, "Autonomous Automobile
//! Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation
//! and Racing", American Control Conference 2007 (also Thrun et al., "Stanley: The
//! Robot that Won the DARPA Grand Challenge", JFR 2006). Reimplemented from the paper's
//! control law:
//!
//! `delta = psi_e + atan(k * e_fa / (k_soft + v)) + k_yaw * (r_traj - r_meas)`
//!
//! where `e_fa` is the cross-track error of the front axle (positive when the path is
//! to the left), `psi_e` the heading error to the path tangent, and `r_traj = v * kappa`.
//! The paper's steering-servo delay term is omitted. Speed is the plan's speed at the
//! front-axle projection, times `speed_scale`.

use super::project_on_plan;
use crate::obs::{Obs, SlotCtx};
use crate::slots::{Controller, LocalPlan};
use serde::{Deserialize, Serialize};
use unicorn_core::math::{np_clip, wrap_angle};
use unicorn_core::msgs::AckermannCmd;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct StanleyParams {
    /// Cross-track gain `k` [1/s].
    pub k: f64,
    /// Softening speed `k_soft` [m/s], keeps the gain finite at low speed.
    pub k_soft: f64,
    /// Yaw-rate damping gain.
    pub k_yaw: f64,
    /// Distance from the reference point (CG) to the front axle [m]; `<= 0` uses `lf`.
    pub front_offset: f64,
    pub max_steer: f64,
    pub speed_scale: f64,
}

impl Default for StanleyParams {
    fn default() -> Self {
        Self {
            k: 1.5,
            k_soft: 1.0,
            k_yaw: 0.05,
            front_offset: 0.0,
            max_steer: 0.4189,
            speed_scale: 1.0,
        }
    }
}

pub struct Stanley {
    pub params: StanleyParams,
    lf: f64,
}

impl Stanley {
    pub fn new(params: StanleyParams) -> Self {
        Self {
            params,
            lf: 0.15875,
        }
    }

    /// The control law alone, for testing: returns the steering angle.
    pub fn law(&self, heading_err: f64, cross_track: f64, v: f64, r_traj: f64, r: f64) -> f64 {
        let p = &self.params;
        let raw =
            heading_err + (p.k * cross_track).atan2(p.k_soft + v.max(0.0)) + p.k_yaw * (r_traj - r);
        np_clip(raw, -p.max_steer, p.max_steer)
    }
}

impl Controller for Stanley {
    fn name(&self) -> &'static str {
        "stanley"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.lf = if self.params.front_offset > 0.0 {
            self.params.front_offset
        } else {
            ctx.vehicle.lf
        };
    }

    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd {
        let o = obs.odom;
        let (fx, fy) = (o.x + self.lf * o.yaw.cos(), o.y + self.lf * o.yaw.sin());
        let Some((i, t, lat, psi)) = project_on_plan(&plan.wpnts, fx, fy) else {
            return AckermannCmd::default();
        };
        let (a, b) = (plan.wpnts[i], plan.wpnts[i + 1]);
        let v = o.vx.hypot(o.vy);
        let kappa = a.kappa_radpm + t * (b.kappa_radpm - a.kappa_radpm);
        // The car is `lat` to the left of the path, so the path is at `-lat`.
        let steer = self.law(wrap_angle(psi - o.yaw), -lat, v, v * kappa, o.yaw_rate);
        let speed = (a.vx_mps + t * (b.vx_mps - a.vx_mps)) * self.params.speed_scale;
        AckermannCmd {
            steering_angle: steer,
            speed,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn law_is_heading_error_on_the_path() {
        let s = Stanley::new(StanleyParams {
            k_yaw: 0.0,
            ..Default::default()
        });
        assert!((s.law(0.1, 0.0, 5.0, 0.0, 0.0) - 0.1).abs() < 1e-12);
    }

    #[test]
    fn law_steers_towards_the_path_and_saturates() {
        let s = Stanley::new(StanleyParams::default());
        // Path to the left (positive cross-track) steers left.
        assert!(s.law(0.0, 0.5, 2.0, 0.0, 0.0) > 0.0);
        assert!(s.law(0.0, -0.5, 2.0, 0.0, 0.0) < 0.0);
        assert_eq!(s.law(0.0, 50.0, 0.0, 0.0, 0.0), s.params.max_steer);
        // Higher speed means a gentler correction for the same error.
        assert!(s.law(0.0, 0.3, 1.0, 0.0, 0.0) > s.law(0.0, 0.3, 8.0, 0.0, 0.0));
    }

    #[test]
    fn yaw_damping_opposes_excess_yaw_rate() {
        let s = Stanley::new(StanleyParams::default());
        assert!(s.law(0.0, 0.0, 3.0, 0.0, 1.0) < 0.0);
    }
}
