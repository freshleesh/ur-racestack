//! Wrappers around the reactive controllers that already exist in `unicorn-control`.
//!
//! - [`FtgPolicy`]: ForzaETH/UNICORN follow-the-gap with disparity bubbles
//!   (`controller/ftg/ftg.py`, MIT), the stack's FTGONLY fallback.
//! - [`GapFollowPolicy`]: F1TENTH lab-4 style follow-the-gap (closest-point bubble, widest
//!   gap, aim at its middle), the `creating_autonomous_car` teaching controller.
//! - [`WallFollowPolicy`]: F1TENTH lab-3 PID right-wall follower, teaching controller.
//!
//! Parameters default to the values those crates already use (from
//! `stack_master/config/controller.yaml` and `reactive_controller.yaml`).

use crate::obs::{Obs, SlotCtx};
use crate::slots::Policy;
use serde::{Deserialize, Serialize};
use unicorn_control::teaching::{GapFollow, WallFollow};
use unicorn_control::{Ftg, FtgParams};
use unicorn_core::msgs::AckermannCmd;

fn cmd(steer: f64, speed: f64) -> AckermannCmd {
    AckermannCmd {
        steering_angle: steer,
        speed,
        ..Default::default()
    }
}

/// Serde mirror of [`FtgParams`].
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FtgConfig {
    pub max_lidar_dist: f64,
    pub max_speed: f64,
    pub track_width: f64,
    pub front_fov_deg: f64,
    pub smooth_deg: f64,
    pub disp_thresh: f64,
    pub bubble_m: f64,
    pub steer_ema: f64,
    pub max_steer: f64,
    pub speed_scale: f64,
}

impl Default for FtgConfig {
    fn default() -> Self {
        let d = FtgParams::default();
        Self {
            max_lidar_dist: d.max_lidar_dist,
            max_speed: d.max_speed,
            track_width: d.track_width,
            front_fov_deg: d.front_fov_deg,
            smooth_deg: d.smooth_deg,
            disp_thresh: d.disp_thresh,
            bubble_m: d.bubble_m,
            steer_ema: d.steer_ema,
            max_steer: d.max_steer,
            speed_scale: d.speed_scale,
        }
    }
}

impl From<FtgConfig> for FtgParams {
    fn from(c: FtgConfig) -> Self {
        FtgParams {
            max_lidar_dist: c.max_lidar_dist,
            max_speed: c.max_speed,
            track_width: c.track_width,
            front_fov_deg: c.front_fov_deg,
            smooth_deg: c.smooth_deg,
            disp_thresh: c.disp_thresh,
            bubble_m: c.bubble_m,
            steer_ema: c.steer_ema,
            max_steer: c.max_steer,
            speed_scale: c.speed_scale,
        }
    }
}

pub struct FtgPolicy {
    pub config: FtgConfig,
    inner: Ftg,
}

impl FtgPolicy {
    pub fn new(config: FtgConfig) -> Self {
        Self {
            config,
            inner: Ftg::new(config.into()),
        }
    }
}

impl Policy for FtgPolicy {
    fn name(&self) -> &'static str {
        "ftg"
    }
    fn reset(&mut self, _ctx: &SlotCtx) {
        self.inner = Ftg::new(self.config.into());
    }
    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let s = obs.scan;
        let (speed, steer) = self
            .inner
            .process(&s.ranges, s.angle_min, s.angle_increment);
        cmd(steer, speed)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct GapFollowConfig {
    pub bubble_radius: f64,
    pub speed: f64,
    pub max_steer: f64,
    pub max_range: f64,
    pub half_fov: f64,
}

impl Default for GapFollowConfig {
    fn default() -> Self {
        let g = GapFollow::default();
        Self {
            bubble_radius: g.bubble_radius,
            speed: g.speed,
            max_steer: g.max_steer,
            max_range: g.max_range,
            half_fov: g.half_fov,
        }
    }
}

pub struct GapFollowPolicy {
    pub inner: GapFollow,
}

impl GapFollowPolicy {
    pub fn new(c: GapFollowConfig) -> Self {
        Self {
            inner: GapFollow {
                bubble_radius: c.bubble_radius,
                speed: c.speed,
                max_steer: c.max_steer,
                max_range: c.max_range,
                half_fov: c.half_fov,
            },
        }
    }
}

impl Policy for GapFollowPolicy {
    fn name(&self) -> &'static str {
        "gap_follow"
    }
    fn reset(&mut self, _ctx: &SlotCtx) {}
    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let s = obs.scan;
        let (steer, speed) = self
            .inner
            .compute(&s.ranges, s.angle_min, s.angle_increment);
        cmd(steer, speed)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WallFollowConfig {
    pub target_dist: f64,
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub speed: f64,
    pub max_steer: f64,
    pub lookahead: f64,
}

impl Default for WallFollowConfig {
    fn default() -> Self {
        let w = WallFollow::default();
        Self {
            target_dist: w.target_dist,
            kp: w.kp,
            ki: w.ki,
            kd: w.kd,
            speed: w.speed,
            max_steer: w.max_steer,
            lookahead: w.lookahead,
        }
    }
}

pub struct WallFollowPolicy {
    pub config: WallFollowConfig,
    inner: WallFollow,
    dt: f64,
}

impl WallFollowPolicy {
    pub fn new(config: WallFollowConfig) -> Self {
        Self {
            config,
            inner: Self::fresh(&config),
            dt: 0.02,
        }
    }

    fn fresh(c: &WallFollowConfig) -> WallFollow {
        // The PID state fields are private, so start from the default and set the gains.
        let mut w = WallFollow::default();
        w.target_dist = c.target_dist;
        w.kp = c.kp;
        w.ki = c.ki;
        w.kd = c.kd;
        w.speed = c.speed;
        w.max_steer = c.max_steer;
        w.lookahead = c.lookahead;
        w
    }
}

impl Policy for WallFollowPolicy {
    fn name(&self) -> &'static str {
        "wall_follow"
    }
    fn reset(&mut self, ctx: &SlotCtx) {
        self.inner = Self::fresh(&self.config);
        self.dt = ctx.dt;
    }
    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let s = obs.scan;
        let (steer, speed) = self
            .inner
            .compute(&s.ranges, s.angle_min, s.angle_increment, self.dt);
        cmd(steer, speed)
    }
}
