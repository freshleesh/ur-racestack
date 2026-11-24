//! The stack's own controller: ForzaETH/UNICORN MAP (model- and acceleration-based
//! pursuit) as ported in [`unicorn_control::L1Controller`] (MIT, ported from
//! `controller/map/src/MAP_Controller.py`).
//!
//! Inputs match `unicorn-stack`'s time trial (`State::Other`, no opponent, zero
//! acceleration history), so this wrapper reproduces that loop's commands for the same
//! plan.

use crate::obs::{Obs, SlotCtx};
use crate::slots::{Controller, LocalPlan};
use unicorn_control::l1::{ControlInput, L1Controller, L1Params, LocalWaypoint, State};
use unicorn_core::msgs::AckermannCmd;

/// `controller_manager.ros__parameters` from `stack_master/config/controller.yaml`
/// (L1 keys only), used when no yaml is given.
pub const DEFAULT_CONTROLLER_YAML: &str = "controller_manager:
  ros__parameters:
    t_clip_min: 0.7
    t_clip_max: 8.0
    m_l1: 0.47
    q_l1: -0.2
    speed_lookahead: 0.25
    lat_err_coeff: 1.0
    acc_scaler_for_steer: 1.0
    dec_scaler_for_steer: 1.0
    start_scale_speed: 6.5
    end_scale_speed: 10.0
    downscale_factor: 0.5
    speed_lookahead_for_steer: 0.0
    trailing_gap: 2.5
    trailing_vel_gain: 0.25
    trailing_p_gain: 1.35
    trailing_i_gain: 0.0
    trailing_d_gain: 1.0
    blind_trailing_speed: 1.5
    curvature_factor: 0.145
    speed_factor_for_lat_err: 1.0
    speed_factor_for_curvature: 1.0
    KP: 0.8
    KI: 0.0
    KD: 0.05
    heading_error_thres: 10.0
    steer_gain_for_speed: 1.0
    future_constant: 0.05
    AEB_thres: 0.5
    speed_diff_thres: 0.1
    start_speed: 10.0
    start_curvature_factor: 1.5
";

pub struct MapL1 {
    pub params: L1Params,
    inner: Option<L1Controller>,
    local: Vec<LocalWaypoint>,
    pub errors: u32,
}

impl MapL1 {
    pub fn new(params: L1Params) -> Self {
        Self {
            params,
            inner: None,
            local: Vec::new(),
            errors: 0,
        }
    }
}

impl Controller for MapL1 {
    fn name(&self) -> &'static str {
        "map"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        let mut p = self.params.clone();
        p.loop_rate = 1.0 / ctx.dt;
        self.inner = Some(L1Controller::new(p, ctx.refline.conv.clone()));
        self.errors = 0;
    }

    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd {
        let Some(ctl) = self.inner.as_mut() else {
            return AckermannCmd::default();
        };
        self.local.clear();
        self.local
            .extend(plan.wpnts.iter().map(LocalWaypoint::from));
        let o = obs.odom;
        let speed = o.vx.hypot(o.vy);
        let f = obs.frenet.unwrap_or_default();
        let input = ControlInput {
            state: State::Other,
            pose: [o.x, o.y, o.yaw],
            waypoints: &self.local,
            speed_now: speed,
            yaw_rate: o.yaw_rate,
            opponent: None,
            frenet: [f.s, f.d, speed, 0.0],
            acc_now: [0.0; 10],
            track_length: obs.refline.length,
        };
        match ctl.step(&input) {
            Ok(out) => AckermannCmd {
                steering_angle: out.steering_angle,
                speed: out.speed,
                ..Default::default()
            },
            Err(_) => {
                self.errors += 1;
                AckermannCmd::default()
            }
        }
    }
}
