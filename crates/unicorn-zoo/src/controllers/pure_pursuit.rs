//! Pure pursuit (Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm",
//! CMU-RI-TR-92-01, 1992), wrapping [`unicorn_control::teaching::PurePursuit`].
//!
//! The wrapped controller uses a fixed lookahead. `lookahead_time > 0` turns on the usual
//! speed-scheduled lookahead `L = max(lookahead, lookahead_time * v)`; the default `0`
//! keeps the original fixed-lookahead behaviour.

use crate::obs::{Obs, SlotCtx};
use crate::slots::{Controller, LocalPlan};
use serde::{Deserialize, Serialize};
use unicorn_control::teaching::PurePursuit;
use unicorn_core::msgs::AckermannCmd;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PurePursuitParams {
    pub lookahead: f64,
    pub lookahead_time: f64,
    pub wheelbase: f64,
    pub max_steer: f64,
}

impl Default for PurePursuitParams {
    /// `stack_master/config/ppc.yaml`, as in the teaching controller.
    fn default() -> Self {
        let pp = PurePursuit::default();
        Self {
            lookahead: pp.lookahead,
            lookahead_time: 0.0,
            wheelbase: pp.wheelbase,
            max_steer: pp.max_steer,
        }
    }
}

pub struct PurePursuitCtl {
    pub params: PurePursuitParams,
}

impl PurePursuitCtl {
    pub fn new(params: PurePursuitParams) -> Self {
        Self { params }
    }
}

impl Controller for PurePursuitCtl {
    fn name(&self) -> &'static str {
        "pure_pursuit"
    }

    fn reset(&mut self, _ctx: &SlotCtx) {}

    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd {
        let p = self.params;
        let v = obs.odom.vx.hypot(obs.odom.vy);
        let pp = PurePursuit {
            lookahead: p.lookahead.max(p.lookahead_time * v),
            wheelbase: p.wheelbase,
            max_steer: p.max_steer,
        };
        let o = obs.odom;
        match pp.compute([o.x, o.y, o.yaw], &plan.wpnts) {
            Some((steer, speed, _)) => AckermannCmd {
                steering_angle: steer,
                speed,
                ..Default::default()
            },
            None => AckermannCmd::default(),
        }
    }
}
