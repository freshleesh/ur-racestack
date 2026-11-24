//! [`UnicornController`]: `controller_manager` + `simple_mux` as race.rs runs them.
//!
//! - MAP (`L1Controller`) in every state but FTGONLY, with the state, trailing target and
//!   Frenet odometry from the planner's [`unicorn_zoo::Behaviour`]; FTG on the scan in
//!   FTGONLY.
//! - Yaw rate 0 (`/imu/data` is not published in sim), zero acceleration history.
//! - The safety stop: after 12 controller ticks (50 Hz / 40 Hz × 10) without a new state
//!   machine output, command zero.
//! - Commands are rounded to `f32`, as `AckermannDriveStamped` carries them.
//! - `fix_l1_*` flags from the driver's fix set.

use crate::config::UnicornParams;
use unicorn_control::l1::{
    ControlInput, L1Controller, L1Params, LocalWaypoint, Opponent, State as CtlState,
};
use unicorn_control::{Ftg, FtgParams};
use unicorn_core::msgs::AckermannCmd;
use unicorn_zoo::{Controller, Diagnostics, LocalPlan, Obs, SlotCtx};

/// race.rs's `ftg_params`: `ftg_*` keys of `controller.yaml` over the defaults.
pub fn ftg_params(yaml: &str) -> FtgParams {
    let doc: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap_or(serde_yaml::Value::Null);
    let sec = doc
        .get("controller_manager")
        .and_then(|c| c.get("ros__parameters"))
        .cloned()
        .unwrap_or(serde_yaml::Value::Null);
    let d = FtgParams::default();
    let f = |key: &str, def: f64| {
        sec.get(key)
            .and_then(serde_yaml::Value::as_f64)
            .unwrap_or(def)
    };
    FtgParams {
        max_lidar_dist: f("ftg_max_lidar_dist", d.max_lidar_dist),
        max_speed: f("ftg_max_speed", d.max_speed),
        track_width: f("ftg_track_width", d.track_width),
        front_fov_deg: f("ftg_front_fov_deg", d.front_fov_deg),
        smooth_deg: f("ftg_smooth_deg", d.smooth_deg),
        disp_thresh: f("ftg_disp_thresh", d.disp_thresh),
        bubble_m: f("ftg_bubble_m", d.bubble_m),
        steer_ema: f("ftg_steer_ema", d.steer_ema),
        max_steer: f("ftg_max_steer", d.max_steer),
        speed_scale: d.speed_scale,
    }
}

pub struct UnicornController {
    pub params: UnicornParams,
    l1: Option<L1Controller>,
    ftg: Option<Ftg>,
    track_len: f64,
    safety_counter: u32,
    last_seq: u64,
    error: Option<String>,
    pub errors: u64,
}

impl UnicornController {
    pub fn new(params: UnicornParams) -> Self {
        Self {
            params,
            l1: None,
            ftg: None,
            track_len: 0.0,
            safety_counter: 0,
            last_seq: 0,
            error: None,
            errors: 0,
        }
    }

    fn setup(&mut self, ctx: &SlotCtx) -> Result<(), String> {
        let path = self
            .params
            .stack_root
            .join("stack_master/config/controller.yaml");
        let text = std::fs::read_to_string(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let mut l1 = L1Params::from_ros_yaml(&text).map_err(|e| format!("controller.yaml: {e}"))?;
        l1.fix_l1_brake_rate = self.params.fix("fix_l1_brake_rate");
        l1.fix_l1_lateral_limit = self.params.fix("fix_l1_lateral_limit");
        l1.fix_l1_min_lookahead = self.params.fix("fix_l1_min_lookahead");
        let line = &ctx.refline.wpnts;
        let xs: Vec<f64> = line.iter().map(|w| w.x_m).collect();
        let ys: Vec<f64> = line.iter().map(|w| w.y_m).collect();
        let conv = unicorn_core::FrenetConverter::new(&xs, &ys, None).map_err(|e| e.to_string())?;
        self.track_len = line[line.len() - 1].s_m;
        self.l1 = Some(L1Controller::new(l1, conv));
        self.ftg = Some(Ftg::new(ftg_params(&text)));
        Ok(())
    }
}

impl Controller for UnicornController {
    fn name(&self) -> &'static str {
        "map_stack"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.safety_counter = 0;
        self.last_seq = 0;
        self.errors = 0;
        self.error = self.setup(ctx).err();
    }

    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd {
        let (Some(l1), Some(ftg)) = (self.l1.as_mut(), self.ftg.as_mut()) else {
            return AckermannCmd::default();
        };
        let Some(b) = &plan.behaviour else {
            return AckermannCmd::default();
        };
        // No state machine output yet: race.rs's controller returns before publishing.
        if b.seq == 0 || plan.wpnts.is_empty() {
            return AckermannCmd::default();
        }
        if b.seq != self.last_seq {
            self.last_seq = b.seq;
            self.safety_counter = 0;
        }
        if b.request_boost {
            l1.request_boost();
        }
        let (speed, steer) = if b.state != "FTGONLY" {
            let Some(frenet) = b.frenet else {
                return AckermannCmd::default();
            };
            let wps: Vec<LocalWaypoint> = plan.wpnts.iter().map(LocalWaypoint::from).collect();
            let o = obs.odom;
            let input = ControlInput {
                state: CtlState::from_name(&b.state),
                pose: [o.x, o.y, o.yaw],
                waypoints: &wps,
                speed_now: o.vx,
                yaw_rate: 0.0,
                opponent: b.trailing.map(|t| Opponent {
                    s: t.s,
                    d: t.d,
                    vs: t.vs,
                    is_static: t.is_static,
                    is_visible: t.is_visible,
                }),
                frenet,
                acc_now: [0.0; 10],
                track_length: self.track_len,
            };
            let out = match l1.step(&input) {
                Ok(o) => o,
                Err(_) => {
                    self.errors += 1;
                    return AckermannCmd::default();
                }
            };
            self.safety_counter += 1;
            let stop_after = (50.0_f64 / 40.0 * 10.0) as u32;
            if self.safety_counter >= stop_after {
                (0.0, 0.0)
            } else {
                (out.speed, out.steering_angle)
            }
        } else {
            let s = obs.scan;
            ftg.process(&s.ranges, s.angle_min, s.angle_increment)
        };
        AckermannCmd {
            steering_angle: f64::from(steer as f32),
            speed: f64::from(speed as f32),
            ..Default::default()
        }
    }

    fn diagnostics(&self) -> Diagnostics {
        Diagnostics {
            failures: self.errors as u32,
            error: self.error.clone(),
            ..Default::default()
        }
    }
}
