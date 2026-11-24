//! [`UnicornPlanner`]: the UNICORN behaviour layer as a zoo `Planner`.
//!
//! Node for node this is `unicorn-stack`'s `race.rs` without the simulator side (bridge,
//! scan overlay, virtual opponent, static obstacle manager) and without the recorder:
//!
//! | race.rs node | here |
//! |---|---|
//! | global_republisher (2 s) | once at reset, then every 2 s |
//! | sector_tuner, ot_interpolator (0.5 s) | same |
//! | frenet_odom, odom/frenet fan-out | every `plan` call (the bench's control rate) |
//! | detect + tracking (25 ms) | the **detector slot** (`obs.obstacles`) |
//! | tracking_merger (40 ms) | same, real tracks only |
//! | opponent_trajectory + GP, opp_prediction (0.1 s), update_waypoints (1 s) | same |
//! | recovery (25 ms), start / static avoidance / lane change or SQP (50 ms) | same |
//! | state_machine (12.5 ms) | same |
//! | controller + simple_mux (20 ms) | [`crate::UnicornController`] at the bench control rate |
//!
//! Timers run on race.rs's 2.5 ms grid, catching up to `obs.stamp` on each call, in
//! race.rs's order. Odometry is delivered once per call (at the control rate), where
//! race.rs delivers it at the bridge's 80 Hz.
//!
//! Differences from race.rs, all deliberate:
//! - The first `/global_waypoints` arrive at t = 0, as if the stack had booted before the
//!   start; race.rs waits for its 2 s timer.
//! - The planners get the prior map. In race.rs the bridge draws the static obstacles into
//!   `/map`, so the planners there know where they are without perception.
//! - Obstacles come only from the detector slot; race.rs also merges the virtual obstacle
//!   topics in `overlay` mode (not merged there either, since `inject_mode` is `overlay`).

use crate::config::{StackFiles, UnicornParams};
use std::collections::BTreeMap;
use std::sync::Arc;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::{BehaviorStrategy, Obstacle, Odom};
use unicorn_core::Wpnt;
use unicorn_overtake::lane_change::{LaneChange, LaneChangeParams};
use unicorn_overtake::sqp::{SqpAvoidance, SqpParams};
use unicorn_planner::recovery::RecoveryParams;
use unicorn_planner::static_avoidance::StaticParams;
use unicorn_planner::update_waypoints::UpdateWaypointsParams;
use unicorn_planner::{
    PlannerError, RecoverySpliner, StartSplineV2, StaticAvoidance, UpdateWaypoints,
};
use unicorn_prediction::gaussian_process_opp_traj::{GpOppTrajNode, Params as GpParams};
use unicorn_prediction::opp_prediction::{
    OppTrajPredictor, Params as PredParams, StepOutput as PredOut,
};
use unicorn_prediction::opponent_trajectory::{OpponentTrajectoryNode, Params as OppTrajParams};
use unicorn_prediction::ObstacleArray;
use unicorn_stack::race::OtPlanner;
use unicorn_state_machine::{StateMachine, StepError, WpntArray};
use unicorn_tools::frenet_odom_republisher::{FrenetOdomRepublisher, OdomInput};
use unicorn_tools::overtaking_sector_tuner::OvertakingInterpolator;
use unicorn_tools::sector_tuner::{SectorFixes, SectorTuner};
use unicorn_virtual::tracking_merger::{TrackingMerger, TrackingMergerParams};
use unicorn_zoo::{Behaviour, LocalPlan, Obs, PlanMode, Planner, SlotCtx, TrailTarget};

const TICK_US: u64 = 2500;

fn every(now: u64, period_us: u64) -> bool {
    now > 0 && now.is_multiple_of(period_us)
}

/// Everything that exists once the stack's files are loaded.
struct Nodes {
    global_msg: Vec<Wpnt>,
    sp_msg: Vec<Wpnt>,
    center_msg: Vec<Wpnt>,
    track_len: f64,
    merger: TrackingMerger,
    tuner: SectorTuner,
    ot_interp: OvertakingInterpolator,
    frenet_odom: FrenetOdomRepublisher,
    sm: StateMachine,
    recovery: RecoverySpliner,
    start: StartSplineV2,
    static_av: StaticAvoidance,
    lane: Option<LaneChange>,
    sqp: Option<SqpAvoidance>,
    updater: UpdateWaypoints,
    opp_traj: Option<OpponentTrajectoryNode>,
    gp: Option<GpOppTrajNode>,
    predictor: OppTrajPredictor,
    overtake_map: Option<unicorn_overtake::grid_filter::OccupancyGrid>,
    pred_out: PredOut,
    behavior: BehaviorStrategy,
    ego_sd: Option<(f64, f64)>,
    frenet: Option<[f64; 4]>,
    opp_next_us: u64,
    seq: u64,
    boost: bool,
    /// Time of the tick being run, for callbacks that take `now`.
    pred_out_now: f64,
    /// Telemetry copies of the latest avoidance / recovery paths and the prediction.
    tele_avoid: Vec<[f64; 2]>,
    tele_recovery: Vec<[f64; 2]>,
    tele_pred: Vec<[f64; 2]>,
}

pub struct UnicornPlanner {
    pub params: UnicornParams,
    nodes: Option<Box<Nodes>>,
    now_us: u64,
    error: Option<String>,
    /// Errors by node, counted (planners that are not ready are not errors).
    pub errors: BTreeMap<String, u64>,
}

impl UnicornPlanner {
    pub fn new(params: UnicornParams) -> Self {
        Self {
            params,
            nodes: None,
            now_us: 0,
            error: None,
            errors: BTreeMap::new(),
        }
    }

    /// The state machine's current state, if running.
    pub fn state(&self) -> Option<&str> {
        self.nodes.as_ref().map(|n| n.behavior.state.as_str())
    }

    fn err(errors: &mut BTreeMap<String, u64>, node: &str) {
        *errors.entry(node.to_string()).or_default() += 1;
    }

    fn build(&self, ctx: &SlotCtx) -> Result<Nodes, String> {
        let p = &self.params;
        let dir = ctx
            .track_dir
            .ok_or("the unicorn driver needs a stack map (stack_master/maps/<name>)")?;
        let files = StackFiles::load(p, dir)?;
        let fix = |n: &str| p.fixes.iter().any(|f| f == n);
        let g = files.global.iqp.clone();
        let track_len = g[g.len() - 1].s_m;

        let mut n = Nodes {
            global_msg: g,
            sp_msg: files.global.shortest_path.clone(),
            center_msg: files.global.centerline.clone(),
            track_len,
            merger: TrackingMerger::new(TrackingMergerParams::default()),
            tuner: SectorTuner::with_fixes(
                files.sector_params,
                SectorFixes {
                    fix_sector_compounding: fix("fix_sector_compounding"),
                },
            ),
            ot_interp: OvertakingInterpolator::new(files.ot_params),
            frenet_odom: FrenetOdomRepublisher::new(),
            sm: files.sm,
            recovery: RecoverySpliner::new(&RecoveryParams {
                fix_recovery_smooth: fix("fix_recovery_smooth"),
                ..RecoveryParams::default()
            })
            .map_err(|e| format!("recovery: {e}"))?,
            start: StartSplineV2::new(1.0).map_err(|e| format!("start spline: {e}"))?,
            static_av: StaticAvoidance::new(&StaticParams::default())
                .map_err(|e| format!("static avoidance: {e}"))?,
            lane: None,
            sqp: None,
            updater: UpdateWaypoints::new(&UpdateWaypointsParams {
                fix_waypoint_sync: fix("fix_waypoint_sync"),
                ..UpdateWaypointsParams::default()
            }),
            opp_traj: None,
            gp: None,
            predictor: OppTrajPredictor::new(PredParams::default()),
            overtake_map: None,
            pred_out: PredOut::default(),
            behavior: BehaviorStrategy::default(),
            ego_sd: None,
            frenet: None,
            opp_next_us: 40_000,
            seq: 0,
            boost: false,
            pred_out_now: 0.0,
            tele_avoid: Vec::new(),
            tele_recovery: Vec::new(),
            tele_pred: Vec::new(),
        };
        // The bridge's /map: 0 free, 100 occupied, row 0 at the bottom; from the prior map.
        if let Some(m) = ctx.prior_map {
            let data: Vec<i8> = m.free.iter().map(|&f| if f { 0 } else { 100 }).collect();
            let planner = unicorn_planner::OccupancyGrid {
                width: m.width,
                height: m.height,
                resolution: m.resolution,
                origin_x: m.origin_x,
                origin_y: m.origin_y,
                data: data.clone(),
            };
            n.recovery
                .on_map(&planner)
                .map_err(|e| format!("recovery map: {e}"))?;
            n.start
                .on_map(&planner)
                .map_err(|e| format!("start map: {e}"))?;
            n.static_av
                .on_map(&planner)
                .map_err(|e| format!("static map: {e}"))?;
            n.overtake_map = Some(unicorn_overtake::grid_filter::OccupancyGrid {
                resolution: m.resolution,
                origin_x: m.origin_x,
                origin_y: m.origin_y,
                width: m.width,
                height: m.height,
                data,
            });
        }
        Ok(n)
    }
}

impl Nodes {
    fn global_republisher(&mut self, p: &UnicornParams, errors: &mut BTreeMap<String, u64>) {
        let g = std::mem::take(&mut self.global_msg);
        self.tuner.on_global_waypoints(g.clone());
        self.tuner.on_shortest_path(self.sp_msg.clone());
        self.ot_interp.on_global_waypoints(g.clone());
        if self
            .ot_interp
            .on_shortest_path(self.sp_msg.clone())
            .is_err()
        {
            UnicornPlanner::err(errors, "ot_interpolator");
        }
        if self.frenet_odom.on_global_waypoints(&g).is_err() {
            UnicornPlanner::err(errors, "frenet_odom");
        }
        self.merger.gb_cb(&g);
        if self.recovery.on_global_waypoints(&g).is_err() {
            UnicornPlanner::err(errors, "recovery");
        }
        if self.start.on_global_waypoints(&g).is_err() {
            UnicornPlanner::err(errors, "start_spline");
        }
        if self.static_av.on_global_waypoints(&g).is_err() {
            UnicornPlanner::err(errors, "static_avoidance");
        }
        self.updater.on_global_waypoints(&g);
        self.sm.glb_wpnts_og_cb(&g);
        self.predictor.on_center_wpnts(&self.center_msg);
        self.first_global_waypoints(&g, p, errors);
        if let Some(lane) = &mut self.lane {
            if lane.center_wpnts_cb(&self.center_msg).is_err() {
                UnicornPlanner::err(errors, "lane_change");
            }
        }
        self.global_msg = g;
    }

    fn first_global_waypoints(
        &mut self,
        g: &[Wpnt],
        p: &UnicornParams,
        errors: &mut BTreeMap<String, u64>,
    ) {
        let fix = |n: &str| p.fixes.iter().any(|f| f == n);
        if self.opp_traj.is_none() {
            match OpponentTrajectoryNode::new(
                g,
                OppTrajParams {
                    fix_lap_count_gap: fix("fix_lap_count_gap"),
                    ..OppTrajParams::default()
                },
            ) {
                Ok(n) => self.opp_traj = Some(n),
                Err(_) => UnicornPlanner::err(errors, "opponent_trajectory"),
            }
        }
        if self.gp.is_none() {
            match GpOppTrajNode::with_params(
                g,
                GpParams {
                    fix_gp_sanity: fix("fix_gp_sanity"),
                    fix_gp_var_align: fix("fix_gp_var_align"),
                    fix_gp_prune: fix("fix_gp_prune"),
                },
            ) {
                Ok(n) => self.gp = Some(n),
                Err(_) => UnicornPlanner::err(errors, "gp"),
            }
        }
        match p.ot_planner {
            OtPlanner::LaneChange if self.lane.is_none() => {
                match LaneChange::new(
                    LaneChangeParams {
                        fix_lane_prediction_mutation: fix("fix_lane_prediction_mutation"),
                        fix_lane_gap_average: fix("fix_lane_gap_average"),
                        ..LaneChangeParams::default()
                    },
                    g,
                ) {
                    Ok(mut l) => {
                        if let Some(m) = &self.overtake_map {
                            if l.map_cb(m).is_err() {
                                UnicornPlanner::err(errors, "lane_change");
                            }
                        }
                        self.lane = Some(l);
                    }
                    Err(_) => UnicornPlanner::err(errors, "lane_change"),
                }
            }
            OtPlanner::Sqp if self.sqp.is_none() => {
                match SqpAvoidance::new(
                    SqpParams {
                        fix_sqp_wrap: fix("fix_sqp_wrap"),
                        fix_sqp_obs_alias: fix("fix_sqp_obs_alias"),
                        fix_sqp_desired_dd: fix("fix_sqp_desired_dd"),
                        fix_sqp_consecutive_constraint: fix("fix_sqp_consecutive_constraint"),
                        ..SqpParams::default()
                    },
                    g,
                ) {
                    Ok(q) => self.sqp = Some(q),
                    Err(_) => UnicornPlanner::err(errors, "sqp"),
                }
            }
            _ => {}
        }
    }

    fn sector_tuner_step(&mut self, now: f64, errors: &mut BTreeMap<String, u64>) {
        let out = match self.tuner.step() {
            Ok(Some(w)) => w.to_vec(),
            Ok(None) => return,
            Err(_) => {
                UnicornPlanner::err(errors, "sector_tuner");
                return;
            }
        };
        self.publish_scaled(out, now, errors);
    }

    fn publish_scaled(&mut self, w: Vec<Wpnt>, now: f64, errors: &mut BTreeMap<String, u64>) {
        if self.ot_interp.on_scaled(w.clone()).is_err() {
            UnicornPlanner::err(errors, "ot_interpolator");
        }
        self.recovery.on_global_waypoints_scaled(w.clone());
        self.start.on_global_waypoints_scaled(w.clone());
        self.static_av.on_global_waypoints_scaled(w.clone());
        self.updater.on_global_waypoints_scaled(w.clone());
        if let Some(l) = &mut self.lane {
            if l.scaled_wpnts_cb(&w).is_err() {
                UnicornPlanner::err(errors, "lane_change");
            }
        }
        if let Some(q) = &mut self.sqp {
            if q.scaled_wpnts_cb(&w).is_err() {
                UnicornPlanner::err(errors, "sqp");
            }
        }
        let msg = WpntArray {
            stamp: now,
            wpnts: Arc::new(w),
        };
        if self.sm.glb_wpnts_cb(msg).is_err() {
            UnicornPlanner::err(errors, "state_machine");
        }
    }

    fn ot_interpolator_step(&mut self, errors: &mut BTreeMap<String, u64>) {
        match self.ot_interp.step() {
            Ok(Some(w)) => {
                let w = w.to_vec();
                self.sm.overtake_cb(w);
            }
            Ok(None) => {}
            Err(_) => UnicornPlanner::err(errors, "ot_interpolator"),
        }
    }

    fn publish_odom(&mut self, o: &Odom) {
        let (x, y, yaw, vx, vy) = (o.x, o.y, o.yaw, o.vx, o.vy);
        let (hs, hc) = (0.5 * yaw).sin_cos();
        let fr = self.frenet_odom.on_odom(&OdomInput {
            x,
            y,
            qx: 0.0,
            qy: 0.0,
            qz: hs,
            qw: hc,
            vx,
            vy,
        });
        // `/imu/data` is never published in sim, so the stack's yaw rate stays 0.
        let odom = Odom {
            yaw_rate: 0.0,
            ..*o
        };
        self.sm.odom_cb(&odom);
        self.recovery.on_odom(x, y, yaw);
        self.start.on_odom(x, y, yaw);
        self.static_av.on_odom(x, y, yaw);
        if let Some(l) = &mut self.lane {
            l.state_cartesian_cb();
        }
        if let Some(q) = &mut self.sqp {
            q.state_cartesian_cb(&odom);
        }
        if let Some(f) = fr {
            self.ego_sd = Some((f.s, f.d));
            self.frenet = Some([f.s, f.d, f.s_dot, f.d_dot]);
            let frenet = Odom {
                stamp: o.stamp,
                x: f.s,
                y: f.d,
                yaw,
                vx: f.s_dot,
                vy: f.d_dot,
                yaw_rate: 0.0,
            };
            self.sm.frenet_pose_cb(&frenet);
            self.recovery.on_odom_frenet(f.s, f.d);
            self.start.on_odom_frenet(f.s);
            self.static_av.on_odom_frenet(f.s);
            self.updater.on_odom_frenet(f.s, f.s_dot, o.stamp);
            self.predictor.on_odom_frenet(f.s);
            if let Some(n) = &mut self.opp_traj {
                n.on_odom_frenet(f.s, f.d, f.s_dot, f.d_dot);
            }
            if let Some(l) = &mut self.lane {
                l.state_frenet_cb(f.s, f.d);
            }
            if let Some(q) = &mut self.sqp {
                q.state_frenet_cb(&frenet);
            }
        }
    }

    fn publish_tracking(&mut self, obstacles: Vec<Obstacle>, now: f64) {
        if let Some(l) = &mut self.lane {
            l.obs_perception_cb(&obstacles);
        }
        if let Some(q) = &mut self.sqp {
            q.obs_perception_cb(&obstacles);
        }
        let arr = ObstacleArray {
            stamp: now,
            obstacles,
        };
        self.predictor.on_obstacles(&arr);
        self.sm.obstacle_perception_cb(arr.obstacles.clone());
        if let Some(n) = &mut self.opp_traj {
            n.on_obstacles(arr);
        }
    }

    fn opponent_trajectory_step(&mut self, now_us: u64, errors: &mut BTreeMap<String, u64>) {
        let now = now_us as f64 * 1e-6;
        let Some(node) = &mut self.opp_traj else {
            self.opp_next_us = now_us + 40_000;
            return;
        };
        let msgs = node.step(now);
        self.opp_next_us = now_us + (node.period() * 1e6).round() as u64;
        for m in msgs {
            let Some(gp) = &mut self.gp else { continue };
            match gp.on_proj_opp_traj(&m) {
                Ok(list) => {
                    for traj in list {
                        if let Some(n) = &mut self.opp_traj {
                            n.on_opponent_trajectory(&traj);
                        }
                        self.predictor.on_opponent_trajectory(&traj);
                        if let Some(q) = &mut self.sqp {
                            q.opponent_trajectory_cb(&traj);
                        }
                    }
                }
                Err(_) => UnicornPlanner::err(errors, "gp"),
            }
        }
    }

    fn predictor_step(&mut self) {
        let mut out = std::mem::take(&mut self.pred_out);
        self.predictor.step(&mut out);
        if let Some(f) = out.force_trailing {
            self.sm.force_trailing_cb(f);
            if let Some(l) = &mut self.lane {
                l.force_trailing_cb(f);
            }
        }
        if out.obstacles_published {
            if let Some(l) = &mut self.lane {
                l.obs_prediction_cb(&out.obstacles);
            }
            if let Some(q) = &mut self.sqp {
                q.obs_prediction_cb(&out.obstacles);
            }
        }
        if let Some(l) = &mut self.lane {
            l.obstacle_prediction_cb(&out.prediction, self.pred_out_now);
        }
        self.tele_pred.clear();
        self.tele_pred.extend(
            out.prediction
                .predictions
                .iter()
                .map(|p| [p.pred_x, p.pred_y]),
        );
        self.sm.obstacle_prediction_cb(out.prediction.clone());
        if out.delete_all {
            if let Some(l) = &mut self.lane {
                l.obs_prediction_cb(&[]);
            }
            if let Some(q) = &mut self.sqp {
                q.obs_prediction_cb(&[]);
            }
        }
        self.pred_out = out;
    }

    fn updater_step(&mut self, errors: &mut BTreeMap<String, u64>) {
        match self.updater.step().map(<[Wpnt]>::to_vec) {
            Ok(w) => {
                self.predictor.on_wpnts_updated(&w);
                if let Some(l) = &mut self.sqp {
                    if l.updated_wpnts_cb(&w).is_err() {
                        UnicornPlanner::err(errors, "sqp");
                    }
                }
            }
            Err(e) => planner_err(errors, "update_waypoints", &e),
        }
    }

    fn recovery_step(&mut self, now: f64, errors: &mut BTreeMap<String, u64>) {
        match self.recovery.step(now) {
            Ok(out) => {
                self.tele_recovery.clear();
                self.tele_recovery
                    .extend(out.recovery.iter().map(|w| [w.x_m, w.y_m]));
                self.sm.recovery_wpnts_cb(
                    WpntArray {
                        stamp: out.stamp,
                        wpnts: Arc::new(out.recovery),
                    },
                    now,
                );
                self.sm.ot_blended_recovery_cb(
                    WpntArray {
                        stamp: out.stamp,
                        wpnts: Arc::new(out.blended),
                    },
                    now,
                );
            }
            Err(e) => planner_err(errors, "recovery", &e),
        }
    }

    fn start_step(&mut self, now: f64, errors: &mut BTreeMap<String, u64>) {
        match self.start.step(now) {
            Ok(msg) => self.sm.start_wpnts_cb(msg),
            Err(e) => planner_err(errors, "start_spline", &e),
        }
    }

    fn static_avoidance_step(&mut self, now: f64, errors: &mut BTreeMap<String, u64>) {
        match self.static_av.step(now) {
            Ok(msg) => self.sm.static_avoidance_cb(msg),
            Err(e) => planner_err(errors, "static_avoidance", &e),
        }
    }

    fn deliver_evasion(&mut self, msg: unicorn_core::msgs::OtWpntArray, now: f64) {
        self.tele_avoid.clear();
        self.tele_avoid
            .extend(msg.wpnts.iter().map(|w| [w.x_m, w.y_m]));
        self.recovery.on_ot_wpnts(&msg, now);
        self.sm.avoidance_cb(msg);
    }

    fn overtake_planner_step(&mut self, now: f64, errors: &mut BTreeMap<String, u64>) {
        if let Some(lane) = &mut self.lane {
            match lane.step(now) {
                Ok(out) => {
                    if let Some(m) = out.merger {
                        self.sm.merger_cb(vec![m[0] as f32, m[1] as f32]);
                    }
                    if let Some(ev) = out.evasion {
                        self.deliver_evasion(ev, now);
                    }
                }
                Err(unicorn_overtake::lane_change::LaneChangeError::NotReady) => {}
                Err(_) => UnicornPlanner::err(errors, "lane_change"),
            }
        }
        if let Some(q) = &mut self.sqp {
            match q.step(now) {
                Ok(out) => {
                    if let Some(m) = out.merger {
                        self.sm.merger_cb(vec![m[0] as f32, m[1] as f32]);
                    }
                    if let Some(ev) = out.evasion {
                        self.deliver_evasion(ev, now);
                    }
                }
                Err(unicorn_overtake::sqp::SqpError::NotReady) => {}
                Err(_) => UnicornPlanner::err(errors, "sqp"),
            }
        }
    }

    fn state_machine_step(&mut self, now: f64, errors: &mut BTreeMap<String, u64>) {
        let out = match self.sm.step(now) {
            Ok(o) => o,
            Err(StepError::NotReady(_)) => return,
            Err(StepError::NonFinitePose(_)) => {
                UnicornPlanner::err(errors, "state_machine_non_finite_pose");
                return;
            }
        };
        self.behavior.state.clear();
        self.behavior.state.push_str(out.state.as_str());
        self.behavior.local_wpnts.clone_from(&out.local_wpnts);
        self.behavior
            .overtaking_targets
            .clone_from(&out.overtaking_targets);
        self.behavior
            .trailing_targets
            .clone_from(&out.trailing_targets);
        self.behavior.need_vel_planner = out.need_vel_planner;
        let save_traj = out.publish_save_start_traj;
        let ot_checks: Vec<bool> = out.ot_section_checks.clone();
        if save_traj {
            self.sm.save_start_traj_cb(now);
            self.start.on_save_start_traj();
            self.boost = true;
        }
        for c in ot_checks {
            if let Some(q) = &mut self.sqp {
                q.ot_sections_check_cb(c);
            }
        }
        let state = self.behavior.state.clone();
        self.static_av.on_behavior(&self.behavior);
        self.updater.on_state_machine(&state, now);
        if let Some(n) = &mut self.opp_traj {
            n.on_state_machine(&state);
        }
        if let Some(l) = &mut self.lane {
            l.behavior_cb();
        }
        if let Some(q) = &mut self.sqp {
            q.behavior_cb();
        }
        self.seq += 1;
    }
}

fn planner_err(errors: &mut BTreeMap<String, u64>, node: &str, e: &PlannerError) {
    if !matches!(e, PlannerError::NotReady(_)) {
        UnicornPlanner::err(errors, node);
    }
}

impl Planner for UnicornPlanner {
    fn name(&self) -> &'static str {
        "unicorn"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.now_us = 0;
        self.errors.clear();
        match self.build(ctx) {
            Ok(mut n) => {
                self.error = None;
                n.global_republisher(&self.params, &mut self.errors);
                self.nodes = Some(Box::new(n));
            }
            Err(e) => {
                self.error = Some(e);
                self.nodes = None;
            }
        }
    }

    fn error(&self) -> Option<String> {
        self.error.clone()
    }

    fn plan(&mut self, obs: &Obs, out: &mut LocalPlan) {
        let Some(n) = self.nodes.as_mut() else {
            out.wpnts.clear();
            out.behaviour = None;
            return;
        };
        let errors = &mut self.errors;
        let p = &self.params;
        n.publish_odom(obs.odom);
        n.merger.real_cb(obs.obstacles, obs.stamp);

        let target = ((obs.stamp * 1e6) / TICK_US as f64).floor() as u64 * TICK_US;
        while self.now_us < target {
            self.now_us += TICK_US;
            let t = self.now_us;
            let now = t as f64 * 1e-6;
            n.pred_out_now = now;
            if every(t, 2_000_000) {
                n.global_republisher(p, errors);
            }
            if every(t, 500_000) {
                n.sector_tuner_step(now, errors);
                n.ot_interpolator_step(errors);
            }
            if every(t, 40_000) {
                let obstacles = n.merger.tick(now);
                n.publish_tracking(obstacles, now);
            }
            if t >= n.opp_next_us {
                n.opponent_trajectory_step(t, errors);
            }
            if every(t, 100_000) {
                n.predictor_step();
            }
            if every(t, 1_000_000) {
                n.updater_step(errors);
            }
            if every(t, 25_000) {
                n.recovery_step(now, errors);
            }
            if every(t, 50_000) {
                n.start_step(now, errors);
                n.static_avoidance_step(now, errors);
                n.overtake_planner_step(now, errors);
            }
            if every(t, 12_500) {
                n.state_machine_step(now, errors);
            }
        }

        out.wpnts.clone_from(&n.behavior.local_wpnts);
        let trailing = n.behavior.trailing_targets.first().map(|o| TrailTarget {
            s: o.s_center,
            d: o.d_center,
            vs: o.vs,
            is_static: o.is_static,
            is_visible: o.is_visible,
        });
        out.mode = match (n.behavior.state.as_str(), trailing) {
            ("TRAILING", Some(t)) => PlanMode::Trail {
                gap_target: py_mod(t.s - n.ego_sd.map_or(0.0, |e| e.0), n.track_len),
            },
            ("OVERTAKE", _) => PlanMode::Overtake,
            _ => PlanMode::Race,
        };
        out.behaviour = Some(Behaviour {
            state: n.behavior.state.clone(),
            trailing,
            seq: n.seq,
            request_boost: std::mem::take(&mut n.boost),
            frenet: n.frenet,
            avoid: n.tele_avoid.clone(),
            recovery: n.tele_recovery.clone(),
            pred: n.tele_pred.clone(),
        });
    }
}
