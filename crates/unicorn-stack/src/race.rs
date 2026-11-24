//! ROS-free full-stack race: `stack_master/launch/race.launch.xml` + `base_system.launch.xml` with
//! `sim:=true`, in one thread, one process, one seed.
//!
//! **Scheduling.** A fixed 2.5 ms tick, the GCD of all node periods. Every node is a timer on that
//! grid, first firing one period after t = 0 as a ROS timer does. Nodes due at the same tick run in
//! the order of [`Stack::run_tick`], upstream first.
//!
//! **Message delay: zero.** A publisher calls its subscribers' callbacks directly, so a message is
//! visible to every node that runs later in the same tick. Computation takes no simulated time.
//! The report lists what this hides.

pub mod metrics;
pub mod scenario;
pub mod vel;

use metrics::{ComponentStats, GapInput, ParamOverride, RaceResult, Recorder, Timing, TraceRow};
pub use metrics::{Dist, Outcome};
use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};
pub use scenario::{FrenetPose, OpponentCfg, OtPlanner, OtSectorOverride, RaceConfig, SCENARIOS};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Instant;
use unicorn_control::l1::{
    ControlInput, L1Controller, L1Params, LocalWaypoint, Opponent, State as CtlState,
};
use unicorn_control::{Ftg, FtgParams};
use unicorn_core::math::{py_mod, wrap_angle};
use unicorn_core::msgs::{BehaviorStrategy, LaserScan, Obstacle, Odom};
use unicorn_core::{FrenetConverter, GlobalWaypoints, Wpnt};
use unicorn_overtake::lane_change::{LaneChange, LaneChangeParams};
use unicorn_overtake::sqp::{SqpAvoidance, SqpParams};
use unicorn_perception::detect::Transform;
use unicorn_perception::{Detect, DetectParams, GridFilter, StaticDynamic, TrackerParams};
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
use unicorn_state_machine::{
    CacheId, ParamValue, PlannerSet, Sectors, StateMachine, StateMachineParams, StepError,
    VehicleParams, WpntArray,
};
use unicorn_tools::frenet_odom_republisher::{FrenetOdomRepublisher, OdomInput};
use unicorn_tools::overtaking_sector_tuner::{OtParams, OvertakingInterpolator};
use unicorn_tools::sector_tuner::{SectorFixes, SectorParams, SectorTuner};
use unicorn_tools::stack_master::simple_mux::{
    DriveStamped, JoyInput, MuxFlavor, SimpleMux, SimpleMuxParams,
};
use unicorn_virtual::bridge::{BridgeEvent, BridgeParams, GridOut, GymBridge};
use unicorn_virtual::opponent_controller::{OpponentController, OpponentControllerParams};
use unicorn_virtual::opponent_vehicle::{OpponentVehicle, OpponentVehicleParams};
use unicorn_virtual::scan_overlay::{ScanOverlay, ScanOverlayParams, ScanView};
use unicorn_virtual::static_obstacle_manager::StaticObstacleManager;
use unicorn_virtual::tracking_merger::{TrackingMerger, TrackingMergerParams};

/// The scheduler's tick, in microseconds.
pub const TICK_US: u64 = 2500;
/// What [`RaceConfig::noise`] sets on the bridge's scans, the bridge's default.
const SCAN_NOISE_STD: f64 = 0.01;
/// `ego_racecar.xacro` `laser_distance_from_base_link`: the TF the overlay and detect read. The
/// bridge's own scan is cast from 0.27 (`sim.yaml`). The 5 mm mismatch is in the original.
const LASER_TF_X: f64 = 0.275;
const SCAN_FOV: f64 = 4.7;
const SCAN_BEAMS: usize = 2160;

#[derive(Debug, thiserror::Error)]
pub enum RaceError {
    #[error("{0}: {1}")]
    Setup(&'static str, String),
    #[error("cannot read {0}: {1}")]
    Io(PathBuf, std::io::Error),
    #[error("yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
}

fn setup<E: std::fmt::Display>(what: &'static str) -> impl Fn(E) -> RaceError {
    move |e| RaceError::Setup(what, e.to_string())
}

fn read(path: &Path) -> Result<String, RaceError> {
    std::fs::read_to_string(path).map_err(|e| RaceError::Io(path.to_owned(), e))
}

/// Applies an [`OtSectorOverride`] list to the text of `ot_sectors.yaml`.
fn override_ot_yaml(text: &str, list: &[OtSectorOverride]) -> Result<String, RaceError> {
    let mut doc: serde_yaml::Value = serde_yaml::from_str(text)?;
    let params = doc
        .get_mut("ot_sector_tuner")
        .and_then(|n| n.get_mut("ros__parameters"))
        .ok_or(RaceError::Setup(
            "ot_sectors.yaml",
            "no ot_sector_tuner".into(),
        ))?;
    for o in list {
        let key = format!("Overtaking_sector{}", o.index);
        let sec = params
            .get_mut(key.as_str())
            .ok_or(RaceError::Setup("ot_sectors.yaml", format!("no {key}")))?;
        sec["ot_flag"] = serde_yaml::Value::Bool(o.ot_flag);
        if let Some(end) = o.end {
            sec["end"] = serde_yaml::Value::from(end);
        }
    }
    Ok(serde_yaml::to_string(&doc)?)
}

/// Applies [`RaceConfig::sector_scaling`] and [`RaceConfig::only_ftg_sectors`] to the text of `speed_scaling.yaml`.
fn override_speed_yaml(
    text: &str,
    scaling: Option<f64>,
    only_ftg: &[usize],
) -> Result<String, RaceError> {
    let mut doc: serde_yaml::Value = serde_yaml::from_str(text)?;
    let params = doc
        .get_mut("speed_sector_tuner")
        .and_then(|n| n.get_mut("ros__parameters"))
        .ok_or(RaceError::Setup(
            "speed_scaling.yaml",
            "no speed_sector_tuner".into(),
        ))?;
    let n = params
        .get("n_sectors")
        .and_then(serde_yaml::Value::as_i64)
        .unwrap_or(0);
    for i in 0..n {
        let key = format!("Sector{i}");
        if let Some(sec) = params.get_mut(key.as_str()) {
            if let Some(sc) = scaling {
                sec["scaling"] = serde_yaml::Value::from(sc);
            }
            if only_ftg.contains(&(i as usize)) {
                sec["only_FTG"] = serde_yaml::Value::Bool(true);
            }
        }
    }
    Ok(serde_yaml::to_string(&doc)?)
}

fn ftg_params(yaml: &str) -> Result<FtgParams, RaceError> {
    let doc: serde_yaml::Value = serde_yaml::from_str(yaml)?;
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
    Ok(FtgParams {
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
    })
}

fn pose_on_line(conv: &FrenetConverter, wp: &[Wpnt], p: FrenetPose) -> [f64; 3] {
    let (x, y) = conv.get_cartesian(p.s, p.d);
    let i = conv.closest_index(x, y).min(wp.len() - 1);
    [x, y, wrap_angle(wp[i].psi_rad + p.heading_err_rad)]
}

/// Named wall-clock accumulators.
#[derive(Default)]
struct Clock {
    ns: BTreeMap<&'static str, Vec<u64>>,
}

impl Clock {
    fn add(&mut self, name: &'static str, t0: Instant) {
        self.ns
            .entry(name)
            .or_default()
            .push(t0.elapsed().as_nanos() as u64);
    }
}

#[derive(Default)]
struct ControllerInputs {
    speed_now: f64,
    pose: Option<[f64; 3]>,
    frenet: Option<[f64; 4]>,
    waypoints: Option<Vec<LocalWaypoint>>,
    state: String,
    opponent: Option<Opponent>,
    safety_counter: u32,
    scan: Option<Vec<f64>>,
}

struct Stack {
    cfg: RaceConfig,
    rec: Recorder,
    clock: Clock,
    now_us: u64,
    trace: Vec<TraceRow>,

    // Fixed messages.
    global_msg: Vec<Wpnt>,
    sp_msg: Vec<Wpnt>,
    center_msg: Vec<Wpnt>,
    /// Peak speed of the file's raceline and where, for the compounding ratio.
    peak_idx: usize,
    peak_v: f64,
    gt_conv: FrenetConverter,
    track_len: f64,

    // Nodes, in launch file order.
    bridge: GymBridge,
    overlay: ScanOverlay,
    merger: TrackingMerger,
    opp_vehicle: OpponentVehicle,
    opp_ctrl: OpponentController,
    static_mgr: StaticObstacleManager,
    tuner: SectorTuner,
    ot_interp: OvertakingInterpolator,
    frenet_odom: FrenetOdomRepublisher,
    detect: Detect,
    tracker: StaticDynamic,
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
    ctl: Option<(L1Controller, f64)>,
    ftg: Ftg,
    mux: SimpleMux,

    // Latest messages and scratch.
    l1_params: L1Params,
    overtake_map: Option<unicorn_overtake::grid_filter::OccupancyGrid>,
    ctl_in: ControllerInputs,
    pred_out: PredOut,
    scan32: Vec<f32>,
    box_noise: Option<Normal<f64>>,
    box_rng: ChaCha8Rng,
    opp_next_us: u64,
    behavior: BehaviorStrategy,
    ego: [f64; 3],
    ego_v: f64,
    ego_sd: Option<(f64, f64)>,
    cmd: [f64; 2],
    l1_diag: (f64, f64),
    scan_range_max: f64,
    cmd_queue: std::collections::VecDeque<(u64, f64, f64)>,
    last_tracks: Vec<Obstacle>,
    opp_scale: Option<f64>,
    opp_released: bool,
    opp_prev_xy: Option<[f64; 2]>,
    static_xy: Vec<[f64; 2]>,
    last_site_line: u32,
    wall_hit_t: Option<f64>,
    start_click_pending: Option<f64>,
    start_saved: bool,
    n_tracked: usize,
    opp_truth: Option<([f64; 2], f64)>,
    vel_errors: vel::VelErrorCounts,
    terminated: Option<&'static str>,
}

/// A timer of this period fires now. Not at t = 0: a ROS timer's first call is one period in.
fn every(now: u64, period_us: u64) -> bool {
    now > 0 && now.is_multiple_of(period_us)
}

impl Stack {
    fn now(&self) -> f64 {
        self.now_us as f64 * 1e-6
    }

    fn fix(&self, name: &str) -> bool {
        self.cfg.fixes.contains(name)
    }

    /// One 2.5 ms tick. The order is the launch file's data flow, upstream first.
    fn run_tick(&mut self) {
        let n = self.now_us;
        self.scenario_actions();
        if every(n, 2_000_000) {
            self.global_republisher();
        }
        if every(n, 500_000) {
            self.sector_tuner_step();
            self.ot_interpolator_step();
        }
        if every(n, 100_000) {
            self.static_manager_step();
        }
        if every(n, 25_000) {
            self.opponent_controller_step();
            self.opponent_vehicle_step();
        }
        if every(n, 12_500) {
            self.bridge_step();
        }
        if every(n, 25_000) {
            self.detect_step();
            self.tracker_step();
        }
        if every(n, 40_000) {
            self.merger_step();
        }
        if n >= self.opp_next_us {
            self.opponent_trajectory_step();
        }
        if every(n, 100_000) {
            self.predictor_step();
        }
        if every(n, 1_000_000) {
            self.updater_step();
        }
        if every(n, 25_000) {
            self.recovery_step();
        }
        if every(n, 50_000) {
            self.start_step();
            self.static_avoidance_step();
            self.overtake_planner_step();
        }
        if every(n, 12_500) {
            self.state_machine_step();
        }
        if every(n, 20_000) {
            self.controller_step();
            self.mux_step();
        }
        if every(n, 25_000) {
            self.sample_ground_truth();
        }
    }

    fn override_note(&mut self, name: &str, value: String, shipped: &str, reason: &str) {
        self.rec.out.param_overrides.push(ParamOverride {
            name: name.into(),
            value,
            shipped: shipped.into(),
            reason: reason.into(),
        });
    }

    /// What an operator does from the RViz panel and the joystick.
    fn scenario_actions(&mut self) {
        let now = self.now();
        if self.now_us == 0 {
            // simple_mux publishes nothing until a joystick message selects a source.
            self.mux.on_joy(
                JoyInput {
                    axes: &[],
                    buttons: &[0, 0, 0, 0, 0, 1],
                },
                0,
            );
        }
        // The opponent starts driving when the ego first moves; before that the ego is not ready.
        if !self.opp_released && self.cfg.opponent.is_some() && self.ego_v > 0.1 {
            self.opp_released = true;
            self.opp_ctrl.mode_cb("path");
        }
        if let Some(ahead) = self.start_click_pending {
            if self.ego_sd.is_some() && !self.global_msg.is_empty() && now > 3.0 {
                let (s, _) = self.ego_sd.unwrap_or((0.0, 0.0));
                let target = py_mod(s + ahead, self.track_len);
                let (x, y) = self.gt_conv.get_cartesian(target, 0.0);
                let i = self
                    .gt_conv
                    .closest_index(x, y)
                    .min(self.global_msg.len() - 1);
                self.start.on_goal_pose(x, y, self.global_msg[i].psi_rad);
                self.start_click_pending = None;
            }
        }
        if !self.start_saved
            && self.cfg.start_click_ahead_m.is_some()
            && self.start_click_pending.is_none()
        {
            // The operator sets save_start_traj some time after clicking; 0.2 s spans two 20 Hz
            // planner ticks, so the candidate exists.
            if now > 3.3 {
                self.start_saved = true;
                if let Err(e) = self.sm.set_param("save_start_traj", ParamValue::Bool(true)) {
                    self.rec.error("scenario", format!("{e:?}"), e.to_string());
                }
            }
        }
    }

    // ------------------------------------------------------------------------- global_republisher

    fn global_republisher(&mut self) {
        let t0 = Instant::now();
        let g = std::mem::take(&mut self.global_msg);
        self.tuner.on_global_waypoints(g.clone());
        self.tuner.on_shortest_path(self.sp_msg.clone());
        self.ot_interp.on_global_waypoints(g.clone());
        if let Err(e) = self.ot_interp.on_shortest_path(self.sp_msg.clone()) {
            self.rec
                .error("ot_interpolator", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.frenet_odom.on_global_waypoints(&g) {
            self.rec
                .error("frenet_odom", format!("{e:?}"), e.to_string());
        }
        self.merger.gb_cb(&g);
        self.bridge.raceline_cb(&g);
        if let Some(scale) = self.opp_scale {
            let mut scaled = g.clone();
            for w in &mut scaled {
                w.vx_mps *= scale;
            }
            self.opp_ctrl.wp_cb(&scaled);
        }
        if let Err(e) = self.recovery.on_global_waypoints(&g) {
            self.rec.error("recovery", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.start.on_global_waypoints(&g) {
            self.rec
                .error("start_spline", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.static_av.on_global_waypoints(&g) {
            self.rec
                .error("static_avoidance", format!("{e:?}"), e.to_string());
        }
        self.updater.on_global_waypoints(&g);
        self.sm.glb_wpnts_og_cb(&g);
        self.predictor.on_center_wpnts(&self.center_msg);
        self.first_global_waypoints(&g);
        if let Some(lane) = &mut self.lane {
            if let Err(e) = lane.center_wpnts_cb(&self.center_msg) {
                self.rec
                    .error("lane_change", format!("{e:?}"), e.to_string());
            }
        }
        self.global_msg = g;
        self.clock.add("global_republisher", t0);
    }

    /// Nodes whose constructor blocks on the first `/global_waypoints`.
    fn first_global_waypoints(&mut self, g: &[Wpnt]) {
        if self.ctl.is_none() {
            let xs: Vec<f64> = g.iter().map(|w| w.x_m).collect();
            let ys: Vec<f64> = g.iter().map(|w| w.y_m).collect();
            match FrenetConverter::new(&xs, &ys, None) {
                Ok(c) => {
                    self.ctl = Some((
                        L1Controller::new(self.l1_params.clone(), c),
                        g[g.len() - 1].s_m,
                    ));
                }
                Err(e) => self
                    .rec
                    .error("controller", format!("{e:?}"), e.to_string()),
            }
        }
        if self.opp_traj.is_none() {
            match OpponentTrajectoryNode::new(
                g,
                OppTrajParams {
                    fix_lap_count_gap: self.fix("fix_lap_count_gap"),
                    ..OppTrajParams::default()
                },
            ) {
                Ok(n) => self.opp_traj = Some(n),
                Err(e) => self
                    .rec
                    .error("opponent_trajectory", format!("{e:?}"), e.to_string()),
            }
        }
        if self.gp.is_none() {
            match GpOppTrajNode::with_params(
                g,
                GpParams {
                    fix_gp_sanity: self.fix("fix_gp_sanity"),
                    fix_gp_var_align: self.fix("fix_gp_var_align"),
                    fix_gp_prune: self.fix("fix_gp_prune"),
                },
            ) {
                Ok(n) => self.gp = Some(n),
                Err(e) => self.rec.error("gp", format!("{e:?}"), e.to_string()),
            }
        }
        match self.cfg.ot_planner {
            OtPlanner::LaneChange if self.lane.is_none() => {
                match LaneChange::new(
                    LaneChangeParams {
                        fix_lane_prediction_mutation: self.fix("fix_lane_prediction_mutation"),
                        fix_lane_gap_average: self.fix("fix_lane_gap_average"),
                        ..LaneChangeParams::default()
                    },
                    g,
                ) {
                    Ok(mut l) => {
                        if let Some(m) = &self.overtake_map {
                            if let Err(e) = l.map_cb(m) {
                                self.rec
                                    .error("lane_change", format!("{e:?}"), e.to_string());
                            }
                        }
                        self.lane = Some(l);
                    }
                    Err(e) => self
                        .rec
                        .error("lane_change", format!("{e:?}"), e.to_string()),
                }
            }
            OtPlanner::Sqp if self.sqp.is_none() => {
                match SqpAvoidance::new(
                    SqpParams {
                        fix_sqp_wrap: self.fix("fix_sqp_wrap"),
                        fix_sqp_obs_alias: self.fix("fix_sqp_obs_alias"),
                        fix_sqp_desired_dd: self.fix("fix_sqp_desired_dd"),
                        fix_sqp_consecutive_constraint: self.fix("fix_sqp_consecutive_constraint"),
                        ..SqpParams::default()
                    },
                    g,
                ) {
                    Ok(q) => self.sqp = Some(q),
                    Err(e) => self.rec.error("sqp", format!("{e:?}"), e.to_string()),
                }
            }
            _ => {}
        }
    }

    // ---------------------------------------------------------------------- sector tuner, ot line

    fn sector_tuner_step(&mut self) {
        let t0 = Instant::now();
        let now = self.now();
        let out = match self.tuner.step() {
            Ok(Some(w)) => w.to_vec(),
            Ok(None) => return,
            Err(e) => {
                self.rec
                    .error("sector_tuner", format!("{e:?}"), e.to_string());
                return;
            }
        };
        self.clock.add("sector_tuner", t0);
        if let Some(w) = out.get(self.peak_idx) {
            self.rec.on_tuner(now, w.vx_mps / self.peak_v);
        }
        self.publish_scaled(out, now);
    }

    fn publish_scaled(&mut self, w: Vec<Wpnt>, now: f64) {
        let t0 = Instant::now();
        if let Err(e) = self.ot_interp.on_scaled(w.clone()) {
            self.rec
                .error("ot_interpolator", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.detect.path_cb(&w) {
            self.rec.error("detect", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.tracker.path_callback(&w) {
            self.rec.error("tracking", format!("{e:?}"), e.to_string());
        }
        self.recovery.on_global_waypoints_scaled(w.clone());
        self.start.on_global_waypoints_scaled(w.clone());
        self.static_av.on_global_waypoints_scaled(w.clone());
        self.updater.on_global_waypoints_scaled(w.clone());
        if let Some(l) = &mut self.lane {
            if let Err(e) = l.scaled_wpnts_cb(&w) {
                self.rec
                    .error("lane_change", format!("{e:?}"), e.to_string());
            }
        }
        if let Some(q) = &mut self.sqp {
            if let Err(e) = q.scaled_wpnts_cb(&w) {
                self.rec.error("sqp", format!("{e:?}"), e.to_string());
            }
        }
        let msg = WpntArray {
            stamp: now,
            wpnts: Arc::new(w),
        };
        if let Err(e) = self.sm.glb_wpnts_cb(msg) {
            self.rec
                .error("state_machine", format!("{e:?}"), e.to_string());
        }
        self.clock.add("scaled_delivery", t0);
    }

    fn ot_interpolator_step(&mut self) {
        let t0 = Instant::now();
        let out = match self.ot_interp.step() {
            Ok(Some(w)) => w.to_vec(),
            Ok(None) => {
                self.rec.not_ready("ot_interpolator", "NoOutput");
                return;
            }
            Err(e) => {
                self.rec
                    .error("ot_interpolator", format!("{e:?}"), e.to_string());
                return;
            }
        };
        self.clock.add("ot_interpolator", t0);
        let peak = out.iter().map(|w| w.vx_mps).fold(0.0, f64::max);
        self.rec.out.sector_tuner.ot_line_ratio = Some(peak / self.peak_v);
        self.sm.overtake_cb(out);
    }

    // -------------------------------------------------------------------------------- opponent

    fn static_manager_step(&mut self) {
        let list = self.static_mgr.publish();
        let now = self.now();
        self.overlay.obs_cb("/sim/static_obstacles", &list, now);
        self.merger.virt_cb("/sim/static_obstacles", &list, now);
        self.bridge.stat_obs_cb(&list);
        self.opp_vehicle.static_cb(&list);
    }

    fn opponent_controller_step(&mut self) {
        let t0 = Instant::now();
        if let Some((speed, steer)) = self.opp_ctrl.step() {
            self.opp_vehicle.drive_cb(speed, steer);
        }
        self.clock.add("opponent_controller", t0);
    }

    fn opponent_vehicle_step(&mut self) {
        let t0 = Instant::now();
        let now = self.now();
        let tick = self.opp_vehicle.step(now);
        self.overlay
            .obs_cb("/sim/dynamic_obstacles", &tick.obstacles, now);
        self.merger
            .virt_cb("/sim/dynamic_obstacles", &tick.obstacles, now);
        self.bridge.dyn_obs_cb(&tick.obstacles);
        if let Some(o) = tick.odom {
            self.opp_ctrl.odom_cb(o);
            self.opp_truth = Some(([o.x, o.y], o.vx));
        }
        self.clock.add("opponent_vehicle", t0);
    }

    // ---------------------------------------------------------------------------------- bridge

    fn bridge_step(&mut self) {
        while let Some(&(at, v, steer)) = self.cmd_queue.front() {
            if at > self.now_us {
                break;
            }
            self.bridge.drive_cb(v, steer);
            self.cmd_queue.pop_front();
        }
        let now = self.now();
        let t0 = Instant::now();
        let tick = self.bridge.step(now);
        self.clock.add("bridge_physics_and_scan", t0);
        for ev in &tick.events {
            match ev {
                BridgeEvent::WallCollision => {
                    self.rec.on_wall(now);
                    if self.wall_hit_t.is_none() {
                        self.wall_hit_t = Some(now);
                    }
                }
                BridgeEvent::OpponentCollision => self.rec.on_opp_contact(now),
                BridgeEvent::Respawn { .. } => self.rec.on_respawn(),
                BridgeEvent::VirtualObstacleStop => {}
                // Only with the opt-in `respawn_after_wall_crash` (off here).
                BridgeEvent::MoveOpponent { .. } | BridgeEvent::RespawnLoop => {}
            }
        }
        if let Some(t) = self.wall_hit_t {
            // A wall hit freezes the agent for good in f110_gym; nothing more can happen.
            if now - t > 1.0 {
                self.terminated = Some("wall_collision");
            }
        }
        if let Some(m) = &tick.map {
            self.on_map(m);
        }
        let st = self.bridge.simulator().agents[0].state;
        if st.iter().any(|v| !v.is_finite()) {
            self.rec.out.warnings.ego_state_non_finite += 1;
        }
        self.rec.hash_state(&st);
        let e = tick.ego;
        let yaw = wrap_angle(e.theta);
        self.ego = [e.x, e.y, yaw];
        self.ego_v = e.vx;
        self.publish_odom(now, e.x, e.y, yaw, e.vx, e.vy, e.yaw_rate);
        if let Some(scan) = tick.ego_scan {
            self.publish_scan(now, &scan);
        }
    }

    fn on_map(&mut self, g: &GridOut) {
        let planner = unicorn_planner::OccupancyGrid {
            width: g.width,
            height: g.height,
            resolution: g.resolution,
            origin_x: g.origin.0,
            origin_y: g.origin.1,
            data: g.data.clone(),
        };
        if let Err(e) = self.recovery.on_map(&planner) {
            self.rec.error("recovery", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.start.on_map(&planner) {
            self.rec
                .error("start_spline", format!("{e:?}"), e.to_string());
        }
        if let Err(e) = self.static_av.on_map(&planner) {
            self.rec
                .error("static_avoidance", format!("{e:?}"), e.to_string());
        }
        let overtake = unicorn_overtake::grid_filter::OccupancyGrid {
            resolution: g.resolution,
            origin_x: g.origin.0,
            origin_y: g.origin.1,
            width: g.width,
            height: g.height,
            data: g.data.clone(),
        };
        if let Some(l) = &mut self.lane {
            if let Err(e) = l.map_cb(&overtake) {
                self.rec
                    .error("lane_change", format!("{e:?}"), e.to_string());
            }
        }
        self.overtake_map = Some(overtake);
    }

    #[allow(clippy::too_many_arguments)]
    fn publish_odom(
        &mut self,
        now: f64,
        x: f64,
        y: f64,
        yaw: f64,
        vx: f64,
        vy: f64,
        yaw_rate: f64,
    ) {
        let odom = Odom {
            stamp: now,
            x,
            y,
            yaw,
            vx,
            vy,
            yaw_rate,
        };
        let t0 = Instant::now();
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
        self.clock.add("frenet_odom", t0);

        let t0 = Instant::now();
        self.ctl_in.speed_now = vx;
        self.ctl_in.pose = Some([x, y, yaw]);
        self.overlay.ego_cb([x, y, yaw]);
        self.opp_vehicle.ego_cb([x, y, yaw]);
        self.sm.odom_cb(&odom);
        self.tracker.car_state_glob_callback(x, y, yaw);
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
            if !(f.s.is_finite() && f.d.is_finite()) {
                self.rec.out.warnings.frenet_non_finite += 1;
            }
            self.ego_sd = Some((f.s, f.d));
            self.rec.on_ego(now, f.s, f.d, vx, 0.0125);
            self.ctl_in.frenet = Some([f.s, f.d, f.s_dot, f.d_dot]);
            let frenet = Odom {
                stamp: now,
                x: f.s,
                y: f.d,
                yaw,
                vx: f.s_dot,
                vy: f.d_dot,
                yaw_rate,
            };
            self.sm.frenet_pose_cb(&frenet);
            self.tracker.car_state_callback(f.s);
            self.recovery.on_odom_frenet(f.s, f.d);
            self.start.on_odom_frenet(f.s);
            self.static_av.on_odom_frenet(f.s);
            self.updater.on_odom_frenet(f.s, f.s_dot, now);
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
        self.clock.add("odom_delivery", t0);
    }

    fn publish_scan(&mut self, now: f64, raw: &[f64]) {
        let t0 = Instant::now();
        self.scan32.clear();
        self.scan32.extend(raw.iter().map(|&r| r as f32));
        let inc = SCAN_FOV / (SCAN_BEAMS - 1) as f64;
        let angle_min = -SCAN_FOV / 2.0;
        let [x, y, yaw] = self.ego;
        let tf = [x + LASER_TF_X * yaw.cos(), y + LASER_TF_X * yaw.sin(), yaw];
        let view = ScanView {
            angle_min,
            angle_increment: inc,
            range_max: self.scan_range_max,
            ranges: &self.scan32,
        };
        let mut overlaid = self.overlay.scan_cb(&view, Some(tf), now);
        if let (Some(noise), Some(out)) = (&self.box_noise, &mut overlaid) {
            for (o, raw) in out.iter_mut().zip(&self.scan32) {
                if o.to_bits() != raw.to_bits() {
                    *o += noise.sample(&mut self.box_rng) as f32;
                }
            }
        }
        let ranges: Vec<f64> = overlaid
            .as_deref()
            .unwrap_or(&self.scan32)
            .iter()
            .map(|&r| f64::from(r))
            .collect();
        self.clock.add("scan_overlay", t0);
        self.tracker.scans_callback(&ranges);
        self.ctl_in.scan = Some(ranges.clone());
        self.detect.laser_cb(LaserScan {
            stamp: now,
            angle_min,
            angle_increment: inc,
            range_min: 0.0,
            range_max: self.scan_range_max,
            ranges,
        });
    }

    // ------------------------------------------------------------------------------ perception

    fn detect_step(&mut self) {
        let t0 = Instant::now();
        let now = self.now();
        let [x, y, yaw] = self.ego;
        let (hs, hc) = (0.5 * yaw).sin_cos();
        let tf = Transform {
            translation: [x + LASER_TF_X * yaw.cos(), y + LASER_TF_X * yaw.sin(), 0.0],
            rotation: [0.0, 0.0, hs, hc],
        };
        if let Some(out) = self.detect.timer_callback(Some(&tf)) {
            self.tracker.obstacle_callback(now, &out.raw_obstacles);
        }
        self.clock.add("detect", t0);
    }

    fn tracker_step(&mut self) {
        let t0 = Instant::now();
        let now = self.now();
        if let Some(out) = self.tracker.timer_callback() {
            self.merger.real_cb(&out.obstacles, now);
        }
        self.clock.add("tracking", t0);
    }

    fn merger_step(&mut self) {
        let t0 = Instant::now();
        let now = self.now();
        let obstacles = self.merger.tick(now);
        self.clock.add("tracking_merger", t0);
        self.publish_tracking(obstacles, now);
    }

    fn publish_tracking(&mut self, obstacles: Vec<Obstacle>, now: f64) {
        let opp = self.opp_truth.map(|(p, _)| p);
        let near = match (opp, self.ego_sd) {
            (Some(p), Some((s, _))) => {
                let (os, _) = self.gt_conv.get_frenet(p[0], p[1]);
                let gap = py_mod(os - s, self.track_len);
                (0.5..6.0).contains(&gap)
            }
            _ => false,
        };
        self.rec
            .on_tracking(now, &obstacles, opp, near, &self.static_xy);
        self.n_tracked = obstacles.len();
        self.last_tracks.clone_from(&obstacles);

        let t0 = Instant::now();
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
        self.clock.add("tracking_delivery", t0);
    }

    // ------------------------------------------------------------------------------ prediction

    fn opponent_trajectory_step(&mut self) {
        let now = self.now();
        let Some(node) = &mut self.opp_traj else {
            self.opp_next_us = self.now_us + 40_000;
            return;
        };
        let t0 = Instant::now();
        let msgs = node.step(now);
        // 0.04 s normally and 0.02 s inside the wait loop, both on the tick grid.
        self.opp_next_us = self.now_us + (node.period() * 1e6).round() as u64;
        self.clock.add("opponent_trajectory", t0);
        for m in msgs {
            let Some(gp) = &mut self.gp else { continue };
            let t0 = Instant::now();
            let res = gp.on_proj_opp_traj(&m);
            self.clock.add("gp_fit", t0);
            self.rec.out.planners.gp_fits += 1;
            match res {
                Ok(list) => {
                    for traj in list {
                        self.rec.out.planners.opponent_trajectory_msgs += 1;
                        if self
                            .rec
                            .out
                            .planners
                            .t_first_opponent_trajectory_s
                            .is_none()
                        {
                            self.rec.out.planners.t_first_opponent_trajectory_s = Some(now);
                        }
                        if let Some(n) = &mut self.opp_traj {
                            n.on_opponent_trajectory(&traj);
                        }
                        self.predictor.on_opponent_trajectory(&traj);
                        if let Some(q) = &mut self.sqp {
                            q.opponent_trajectory_cb(&traj);
                        }
                    }
                }
                Err(e) => self.rec.error("gp", format!("{e:?}"), e.to_string()),
            }
        }
    }

    fn predictor_step(&mut self) {
        let now = self.now();
        let t0 = Instant::now();
        let mut out = std::mem::take(&mut self.pred_out);
        self.predictor.step(&mut out);
        self.clock.add("opp_prediction", t0);
        if let Some(f) = out.force_trailing {
            if f {
                self.rec.out.planners.force_trailing_true_ticks += 1;
            } else {
                self.rec.out.planners.force_trailing_false_ticks += 1;
            }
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
        if !out.prediction.predictions.is_empty() {
            self.rec.out.planners.predictions += 1;
            if self.rec.out.planners.t_first_prediction_s.is_none() {
                self.rec.out.planners.t_first_prediction_s = Some(now);
            }
        }
        if let Some(l) = &mut self.lane {
            l.obstacle_prediction_cb(&out.prediction, now);
        }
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

    fn updater_step(&mut self) {
        let t0 = Instant::now();
        let res = self.updater.step().map(<[Wpnt]>::to_vec);
        match res {
            Ok(w) => {
                if let Some(p) = w.get(self.peak_idx) {
                    self.rec.out.sector_tuner.updated_line_ratio = Some(p.vx_mps / self.peak_v);
                }
                self.predictor.on_wpnts_updated(&w);
                if let Some(l) = &mut self.sqp {
                    if let Err(e) = l.updated_wpnts_cb(&w) {
                        self.rec.error("sqp", format!("{e:?}"), e.to_string());
                    }
                }
            }
            Err(e) => self.planner_err("update_waypoints", &e),
        }
        self.clock.add("update_waypoints", t0);
    }

    // -------------------------------------------------------------------------------- planners

    fn planner_err(&mut self, node: &str, e: &PlannerError) {
        match e {
            PlannerError::NotReady(what) => self.rec.not_ready(node, what),
            other => self
                .rec
                .error(node, format!("{other:?}"), other.to_string()),
        }
    }

    fn recovery_step(&mut self) {
        let now = self.now();
        let t0 = Instant::now();
        let res = self.recovery.step(now);
        self.clock.add("recovery", t0);
        match res {
            Ok(out) => {
                if !out.recovery.is_empty() {
                    self.rec.out.planners.recovery_paths += 1;
                }
                let t0 = Instant::now();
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
                self.clock.add("sm_recovery_cb_with_vel_planner", t0);
            }
            Err(e) => self.planner_err("recovery", &e),
        }
    }

    fn start_step(&mut self) {
        let now = self.now();
        let t0 = Instant::now();
        let res = self.start.step(now);
        self.clock.add("start_spline", t0);
        match res {
            Ok(msg) => {
                if !msg.wpnts.is_empty() {
                    self.rec.out.planners.start_paths += 1;
                }
                self.sm.start_wpnts_cb(msg);
            }
            Err(e) => self.planner_err("start_spline", &e),
        }
    }

    fn static_avoidance_step(&mut self) {
        let now = self.now();
        let t0 = Instant::now();
        let res = self.static_av.step(now);
        self.clock.add("static_avoidance", t0);
        match res {
            Ok(msg) => {
                if !msg.wpnts.is_empty() {
                    self.rec.out.planners.static_paths += 1;
                }
                let t0 = Instant::now();
                self.sm.static_avoidance_cb(msg);
                self.clock.add("sm_static_cb_with_vel_planner", t0);
            }
            Err(e) => self.planner_err("static_avoidance", &e),
        }
    }

    fn overtake_planner_step(&mut self) {
        let now = self.now();
        if self.lane.is_some() {
            self.lane_change_step(now);
        }
        if self.sqp.is_some() {
            self.sqp_step(now);
        }
    }

    fn deliver_evasion(&mut self, msg: unicorn_core::msgs::OtWpntArray, now: f64) {
        if let (Some(a), Some(b)) = (msg.wpnts.first(), msg.wpnts.last()) {
            if b.s_m < a.s_m || b.s_m > self.track_len {
                self.rec.out.planners.avoidance_paths_crossing_s0 += 1;
            }
        }
        let t0 = Instant::now();
        self.recovery.on_ot_wpnts(&msg, now);
        self.sm.avoidance_cb(msg);
        self.clock.add("sm_avoidance_cb_with_vel_planner", t0);
    }

    fn lane_change_step(&mut self, now: f64) {
        let Some(lane) = &mut self.lane else { return };
        let t0 = Instant::now();
        let res = lane.step(now);
        self.clock.add("lane_change", t0);
        match res {
            Ok(out) => {
                let p = &mut self.rec.out.planners;
                p.lane_change_steps += 1;
                if let Some(ev) = out.evasion {
                    if ev.wpnts.is_empty() {
                        p.lane_change_cleared += 1;
                    } else {
                        p.lane_change_paths += 1;
                        if p.t_first_avoidance_path_s.is_none() {
                            p.t_first_avoidance_path_s = Some(now);
                        }
                    }
                    self.deliver_evasion(ev, now);
                }
                if let Some(m) = out.merger {
                    self.sm.merger_cb(vec![m[0] as f32, m[1] as f32]);
                }
            }
            Err(unicorn_overtake::lane_change::LaneChangeError::NotReady) => {
                self.rec.not_ready("lane_change", "NotReady");
            }
            Err(e) => self
                .rec
                .error("lane_change", format!("{e:?}"), e.to_string()),
        }
    }

    fn sqp_step(&mut self, now: f64) {
        let Some(q) = &mut self.sqp else { return };
        let t0 = Instant::now();
        let res = q.step(now);
        self.clock.add("sqp", t0);
        match res {
            Ok(out) => {
                let p = &mut self.rec.out.planners;
                p.sqp_steps += 1;
                if let Some(ev) = out.evasion {
                    if ev.wpnts.is_empty() {
                        p.sqp_failed_solves += 1;
                    } else {
                        p.sqp_paths += 1;
                        if p.t_first_avoidance_path_s.is_none() {
                            p.t_first_avoidance_path_s = Some(now);
                        }
                    }
                    self.deliver_evasion(ev, now);
                }
                if let Some(m) = out.merger {
                    self.sm.merger_cb(vec![m[0] as f32, m[1] as f32]);
                }
            }
            Err(unicorn_overtake::sqp::SqpError::NotReady) => self.rec.not_ready("sqp", "NotReady"),
            Err(e) => self.rec.error("sqp", format!("{e:?}"), e.to_string()),
        }
    }

    // --------------------------------------------------------------------------- state machine

    fn state_machine_step(&mut self) {
        let now = self.now();
        let t0 = Instant::now();
        let res = self.sm.step(now);
        let out = match res {
            Ok(o) => o,
            Err(StepError::NotReady(what)) => {
                self.rec.not_ready("state_machine", what);
                return;
            }
            Err(StepError::NonFinitePose(_)) => {
                self.rec.out.warnings.state_machine_non_finite_pose += 1;
                return;
            }
        };
        let state = out.state.as_str();
        let src = out.local_wpnts_src.as_str();
        if let Some(tr) = &out.transition {
            self.last_site_line = tr.site.python_line();
        } else {
            self.last_site_line = 0;
        }
        self.behavior.state.clear();
        self.behavior.state.push_str(state);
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
        self.clock.add("state_machine", t0);

        let (d, heading_err) = self.pose_errors();
        let ot_exit =
            (self.rec.state_now == "OVERTAKE" && state != "OVERTAKE").then(|| self.ot_exit(now));
        let genuine = self.rec.state_now == state || self.genuine_target();
        self.rec.on_state(
            now,
            0.0125,
            state,
            src,
            self.last_site_line,
            d,
            heading_err,
            ot_exit,
            genuine,
        );

        let t0 = Instant::now();
        if save_traj {
            self.sm.save_start_traj_cb(now);
            self.start.on_save_start_traj();
            if let Some((c, _)) = &mut self.ctl {
                c.request_boost();
            }
        }
        for c in ot_checks {
            if let Some(q) = &mut self.sqp {
                q.ot_sections_check_cb(c);
            }
        }
        self.static_av.on_behavior(&self.behavior);
        self.updater.on_state_machine(state, now);
        if let Some(n) = &mut self.opp_traj {
            n.on_state_machine(state);
        }
        if let Some(l) = &mut self.lane {
            l.behavior_cb();
        }
        if let Some(q) = &mut self.sqp {
            q.behavior_cb();
        }
        self.ctl_in.opponent = self.behavior.trailing_targets.first().map(|o| Opponent {
            s: o.s_center,
            d: o.d_center,
            vs: o.vs,
            is_static: o.is_static,
            is_visible: o.is_visible,
        });
        self.ctl_in.waypoints = Some(
            self.behavior
                .local_wpnts
                .iter()
                .map(LocalWaypoint::from)
                .collect(),
        );
        self.ctl_in.safety_counter = 0;
        self.ctl_in.state.clear();
        self.ctl_in.state.push_str(state);
        self.clock.add("behavior_delivery", t0);
    }

    fn ot_exit(&self, now: f64) -> metrics::OtExit {
        let static_mode = self.sm.static_overtaking_mode;
        let id = if static_mode {
            CacheId::StaticAvoidance
        } else {
            CacheId::Avoidance
        };
        let c = self.sm.waypoint_data(id);
        let (s, _) = self.ego_sd.unwrap_or((0.0, 0.0));
        let [x, y, _] = self.ego;
        let path_ahead_m = c.list.last().map(|w| py_mod(w.s_m - s, self.track_len));
        let path_min_dist_m = c
            .list
            .iter()
            .map(|w| (w.x_m - x).hypot(w.y_m - y))
            .fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.min(v))));
        let blocked = c
            .free_dbg
            .as_ref()
            .and_then(|f| f.obs.iter().find(|o| o.blocked));
        let idx = s / 0.1;
        metrics::OtExit {
            static_mode,
            ego_s: s,
            in_ot_sector: self
                .sm
                .sectors
                .overtake_zones
                .iter()
                .any(|z| z[0] <= idx && idx <= z[1]),
            cache_age_s: c.stamp.map(|t| now - t),
            path_ahead_m,
            path_min_dist_m,
            free: c.free_dbg.as_ref().map(|f| f.is_free),
            blocked_branch: blocked.map(|o| o.branch),
            blocked_free_dist_m: blocked.and_then(|o| o.free_dist),
            blocked_gap_m: blocked.map(|o| o.gap),
            ttl_count: self.sm.overtaking_ttl_count,
        }
    }

    /// A published track is within 1 m of a true object and inside the interest horizon ahead.
    fn genuine_target(&self) -> bool {
        let Some((s, _)) = self.ego_sd else {
            return false;
        };
        let opp = self.opp_truth.map(|(p, _)| p);
        self.last_tracks.iter().any(|o| {
            let ahead = py_mod(o.s_start - s, self.track_len) < self.sm.params.interest_horizon_m;
            let near = |p: &[f64; 2]| (o.x_m - p[0]).hypot(o.y_m - p[1]) < metrics::ASSOC_RADIUS_M;
            ahead && (opp.as_ref().is_some_and(near) || self.static_xy.iter().any(near))
        })
    }

    fn pose_errors(&self) -> (f64, f64) {
        let (_, d) = self.ego_sd.unwrap_or((0.0, 0.0));
        let [x, y, yaw] = self.ego;
        (d, self.gt_conv.e_psi(x, y, yaw))
    }

    // ------------------------------------------------------------------------------ controller

    fn controller_step(&mut self) {
        let now = self.now();
        let Some((ctl, track_length)) = &mut self.ctl else {
            return;
        };
        let (Some(wps), Some(pose), Some(frenet)) = (
            self.ctl_in.waypoints.as_deref(),
            self.ctl_in.pose,
            self.ctl_in.frenet,
        ) else {
            return;
        };
        let t0 = Instant::now();
        // controller_manager.py: 50 Hz over a 40 Hz state machine rate, times 10.
        let stop_after = (50.0_f64 / 40.0 * 10.0) as u32;
        let (speed, steer) = if self.ctl_in.state != "FTGONLY" {
            let input = ControlInput {
                state: CtlState::from_name(&self.ctl_in.state),
                pose,
                waypoints: wps,
                speed_now: self.ctl_in.speed_now,
                // `/imu/data`: gym_bridge_launch.py has "TODO: add IMU", so these stay at zero in sim.
                yaw_rate: 0.0,
                opponent: self.ctl_in.opponent,
                frenet,
                acc_now: [0.0; 10],
                track_length: *track_length,
            };
            let out = match ctl.step(&input) {
                Ok(o) => o,
                Err(e) => {
                    self.rec
                        .error("controller", format!("{e:?}"), e.to_string());
                    return;
                }
            };
            self.l1_diag = (out.l1_distance, out.curvature_waypoints);
            let w = ctl.warnings;
            let warn = &mut self.rec.out.warnings;
            warn.controller_non_finite_speed += u64::from(w.non_finite_speed);
            warn.controller_non_finite_steer += u64::from(w.non_finite_steer);
            warn.controller_zero_l1_vector += u64::from(w.zero_l1_vector);
            self.ctl_in.safety_counter += 1;
            if self.ctl_in.safety_counter >= stop_after {
                warn.controller_no_wpnts_stop += 1;
                (0.0, 0.0)
            } else {
                (out.speed, out.steering_angle)
            }
        } else if let Some(scan) = &self.ctl_in.scan {
            let inc = SCAN_FOV / (SCAN_BEAMS - 1) as f64;
            self.ftg.process(scan, -SCAN_FOV / 2.0, inc)
        } else {
            return;
        };
        self.clock.add("controller", t0);
        self.cmd = [speed, steer];
        if self.rec.state_now == "GB_TRACK" {
            let i = self
                .gt_conv
                .closest_index(pose[0], pose[1])
                .min(self.global_msg.len() - 1);
            let v = self.global_msg[i].vx_mps;
            if v > 0.0 {
                self.rec.on_gb_cmd_ratio(now, speed / v);
            }
        }
        // Single-precision on the wire, as `AckermannDriveStamped`.
        self.mux.on_drive(DriveStamped {
            stamp_ns: self.now_us as i64 * 1000,
            frame_id: "base_link".into(),
            steering_angle: f64::from(steer as f32),
            speed: f64::from(speed as f32),
            ..Default::default()
        });
    }

    fn mux_step(&mut self) {
        let t0 = Instant::now();
        if let Some((drive, _)) = self.mux.step(self.now_us as i64 * 1000) {
            if self.cfg.cmd_delay_us == 0 {
                self.bridge.drive_cb(drive.speed, drive.steering_angle);
            } else {
                let at = self.now_us + self.cfg.cmd_delay_us;
                self.cmd_queue
                    .push_back((at, drive.speed, drive.steering_angle));
            }
        }
        self.clock.add("simple_mux", t0);
    }

    // --------------------------------------------------------------------------- ground truth

    fn sample_ground_truth(&mut self) {
        let now = self.now();
        // No odometry in the Frenet frame before the first /global_waypoints.
        let Some((ego_s, ego_d)) = self.ego_sd else {
            return;
        };
        let [x, y, yaw] = self.ego;
        let (mut opp_s, mut opp_d, mut opp_v, mut rel) = (f64::NAN, f64::NAN, f64::NAN, f64::NAN);
        if let Some((p, v)) = self.opp_truth {
            let (os, od) = self.gt_conv.get_frenet(p[0], p[1]);
            let moved = self
                .opp_prev_xy
                .is_some_and(|q| (q[0] - p[0]).hypot(q[1] - p[1]) > 1e-9);
            self.opp_prev_xy = Some(p);
            let center = (x - p[0]).hypot(y - p[1]);
            rel = self.rec.on_opponent(
                now,
                ego_s,
                os,
                moved,
                GapInput {
                    center,
                    radius: metrics::EGO_HALF + 0.5 * self.opp_vehicle.params.box_size,
                },
            );
            opp_s = os;
            opp_d = od;
            opp_v = v;
        }
        for o in self.static_xy.clone() {
            let center = (x - o[0]).hypot(y - o[1]);
            self.rec
                .on_static_distance(center, metrics::EGO_HALF + 0.5 * self.static_mgr.size);
        }
        if self.cfg.record_trace {
            let first = self.behavior.local_wpnts.first();
            let st = self.bridge.simulator().agents[0].state;
            self.trace.push(TraceRow {
                t: now,
                x,
                y,
                s: ego_s,
                d: ego_d,
                vs: self.ego_v,
                yaw,
                heading_err: self.gt_conv.e_psi(x, y, yaw),
                cmd_speed: self.cmd[0],
                cmd_steer: self.cmd[1],
                state: self.rec.state_now,
                local_first_s: first.map_or(f64::NAN, |w| w.s_m),
                local_first_v: first.map_or(f64::NAN, |w| w.vx_mps),
                opp_s,
                opp_d,
                opp_v,
                rel,
                n_tracked: self.n_tracked,
                steer_actual: st[2],
                yaw_rate: st[5],
                slip: st[6],
                l1_distance: self.l1_diag.0,
                curv_wp: self.l1_diag.1,
                local_kappa_max: self
                    .behavior
                    .local_wpnts
                    .iter()
                    .map(|w| w.kappa_radpm.abs())
                    .fold(0.0, f64::max),
                src: self.rec.src_now,
                lat_err_wp: {
                    let wp = self.behavior.local_wpnts.iter().min_by(|a, b| {
                        let da = (a.x_m - x).hypot(a.y_m - y);
                        let db = (b.x_m - x).hypot(b.y_m - y);
                        da.total_cmp(&db)
                    });
                    wp.map_or(f64::NAN, |w| ego_d.abs() - w.d_m.abs())
                },
                ay_kin: self.ego_v * self.ego_v * st[2].tan() / 0.33,
            });
        }
    }
}

/// One run.
pub fn run(cfg: &RaceConfig) -> Result<RaceResult, RaceError> {
    let wall0 = Instant::now();
    let master = cfg.stack_root.join("stack_master");
    let map_dir = master.join("maps").join(&cfg.map);
    let cfg_dir = master.join("config");
    let yaml_path = map_dir.join(format!("{}.yaml", cfg.map));
    let png_path = map_dir.join(format!("{}.png", cfg.map));

    let gw = GlobalWaypoints::load(map_dir.join("global_waypoints.json"))
        .map_err(setup("global_waypoints.json"))?;
    if gw.iqp.len() < 4 {
        return Err(RaceError::Setup(
            "global_waypoints.json",
            "too short".into(),
        ));
    }
    let track_len = gw.iqp[gw.iqp.len() - 1].s_m;
    let xs: Vec<f64> = gw.iqp.iter().map(|w| w.x_m).collect();
    let ys: Vec<f64> = gw.iqp.iter().map(|w| w.y_m).collect();
    let psi: Vec<f64> = gw.iqp.iter().map(|w| w.psi_rad).collect();
    let gt_conv = FrenetConverter::new(&xs, &ys, Some(&psi)).map_err(setup("converter"))?;
    let (peak_idx, peak_v) =
        gw.iqp.iter().enumerate().fold(
            (0, 0.0),
            |b, (i, w)| if w.vx_mps > b.1 { (i, w.vx_mps) } else { b },
        );

    // Sectors, with in-memory overrides.
    let speed_text = read(&map_dir.join("speed_scaling.yaml"))?;
    let ot_text = read(&map_dir.join("ot_sectors.yaml"))?;
    let speed_text = if cfg.sector_scaling.is_some() || !cfg.only_ftg_sectors.is_empty() {
        override_speed_yaml(&speed_text, cfg.sector_scaling, &cfg.only_ftg_sectors)?
    } else {
        speed_text
    };
    let ot_text = if cfg.ot_sector_overrides.is_empty() {
        ot_text
    } else {
        override_ot_yaml(&ot_text, &cfg.ot_sector_overrides)?
    };
    let sector_params =
        SectorParams::from_yaml(&speed_text).map_err(setup("speed_scaling.yaml"))?;
    let configured_scaling = sector_params.sectors.first().map_or(1.0, |s| s.scaling);
    let ot_params = OtParams::from_yaml(&ot_text).map_err(setup("ot_sectors.yaml"))?;
    let sectors =
        Sectors::from_yaml(Some(&speed_text), Some(&ot_text)).map_err(setup("sectors"))?;

    // State machine: the launch file's <param> lines over the yaml.
    let mut sm_params = StateMachineParams::load(cfg_dir.join("state_machine_params.yaml"))
        .map_err(setup("state_machine_params.yaml"))?;
    sm_params.sim = true;
    sm_params.racecar_version = "SIM".into();
    sm_params.timetrials_only = false;
    sm_params.ot_planner = cfg.ot_planner.as_str().into();
    sm_params.map = cfg.map.clone();
    sm_params.fix_heading_check = cfg.fixes.contains("fix_heading_check");
    let planners = PlannerSet::load_dir(cfg.stack_root.join("state_machine/config/planners"))
        .map_err(setup("planner yamls"))?;
    let vehicle = VehicleParams::load(cfg_dir.join("SIM/racecar_f110.ini"))
        .map_err(setup("racecar_f110.ini"))?;
    let vel_errors: vel::VelErrorCounts = Arc::new(Mutex::new(BTreeMap::new()));
    let velocity = vel::VelAdapter::load(&cfg_dir.join("SIM"), vel_errors.clone())
        .map_err(setup("veh_dyn_info"))?;
    let mut sm = StateMachine::new(
        sm_params,
        planners,
        vehicle,
        sectors,
        Some(Box::new(velocity)),
    )
    .map_err(setup("state machine"))?;
    // The OVERTAKE exit diagnosis reads the free-check records.
    sm.debug_snapshots = true;

    // Start poses, with seeded jitter.
    let mut rng = ChaCha8Rng::seed_from_u64(cfg.seed ^ 0x005e_ed0f_u64);
    let mut ego_pose = cfg.ego_start;
    if cfg.ego_jitter.0 > 0.0 {
        ego_pose.d += rng.gen_range(-cfg.ego_jitter.0..=cfg.ego_jitter.0);
    }
    if cfg.ego_jitter.1 > 0.0 {
        ego_pose.heading_err_rad += rng.gen_range(-cfg.ego_jitter.1..=cfg.ego_jitter.1);
    }
    let ego_xyth = pose_on_line(&gt_conv, &gw.iqp, ego_pose);
    let noise = if cfg.noise { SCAN_NOISE_STD } else { 0.0 };
    let bridge_params = BridgeParams {
        sx: ego_xyth[0],
        sy: ego_xyth[1],
        stheta: ego_xyth[2],
        num_agent: 1,
        use_external_opponent: true,
        raycaster_scan_noise_std: noise,
        gym_scan_noise_std: noise,
        seed: cfg.seed,
        ..BridgeParams::default()
    };
    let bridge = GymBridge::new(bridge_params, &yaml_path).map_err(setup("bridge"))?;

    let mut opp_vehicle = OpponentVehicle::new(OpponentVehicleParams::default(), None);
    let mut opp_ctrl = OpponentController::new(OpponentControllerParams {
        // map_path stays empty: its path comes only from /global_waypoints.
        mode: "manual".into(),
        lookahead: cfg
            .opp_lookahead
            .unwrap_or(OpponentControllerParams::default().lookahead),
        ..OpponentControllerParams::default()
    });
    let mut overrides = Vec::new();
    let mut note = |name: &str, value: String, shipped: &str, reason: &str| {
        overrides.push(ParamOverride {
            name: name.into(),
            value,
            shipped: shipped.into(),
            reason: reason.into(),
        });
    };
    note(
        "bridge.sx,sy,stheta",
        format!("{:.3},{:.3},{:.3}", ego_xyth[0], ego_xyth[1], ego_xyth[2]),
        "0.5,1.25,-0.7",
        "sim.yaml's start is not on map f's raceline; start at the scenario pose",
    );
    note(
        "simple_mux",
        "autodrive selected at t=0".into(),
        "joystick button 5",
        "no joystick in the process",
    );
    let mut opp_scale = None;
    if let Some(o) = cfg.opponent {
        let s = o.s
            + if cfg.placement_jitter_m > 0.0 {
                rng.gen_range(-cfg.placement_jitter_m..=cfg.placement_jitter_m)
            } else {
                0.0
            };
        let p = pose_on_line(
            &gt_conv,
            &gw.iqp,
            FrenetPose {
                s: py_mod(s, track_len),
                d: o.d,
                heading_err_rad: 0.0,
            },
        );
        opp_vehicle.spawn_cb(p[0], p[1], p[2]);
        // The node's cap would otherwise win over the speed scale.
        opp_ctrl.max_speed = f64::INFINITY;
        opp_scale = Some(o.speed_scale);
        note(
            "opponent_controller.max_speed",
            "inf".into(),
            "2.0 (panel can raise to 8)",
            "the waypoint speed times the scale must set the speed",
        );
        note(
            "opponent_controller path speeds",
            format!("raceline x {}", o.speed_scale),
            "raceline",
            "scenario definition",
        );
        note(
            "opponent_controller.mode",
            "path, set when the ego first moves".into(),
            "manual",
            "what the panel's Path button does; a start time ties the two cars together",
        );
    }
    let mut static_mgr = StaticObstacleManager::default();
    let mut static_xy = Vec::new();
    let mut static_s = Vec::new();
    for &(s, d) in &cfg.static_obstacles {
        let (mut s, mut d) = (s, d);
        if cfg.static_jitter_m > 0.0 {
            s += rng.gen_range(-cfg.static_jitter_m..=cfg.static_jitter_m);
            d += rng.gen_range(-cfg.static_jitter_m..=cfg.static_jitter_m);
        }
        static_s.push(s);
        let (x, y) = gt_conv.get_cartesian(s, d);
        static_mgr.click_cb(x, y);
        static_xy.push([x, y]);
    }
    for o in &cfg.ot_sector_overrides {
        note(
            &format!("ot_sector_tuner.Overtaking_sector{}", o.index),
            format!("ot_flag={} end={:?}", o.ot_flag, o.end),
            "ot_flag=false",
            "map f has no overtaking section as shipped",
        );
    }
    if let Some(sc) = cfg.sector_scaling {
        note(
            "speed_sector_tuner.Sector*.scaling",
            format!("{sc}"),
            "1.0",
            "shipped scaling of 1.0 cannot show compounding",
        );
    }
    for i in &cfg.only_ftg_sectors {
        note(
            &format!("speed_sector_tuner.Sector{i}.only_FTG"),
            "true".into(),
            "false",
            "the shipped map never reaches FTGONLY",
        );
    }
    if cfg.cmd_delay_us > 0 {
        note(
            "simple_mux -> bridge delay",
            format!("{} us", cfg.cmd_delay_us),
            "0 (zero-delay model)",
            "latency sensitivity test",
        );
    }
    if cfg.box_noise_std > 0.0 {
        note(
            "scan_overlay beam noise",
            format!("{}", cfg.box_noise_std),
            "none",
            "the overlay's exact ranges leave perception of virtual objects noise-free",
        );
    }
    if !cfg.noise {
        note(
            "bridge scan noise",
            "0".into(),
            "0.01",
            "noise-free run requested",
        );
    }

    let grid =
        GridFilter::load_map_from_yaml(&yaml_path, &png_path).map_err(setup("detect map"))?;
    let tracker_yaml = cfg_dir.join("opponent_tracker_params.yaml");
    let dp = DetectParams::from_yaml(&tracker_yaml).map_err(setup("detect params"))?;
    let detect = Detect::new(dp, grid);
    let mut tracker_params =
        TrackerParams::from_yaml(&tracker_yaml).map_err(setup("tracker params"))?;
    tracker_params.fix_ttl_dynamic = cfg.fixes.contains("fix_ttl_dynamic");
    tracker_params.fix_invalid_position = cfg.fixes.contains("fix_invalid_position");
    tracker_params.fix_static_flag = cfg.fixes.contains("fix_static_flag");
    let tracker = StaticDynamic::new(tracker_params);

    let controller_yaml = read(&cfg_dir.join("controller.yaml"))?;
    let mut l1_params =
        L1Params::from_ros_yaml(&controller_yaml).map_err(setup("controller.yaml"))?;
    l1_params.fix_l1_brake_rate = cfg.fixes.contains("fix_l1_brake_rate");
    l1_params.fix_l1_lateral_limit = cfg.fixes.contains("fix_l1_lateral_limit");
    l1_params.fix_l1_min_lookahead = cfg.fixes.contains("fix_l1_min_lookahead");
    if let Some(v) = cfg.l1_brake_rate_limit {
        l1_params.l1_brake_rate_limit = v;
    }
    if let Some(v) = cfg.l1_lat_accel_limit {
        l1_params.l1_lat_accel_limit = v;
    }
    if let Some(v) = cfg.l1_min_lookahead_time {
        l1_params.l1_min_lookahead_time = v;
    }
    let ftg = Ftg::new(ftg_params(&controller_yaml)?);

    let mut rec = Recorder::new(track_len, configured_scaling);
    rec.out.scenario = cfg.scenario.clone();
    rec.out.active_fixes = cfg.fixes.iter().cloned().collect();
    rec.static_s = static_s;
    rec.out.map = cfg.map.clone();
    rec.out.seed = cfg.seed;
    rec.out.ot_planner = cfg.ot_planner.as_str().into();
    rec.out.noise = cfg.noise;
    rec.out.duration_s = cfg.duration_s;
    rec.out.param_overrides = overrides;

    let mut stack = Stack {
        cfg: cfg.clone(),
        rec,
        clock: Clock::default(),
        now_us: 0,
        trace: Vec::new(),
        global_msg: gw.iqp.clone(),
        sp_msg: gw.shortest_path.clone(),
        center_msg: gw.centerline.clone(),
        peak_idx,
        peak_v,
        gt_conv,
        track_len,
        bridge,
        overlay: ScanOverlay::new(ScanOverlayParams {
            scan_distance_to_base_link: LASER_TF_X,
            ..ScanOverlayParams::default()
        }),
        merger: TrackingMerger::new(TrackingMergerParams::default()),
        opp_vehicle,
        opp_ctrl,
        static_mgr,
        tuner: SectorTuner::with_fixes(
            sector_params,
            SectorFixes {
                fix_sector_compounding: cfg.fixes.contains("fix_sector_compounding"),
            },
        ),
        ot_interp: OvertakingInterpolator::new(ot_params),
        frenet_odom: FrenetOdomRepublisher::new(),
        detect,
        tracker,
        sm,
        recovery: RecoverySpliner::new(&RecoveryParams {
            fix_recovery_smooth: cfg.fixes.contains("fix_recovery_smooth"),
            ..RecoveryParams::default()
        })
        .map_err(setup("recovery"))?,
        start: StartSplineV2::new(1.0).map_err(setup("start spline"))?,
        static_av: StaticAvoidance::new(&StaticParams::default())
            .map_err(setup("static avoidance"))?,
        lane: None,
        sqp: None,
        updater: UpdateWaypoints::new(&UpdateWaypointsParams {
            fix_waypoint_sync: cfg.fixes.contains("fix_waypoint_sync"),
            ..UpdateWaypointsParams::default()
        }),
        opp_traj: None,
        gp: None,
        predictor: OppTrajPredictor::new(PredParams::default()),
        ctl: None,
        ftg,
        mux: SimpleMux::new(
            MuxFlavor::Unicorn,
            SimpleMuxParams {
                sim: true,
                ..SimpleMuxParams::default()
            },
        )
        .map_err(setup("simple_mux"))?,
        l1_params,
        overtake_map: None,
        ctl_in: ControllerInputs::default(),
        pred_out: PredOut::default(),
        scan32: Vec::with_capacity(SCAN_BEAMS),
        box_noise: (cfg.box_noise_std > 0.0)
            .then(|| Normal::new(0.0, cfg.box_noise_std).ok())
            .flatten(),
        box_rng: ChaCha8Rng::seed_from_u64(cfg.seed.wrapping_add(11)),
        opp_next_us: 40_000,
        behavior: BehaviorStrategy::default(),
        ego: ego_xyth,
        ego_v: 0.0,
        ego_sd: None,
        cmd: [0.0, 0.0],
        l1_diag: (f64::NAN, f64::NAN),
        cmd_queue: std::collections::VecDeque::new(),
        // `fix_scan_range_max`: the raycaster's 10 m, instead of the bridge's literal 30.
        scan_range_max: if cfg.fixes.contains("fix_scan_range_max") {
            10.0
        } else {
            30.0
        },
        last_tracks: Vec::new(),
        opp_scale,
        opp_released: false,
        opp_prev_xy: None,
        static_xy,
        last_site_line: 0,
        wall_hit_t: None,
        start_click_pending: cfg.start_click_ahead_m,
        start_saved: false,
        n_tracked: 0,
        opp_truth: None,
        vel_errors,
        terminated: None,
    };
    if cfg.start_click_ahead_m.is_some() {
        stack.override_note(
            "/move_base_simple/goal + save_start_traj",
            "clicked at t=3.0, saved at t=3.3".into(),
            "RViz click and rqt parameter",
            "operator actions of the START procedure",
        );
    }
    let startup_s = wall0.elapsed().as_secs_f64();

    let steps = (cfg.duration_s * 1e6 / TICK_US as f64).round() as u64;
    let t_loop = Instant::now();
    for k in 0..=steps {
        stack.now_us = k * TICK_US;
        stack.run_tick();
        if stack.terminated.is_some() {
            break;
        }
    }
    let wall_s = t_loop.elapsed().as_secs_f64();
    let t_end = stack.now();

    let terminated = stack.terminated.unwrap_or("duration").to_string();
    let vel_counts = stack
        .vel_errors
        .lock()
        .map(|m| m.clone())
        .unwrap_or_default();
    let mut outcome = stack.rec.finish(t_end);
    outcome.terminated = terminated;
    for (k, v) in vel_counts {
        outcome.planner_errors.insert(format!("vel_planner:{k}"), v);
    }

    let mut components = BTreeMap::new();
    let mut total_ns = 0u64;
    for v in stack.clock.ns.values() {
        total_ns += v.iter().sum::<u64>();
    }
    for (name, v) in stack.clock.ns {
        let sum: u64 = v.iter().sum();
        components.insert(
            name,
            ComponentStats {
                calls: v.len(),
                total_ms: sum as f64 * 1e-6,
                share: sum as f64 / total_ns.max(1) as f64,
                stats: crate::timetrial::Stats::from_ns(v),
            },
        );
    }
    let timing = Timing {
        components,
        total_component_s: total_ns as f64 * 1e-9,
        wall_s,
        startup_s,
        realtime_factor: t_end / wall_s.max(1e-9),
    };
    Ok(RaceResult {
        outcome,
        timing,
        trace: stack.trace,
    })
}

/// A multi-seed run. Outcomes are returned in seed order; timing is not meaningful under `jobs > 1`.
pub fn run_seeds(
    cfg: &RaceConfig,
    seeds: &[u64],
    jobs: usize,
) -> Vec<Result<RaceResult, RaceError>> {
    let jobs = jobs.max(1);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let results: Mutex<Vec<Option<Result<RaceResult, RaceError>>>> =
        Mutex::new((0..seeds.len()).map(|_| None).collect());
    std::thread::scope(|scope| {
        for _ in 0..jobs {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                let Some(&seed) = seeds.get(i) else { return };
                let mut c = cfg.clone();
                c.seed = seed;
                let r = run(&c);
                if let Ok(mut all) = results.lock() {
                    all[i] = Some(r);
                }
            });
        }
    });
    results
        .into_inner()
        .unwrap_or_default()
        .into_iter()
        .flatten()
        .collect()
}

/// Distribution of each scalar over the runs. A metric absent from a run (no lap, no opponent)
/// contributes nothing, so `n` says how many runs had it.
pub fn distribution(outcomes: &[&Outcome]) -> BTreeMap<String, Dist> {
    let mut vals: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for o in outcomes {
        for (k, v) in o.scalars() {
            vals.entry(k).or_default().push(v);
        }
    }
    vals.into_iter().map(|(k, v)| (k, Dist::of(v))).collect()
}
