//! `state_machine_node.py`: `class StateMachine` without ROS. Callbacks that compare against the
//! clock take `now`, and `step` is the timer body.

use crate::debug::{CacheDebug, DebugSnapshot, FreeDebug, FreeRecord, RecoverySlice, SpliniSlice};
use crate::params::{ParamError, ParamValue, PlannerSet, StateMachineParams, VehicleParams};
use crate::sectors::Sectors;
use crate::types::{Override, StateType, TransitionRecord, WpntSource};
use crate::velocity::{VelProfileRequest, VelocityPlanner};
use crate::waypoint_data::{CacheId, WaypointData};
use serde_yaml::{Mapping, Value};
use std::path::Path;
use std::sync::Arc;
use unicorn_core::math::{np_argmin, np_clip, py_max, py_mod, wrap_angle};
use unicorn_core::msgs::{Obstacle, Odom, OtWpntArray, Prediction, PredictionArray};
use unicorn_core::Wpnt;

/// `f110_msgs/WpntArray`; `unicorn_core::msgs` has only the `OTWpntArray` variant. The waypoints are
/// shared so a cache can hold a message without copying it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WpntArray {
    pub stamp: f64,
    pub wpnts: Arc<Vec<Wpnt>>,
}

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum StepError {
    /// The original blocks in `__init__` until these have arrived, so it never ticks without them.
    #[error("still waiting for {0}")]
    NotReady(&'static str),
    /// `int(cur_s / ...)` raises in the original and kills the node. The caller decides here.
    #[error("frenet s is not finite: {0}")]
    NonFinitePose(f64),
}

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum InputError {
    /// `glb_wpnts_cb` raises IndexError for fewer than 3 points (the last one is dropped as a
    /// duplicate of the first, and then two are needed for the spacing).
    #[error("global waypoints need at least 3 points, got {0}")]
    TooFewGlobalWaypoints(usize),
}

/// Everything one `step` publishes. Buffers are reused between ticks.
#[derive(Debug, Clone)]
pub struct StepOutput {
    /// `behavior_strategy.state` and `/state_machine`. Never LOSTLINE.
    pub state: StateType,
    /// After the empty-path fallback.
    pub local_wpnts_src: WpntSource,
    /// `local_waypoints` and `behavior_strategy.local_wpnts`.
    pub local_wpnts: Vec<Wpnt>,
    pub overtaking_targets: Vec<Obstacle>,
    pub trailing_targets: Vec<Obstacle>,
    /// Always false in the original.
    pub need_vel_planner: bool,
    /// `cur_volt < volt_threshold`: the `/emergency_marker` text marker was published.
    pub low_voltage: bool,
    /// `/ot_section_check`, once per `_check_ot_sector` call this tick (zero, one or more).
    pub ot_section_checks: Vec<bool>,
    /// Publish `Bool(true)` on `/save_start_traj`. The node receives its own message and must feed
    /// it to [`StateMachine::save_start_traj_cb`].
    pub publish_save_start_traj: bool,
    /// Call [`StateMachine::save_params_to_yaml`].
    pub save_params_requested: bool,
    /// The transition's return value; `None` when `decided_by` overrode the table.
    pub transition: Option<TransitionRecord>,
    pub decided_by: Option<Override>,
    /// The state before the transition, including a callback's switch to START.
    pub previous_state: StateType,
    /// Position of the `/state_marker` sphere, set on the first tick (`visualize_state`). Colour it
    /// with [`StateType::marker_color`]. `lap_analyser` reads this marker, so publish it always.
    pub state_marker_xy: [f64; 2],
    /// `/state_machine/debug`. `None` unless [`StateMachine::debug_snapshots`] is on.
    pub debug: Option<DebugSnapshot>,
}

/// The message slot `_check_latest_wpnts` reads. A slot, not a value, because a callback may have
/// replaced it, and it must be read at the time of the check.
#[derive(Debug, Clone, Copy)]
pub(crate) enum SourceSlot {
    Recovery,
    Avoidance,
    StaticAvoidance,
}

/// `int(x)`: truncates. Non-finite input raises in the original and saturates or gives 0 here.
pub(crate) fn trunc_i64(x: f64) -> i64 {
    x as i64
}

pub struct StateMachine {
    pub params: StateMachineParams,
    pub sectors: Sectors,
    pub vehicle: VehicleParams,
    /// Build the [`DebugSnapshot`] and per-obstacle free records on every tick. On by default,
    /// since the original always publishes them; turn off to skip that work.
    pub debug_snapshots: bool,
    velocity: Option<Box<dyn VelocityPlanner>>,

    // Copies taken at start-up. The original's parameter callback does not update these, so a live
    // change of `rate`, `n_loc_wpnts`, `track_length`, `volt_threshold` never reaches the logic.
    rate_hz: f64,
    pub(crate) n_loc_wpnts: usize,
    pub(crate) ot_planner: String,
    volt_threshold: f64,
    timetrials_only: bool,
    blended_recovery_grace_loops: i64,

    pub(crate) waypoints_dist: f64,
    pub(crate) wpnt_dist: f64,
    pub track_length: f64,
    pub max_s: f64,
    pub max_speed: f64,
    num_glb_wpnts: usize,
    pub(crate) num_ot_points: usize,
    pub(crate) cur_id_ot: i64,

    pub cur_s: f64,
    pub cur_d: f64,
    pub cur_vs: f64,
    /// x, y, yaw. Yaw is read only by `fix_heading_check`.
    current_position: Option<[f64; 3]>,
    pub cur_volt: f64,

    gb_wpnts: Option<WpntArray>,
    pub(crate) overtake_wpnts: Arc<Vec<Wpnt>>,
    overtake_received: bool,
    recovery_wpnts: Option<WpntArray>,
    recovery_plain: Option<WpntArray>,
    recovery_blended: Option<WpntArray>,
    avoidance_wpnts: Option<WpntArray>,
    static_avoidance_wpnts: Option<WpntArray>,
    start_candidate: WpntArray,

    pub(crate) caches: [WaypointData; 5],
    prev_src_cache: Option<CacheId>,

    obstacles: Vec<Obstacle>,
    pub(crate) obstacles_in_interest: Vec<Obstacle>,
    obstacles_prediction_id: Option<i32>,
    obstacles_prediction: Vec<Prediction>,
    prediction_dt: f64,

    // Stored as the original does; nothing reads them.
    pub ego_prediction: Vec<Prediction>,
    pub merger: Option<Vec<f32>>,
    pub force_trailing: bool,
    pub fail_trailing: bool,
    use_force_trailing: bool,

    pub ftg_counter: i64,
    ftg_disabled: bool,
    force_gbtrack_state: bool,
    pub overtaking_ttl_count: i64,
    pub(crate) overtaking_ttl_count_threshold: i64,
    pub blended_grace_count: i64,
    pub static_overtaking_mode: bool,
    save_start_traj_requested: bool,
    save_params_requested: bool,

    pub cur_state: StateType,
    pub(crate) local_wpnts_src: WpntSource,
    state_marker_xy: Option<[f64; 2]>,
    /// Calls where the velocity planner failed and the planner's speeds were kept. The original
    /// dies on these, so the node layer should log when this grows.
    pub vel_plan_failures: u64,

    pub(crate) splini_dbg: Option<SpliniSlice>,
    pub(crate) recovery_dbg: Option<RecoverySlice>,
    pub(crate) out: StepOutput,

    // Reused by update_velocity.
    vel_kappa: Vec<f64>,
    vel_el: Vec<f64>,
    vel_out: Vec<f64>,
}

impl StateMachine {
    /// `velocity` is `None` when the vehicle dynamics files are missing, which is the original's
    /// "velocity replanning degraded" mode: planner velocities pass through untouched.
    pub fn new(
        params: StateMachineParams,
        planners: PlannerSet,
        vehicle: VehicleParams,
        sectors: Sectors,
        velocity: Option<Box<dyn VelocityPlanner>>,
    ) -> Result<Self, ParamError> {
        if !(1..=200).contains(&params.rate) {
            return Err(ParamError::OutOfRange {
                name: "rate".into(),
                value: params.rate as f64,
                lo: 1.0,
                hi: 200.0,
            });
        }
        let rate_hz = params.rate as f64;
        let mut gb = WaypointData::new(planners.global_tracking, true);
        gb.is_gb_track_wpnts = true;
        let mut recovery = WaypointData::new(planners.recovery_planner, false);
        recovery.vel_planner_safety_factor = 0.5;
        let mut avoidance = WaypointData::new(planners.dynamic_avoidance_planner, false);
        avoidance.is_ot_wpnts = true;
        let mut static_avoidance = WaypointData::new(planners.static_avoidance_planner, false);
        static_avoidance.is_ot_wpnts = true;
        let start = WaypointData::new(planners.start_planner, false);
        Ok(Self {
            n_loc_wpnts: params.n_loc_wpnts,
            ot_planner: params.ot_planner.clone(),
            track_length: params.track_length,
            volt_threshold: params.volt_threshold,
            timetrials_only: params.timetrials_only,
            rate_hz,
            blended_recovery_grace_loops: trunc_i64(0.5 * rate_hz),
            overtaking_ttl_count_threshold: trunc_i64(params.overtaking_ttl_sec * rate_hz),
            ftg_disabled: !params.ftg_active,
            force_gbtrack_state: params.force_gbtrack,
            // Inverted at start-up but not on live update, as in the original; see the report.
            use_force_trailing: !params.use_force_trailing,
            params,
            sectors,
            vehicle,
            debug_snapshots: true,
            velocity,
            waypoints_dist: 0.1,
            wpnt_dist: 0.1,
            max_s: 0.0,
            max_speed: -1.0,
            num_glb_wpnts: 0,
            num_ot_points: 0,
            cur_id_ot: 1,
            cur_s: 0.0,
            cur_d: 0.0,
            cur_vs: 0.0,
            current_position: None,
            cur_volt: 11.69,
            gb_wpnts: None,
            overtake_wpnts: Arc::new(Vec::new()),
            overtake_received: false,
            recovery_wpnts: None,
            recovery_plain: None,
            recovery_blended: None,
            avoidance_wpnts: None,
            static_avoidance_wpnts: None,
            start_candidate: WpntArray::default(),
            caches: [gb, recovery, avoidance, static_avoidance, start],
            prev_src_cache: None,
            obstacles: Vec::new(),
            obstacles_in_interest: Vec::new(),
            obstacles_prediction_id: None,
            obstacles_prediction: Vec::new(),
            prediction_dt: 0.02,
            ego_prediction: Vec::new(),
            merger: None,
            force_trailing: false,
            fail_trailing: false,
            ftg_counter: 0,
            overtaking_ttl_count: 0,
            blended_grace_count: 0,
            static_overtaking_mode: false,
            save_start_traj_requested: false,
            save_params_requested: false,
            cur_state: StateType::GbTrack,
            local_wpnts_src: WpntSource::GbTrack,
            state_marker_xy: None,
            vel_plan_failures: 0,
            splini_dbg: None,
            recovery_dbg: None,
            out: StepOutput {
                state: StateType::GbTrack,
                local_wpnts_src: WpntSource::GbTrack,
                local_wpnts: Vec::new(),
                overtaking_targets: Vec::new(),
                trailing_targets: Vec::new(),
                need_vel_planner: false,
                low_voltage: false,
                ot_section_checks: Vec::new(),
                publish_save_start_traj: false,
                save_params_requested: false,
                transition: None,
                decided_by: None,
                previous_state: StateType::GbTrack,
                state_marker_xy: [0.0, 0.0],
                debug: None,
            },
            vel_kappa: Vec::new(),
            vel_el: Vec::new(),
            vel_out: Vec::new(),
        })
    }

    pub(crate) fn cache(&self, id: CacheId) -> &WaypointData {
        &self.caches[id as usize]
    }

    pub(crate) fn cache_mut(&mut self, id: CacheId) -> &mut WaypointData {
        &mut self.caches[id as usize]
    }

    /// Read access to a cache, for the node layer's logs and for tests.
    pub fn waypoint_data(&self, id: CacheId) -> &WaypointData {
        self.cache(id)
    }

    pub fn overtaking_ttl_threshold(&self) -> i64 {
        self.overtaking_ttl_count_threshold
    }

    /// `ftg_timer_sec * rate_hz`, compared against the FTG counter.
    pub fn ftg_threshold(&self) -> f64 {
        self.params.ftg_timer_sec * self.rate_hz
    }

    pub(crate) fn current_xy(&self) -> [f64; 2] {
        self.current_position
            .map_or([f64::NAN; 2], |p| [p[0], p[1]])
    }

    // ------------------------------------------------------------------------------- parameters

    /// `StateMachineParams.parameters_callback` for one parameter.
    pub fn set_param(&mut self, name: &str, value: ParamValue) -> Result<(), ParamError> {
        self.params.store(name, &value)?;
        match name {
            "overtaking_ttl_sec" => {
                // Uses the parameter's rate, unlike everything else, which keeps the start-up rate.
                self.overtaking_ttl_count_threshold =
                    trunc_i64(self.params.overtaking_ttl_sec * self.params.rate as f64);
            }
            "ftg_active" => self.ftg_disabled = !self.params.ftg_active,
            "force_GBTRACK" => self.force_gbtrack_state = self.params.force_gbtrack,
            "use_force_trailing" => self.use_force_trailing = self.params.use_force_trailing,
            "save_start_traj" if self.params.save_start_traj => {
                self.save_start_traj_requested = true;
            }
            "save_params" if self.params.save_params => {
                self.save_params_requested = true;
            }
            _ => {}
        }
        Ok(())
    }

    /// `save_params_to_yaml`, for [`StepOutput::save_params_requested`]. Other keys in the file are
    /// kept; comments are lost, as with `yaml.dump`.
    pub fn save_params_to_yaml(&self, path: impl AsRef<Path>) -> Result<(), ParamError> {
        let path = path.as_ref();
        let io = |source| ParamError::Io {
            path: path.display().to_string(),
            source,
        };
        let text = std::fs::read_to_string(path).map_err(io)?;
        let mut doc: Value = serde_yaml::from_str(&text)?;
        if !doc.is_mapping() {
            doc = Value::Mapping(Mapping::new());
        }
        let map = doc
            .as_mapping_mut()
            .ok_or_else(|| ParamError::Missing("yaml root".into()))?;
        let node = map
            .entry(Value::from("state_machine"))
            .or_insert_with(|| Value::Mapping(Mapping::new()));
        let node = node
            .as_mapping_mut()
            .ok_or_else(|| ParamError::Missing("state_machine".into()))?;
        let block = node
            .entry(Value::from("ros__parameters"))
            .or_insert_with(|| Value::Mapping(Mapping::new()));
        let block = block
            .as_mapping_mut()
            .ok_or_else(|| ParamError::Missing("ros__parameters".into()))?;
        let p = &self.params;
        let values: [(&str, Value); 12] = [
            ("lateral_width_gb_m", p.lateral_width_gb_m.into()),
            ("lateral_width_ot_m", p.lateral_width_ot_m.into()),
            ("overtaking_ttl_sec", p.overtaking_ttl_sec.into()),
            ("splini_hyst_timer_sec", p.splini_hyst_timer_sec.into()),
            ("splini_ttl", p.splini_ttl.into()),
            ("pred_splini_ttl", p.pred_splini_ttl.into()),
            ("emergency_break_horizon", p.emergency_break_horizon.into()),
            ("ftg_speed_mps", p.ftg_speed_mps.into()),
            ("ftg_timer_sec", p.ftg_timer_sec.into()),
            ("ftg_active", p.ftg_active.into()),
            ("force_GBTRACK", p.force_gbtrack.into()),
            ("save_params", false.into()),
        ];
        for (k, v) in values {
            block.insert(Value::from(k), v);
        }
        let out = serde_yaml::to_string(&doc)?;
        std::fs::write(path, out).map_err(io)
    }

    /// `_sector_param_event_cb`.
    pub fn sector_param_event(&mut self, node: &str, changed: &[(String, ParamValue)]) {
        self.sectors.param_event(node, changed);
    }

    // -------------------------------------------------------------------------------- callbacks

    /// `/save_start_traj`. The only way into START.
    pub fn save_start_traj_cb(&mut self, now: f64) {
        if self.start_candidate.wpnts.is_empty() {
            return;
        }
        let sf = self.cache(CacheId::Start).vel_planner_safety_factor;
        let mut candidate = std::mem::take(&mut self.start_candidate);
        self.update_velocity(Arc::make_mut(&mut candidate.wpnts).as_mut_slice(), sf);
        self.cache_mut(CacheId::Start)
            .initialize_traj(&candidate, now);
        self.start_candidate = candidate;
        self.cur_state = StateType::Start;
    }

    /// `/vesc/sensors/core`, `state.voltage_input`. Subscribed only when `sim` is false.
    pub fn vesc_state_cb(&mut self, voltage_input: f64) {
        self.cur_volt = voltage_input;
    }

    /// `/planner/recovery/wpnts`.
    pub fn recovery_wpnts_cb(&mut self, mut msg: WpntArray, now: f64) {
        if !msg.wpnts.is_empty() {
            let sf = self.cache(CacheId::Recovery).vel_planner_safety_factor;
            self.update_velocity(Arc::make_mut(&mut msg.wpnts).as_mut_slice(), sf);
        }
        self.recovery_plain = Some(msg);
        self.select_recovery_source(now);
    }

    /// `/planner/ot_blended_recovery/wpnts`.
    pub fn ot_blended_recovery_cb(&mut self, mut msg: WpntArray, now: f64) {
        if !msg.wpnts.is_empty() {
            let sf = self.cache(CacheId::Recovery).vel_planner_safety_factor;
            self.update_velocity(Arc::make_mut(&mut msg.wpnts).as_mut_slice(), sf);
        }
        self.recovery_blended = Some(msg);
        self.select_recovery_source(now);
    }

    /// Runs on recovery messages only, so the grace window is sampled at message arrival.
    fn select_recovery_source(&mut self, now: f64) {
        if self.cache(CacheId::Recovery).frozen {
            return;
        }
        let allow_blended = self.cur_state == StateType::Overtake || self.blended_grace_count > 0;
        let threshold = self.cache(CacheId::Recovery).params.latest_threshold;
        let use_blended = allow_blended
            && self
                .recovery_blended
                .as_ref()
                .is_some_and(|b| !b.wpnts.is_empty() && now - b.stamp <= threshold);
        self.recovery_wpnts = if use_blended {
            self.recovery_blended.clone()
        } else {
            self.recovery_plain.clone()
        };
    }

    /// `/planner/avoidance/otwpnts`.
    pub fn avoidance_cb(&mut self, msg: OtWpntArray) {
        let msg = self.prepared_ot(msg, CacheId::Avoidance);
        self.avoidance_wpnts = Some(msg);
    }

    /// `/planner/avoidance/static_otwpnts`.
    pub fn static_avoidance_cb(&mut self, msg: OtWpntArray) {
        let msg = self.prepared_ot(msg, CacheId::StaticAvoidance);
        self.static_avoidance_wpnts = Some(msg);
    }

    fn prepared_ot(&mut self, msg: OtWpntArray, id: CacheId) -> WpntArray {
        let mut wpnts = msg.wpnts;
        if !wpnts.is_empty() {
            let sf = self.cache(id).vel_planner_safety_factor;
            self.update_velocity(&mut wpnts, sf);
        }
        WpntArray {
            stamp: msg.stamp,
            wpnts: Arc::new(wpnts),
        }
    }

    /// `/planner/start_wpnts`.
    pub fn start_wpnts_cb(&mut self, msg: OtWpntArray) {
        if !msg.wpnts.is_empty() {
            self.start_candidate = WpntArray {
                stamp: msg.stamp,
                wpnts: Arc::new(msg.wpnts),
            };
        }
    }

    /// `/global_waypoints/overtaking`. The original also fits splines here that nothing reads.
    pub fn overtake_cb(&mut self, wpnts: Vec<Wpnt>) {
        self.num_ot_points = wpnts.len();
        self.overtake_wpnts = Arc::new(wpnts);
        self.overtake_received = true;
    }

    /// `/global_waypoints_scaled`.
    pub fn glb_wpnts_cb(&mut self, mut msg: WpntArray) -> Result<(), InputError> {
        let wpnts = Arc::make_mut(&mut msg.wpnts);
        if wpnts.len() < 3 {
            return Err(InputError::TooFewGlobalWaypoints(wpnts.len()));
        }
        // The last point's s is the loop length and the point itself repeats the first.
        let track_len = wpnts.last().map_or(0.0, |w| w.s_m);
        wpnts.pop();
        self.num_glb_wpnts = wpnts.len();
        self.n_loc_wpnts = self.n_loc_wpnts.min(self.num_glb_wpnts / 2);
        self.max_s = wpnts.last().map_or(0.0, |w| w.s_m);
        if track_len > 1.0 {
            self.track_length = track_len;
        }
        self.wpnt_dist = wpnts[1].s_m - wpnts[0].s_m;
        self.gb_wpnts = Some(msg);
        Ok(())
    }

    /// `/global_waypoints`.
    pub fn glb_wpnts_og_cb(&mut self, wpnts: &[Wpnt]) {
        if self.max_speed == -1.0 {
            if let Some(first) = wpnts.first() {
                // Python's max(): a later value replaces only when strictly greater.
                self.max_speed = wpnts.iter().fold(first.vx_mps, |m, w| py_max(m, w.vx_mps));
            }
        }
    }

    /// `/tracking/obstacles`. The interest filter uses `cur_s` at message arrival.
    pub fn obstacle_perception_cb(&mut self, obstacles: Vec<Obstacle>) {
        if self.timetrials_only {
            return;
        }
        self.obstacles_in_interest.clear();
        for obs in &obstacles {
            let gap = py_mod(obs.s_start - self.cur_s, self.track_length);
            if gap < self.params.interest_horizon_m {
                self.obstacles_in_interest.push(obs.clone());
            }
        }
        self.obstacles = obstacles;
    }

    /// `/mpc_controller/ego_prediction`.
    pub fn ego_prediction_cb(&mut self, msg: PredictionArray) {
        self.ego_prediction = msg.predictions;
    }

    /// `/opponent_prediction/obstacles_pred`.
    pub fn obstacle_prediction_cb(&mut self, msg: PredictionArray) {
        if msg.predictions.is_empty() {
            self.obstacles_prediction.clear();
        } else {
            self.obstacles_prediction_id = Some(msg.id);
            self.obstacles_prediction = msg.predictions;
            if msg.dt > 0.0 {
                self.prediction_dt = msg.dt;
            }
        }
    }

    /// `/car_state/odom_frenet`: `x` is s, `y` is d, `vx` is vs.
    pub fn frenet_pose_cb(&mut self, frenet: &Odom) {
        self.cur_s = frenet.x;
        self.cur_d = frenet.y;
        self.cur_vs = frenet.vx;
        if self.num_ot_points != 0 {
            self.cur_id_ot = self.find_nearest_ot_s();
        }
    }

    /// `/car_state/odom`.
    pub fn odom_cb(&mut self, odom: &Odom) {
        self.current_position = Some([odom.x, odom.y, odom.yaw]);
    }

    /// `/planner/avoidance/merger`.
    pub fn merger_cb(&mut self, data: Vec<f32>) {
        self.merger = Some(data);
    }

    /// `/opponent_prediction/force_trailing`.
    pub fn force_trailing_cb(&mut self, data: bool) {
        self.force_trailing = data && self.use_force_trailing;
    }

    /// `planner/avoidance/fail_trailing`.
    pub fn fail_trailing_cb(&mut self, data: bool) {
        self.fail_trailing = data;
    }

    fn find_nearest_ot_s(&self) -> i64 {
        let n = self.num_ot_points as i64;
        let cur_s = self.cur_s;
        let id = self.cur_id_ot;
        let idx = |k: i64| (id - 5 + k).rem_euclid(n) as usize;
        let chosen = np_argmin((0..10).map(|k| (cur_s - self.overtake_wpnts[idx(k)].s_m).abs()))
            .unwrap_or(0);
        idx(chosen as i64) as i64
    }

    // ------------------------------------------------------------------------------- conditions

    fn check_only_ftg_zone(&self) -> bool {
        let v = self.cur_s / self.waypoints_dist;
        self.sectors
            .only_ftg_zones
            .iter()
            .any(|z| z[0] <= v && v <= z[1])
    }

    pub(crate) fn check_close_to_raceline(&self, threshold_m: Option<f64>) -> bool {
        self.cur_d.abs() < threshold_m.unwrap_or(self.params.gb_ego_width_m)
    }

    /// `_check_close_to_raceline_heading(20)`. The original compares `cur_d`, not the heading,
    /// against 20 degrees in radians, and nothing calls the path that looks at the heading. With
    /// `fix_heading_check` this compares the wrapped heading error with those 20 degrees.
    fn check_close_to_raceline_heading_20(&self) -> bool {
        let threshold = 20.0_f64.to_radians();
        if !self.params.fix_heading_check {
            return self.cur_d.abs() < threshold;
        }
        // The same waypoint choice as the original's `cloest_wpnt_idx`.
        let list = &self.cache(CacheId::Gb).list;
        let index =
            trunc_i64(self.cur_s / self.waypoints_dist).rem_euclid(list.len().max(1) as i64);
        match (list.get(index as usize), self.current_position) {
            (Some(w), Some(p)) => wrap_angle(p[2] - w.psi_rad).abs() < threshold,
            _ => false,
        }
    }

    /// `_check_close_to_raceline(0.05) * _check_close_to_raceline_heading(20)`.
    pub(crate) fn close_and_heading(&self) -> bool {
        self.check_close_to_raceline(Some(0.05)) && self.check_close_to_raceline_heading_20()
    }

    fn check_ot_sector(&mut self) -> bool {
        let v = self.cur_s / self.waypoints_dist;
        let inside = self
            .sectors
            .overtake_zones
            .iter()
            .any(|z| z[0] <= v && v <= z[1]);
        self.out.ot_section_checks.push(inside);
        inside
    }

    /// The original's `threshold_m` argument is ignored, so it is not taken here.
    fn check_getting_closer(&self) -> bool {
        self.obstacles_in_interest
            .first()
            .is_some_and(|o| self.cur_vs - o.vs > -0.5)
    }

    pub(crate) fn check_enemy_in_front(&self) -> bool {
        self.obstacles
            .iter()
            .any(|o| py_mod(o.s_start - self.cur_s, self.track_length) < self.params.gb_horizon_m)
    }

    pub(crate) fn check_latest_wpnts(&mut self, slot: SourceSlot, id: CacheId, now: f64) -> bool {
        let data = self.cache(id);
        if data.frozen {
            return data.is_init && self.check_on_spline(id);
        }
        let threshold = data.params.latest_threshold;
        let src = match slot {
            SourceSlot::Recovery => &self.recovery_wpnts,
            SourceSlot::Avoidance => &self.avoidance_wpnts,
            SourceSlot::StaticAvoidance => &self.static_avoidance_wpnts,
        };
        match src {
            Some(msg) if !msg.wpnts.is_empty() && now - msg.stamp <= threshold => {}
            _ => return false,
        }
        // A cheap Arc clone: `initialize_traj` borrows the cache mutably.
        let msg = src.clone();
        if let Some(msg) = msg {
            self.cache_mut(id).initialize_traj(&msg, now);
        }
        self.check_on_spline(id)
    }

    pub(crate) fn check_ftg(&mut self) -> bool {
        if self.ftg_disabled {
            return false;
        }
        if matches!(self.cur_state, StateType::Trailing | StateType::Attack)
            && self.cur_vs < self.params.ftg_speed_mps
        {
            self.ftg_counter += 1;
        } else {
            self.ftg_counter = 0;
        }
        self.ftg_counter as f64 > self.ftg_threshold()
    }

    pub(crate) fn check_on_spline(&self, id: CacheId) -> bool {
        let data = self.cache(id);
        if !data.is_init {
            return false;
        }
        let last_s = data.list.last().map_or(f64::NAN, |w| w.s_m);
        let gap = py_mod(last_s - self.cur_s, self.track_length);
        let min_dist = data.min_distance(self.current_xy());
        gap > data.params.on_spline_front_horizon_thres_m
            && min_dist < data.params.on_spline_min_dist_thres_m
    }

    pub(crate) fn check_free_frenet(&mut self, id: CacheId) -> bool {
        let mut is_free = true;
        let mut closest: Option<usize> = None;
        let mut min_gap = 2.0_f64;
        let debug = self.debug_snapshots;
        let mut dbg = if debug {
            let mut d = self.cache_mut(id).free_dbg.take().unwrap_or_default();
            d.obs.clear();
            Some(d)
        } else {
            None
        };

        let data = self.cache(id);
        let p = data.params;
        let length = self.vehicle.length;
        let ego_half = self.params.gb_ego_width_m / 2.0;
        if let Some(d) = dbg.as_mut() {
            d.is_init = data.is_init;
            d.n_obs = self.obstacles_in_interest.len();
        }

        if data.is_init {
            let last_s = data.array.last().map_or(f64::NAN, |a| a[2]);
            let max_gap = py_mod(last_s - self.cur_s, self.max_s);
            let predictions = &self.obstacles_prediction;
            let nearest_d = |s: f64| -> f64 {
                let i = np_argmin(data.array.iter().map(|a| (a[2] - s).abs())).unwrap_or(0);
                // The global cache's list and array can differ in length after a new global
                // message of another size. The original raises IndexError in that case.
                data.list.get(i).map_or(0.0, |w| w.d_m)
            };
            for (k, obs) in self.obstacles_in_interest.iter().enumerate() {
                let obs_s = obs.s_center;
                let gap = py_mod(obs_s - self.cur_s, self.max_s);
                let scaling = np_clip(gap / p.free_scaling_reference_distance_m, 0.0, 1.0);
                let mut blocked = false;
                let branch;
                let mut free_dist_rec = None;
                let (mut pred_n, mut pred_id, mut pred_len) = (None, None, None);

                let geom = |ot_d: f64, obs_d: f64| (ot_d - obs_d).abs() - obs.size / 2.0 - ego_half;
                if obs.is_static {
                    if !data.is_closed && gap > max_gap {
                        branch = "static/beyond_path";
                        blocked = true;
                    } else if gap < p.max_horizon {
                        let ot_d = if data.is_gb_track_wpnts {
                            0.0
                        } else {
                            nearest_d(obs_s)
                        };
                        let free_dist = geom(ot_d, obs.d_center);
                        branch = "static/geom";
                        free_dist_rec = Some(free_dist);
                        blocked = free_dist < p.lateral_width_m * scaling;
                    } else {
                        branch = "static/gap>=max_horizon";
                    }
                } else if !predictions.is_empty() && self.obstacles_prediction_id == Some(obs.id) {
                    branch = "dyn/pred";
                    let relative_vs = self.cur_vs - obs.vs;
                    let clip_vs = py_max(relative_vs, self.params.overtake_min_closing_mps);
                    let ttc = (gap - length) / clip_vs;
                    let tt0 = (gap + 0.3 * length) / clip_vs;
                    let len = predictions.len();
                    let (mut start, mut end) = (0usize, len);
                    if data.is_ot_wpnts {
                        if ttc > 0.0 {
                            start = ((ttc / self.prediction_dt) as usize).min(len);
                        }
                        if tt0 > 0.0 {
                            end = ((tt0 / self.prediction_dt) as usize).min(len);
                        }
                    }
                    let mut worst: Option<f64> = None;
                    for pred in predictions.get(start..end).unwrap_or(&[]) {
                        let free_dist = geom(nearest_d(pred.pred_s), pred.pred_d);
                        // `worst_fd is None or free_dist < worst_fd`.
                        if worst.is_none_or(|w| free_dist < w) {
                            worst = Some(free_dist);
                        }
                        if free_dist < p.lateral_width_m * scaling {
                            blocked = true;
                        }
                    }
                    free_dist_rec = worst;
                    pred_n = Some(end as i64 - start as i64);
                } else {
                    pred_id = Some(self.obstacles_prediction_id);
                    pred_len = Some(predictions.len());
                    if !data.is_closed && gap > max_gap {
                        branch = "dyn/nopred/beyond_path";
                        blocked = true;
                    } else if gap < p.max_horizon {
                        let ot_d = if data.is_gb_track_wpnts {
                            0.0
                        } else {
                            nearest_d(obs_s)
                        };
                        let free_dist = geom(ot_d, obs.d_center);
                        branch = "dyn/nopred (id_mismatch or empty)";
                        free_dist_rec = Some(free_dist);
                        blocked = free_dist < p.lateral_width_m * scaling;
                    } else {
                        branch = "dyn/nopred/gap>=max_horizon";
                    }
                }

                if blocked {
                    is_free = false;
                    if closest.is_none() || min_gap > gap {
                        closest = Some(k);
                        min_gap = gap;
                    }
                }
                if let Some(d) = dbg.as_mut() {
                    d.obs.push(FreeRecord {
                        id: obs.id,
                        is_static: obs.is_static,
                        gap,
                        d: obs.d_center,
                        branch,
                        free_dist: free_dist_rec,
                        blocked,
                        pred_n,
                        pred_id: pred_id.flatten(),
                        pred_len,
                    });
                }
            }
        } else {
            // Only "blocked" for the avoidance caches. Reads as free for recovery although the
            // original's comment says otherwise. Unreachable in practice, see the report.
            is_free = !data.is_ot_wpnts;
        }

        let target = closest.map(|k| self.obstacles_in_interest[k].clone());
        let data = self.cache_mut(id);
        if let Some(mut d) = dbg {
            d.is_free = is_free;
            data.free_dbg = Some(d);
        }
        data.closest_target = target;
        data.closest_gap = Some(min_gap);
        is_free
    }

    pub(crate) fn check_free_cartesian(&mut self, id: CacheId) -> bool {
        let mut is_free = true;
        let mut closest: Option<usize> = None;
        let mut min_gap: Option<f64> = None;
        let data = self.cache(id);
        let p = data.params;
        if data.is_init {
            for (k, obs) in self.obstacles_in_interest.iter().enumerate() {
                let gap = py_mod(obs.s_center - self.cur_s, self.max_s);
                if gap < p.max_horizon || p.min_horizon < gap - self.max_s {
                    let min_dist = data.min_distance([obs.x_m, obs.y_m]);
                    let free_dist = min_dist - obs.size / 2.0 - self.params.gb_ego_width_m / 2.0;
                    let scaling = np_clip(gap / p.free_scaling_reference_distance_m, 0.0, 1.0);
                    if free_dist < p.lateral_width_m * scaling {
                        is_free = false;
                        if closest.is_none() || min_gap.is_some_and(|m| m > gap) {
                            closest = Some(k);
                            min_gap = Some(gap);
                        }
                    }
                }
            }
        }
        let target = closest.map(|k| self.obstacles_in_interest[k].clone());
        let data = self.cache_mut(id);
        data.closest_target = target;
        data.closest_gap = min_gap;
        is_free
    }

    fn src_cache(&self, src: WpntSource) -> Option<CacheId> {
        match src {
            WpntSource::Overtake => Some(if self.static_overtaking_mode {
                CacheId::StaticAvoidance
            } else {
                CacheId::Avoidance
            }),
            WpntSource::Recovery => Some(CacheId::Recovery),
            WpntSource::GbTrack | WpntSource::Start | WpntSource::FtgOnly => None,
        }
    }

    fn expire_stale_cache(&mut self, id: CacheId, ttl_sec: f64, now: f64) {
        if !self.cache(id).is_init || self.src_cache(self.local_wpnts_src) == Some(id) {
            return;
        }
        let data = self.cache_mut(id);
        if let Some(last) = data.last_init_sec {
            if now - last > ttl_sec {
                data.is_init = false;
                data.closest_target = None;
            }
        }
    }

    fn check_availability(&mut self, slot: SourceSlot, id: CacheId, now: f64) -> bool {
        let data = self.cache(id);
        // `stamp` is None only for a cache that was never initialized. The original would raise
        // here, but every state that reaches this has initialized its cache.
        let Some(stamp) = data.stamp else {
            return false;
        };
        let age = now - stamp;
        let (killing, hyst) = (data.params.killing_timer_sec, data.params.hyst_timer_sec);
        if age > killing {
            self.cache_mut(id).is_init = false;
            return self.check_latest_wpnts(slot, id, now);
        }
        if age > hyst && self.check_latest_wpnts(slot, id, now) {
            return true;
        }
        if !self.check_on_spline(id) {
            return self.check_latest_wpnts(slot, id, now);
        }
        true
    }

    pub(crate) fn check_sustainability(&mut self, slot: SourceSlot, id: CacheId, now: f64) -> bool {
        self.check_availability(slot, id, now) && self.check_free_frenet(id)
    }

    pub(crate) fn check_overtaking_mode(&mut self, now: f64) -> bool {
        if self.check_ot_sector()
            && self.check_getting_closer()
            && self.check_latest_wpnts(SourceSlot::Avoidance, CacheId::Avoidance, now)
            && self.check_free_frenet(CacheId::Avoidance)
        {
            self.static_overtaking_mode = false;
            true
        } else {
            false
        }
    }

    pub(crate) fn check_static_overtaking_mode(&mut self, now: f64) -> bool {
        if self.cur_vs < 3.0
            && self.check_getting_closer()
            && self.check_latest_wpnts(SourceSlot::StaticAvoidance, CacheId::StaticAvoidance, now)
            && self.check_free_frenet(CacheId::StaticAvoidance)
        {
            self.static_overtaking_mode = true;
            true
        } else {
            false
        }
    }

    pub(crate) fn check_overtaking_mode_sustainability(&mut self, now: f64) -> bool {
        if self.static_overtaking_mode {
            self.check_sustainability(SourceSlot::StaticAvoidance, CacheId::StaticAvoidance, now)
        } else {
            self.check_sustainability(SourceSlot::Avoidance, CacheId::Avoidance, now)
        }
    }

    // -------------------------------------------------------------------------------- velocity

    /// `update_velocity`: replans speeds on a planner path through the seam, then derives `ax_mps2`
    /// as `tph.calc_ax_profile(eq_length_output=False)` does.
    fn update_velocity(&mut self, wpnts: &mut [Wpnt], safety_factor: f64) {
        let Some(gb) = self.gb_wpnts.as_ref() else {
            return;
        };
        if self.velocity.is_none() || wpnts.len() < 3 {
            return;
        }
        self.vel_kappa.clear();
        self.vel_kappa.extend(wpnts.iter().map(|w| w.kappa_radpm));
        self.vel_el.clear();
        self.vel_el.extend(wpnts.windows(2).map(|p| {
            let (dx, dy) = (p[1].x_m - p[0].x_m, p[1].y_m - p[0].y_m);
            (dx * dx + dy * dy).sqrt()
        }));
        let bad_el = self.vel_el.iter().any(|e| *e <= 1e-6 || !e.is_finite());
        if bad_el || self.vel_kappa.iter().any(|k| !k.is_finite()) {
            return;
        }
        let last_s = wpnts.last().map_or(0.0, |w| w.s_m);
        let glb_len = gb.wpnts.len() as i64;
        if glb_len == 0 {
            return;
        }
        let glb_idx = trunc_i64(last_s / self.wpnt_dist).rem_euclid(glb_len) as usize;
        let v_end = gb.wpnts[glb_idx].vx_mps;
        let req = VelProfileRequest {
            kappa: &self.vel_kappa,
            el_lengths: &self.vel_el,
            v_start: self.cur_vs,
            v_end,
            safety_factor,
        };
        self.vel_out.clear();
        let Some(planner) = self.velocity.as_mut() else {
            return;
        };
        // An exception from calc_vel_profile kills the original; here the planner's speeds stay.
        if planner.calc_vel_profile(&req, &mut self.vel_out).is_err()
            || self.vel_out.len() != wpnts.len()
        {
            self.vel_plan_failures += 1;
            return;
        }
        for (w, v) in wpnts.iter_mut().zip(&self.vel_out) {
            w.vx_mps = *v;
        }
        let mut last_ax = 0.0;
        for (i, el) in self.vel_el.iter().enumerate() {
            let (v0, v1) = (self.vel_out[i], self.vel_out[i + 1]);
            last_ax = (v1 * v1 - v0 * v0) / (2.0 * el);
            wpnts[i].ax_mps2 = last_ax;
        }
        if let Some(w) = wpnts.last_mut() {
            w.ax_mps2 = last_ax;
        }
    }

    // ------------------------------------------------------------------------------------ step

    fn get_overtaking_target(&mut self) {
        self.out.overtaking_targets.clear();
        let target = self
            .cache(CacheId::Gb)
            .closest_target
            .as_ref()
            .or(self.cache(CacheId::Recovery).closest_target.as_ref())
            .cloned();
        self.out.overtaking_targets.extend(target);
    }

    /// `get_farthest_target`; the source is returned unchanged in the original.
    fn get_trailing_target(&mut self) {
        self.out.trailing_targets.clear();
        let id = match self.local_wpnts_src {
            WpntSource::GbTrack => CacheId::Gb,
            WpntSource::Recovery => CacheId::Recovery,
            WpntSource::Overtake | WpntSource::Start | WpntSource::FtgOnly => return,
        };
        let target = self.cache(id).closest_target.clone();
        self.out.trailing_targets.extend(target);
    }

    /// `loop()`, the timer body at `rate` Hz.
    pub fn step(&mut self, now: f64) -> Result<&StepOutput, StepError> {
        if self.current_position.is_none() {
            return Err(StepError::NotReady("/car_state/odom"));
        }
        // A clone of the Arc, not of the waypoints.
        let Some(gb) = self.gb_wpnts.clone() else {
            return Err(StepError::NotReady("/global_waypoints_scaled"));
        };
        if !self.overtake_received {
            return Err(StepError::NotReady("/global_waypoints/overtaking"));
        }
        if !self.cur_s.is_finite() {
            return Err(StepError::NonFinitePose(self.cur_s));
        }

        self.splini_dbg = None;
        self.recovery_dbg = None;
        self.out.ot_section_checks.clear();
        self.out.publish_save_start_traj = std::mem::take(&mut self.save_start_traj_requested);
        if self.out.publish_save_start_traj {
            self.params.save_start_traj = false;
        }
        self.out.save_params_requested = std::mem::take(&mut self.save_params_requested);
        if self.out.save_params_requested {
            self.params.save_params = false;
        }

        // update_waypoints
        let gb_cache = self.cache_mut(CacheId::Gb);
        if !gb_cache.is_init {
            gb_cache.initialize_traj(&gb, now);
        } else {
            gb_cache.list = gb.wpnts;
        }

        for c in &mut self.caches {
            c.closest_target = None;
        }
        self.expire_stale_cache(CacheId::Avoidance, 2.0, now);
        self.expire_stale_cache(CacheId::StaticAvoidance, 2.0, now);
        self.expire_stale_cache(CacheId::Recovery, 2.0, now);

        self.out.low_voltage = self.cur_volt < self.volt_threshold;
        self.out.previous_state = self.cur_state;
        self.out.transition = None;
        self.out.decided_by = None;

        if self.force_gbtrack_state {
            self.cur_state = StateType::GbTrack;
            self.local_wpnts_src = WpntSource::GbTrack;
            self.out.decided_by = Some(Override::ForceGbTrack);
        } else if self.check_only_ftg_zone() {
            self.cur_state = StateType::FtgOnly;
            self.local_wpnts_src = WpntSource::FtgOnly;
            self.out.decided_by = Some(Override::FtgZone);
        } else {
            let r = self.run_transition(now);
            self.cur_state = r.state;
            self.local_wpnts_src = r.src;
            self.out.transition = Some(r);
        }

        if self.cur_state == StateType::Trailing {
            self.get_trailing_target();
        } else {
            self.out.trailing_targets.clear();
        }
        self.get_overtaking_target();

        // Rule 2: drop the cache of a source we just left.
        let cur_src_cache = self.src_cache(self.local_wpnts_src);
        if let Some(prev) = self.prev_src_cache {
            if Some(prev) != cur_src_cache {
                let c = self.cache_mut(prev);
                c.is_init = false;
                c.closest_target = None;
            }
        }
        self.prev_src_cache = cur_src_cache;

        // _hold_recovery_freeze
        let frozen = self.local_wpnts_src == WpntSource::Recovery;
        self.cache_mut(CacheId::Recovery).frozen = frozen;

        if self.cur_state == StateType::Overtake {
            self.blended_grace_count = self.blended_recovery_grace_loops;
        } else if self.blended_grace_count > 0 {
            self.blended_grace_count -= 1;
        }

        self.fill_local_wpnts(self.local_wpnts_src);
        // Never publish an empty path: only the path source changes, not the state.
        if self.out.local_wpnts.is_empty() {
            self.local_wpnts_src = WpntSource::GbTrack;
            self.fill_local_wpnts(WpntSource::GbTrack);
        }

        if self.debug_snapshots {
            self.fill_debug(now);
        } else {
            self.out.debug = None;
        }

        if self.cur_state == StateType::LostLine {
            self.cur_state = StateType::GbTrack;
        }

        self.out.state_marker_xy = self.state_marker_xy();
        self.out.state = self.cur_state;
        self.out.local_wpnts_src = self.local_wpnts_src;
        self.out.need_vel_planner = false;

        if !matches!(self.cur_state, StateType::Trailing | StateType::Attack) {
            self.ftg_counter = 0;
        }
        Ok(&self.out)
    }

    /// The fixed position `visualize_state` computes once: beside the first waypoint, on its left.
    fn state_marker_xy(&mut self) -> [f64; 2] {
        if let Some(xy) = self.state_marker_xy {
            return xy;
        }
        let list = &self.cache(CacheId::Gb).list;
        let xy = match (list.first(), list.get(1)) {
            (Some(a), Some(b)) => {
                let (nx, ny) = (b.y_m - a.y_m, a.x_m - b.x_m);
                let scale = 1.25 * a.d_left / (nx * nx + ny * ny).sqrt();
                [a.x_m - nx * scale, a.y_m - ny * scale]
            }
            _ => [0.0, 0.0],
        };
        self.state_marker_xy = Some(xy);
        xy
    }

    /// Centre of the raceline, where the "BATTERY TOO LOW!!!" text marker goes.
    pub fn raceline_mean_xy(&self) -> [f64; 2] {
        let list = &self.cache(CacheId::Gb).list;
        let n = list.len() as f64;
        [
            list.iter().map(|w| w.x_m).sum::<f64>() / n,
            list.iter().map(|w| w.y_m).sum::<f64>() / n,
        ]
    }

    fn cache_debug(&self, id: CacheId, topic: &Option<WpntArray>, now: f64) -> CacheDebug {
        let c = self.cache(id);
        CacheDebug {
            topic_s: topic.as_ref().and_then(|t| t.wpnts.first()).map(|w| w.s_m),
            cache_s: c.list.first().map(|w| w.s_m),
            cache_last_s: c.list.last().map(|w| w.s_m),
            cache_age: c.stamp.map(|s| now - s),
            reinit_age: c.last_init_sec.map(|s| now - s),
            reinit_count: c.init_count,
            is_init: c.is_init,
        }
    }

    fn fill_debug(&mut self, now: f64) {
        let first_s = self.out.local_wpnts.first().map(|w| w.s_m);
        let start_gap_m = match first_s {
            // `self.track_length` is falsy only at 0.0.
            Some(f) if self.track_length != 0.0 => {
                let ds = py_mod(f - self.cur_s, self.track_length);
                let other = self.track_length - ds;
                Some(if other < ds { other } else { ds })
            }
            _ => None,
        };
        let snapshot = DebugSnapshot {
            t: now,
            src: self.local_wpnts_src.as_str(),
            state: self.cur_state.as_str(),
            cur_s: self.cur_s,
            cur_d: self.cur_d,
            cur_vs: self.cur_vs,
            close_to_raceline: self.close_and_heading(),
            n_obs: self.obstacles_in_interest.len(),
            local_first_s: first_s,
            local_last_s: self.out.local_wpnts.last().map(|w| w.s_m),
            local_n: self.out.local_wpnts.len(),
            start_gap_m,
            recovery: self.cache_debug(CacheId::Recovery, &self.recovery_wpnts, now),
            avoidance: self.cache_debug(CacheId::Avoidance, &self.avoidance_wpnts, now),
            splini_slice: self.splini_dbg,
            recovery_slice: self.recovery_dbg,
            gb_free: self.cache(CacheId::Gb).free_dbg.clone(),
            recovery_free: self.cache(CacheId::Recovery).free_dbg.clone(),
        };
        self.out.debug = Some(snapshot);
    }

    /// The current `FreeDebug` of a cache, for tests.
    pub fn free_debug(&self, id: CacheId) -> Option<&FreeDebug> {
        self.cache(id).free_dbg.as_ref()
    }
}
