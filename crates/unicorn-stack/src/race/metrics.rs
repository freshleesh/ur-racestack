//! Everything a run measures. See `docs/reports/unicorn-stack-race.md` for the definitions.
//!
//! [`Outcome`] depends only on the simulated run, so it is bit-identical for the same seed.
//! [`Timing`] holds wall-clock measurements and is kept apart so that determinism can be tested.

use crate::timetrial::Stats;
use serde::Serialize;
use std::collections::BTreeMap;
use unicorn_core::msgs::Obstacle;

/// Length of the simulated ego car, `dynamics.yaml` `length`. Also the margin of an overtake.
pub const CAR_LENGTH: f64 = 0.58;
/// How long the ego must stay ahead for a pass to count.
pub const OVERTAKE_HOLD_S: f64 = 1.0;
/// A track is associated with a true object within this distance of it.
pub const ASSOC_RADIUS_M: f64 = 1.0;
/// `GymBridge._check_collision`: ego half length plus half the obstacle's `size`.
pub const EGO_HALF: f64 = 0.29;

pub const OVERTAKE_DEFINITION: &str = "rel = ego_progress - opp_progress on unwrapped Frenet s, sampled at 40 Hz, ground truth. \
Target k starts at 0 for an opponent ahead. A pass is armed once rel < k*L - car_length and completes when rel > k*L + car_length \
and rel stays above k*L for 1.0 s (or until the run ends). L is the track length. Completing increments k; \
rel falling below (k-1)*L decrements it and counts as passed_back. Clean: no opponent contact and no respawn while armed. \
by_overtake_state: state machine in OVERTAKE when rel crossed k*L. crossed_finish_line: ego within 5 m of s=0 when rel crossed k*L.";

#[derive(Debug, Clone, Default, Serialize)]
pub struct LapMetrics {
    pub completed: usize,
    /// Lap 1 starts when the ego first exceeds 0.1 m/s, so it includes the standing start.
    pub lap_times_s: Vec<f64>,
    pub best_s: Option<f64>,
    /// First exceeds 0.1 m/s.
    pub t_first_motion_s: Option<f64>,
    pub progress_m: f64,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct CollisionMetrics {
    pub wall: u32,
    pub t_first_wall_s: Option<f64>,
    /// `BridgeEvent::OpponentCollision`, a rising edge of the bridge's circle check.
    pub opponent: u32,
    pub t_first_opponent_s: Option<f64>,
    /// Rising edges of the same circle check against static obstacles.
    pub static_obstacle: u32,
    pub respawns: u32,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct GapMetrics {
    /// Centre to centre.
    pub min_center_opponent_m: Option<f64>,
    /// Centre distance minus the bridge's collision radius; negative is contact.
    pub min_gap_opponent_m: Option<f64>,
    pub min_gap_static_m: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Transition {
    pub t: f64,
    pub from: &'static str,
    pub to: &'static str,
    pub src: &'static str,
    /// Line of the `return` in `state_transitions.py`, or 0 if decided outside the table.
    pub site_line: u32,
    /// Only on a transition out of OVERTAKE: why the path stopped being sustainable.
    pub ot_exit: Option<OtExit>,
}

/// The avoidance cache at the tick OVERTAKE ended, in the terms of
/// `_check_overtaking_mode_sustainability`: `check_availability && check_free_frenet`.
#[derive(Debug, Clone, Serialize)]
pub struct OtExit {
    pub static_mode: bool,
    pub ego_s: f64,
    /// False inside `overtake_zones`; decides whether the path can be replaced by a new one.
    pub in_ot_sector: bool,
    pub cache_age_s: Option<f64>,
    /// Path remaining ahead of the car; `check_on_spline` wants more than the planner's threshold.
    pub path_ahead_m: Option<f64>,
    pub path_min_dist_m: Option<f64>,
    pub free: Option<bool>,
    /// The first blocking obstacle's `_check_free_frenet` branch.
    pub blocked_branch: Option<&'static str>,
    pub blocked_free_dist_m: Option<f64>,
    pub blocked_gap_m: Option<f64>,
    pub ttl_count: i64,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct StateMetrics {
    /// Published state, one SM tick each.
    pub time_s: BTreeMap<&'static str, f64>,
    /// `local_wpnts_src`, one SM tick each. Differs from the state in TRAILING and FTGONLY.
    pub source_time_s: BTreeMap<&'static str, f64>,
    /// Entries into TRAILING or OVERTAKE with no published track within 1 m of a true object and
    /// inside `interest_horizon_m` ahead, so a ghost or false track caused them.
    pub false_trailing_entries: u32,
    pub false_overtake_entries: u32,
    pub transition_count: usize,
    pub transitions: Vec<Transition>,
    pub transitions_truncated: bool,
    pub entries: BTreeMap<&'static str, u32>,
}

#[derive(Debug, Clone, Serialize)]
pub struct RecoveryEpisode {
    pub t_enter: f64,
    /// `None` when the run ended in RECOVERY.
    pub t_exit: Option<f64>,
    pub duration_s: f64,
    pub to: Option<&'static str>,
    pub d_at_enter: f64,
    pub d_at_exit: Option<f64>,
    /// Against the raceline tangent; the exit test does not read it (state machine report 5.1).
    pub heading_err_at_exit_rad: Option<f64>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct RecoveryMetrics {
    pub episodes: Vec<RecoveryEpisode>,
    pub total_s: f64,
    pub max_episode_s: f64,
    /// Duration of the first episode that ended.
    pub first_exit_s: Option<f64>,
    /// First motion to the first tick with `|d| < 0.05` on the raceline, for off-line starts.
    pub t_motion_to_on_line_s: Option<f64>,
    /// First motion to the first GB_TRACK tick. Zero for a start on the line.
    pub t_motion_to_gb_track_s: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct OvertakeEvent {
    pub t_armed: f64,
    pub t_alongside: f64,
    pub t_complete: f64,
    pub ego_s_alongside: f64,
    pub crossed_finish_line: bool,
    pub contact: bool,
    pub respawn: bool,
    pub state_alongside: &'static str,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct OvertakeMetrics {
    pub completed: u32,
    pub clean: u32,
    pub by_overtake_state: u32,
    pub crossed_finish_line: u32,
    pub passed_back: u32,
    /// Got alongside but fell back within the hold time.
    pub aborted: u32,
    /// Episodes in OVERTAKE, counted when they end. An episode is successful if the ego got
    /// alongside the opponent or passed a static obstacle during it; otherwise it is aborted.
    pub attempts: u32,
    pub attempts_aborted: u32,
    /// Aborted at or above 5 m/s with `|d|` at or above 0.5 m: the case behind the 70% crash.
    pub attempts_aborted_fast: u32,
    pub events: Vec<OvertakeEvent>,
    pub final_rel_m: Option<f64>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct TrackingMetrics {
    /// Merger ticks at which `/tracking/obstacles` was computed.
    pub ticks: u64,
    /// Consecutive associations of the true opponent under different ids, however long apart.
    /// Includes re-acquiring it after losing sight of it, which is a new track by design.
    pub opponent_id_switches: u32,
    /// The subset with the previous association at most 0.5 s earlier: one object, two tracks.
    pub opponent_id_switches_continuous: u32,
    pub opponent_ids_seen: u32,
    pub opponent_associated_ticks: u64,
    /// Ticks with the opponent 0.5 to 6 m ahead along s. No line-of-sight test.
    pub opponent_near_ticks: u64,
    pub opponent_near_associated_ticks: u64,
    /// Fraction of near ticks with an associated track.
    pub opponent_near_coverage: Option<f64>,
    /// A near track went missing, then came back.
    pub opponent_track_lost_events: u32,
    /// Associated with the moving opponent but published `is_static`.
    pub opponent_static_ticks: u64,
    pub static_id_switches: u32,
    pub static_id_switches_continuous: u32,
    pub static_associated_ticks: u64,
    /// Associated with a static obstacle but published dynamic.
    pub static_dynamic_ticks: u64,
    /// Published obstacles farther than 1 m from every true object.
    pub false_obstacle_msgs: u64,
    pub false_obstacle_ids: u32,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct LateralMetrics {
    pub mean_abs_d_m: f64,
    pub rms_d_m: f64,
    pub max_abs_d_m: f64,
    /// Same, only while in GB_TRACK, which removes planned deviations.
    pub gb_mean_abs_d_m: f64,
    pub gb_max_abs_d_m: f64,
}

/// One 2 Hz `sector_tuner` output. `ratio` is its speed over the file's, at the fastest waypoint.
#[derive(Debug, Clone, Serialize)]
pub struct TunerSample {
    pub t: f64,
    pub ratio: f64,
}

/// `sector_tuner.py:232` compounding (tools report 5.8).
#[derive(Debug, Clone, Default, Serialize)]
pub struct SectorTunerMetrics {
    pub configured_scaling: f64,
    /// `min(ratio / configured)` over all outputs; 1.0 means no compounding at all.
    pub min_compounding: f64,
    pub max_compounding: f64,
    pub compounded_outputs: u32,
    pub t_last_compounded_s: Option<f64>,
    /// The first outputs, enough to see the sequence.
    pub first_samples: Vec<TunerSample>,
    /// Ratio of the last `/global_waypoints/overtaking` output, fastest waypoint, over the file's
    /// raceline: the interpolator keeps the speeds it first saw.
    pub ot_line_ratio: Option<f64>,
    /// `/global_waypoints_updated` over the file's raceline at the fastest waypoint. Not a
    /// compounding measure: `update_waypoints` overwrites speeds with the driven speed in GB_TRACK.
    pub updated_line_ratio: Option<f64>,
    /// The ego's speed command over the file's raceline speed at its position, mean over GB_TRACK
    /// ticks in each 5 s bin of sim time.
    pub gb_cmd_ratio_5s_bins: Vec<f64>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct WarningMetrics {
    pub controller_non_finite_speed: u64,
    pub controller_non_finite_steer: u64,
    pub controller_zero_l1_vector: u64,
    pub ego_state_non_finite: u64,
    pub frenet_non_finite: u64,
    pub state_machine_non_finite_pose: u64,
    pub controller_no_wpnts_stop: u64,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct PlannerActivity {
    pub lane_change_steps: u64,
    /// `evasion` with waypoints.
    pub lane_change_paths: u64,
    /// `evasion` from `clear_all_markers`, without waypoints.
    pub lane_change_cleared: u64,
    pub sqp_steps: u64,
    pub sqp_paths: u64,
    pub sqp_failed_solves: u64,
    pub static_paths: u64,
    pub recovery_paths: u64,
    pub start_paths: u64,
    pub opponent_trajectory_msgs: u64,
    pub gp_fits: u64,
    pub t_first_opponent_trajectory_s: Option<f64>,
    pub predictions: u64,
    pub t_first_prediction_s: Option<f64>,
    pub force_trailing_true_ticks: u64,
    pub force_trailing_false_ticks: u64,
    pub t_first_avoidance_path_s: Option<f64>,
    /// Avoidance paths whose `s` runs through the line (last < first, or last beyond the lap).
    pub avoidance_paths_crossing_s0: u64,
}

#[derive(Debug, Clone, Serialize)]
pub struct ParamOverride {
    pub name: String,
    pub value: String,
    pub shipped: String,
    pub reason: String,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Outcome {
    pub scenario: String,
    /// `fix_*` flags active in this run.
    pub active_fixes: Vec<String>,
    pub map: String,
    pub seed: u64,
    pub ot_planner: String,
    pub noise: bool,
    pub duration_s: f64,
    pub sim_time_s: f64,
    /// `duration`, or `wall_collision` (gym agents stay frozen after a wall hit).
    pub terminated: String,
    pub param_overrides: Vec<ParamOverride>,
    pub laps: LapMetrics,
    pub collisions: CollisionMetrics,
    pub gaps: GapMetrics,
    pub states: StateMetrics,
    pub recovery: RecoveryMetrics,
    pub overtakes: OvertakeMetrics,
    pub overtake_definition: &'static str,
    pub tracking: TrackingMetrics,
    pub lateral: LateralMetrics,
    pub sector_tuner: SectorTunerMetrics,
    pub warnings: WarningMetrics,
    /// `node:Variant` to count, for each `Err` other than "not ready".
    pub planner_errors: BTreeMap<String, u64>,
    /// First message of each kind in [`Self::planner_errors`].
    pub planner_error_samples: BTreeMap<String, String>,
    /// `node:Variant`: ticks before the node's inputs arrived. The original blocks instead.
    pub not_ready: BTreeMap<String, u64>,
    pub planners: PlannerActivity,
    pub mean_speed_mps: f64,
    pub max_speed_mps: f64,
    /// Time below 0.1 m/s after first motion.
    pub stopped_s: f64,
    /// FNV-1a over the bits of the ego state and state id at every physics step.
    pub trajectory_hash: String,
}

impl Outcome {
    /// The scalars a multi-seed table reports.
    pub fn scalars(&self) -> BTreeMap<String, f64> {
        let mut m = BTreeMap::new();
        let mut put = |k: &str, v: f64| {
            m.insert(k.to_string(), v);
        };
        put("laps", self.laps.completed as f64);
        if let Some(b) = self.laps.best_s {
            put("best_lap_s", b);
        }
        if !self.laps.lap_times_s.is_empty() {
            let n = self.laps.lap_times_s.len() as f64;
            put("mean_lap_s", self.laps.lap_times_s.iter().sum::<f64>() / n);
        }
        put("progress_m", self.laps.progress_m);
        put("wall_collisions", f64::from(self.collisions.wall));
        put("opp_collisions", f64::from(self.collisions.opponent));
        put(
            "static_collisions",
            f64::from(self.collisions.static_obstacle),
        );
        put("respawns", f64::from(self.collisions.respawns));
        if let Some(g) = self.gaps.min_gap_opponent_m {
            put("min_gap_opp_m", g);
        }
        if let Some(g) = self.gaps.min_gap_static_m {
            put("min_gap_static_m", g);
        }
        for (k, v) in &self.states.time_s {
            put(&format!("time_{k}_s"), *v);
        }
        put("transitions", self.states.transition_count as f64);
        put(
            "false_trailing",
            f64::from(self.states.false_trailing_entries),
        );
        put(
            "false_overtake",
            f64::from(self.states.false_overtake_entries),
        );
        put("attempts", f64::from(self.overtakes.attempts));
        put(
            "attempts_aborted",
            f64::from(self.overtakes.attempts_aborted),
        );
        put(
            "attempts_aborted_fast",
            f64::from(self.overtakes.attempts_aborted_fast),
        );
        put("recovery_total_s", self.recovery.total_s);
        put("recovery_episodes", self.recovery.episodes.len() as f64);
        put("recovery_max_s", self.recovery.max_episode_s);
        if let Some(v) = self.recovery.first_exit_s {
            put("recovery_first_exit_s", v);
        }
        if let Some(v) = self.recovery.t_motion_to_on_line_s {
            put("motion_to_on_line_s", v);
        }
        if let Some(v) = self.recovery.t_motion_to_gb_track_s {
            put("motion_to_gb_track_s", v);
        }
        put("overtakes", f64::from(self.overtakes.completed));
        put("overtakes_clean", f64::from(self.overtakes.clean));
        put(
            "overtakes_by_state",
            f64::from(self.overtakes.by_overtake_state),
        );
        put(
            "overtakes_finish_line",
            f64::from(self.overtakes.crossed_finish_line),
        );
        put("overtakes_aborted", f64::from(self.overtakes.aborted));
        put(
            "opp_id_switches",
            f64::from(self.tracking.opponent_id_switches),
        );
        put(
            "opp_id_switches_continuous",
            f64::from(self.tracking.opponent_id_switches_continuous),
        );
        put("opp_ids_seen", f64::from(self.tracking.opponent_ids_seen));
        if let Some(v) = self.tracking.opponent_near_coverage {
            put("opp_near_coverage", v);
        }
        put(
            "opp_static_ticks",
            self.tracking.opponent_static_ticks as f64,
        );
        put(
            "static_id_switches",
            f64::from(self.tracking.static_id_switches),
        );
        put(
            "static_id_switches_continuous",
            f64::from(self.tracking.static_id_switches_continuous),
        );
        put(
            "false_obstacle_msgs",
            self.tracking.false_obstacle_msgs as f64,
        );
        put(
            "false_obstacle_ids",
            f64::from(self.tracking.false_obstacle_ids),
        );
        put("mean_abs_d_m", self.lateral.mean_abs_d_m);
        put("max_abs_d_m", self.lateral.max_abs_d_m);
        put("gb_mean_abs_d_m", self.lateral.gb_mean_abs_d_m);
        put("min_compounding", self.sector_tuner.min_compounding);
        let w = &self.warnings;
        put(
            "non_finite_warnings",
            (w.controller_non_finite_speed
                + w.controller_non_finite_steer
                + w.ego_state_non_finite
                + w.frenet_non_finite
                + w.state_machine_non_finite_pose) as f64,
        );
        put(
            "planner_errors",
            self.planner_errors.values().sum::<u64>() as f64,
        );
        for (k, v) in &self.planner_errors {
            put(&format!("err_{k}"), *v as f64);
        }
        put("lane_change_paths", self.planners.lane_change_paths as f64);
        put("sqp_paths", self.planners.sqp_paths as f64);
        put("sqp_failed_solves", self.planners.sqp_failed_solves as f64);
        put("mean_speed_mps", self.mean_speed_mps);
        put("stopped_s", self.stopped_s);
        m
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Timing {
    /// `Instant` around each call in one thread: wall time, CPU time only if the thread is not
    /// preempted. Run with `--jobs 1` under `taskset` for numbers worth comparing.
    pub components: BTreeMap<&'static str, ComponentStats>,
    pub total_component_s: f64,
    pub wall_s: f64,
    pub startup_s: f64,
    pub realtime_factor: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct ComponentStats {
    pub calls: usize,
    pub total_ms: f64,
    pub share: f64,
    #[serde(flatten)]
    pub stats: Stats,
}

#[derive(Debug, Clone, Serialize)]
pub struct RaceResult {
    pub outcome: Outcome,
    pub timing: Timing,
    #[serde(skip)]
    pub trace: Vec<TraceRow>,
}

/// One 40 Hz row.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct TraceRow {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub s: f64,
    pub d: f64,
    pub vs: f64,
    pub yaw: f64,
    pub heading_err: f64,
    pub cmd_speed: f64,
    pub cmd_steer: f64,
    pub state: &'static str,
    pub src: &'static str,
    pub local_first_s: f64,
    pub local_first_v: f64,
    pub opp_s: f64,
    pub opp_d: f64,
    pub opp_v: f64,
    pub rel: f64,
    pub n_tracked: usize,
    /// The sim's steering state, after rate limit and `s_max`.
    pub steer_actual: f64,
    pub yaw_rate: f64,
    pub slip: f64,
    pub l1_distance: f64,
    pub curv_wp: f64,
    /// Largest `|kappa|` in the local waypoints.
    pub local_kappa_max: f64,
    /// `|d|` minus the local waypoint's `|d|` at the nearest one.
    pub lat_err_wp: f64,
    /// `v^2 tan(steer) / wheelbase`, the lateral acceleration the steering asks for.
    pub ay_kin: f64,
}

/// `n`, mean, sample standard deviation, min, median, max over seeds.
#[derive(Debug, Clone, Serialize)]
pub struct Dist {
    pub n: usize,
    pub mean: f64,
    pub std: f64,
    pub min: f64,
    pub p50: f64,
    pub max: f64,
}

impl Dist {
    pub fn of(mut v: Vec<f64>) -> Self {
        let n = v.len();
        v.sort_by(f64::total_cmp);
        let mean = v.iter().sum::<f64>() / n.max(1) as f64;
        let var = if n > 1 {
            v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / (n - 1) as f64
        } else {
            0.0
        };
        let p50 = if n == 0 {
            f64::NAN
        } else if n % 2 == 1 {
            v[n / 2]
        } else {
            0.5 * (v[n / 2 - 1] + v[n / 2])
        };
        Self {
            n,
            mean,
            std: var.sqrt(),
            min: v.first().copied().unwrap_or(f64::NAN),
            p50,
            max: v.last().copied().unwrap_or(f64::NAN),
        }
    }
}

// ------------------------------------------------------------------------------------- recorder

#[derive(Debug, Default)]
struct IdTracker {
    last: Option<i32>,
    last_t: f64,
    seen: Vec<i32>,
    switches: u32,
    continuous: u32,
}

impl IdTracker {
    fn see(&mut self, id: i32, t: f64) {
        if self.last.is_some_and(|l| l != id) {
            self.switches += 1;
            if t - self.last_t <= 0.5 {
                self.continuous += 1;
            }
        }
        self.last = Some(id);
        self.last_t = t;
        if !self.seen.contains(&id) {
            self.seen.push(id);
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Armed {
    t: f64,
}

#[derive(Debug, Clone)]
struct Alongside {
    armed_t: f64,
    t: f64,
    ego_s: f64,
    state: &'static str,
    contact: bool,
    respawn: bool,
    above_margin: bool,
}

/// Gathers the [`Outcome`].
#[derive(Debug, Default)]
pub struct Recorder {
    pub out: Outcome,
    track_len: f64,
    // Ego.
    ego_prev_s: Option<f64>,
    ego_progress: f64,
    last_lap_t: f64,
    d_sum: f64,
    d2_sum: f64,
    d_n: u64,
    gb_d_sum: f64,
    gb_d_n: u64,
    speed_sum: f64,
    speed_n: u64,
    hash: u64,
    on_line_seen: bool,
    // State.
    cur_state: Option<&'static str>,
    entered_recovery_at: Option<(f64, f64)>,
    gb_reached: bool,
    pub state_now: &'static str,
    pub src_now: &'static str,
    // Opponent.
    opp_prev_s: Option<f64>,
    opp_progress: f64,
    opp_s0: f64,
    ego_s0: f64,
    k: i64,
    armed: Option<Armed>,
    alongside: Option<Alongside>,
    contact_since_armed: bool,
    respawn_since_armed: bool,
    // Tracking.
    opp_ids: IdTracker,
    static_ids: IdTracker,
    false_ids: Vec<i32>,
    opp_track_present: bool,
    // OVERTAKE episode: (progress at entry, gaps to static objects at entry).
    episode: Option<(f64, Vec<f64>)>,
    episode_pass: bool,
    v_now: f64,
    pub static_s: Vec<f64>,
    // Cmd ratio.
    bins: Vec<(f64, u64)>,
    static_contact_latch: bool,
}

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

impl Recorder {
    pub fn new(track_len: f64, configured_scaling: f64) -> Self {
        Self {
            track_len,
            hash: FNV_OFFSET,
            state_now: "NONE",
            src_now: "NONE",
            out: Outcome {
                overtake_definition: OVERTAKE_DEFINITION,
                sector_tuner: SectorTunerMetrics {
                    configured_scaling,
                    min_compounding: 1.0,
                    max_compounding: 1.0,
                    ..Default::default()
                },
                ..Default::default()
            },
            ..Default::default()
        }
    }

    pub fn hash_state(&mut self, state: &[f64; 7]) {
        for v in state {
            self.hash = (self.hash ^ v.to_bits()).wrapping_mul(FNV_PRIME);
        }
        for b in self.state_now.bytes() {
            self.hash = (self.hash ^ u64::from(b)).wrapping_mul(FNV_PRIME);
        }
    }

    /// Ego at every physics step.
    pub fn on_ego(&mut self, t: f64, s: f64, d: f64, v: f64, dt: f64) {
        self.v_now = v;
        if self.out.laps.t_first_motion_s.is_none() {
            if v > 0.1 {
                self.out.laps.t_first_motion_s = Some(t);
                self.last_lap_t = t;
            } else {
                self.ego_prev_s = Some(s);
                self.ego_s0 = s;
                return;
            }
        }
        let t0 = self.out.laps.t_first_motion_s.unwrap_or(t);
        if v < 0.1 {
            self.out.stopped_s += dt;
        }
        if let Some(prev) = self.ego_prev_s {
            self.ego_progress += wrap_ds(s - prev, self.track_len);
        }
        self.ego_prev_s = Some(s);
        self.out.laps.progress_m = self.ego_progress;
        let done = self.out.laps.completed;
        if self.ego_progress >= self.track_len * (done + 1) as f64 {
            let lap = t - self.last_lap_t;
            self.last_lap_t = t;
            self.out.laps.lap_times_s.push(lap);
            self.out.laps.completed += 1;
            self.out.laps.best_s = Some(self.out.laps.best_s.map_or(lap, |b: f64| b.min(lap)));
        }
        self.d_sum += d.abs();
        self.d2_sum += d * d;
        self.d_n += 1;
        if d.abs() > self.out.lateral.max_abs_d_m {
            self.out.lateral.max_abs_d_m = d.abs();
        }
        if self.state_now == "GB_TRACK" {
            self.gb_d_sum += d.abs();
            self.gb_d_n += 1;
            if d.abs() > self.out.lateral.gb_max_abs_d_m {
                self.out.lateral.gb_max_abs_d_m = d.abs();
            }
        }
        self.speed_sum += v;
        self.speed_n += 1;
        if v > self.out.max_speed_mps {
            self.out.max_speed_mps = v;
        }
        if !self.on_line_seen && d.abs() < 0.05 {
            self.on_line_seen = true;
            self.out.recovery.t_motion_to_on_line_s = Some(t - t0);
        }
    }

    /// Each state machine tick.
    #[allow(clippy::too_many_arguments)]
    pub fn on_state(
        &mut self,
        t: f64,
        dt: f64,
        state: &'static str,
        src: &'static str,
        site_line: u32,
        d: f64,
        heading_err: f64,
        ot_exit: Option<OtExit>,
        genuine_target: bool,
    ) {
        *self.out.states.time_s.entry(state).or_insert(0.0) += dt;
        *self.out.states.source_time_s.entry(src).or_insert(0.0) += dt;
        self.state_now = state;
        self.src_now = src;
        let prev = self.cur_state;
        if prev != Some(state) {
            if !genuine_target {
                match state {
                    "TRAILING" => self.out.states.false_trailing_entries += 1,
                    "OVERTAKE" => self.out.states.false_overtake_entries += 1,
                    _ => {}
                }
            }
            if prev == Some("OVERTAKE") {
                self.end_attempt(d);
            }
            if state == "OVERTAKE" {
                let ego_s = self.ego_prev_s.unwrap_or(0.0);
                let gaps = self
                    .static_s
                    .iter()
                    .map(|o| unicorn_core::math::py_mod(o - ego_s, self.track_len))
                    .collect();
                self.episode = Some((self.ego_progress, gaps));
                self.episode_pass = self.alongside.is_some();
            }
            *self.out.states.entries.entry(state).or_insert(0) += 1;
            if let Some(from) = prev {
                self.out.states.transition_count += 1;
                if self.out.states.transitions.len() < 2000 {
                    self.out.states.transitions.push(Transition {
                        t,
                        from,
                        to: state,
                        src,
                        site_line,
                        ot_exit,
                    });
                } else {
                    self.out.states.transitions_truncated = true;
                }
            }
            if prev == Some("RECOVERY") {
                if let Some((t_e, d_e)) = self.entered_recovery_at.take() {
                    let dur = t - t_e;
                    self.push_recovery(RecoveryEpisode {
                        t_enter: t_e,
                        t_exit: Some(t),
                        duration_s: dur,
                        to: Some(state),
                        d_at_enter: d_e,
                        d_at_exit: Some(d),
                        heading_err_at_exit_rad: Some(heading_err),
                    });
                }
            }
            if state == "RECOVERY" {
                self.entered_recovery_at = Some((t, d));
            }
            self.cur_state = Some(state);
        }
        if state == "GB_TRACK" && !self.gb_reached {
            if let Some(t0) = self.out.laps.t_first_motion_s {
                // Only an actual departure from RECOVERY or START counts, and only after moving.
                self.gb_reached = true;
                self.out.recovery.t_motion_to_gb_track_s = Some(t - t0);
            }
        }
    }

    fn end_attempt(&mut self, d: f64) {
        let Some((p0, gaps)) = self.episode.take() else {
            return;
        };
        let travelled = self.ego_progress - p0;
        let passed_static = gaps.iter().any(|g| travelled >= *g);
        let o = &mut self.out.overtakes;
        o.attempts += 1;
        if !(self.episode_pass || passed_static) {
            o.attempts_aborted += 1;
            if self.v_now >= 5.0 && d.abs() >= 0.5 {
                o.attempts_aborted_fast += 1;
            }
        }
    }

    fn push_recovery(&mut self, e: RecoveryEpisode) {
        let r = &mut self.out.recovery;
        r.total_s += e.duration_s;
        if e.duration_s > r.max_episode_s {
            r.max_episode_s = e.duration_s;
        }
        if r.first_exit_s.is_none() && e.t_exit.is_some() {
            r.first_exit_s = Some(e.duration_s);
        }
        r.episodes.push(e);
    }

    /// Ground truth of the opponent at 40 Hz. Returns `rel`.
    pub fn on_opponent(
        &mut self,
        t: f64,
        ego_s: f64,
        opp_s: f64,
        moved: bool,
        stamp_gap: GapInput,
    ) -> f64 {
        match self.opp_prev_s {
            None => {
                self.opp_s0 = opp_s;
                self.opp_prev_s = Some(opp_s);
            }
            Some(p) => {
                if moved {
                    self.opp_progress += wrap_ds(opp_s - p, self.track_len);
                }
                self.opp_prev_s = Some(opp_s);
            }
        }
        let center = stamp_gap.center;
        let gap = center - stamp_gap.radius;
        let g = &mut self.out.gaps;
        g.min_center_opponent_m = Some(
            g.min_center_opponent_m
                .map_or(center, |m: f64| m.min(center)),
        );
        g.min_gap_opponent_m = Some(g.min_gap_opponent_m.map_or(gap, |m: f64| m.min(gap)));

        // The start offset is the wrapped gap from ego to opponent, opponent ahead.
        let start_gap = unicorn_core::math::py_mod(self.opp_s0 - self.ego_s0, self.track_len);
        let rel = self.ego_progress - self.opp_progress - start_gap;
        self.out.overtakes.final_rel_m = Some(rel);
        self.update_overtake(t, ego_s, rel);
        rel
    }

    fn update_overtake(&mut self, t: f64, ego_s: f64, rel: f64) {
        let l = self.track_len;
        let line = self.k as f64 * l;
        // A previous pass undone: the opponent came back past the ego.
        if rel < line - l - CAR_LENGTH {
            self.k -= 1;
            self.out.overtakes.passed_back += 1;
            self.alongside = None;
            self.armed = None;
            return;
        }
        if self.armed.is_none() && self.alongside.is_none() && rel < line - CAR_LENGTH {
            self.armed = Some(Armed { t });
            self.contact_since_armed = false;
            self.respawn_since_armed = false;
        }
        if let (Some(armed), true) = (self.armed, rel >= line) {
            self.episode_pass = true;
            self.alongside = Some(Alongside {
                armed_t: armed.t,
                t,
                ego_s,
                state: self.state_now,
                contact: false,
                respawn: false,
                above_margin: false,
            });
            self.armed = None;
        }
        let mut finished = None;
        if let Some(a) = &mut self.alongside {
            a.contact = self.contact_since_armed;
            a.respawn = self.respawn_since_armed;
            if rel < line {
                self.out.overtakes.aborted += 1;
                self.armed = Some(Armed { t: a.armed_t });
                self.alongside = None;
            } else {
                a.above_margin |= rel > line + CAR_LENGTH;
                if a.above_margin && t - a.t >= OVERTAKE_HOLD_S {
                    finished = Some(a.clone());
                }
            }
        }
        if let Some(a) = finished {
            self.complete(a, t);
        }
    }

    fn complete(&mut self, a: Alongside, t: f64) {
        let o = &mut self.out.overtakes;
        o.completed += 1;
        if !a.contact && !a.respawn {
            o.clean += 1;
        }
        if a.state == "OVERTAKE" {
            o.by_overtake_state += 1;
        }
        // Alongside within 5 m of the line, on either side of it.
        let crossed = a.ego_s < 5.0 || a.ego_s > self.track_len - 5.0;
        if crossed {
            o.crossed_finish_line += 1;
        }
        o.events.push(OvertakeEvent {
            t_armed: a.armed_t,
            t_alongside: a.t,
            t_complete: t,
            ego_s_alongside: a.ego_s,
            crossed_finish_line: crossed,
            contact: a.contact,
            respawn: a.respawn,
            state_alongside: a.state,
        });
        self.k += 1;
        self.alongside = None;
    }

    pub fn on_opp_contact(&mut self, t: f64) {
        self.out.collisions.opponent += 1;
        if self.out.collisions.t_first_opponent_s.is_none() {
            self.out.collisions.t_first_opponent_s = Some(t);
        }
        self.contact_since_armed = true;
    }

    pub fn on_respawn(&mut self) {
        self.out.collisions.respawns += 1;
        self.respawn_since_armed = true;
    }

    pub fn on_wall(&mut self, t: f64) {
        self.out.collisions.wall += 1;
        if self.out.collisions.t_first_wall_s.is_none() {
            self.out.collisions.t_first_wall_s = Some(t);
        }
    }

    pub fn on_static_distance(&mut self, center: f64, radius: f64) {
        let gap = center - radius;
        let g = &mut self.out.gaps;
        g.min_gap_static_m = Some(g.min_gap_static_m.map_or(gap, |m: f64| m.min(gap)));
        let hit = gap < 0.0;
        if hit && !self.static_contact_latch {
            self.out.collisions.static_obstacle += 1;
        }
        self.static_contact_latch = hit;
    }

    /// `/tracking/obstacles` at the merger's rate, against ground truth.
    pub fn on_tracking(
        &mut self,
        t: f64,
        obstacles: &[Obstacle],
        opp: Option<[f64; 2]>,
        opp_near: bool,
        statics: &[[f64; 2]],
    ) {
        let m = &mut self.out.tracking;
        m.ticks += 1;
        let mut opp_assoc = None;
        let mut best = ASSOC_RADIUS_M;
        let mut static_assoc = None;
        let mut best_s = ASSOC_RADIUS_M;
        for o in obstacles {
            let mut matched = false;
            if let Some(p) = opp {
                let dist = (o.x_m - p[0]).hypot(o.y_m - p[1]);
                if dist < ASSOC_RADIUS_M {
                    matched = true;
                    if dist < best {
                        best = dist;
                        opp_assoc = Some(o);
                    }
                }
            }
            for p in statics {
                let dist = (o.x_m - p[0]).hypot(o.y_m - p[1]);
                if dist < ASSOC_RADIUS_M {
                    matched = true;
                    if dist < best_s {
                        best_s = dist;
                        static_assoc = Some(o);
                    }
                }
            }
            if !matched {
                m.false_obstacle_msgs += 1;
                if !self.false_ids.contains(&o.id) {
                    self.false_ids.push(o.id);
                    m.false_obstacle_ids += 1;
                }
            }
        }
        if let Some(o) = opp_assoc {
            self.opp_ids.see(o.id, t);
            m.opponent_associated_ticks += 1;
            if o.is_static {
                m.opponent_static_ticks += 1;
            }
        }
        m.opponent_id_switches = self.opp_ids.switches;
        m.opponent_id_switches_continuous = self.opp_ids.continuous;
        m.opponent_ids_seen = self.opp_ids.seen.len() as u32;
        if opp_near {
            m.opponent_near_ticks += 1;
            if opp_assoc.is_some() {
                m.opponent_near_associated_ticks += 1;
                if !self.opp_track_present && m.opponent_near_associated_ticks > 1 {
                    m.opponent_track_lost_events += 1;
                }
                self.opp_track_present = true;
            } else {
                self.opp_track_present = false;
            }
        }
        if let Some(o) = static_assoc {
            self.static_ids.see(o.id, t);
            m.static_associated_ticks += 1;
            if !o.is_static {
                m.static_dynamic_ticks += 1;
            }
        }
        m.static_id_switches = self.static_ids.switches;
        m.static_id_switches_continuous = self.static_ids.continuous;
    }

    pub fn on_tuner(&mut self, t: f64, ratio: f64) {
        let st = &mut self.out.sector_tuner;
        let c = if st.configured_scaling > 0.0 {
            ratio / st.configured_scaling
        } else {
            1.0
        };
        if st.first_samples.len() < 16 {
            st.first_samples.push(TunerSample { t, ratio });
        }
        if c < st.min_compounding {
            st.min_compounding = c;
        }
        if c > st.max_compounding {
            st.max_compounding = c;
        }
        if (c - 1.0).abs() > 1e-9 {
            st.compounded_outputs += 1;
            st.t_last_compounded_s = Some(t);
        }
    }

    pub fn on_gb_cmd_ratio(&mut self, t: f64, ratio: f64) {
        let i = (t / 5.0) as usize;
        if self.bins.len() <= i {
            self.bins.resize(i + 1, (0.0, 0));
        }
        self.bins[i].0 += ratio;
        self.bins[i].1 += 1;
    }

    pub fn error(&mut self, node: &str, debug: String, display: String) {
        let variant: String = debug
            .chars()
            .take_while(|c| c.is_alphanumeric() || *c == '_')
            .collect();
        let key = format!("{node}:{variant}");
        *self.out.planner_errors.entry(key.clone()).or_insert(0) += 1;
        self.out.planner_error_samples.entry(key).or_insert(display);
    }

    pub fn not_ready(&mut self, node: &str, what: &str) {
        *self
            .out
            .not_ready
            .entry(format!("{node}:{what}"))
            .or_insert(0) += 1;
    }

    pub fn finish(mut self, t_end: f64) -> Outcome {
        if let Some((t_e, d_e)) = self.entered_recovery_at.take() {
            self.push_recovery(RecoveryEpisode {
                t_enter: t_e,
                t_exit: None,
                duration_s: t_end - t_e,
                to: None,
                d_at_enter: d_e,
                d_at_exit: None,
                heading_err_at_exit_rad: None,
            });
        }
        let tr = &mut self.out.tracking;
        if tr.opponent_near_ticks > 0 {
            tr.opponent_near_coverage =
                Some(tr.opponent_near_associated_ticks as f64 / tr.opponent_near_ticks as f64);
        }
        let n = self.d_n.max(1) as f64;
        self.out.lateral.mean_abs_d_m = self.d_sum / n;
        self.out.lateral.rms_d_m = (self.d2_sum / n).sqrt();
        self.out.lateral.gb_mean_abs_d_m = self.gb_d_sum / self.gb_d_n.max(1) as f64;
        self.out.mean_speed_mps = self.speed_sum / self.speed_n.max(1) as f64;
        self.out.sector_tuner.gb_cmd_ratio_5s_bins = self
            .bins
            .iter()
            .map(|(s, n)| if *n > 0 { s / *n as f64 } else { f64::NAN })
            .collect();
        // Pending alongside with the hold not elapsed counts if the run ended there.
        if let Some(a) = self.alongside.take() {
            if a.above_margin {
                self.complete(a, t_end);
            }
        }
        self.out.trajectory_hash = format!("{:016x}", self.hash);
        self.out.sim_time_s = t_end;
        self.out
    }
}

/// Inputs of a gap sample.
#[derive(Debug, Clone, Copy)]
pub struct GapInput {
    pub center: f64,
    pub radius: f64,
}

fn wrap_ds(ds: f64, l: f64) -> f64 {
    if ds < -l / 2.0 {
        ds + l
    } else if ds > l / 2.0 {
        ds - l
    } else {
        ds
    }
}
