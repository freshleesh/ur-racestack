//! `sqp_planner/sqp_avoidance_node.py`: the optimization-based avoidance planner.

use crate::ccma::{Ccma, CcmaError};
use crate::head_curv::calc_head_curv_open;
use crate::npy;
use crate::slsqp::{self, Options, Problem, SlsqpError, Workspace};
use std::cell::RefCell;
use unicorn_core::frenet::FrenetConverter;
use unicorn_core::math::{np_mean, py_max, py_min, py_mod};
use unicorn_core::msgs::{Obstacle, Odom, OppWpnt, OpponentTrajectory, OtWpntArray};
use unicorn_core::spline::SplineError;
use unicorn_core::wpnt::Wpnt;

const WIDTH_CAR: f64 = 0.30;
/// Far beyond any real path. Stops a corrupt waypoint spacing from asking for a huge allocation.
const MAX_PATH_POINTS: f64 = 1e7;

/// Dynamic parameters, with the defaults the node declares.
#[derive(Debug, Clone, PartialEq)]
pub struct SqpParams {
    pub evasion_dist: f64,
    pub obs_traj_tresh: f64,
    pub spline_bound_mindist: f64,
    pub lookahead_dist: f64,
    pub avoidance_resolution: usize,
    pub back_to_raceline_before: f64,
    pub back_to_raceline_after: f64,
    pub avoid_static_obs: bool,
    /// Measures every obstacle in the unwrapped, forward-of-car frame of `s_avoidance`, so one
    /// near the finish line maps to the right indices. Original lines 404, 412-413, 417, 420.
    pub fix_sqp_wrap: bool,
    /// Keeps the prediction and perception lists separate, so `self.obs` cannot grow by aliasing.
    /// Original lines 203-209.
    pub fix_sqp_obs_alias: bool,
    /// Keeps the sign of `desired_dd` in `psi_constraint`. Original line 527.
    pub fix_sqp_desired_dd: bool,
    /// Replaces the +1/-1 of `consecutive_points_constraint` with a differentiable product that
    /// has the same feasible set. Original line 535.
    pub fix_sqp_consecutive_constraint: bool,
}

impl Default for SqpParams {
    fn default() -> Self {
        Self {
            evasion_dist: 0.3,
            obs_traj_tresh: 1.0,
            spline_bound_mindist: 0.3,
            lookahead_dist: 10.0,
            avoidance_resolution: 10,
            back_to_raceline_before: 6.0,
            back_to_raceline_after: 8.0,
            avoid_static_obs: false,
            fix_sqp_wrap: false,
            fix_sqp_obs_alias: false,
            fix_sqp_desired_dd: false,
            fix_sqp_consecutive_constraint: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

/// Each variant marks a point where the original raises an exception and its timer callback dies.
#[derive(Debug, thiserror::Error)]
pub enum SqpError {
    #[error("required messages have not arrived")]
    NotReady,
    #[error("waypoint list is too short or has bad ids")]
    BadWaypoints,
    #[error("/global_waypoints_updated has not arrived")]
    MissingUpdatedWaypoints,
    #[error("/opponent_trajectory has not arrived, needed for a dynamic obstacle")]
    MissingOpponentTrajectory,
    #[error("/car_state/odom_frenet has not arrived")]
    MissingFrenetState,
    #[error("obstacle's s_end maps before its s_start in the avoidance window")]
    NegativeObstacleSpan,
    #[error("avoidance_resolution is too small")]
    BadResolution,
    #[error(transparent)]
    Slsqp(#[from] SlsqpError),
    #[error(transparent)]
    Ccma(#[from] CcmaError),
    #[error(transparent)]
    Spline(#[from] SplineError),
}

/// How `consecutive_points_constraint` is written. For consecutive obstacle points `a`, `b` with
/// centres `ca`, `cb`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ConsecutiveForm {
    /// The original: +1 if both are on the same side, else -1. Its gradient is zero everywhere.
    #[default]
    Step,
    /// `(a - ca) * (b - cb) >= 0`: the same feasible set, with a gradient.
    Product,
    /// `side * (a - ca) >= 0` for the point `a`: linear, but a smaller feasible set, because it
    /// forces the chosen side. Measured for comparison and not behind a flag.
    SideLinear,
}

/// The nonlinear program solved by `solve_sqp`. Fields are public so a test can rebuild a
/// problem from recorded inputs of the original. `n` must be at least 4.
#[derive(Debug, Clone)]
pub struct SqpProblem {
    pub n: usize,
    pub delta_s: f64,
    pub current_d: f64,
    /// `np.tan(e_psi) * delta_s`. The original recomputes it on every evaluation.
    pub desired_dd: f64,
    pub frenet_vx: f64,
    pub side: Side,
    pub obs_indices: Vec<usize>,
    pub obs_center_d: Vec<f64>,
    pub obs_min_dist: Vec<f64>,
    /// Keep the sign of `desired_dd`. `false` is the original.
    pub signed_desired_dd: bool,
    pub consecutive: ConsecutiveForm,
    scratch: RefCell<(Vec<f64>, Vec<f64>)>,
}

impl SqpProblem {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        n: usize,
        delta_s: f64,
        current_d: f64,
        desired_dd: f64,
        frenet_vx: f64,
        side: Side,
        obs_indices: Vec<usize>,
        obs_center_d: Vec<f64>,
        obs_min_dist: Vec<f64>,
    ) -> Self {
        Self {
            n,
            delta_s,
            current_d,
            desired_dd,
            frenet_vx,
            side,
            obs_indices,
            obs_center_d,
            obs_min_dist,
            signed_desired_dd: false,
            consecutive: ConsecutiveForm::Step,
            scratch: RefCell::new((vec![0.0; n], vec![0.0; n])),
        }
    }

    pub const MEQ: usize = 4;

    /// Equality plus inequality constraint count.
    pub fn m(&self) -> usize {
        let k = self.obs_indices.len();
        Self::MEQ + k + k.saturating_sub(1) + self.n.saturating_sub(2) + 1 + self.n
    }

    /// Worst constraint violation at `d`, counting bounds: absolute value for equalities,
    /// negative part for inequalities.
    pub fn max_violation(&self, d: &[f64], bounds: &[(f64, f64)]) -> f64 {
        let mut c = vec![0.0; self.m()];
        self.constraints(d, &mut c);
        let mut worst = 0.0f64;
        for (i, v) in c.iter().enumerate() {
            let viol = if i < Self::MEQ {
                v.abs()
            } else {
                (-v).max(0.0)
            };
            worst = worst.max(viol);
        }
        for (x, (lo, up)) in d.iter().zip(bounds) {
            worst = worst.max(lo - x).max(x - up);
        }
        worst
    }
}

impl Problem for SqpProblem {
    fn objective(&self, d: &[f64]) -> f64 {
        let n = d.len();
        let mut guard = self.scratch.borrow_mut();
        let (squares, curv) = &mut *guard;
        squares.clear();
        squares.extend(d.iter().map(|v| v * v));
        curv.clear();
        for i in 0..n - 2 {
            let dd = (d[i + 2] - d[i + 1]) - (d[i + 1] - d[i]);
            curv.push(dd * dd);
        }
        let d0 = d[1] - d[0];
        npy::sum(squares) * 10.0 + npy::sum(curv) * 100.0 + (d0 * d0) * 1000.0
    }

    fn constraints(&self, d: &[f64], out: &mut [f64]) {
        let n = d.len();
        // start_on_raceline_constraint
        out[0] = 0.02 - (d[0] - self.current_d).abs();
        out[1] = 0.02 - d[n - 2].abs();
        out[2] = 0.02 - d[n - 1].abs();
        // psi_constraint. The abs() on desired_dd is in the original.
        let desired = if self.signed_desired_dd {
            self.desired_dd
        } else {
            self.desired_dd.abs()
        };
        out[3] = 0.02 - ((d[1] - d[0]) - desired).abs();
        let mut row = Self::MEQ;
        // obstacle_constraint
        for (k, &idx) in self.obs_indices.iter().enumerate() {
            out[row] = (d[idx] - self.obs_center_d[k]).abs() - self.obs_min_dist[k];
            row += 1;
        }
        // consecutive_points_constraint
        for k in 0..self.obs_indices.len().saturating_sub(1) {
            let (a, b) = (d[self.obs_indices[k]], d[self.obs_indices[k + 1]]);
            let (ca, cb) = (self.obs_center_d[k], self.obs_center_d[k + 1]);
            out[row] = match self.consecutive {
                ConsecutiveForm::Step => {
                    if (a > ca && b > cb) || (a < ca && b < cb) {
                        1.0
                    } else {
                        -1.0
                    }
                }
                ConsecutiveForm::Product => (a - ca) * (b - cb),
                ConsecutiveForm::SideLinear => {
                    if self.side == Side::Left {
                        a - ca
                    } else {
                        ca - a
                    }
                }
            };
            row += 1;
        }
        // turning_radius_constraint
        let ds = self.delta_s;
        let denom = (ds * ds).powf(1.5);
        let v = self.frenet_vx + 1e-6;
        // mu = 0.318 is the original's friction value, not an approximation of 1/pi.
        #[allow(clippy::approx_constant)]
        let kappa_limit = (0.318 * 9.81 / (v * v)).abs();
        let prime = |i: usize| {
            let p = d[i + 1] - d[i];
            if p == 0.0 {
                1e-6
            } else {
                p
            }
        };
        for i in 0..n - 2 {
            let kappa = (ds * (prime(i + 1) - prime(i))) / denom;
            out[row] = kappa_limit - kappa.abs();
            row += 1;
        }
        // first_point_constraint
        out[row] = ds - (d[1] - d[0]).abs();
        row += 1;
        // side_consistency_constraint
        for &v in d {
            out[row] = if self.side == Side::Left { v } else { -v };
            row += 1;
        }
    }
}

/// What one `solve_sqp` call was given and returned.
#[derive(Debug, Clone, PartialEq)]
pub struct SolveDiag {
    pub x0: Vec<f64>,
    pub bounds: Vec<(f64, f64)>,
    pub x: Vec<f64>,
    pub fun: f64,
    pub status: i64,
    pub nit: usize,
    pub nfev: usize,
    pub njev: usize,
    pub side: Side,
    /// Worst violation at `x`, see [`SqpProblem::max_violation`].
    pub max_violation: f64,
    /// Iterations that needed the augmented subproblem, see [`slsqp::Outcome::augmented`].
    pub augmented: usize,
    pub delta_s: f64,
    pub desired_dd: f64,
    pub obs_indices: Vec<usize>,
    pub obs_center_d: Vec<f64>,
    pub obs_min_dist: Vec<f64>,
}

/// What one `loop()` publishes.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SqpOutput {
    /// `/planner/avoidance/otwpnts`. Published with empty `wpnts` if the solver failed, and not
    /// published when no obstacle is considered or outside an overtaking section.
    pub evasion: Option<OtWpntArray>,
    /// `/planner/avoidance/merger`.
    pub merger: Option<[f64; 2]>,
    /// The `else` branch that sends DELETEALL on the marker topic.
    pub clear_markers: bool,
    pub solve: Option<SolveDiag>,
}

/// `SQPAvoidanceNode`: callbacks are methods and the timer body is [`SqpAvoidance::step`].
#[derive(Debug, Clone)]
pub struct SqpAvoidance {
    pub params: SqpParams,
    converter: FrenetConverter,
    ccma: Ccma,
    ws: Workspace,

    obs: Vec<Obstacle>,
    obs_perception: Vec<Obstacle>,
    obs_predict: Vec<Obstacle>,
    // In the original `self.obs` becomes the same object as `self.obs_predict` after the first
    // prediction message, so a later perception callback grows both.
    obs_aliases_predict: bool,

    frenet: Odom,
    cur_yaw: Option<f64>,
    cur_xy: Option<(f64, f64)>,
    have_local_wpnts: bool,

    scaled_wpnts: Vec<Wpnt>,
    scaled_s: Vec<f64>,
    scaled_vmax: Option<f64>,
    scaled_max_idx: i64,
    scaled_max_s: f64,
    scaled_delta_s: f64,

    wpnts_updated: Vec<Wpnt>,
    max_idx_updated: i64,

    opponent: Option<Vec<OppWpnt>>,
    opponent_s: Vec<f64>,
    max_opp_idx: f64,

    ot_section_check: bool,
    last_ot_side: String,
    desired_side: Option<Side>,
    min_radius: f64,
    past_avoidance_d: Vec<f64>,
}

impl SqpAvoidance {
    /// `global_waypoints` is `/global_waypoints`, which the original needs before starting.
    pub fn new(params: SqpParams, global_waypoints: &[Wpnt]) -> Result<Self, SqpError> {
        let x: Vec<f64> = global_waypoints.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = global_waypoints.iter().map(|w| w.y_m).collect();
        let psi: Vec<f64> = global_waypoints.iter().map(|w| w.psi_rad).collect();
        Ok(Self {
            params,
            converter: FrenetConverter::new(&x, &y, Some(&psi))?,
            ccma: Ccma::new(10, 3),
            ws: Workspace::default(),
            obs: Vec::new(),
            obs_perception: Vec::new(),
            obs_predict: Vec::new(),
            obs_aliases_predict: false,
            frenet: Odom::default(),
            cur_yaw: None,
            cur_xy: None,
            have_local_wpnts: false,
            scaled_wpnts: Vec::new(),
            scaled_s: Vec::new(),
            scaled_vmax: None,
            scaled_max_idx: 0,
            scaled_max_s: 0.0,
            scaled_delta_s: 0.0,
            wpnts_updated: Vec::new(),
            max_idx_updated: 0,
            opponent: None,
            opponent_s: Vec::new(),
            max_opp_idx: 0.0,
            ot_section_check: false,
            last_ot_side: String::new(),
            desired_side: None,
            min_radius: 0.55,
            past_avoidance_d: Vec::new(),
        })
    }

    /// `/tracking/obstacles`.
    pub fn obs_perception_cb(&mut self, obstacles: &[Obstacle]) {
        self.obs_perception = obstacles.iter().filter(|o| o.is_static).cloned().collect();
        if self.params.avoid_static_obs {
            let mut merged = self.obs_perception.clone();
            merged.extend_from_slice(&self.obs_predict);
            if self.obs_aliases_predict && !self.params.fix_sqp_obs_alias {
                self.obs_predict.clone_from(&merged);
            }
            self.obs = merged;
        }
    }

    /// `/opponent_prediction/obstacles`.
    pub fn obs_prediction_cb(&mut self, obstacles: &[Obstacle]) {
        self.obs_predict = obstacles.to_vec();
        if self.params.fix_sqp_obs_alias {
            self.obs.clone_from(&self.obs_predict);
            if self.params.avoid_static_obs {
                self.obs.extend_from_slice(&self.obs_perception);
            }
            return;
        }
        if self.params.avoid_static_obs {
            self.obs_predict.extend_from_slice(&self.obs_perception);
        }
        self.obs.clone_from(&self.obs_predict);
        self.obs_aliases_predict = true;
    }

    /// `/car_state/odom_frenet`: `x` holds s, `y` holds d, `yaw` the orientation's yaw.
    pub fn state_frenet_cb(&mut self, odom: &Odom) {
        self.frenet = *odom;
        self.cur_yaw = Some(odom.yaw);
    }

    /// `/car_state/odom`.
    pub fn state_cartesian_cb(&mut self, odom: &Odom) {
        self.cur_xy = Some((odom.x, odom.y));
    }

    /// `/global_waypoints_scaled`.
    pub fn scaled_wpnts_cb(&mut self, wpnts: &[Wpnt]) -> Result<(), SqpError> {
        if wpnts.len() < 2 {
            return Err(SqpError::BadWaypoints);
        }
        self.scaled_s.clear();
        self.scaled_s.extend(wpnts.iter().map(|w| w.s_m));
        self.scaled_wpnts = wpnts.to_vec();
        let vmax = wpnts
            .iter()
            .map(|w| w.vx_mps)
            .fold(f64::NEG_INFINITY, f64::max);
        if self.scaled_vmax != Some(vmax) {
            self.scaled_vmax = Some(vmax);
            self.scaled_max_idx = i64::from(wpnts[wpnts.len() - 1].id);
            self.scaled_max_s = wpnts[wpnts.len() - 1].s_m;
            self.scaled_delta_s = wpnts[1].s_m - wpnts[0].s_m;
        }
        Ok(())
    }

    /// `/global_waypoints_updated`.
    pub fn updated_wpnts_cb(&mut self, wpnts: &[Wpnt]) -> Result<(), SqpError> {
        if wpnts.len() < 2 {
            return Err(SqpError::BadWaypoints);
        }
        self.wpnts_updated = wpnts[..wpnts.len() - 1].to_vec();
        self.max_idx_updated = i64::from(self.wpnts_updated[self.wpnts_updated.len() - 1].id);
        Ok(())
    }

    /// `/behavior_strategy`. The original only stores the local waypoints; they gate startup.
    pub fn behavior_cb(&mut self) {
        self.have_local_wpnts = true;
    }

    /// `/opponent_trajectory`.
    pub fn opponent_trajectory_cb(&mut self, traj: &OpponentTrajectory) {
        self.max_opp_idx = traj.oppwpnts.len() as f64 - 1.0;
        self.opponent_s = traj.oppwpnts.iter().map(|w| w.s_m).collect();
        self.opponent = Some(traj.oppwpnts.clone());
    }

    /// `/ot_section_check`.
    pub fn ot_sections_check_cb(&mut self, value: bool) {
        self.ot_section_check = value;
    }

    /// All the messages `wait_for_messages` blocks on have arrived.
    pub fn ready(&self) -> bool {
        !self.scaled_wpnts.is_empty() && self.have_local_wpnts && self.cur_xy.is_some()
    }

    /// How many obstacles the next tick starts from.
    pub fn obstacle_count(&self) -> usize {
        self.obs.len()
    }

    pub fn last_ot_side(&self) -> &str {
        &self.last_ot_side
    }

    /// Set by the original on every solve. Nothing reads it.
    pub fn min_radius(&self) -> f64 {
        self.min_radius
    }

    /// Forgets the warm start, as a fresh node would have it.
    pub fn reset_warm_start(&mut self) {
        self.past_avoidance_d.clear();
    }

    /// The timer body at 20 Hz. `now` stamps the published message, in seconds.
    pub fn step(&mut self, now: f64) -> Result<SqpOutput, SqpError> {
        if !self.ready() {
            return Err(SqpError::NotReady);
        }
        let cur_s = self.frenet.x;
        let mut sorted = self.obs.clone();
        sorted.sort_by(|a, b| {
            a.s_start
                .partial_cmp(&b.s_start)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut considered: Vec<Obstacle> = sorted
            .into_iter()
            .filter(|o| {
                o.d_center.abs() < self.params.obs_traj_tresh
                    && py_mod(o.s_start - cur_s, self.scaled_max_s) < self.params.lookahead_dist
            })
            .collect();

        let mut out = SqpOutput::default();
        if !considered.is_empty() && self.ot_section_check {
            let (msg, diag) = self.sqp_solver(&mut considered, cur_s, now)?;
            if let Some(last) = msg.wpnts.last() {
                let end = considered[considered.len() - 1].s_end;
                out.merger = Some([
                    py_mod(end, self.scaled_max_s),
                    py_mod(last.s_m, self.scaled_max_s),
                ]);
            }
            out.evasion = Some(msg);
            out.solve = Some(diag);
        } else {
            out.clear_markers = true;
        }
        Ok(out)
    }

    fn sqp_solver(
        &mut self,
        considered: &mut [Obstacle],
        cur_s: f64,
        now: f64,
    ) -> Result<(OtWpntArray, SolveDiag), SqpError> {
        let max_s = self.scaled_max_s;
        let max_idx = self.scaled_max_idx;
        if max_idx <= 0 {
            return Err(SqpError::BadWaypoints);
        }
        if self.params.avoidance_resolution < 4 {
            return Err(SqpError::BadResolution);
        }
        let wrap_fix = self.params.fix_sqp_wrap;
        if wrap_fix {
            // The considered filter has already put s_start ahead of the car.
            for obs in considered.iter_mut() {
                let start = cur_s + py_mod(obs.s_start - cur_s, max_s);
                obs.s_end = start + py_mod(obs.s_end - obs.s_start, max_s);
                obs.s_center = start + py_mod(obs.s_center - obs.s_start, max_s);
                obs.s_start = start;
            }
        }
        group_objects(considered);
        let guess = considered[0].clone();
        let roc = |s: f64| if wrap_fix { py_mod(s, max_s) } else { s };
        let start_idx = npy::argmin_abs_diff(&self.scaled_s, roc(guess.s_start))
            .ok_or(SqpError::BadWaypoints)? as i64;
        let end_idx = npy::argmin_abs_diff(&self.scaled_s, roc(guess.s_end))
            .ok_or(SqpError::BadWaypoints)? as i64;
        let span = (end_idx - start_idx).rem_euclid(max_idx);
        let mut gb_idxs: Vec<usize> = (start_idx..start_idx + span)
            .map(|i| i.rem_euclid(max_idx) as usize)
            .collect();
        if gb_idxs.len() < 20 {
            gb_idxs = (0..20)
                .map(|i| {
                    ((guess.s_center / self.scaled_delta_s + i as f64) as i64).rem_euclid(max_idx)
                        as usize
                })
                .collect();
        }

        let (side, initial_apex) = self.more_space(&guess, &gb_idxs)?;
        self.desired_side = Some(side);
        let mut kappas = Vec::with_capacity(gb_idxs.len());
        for &i in &gb_idxs {
            kappas.push(
                self.scaled_wpnts
                    .get(i)
                    .ok_or(SqpError::BadWaypoints)?
                    .kappa_radpm,
            );
        }
        let max_kappa = kappas
            .iter()
            .fold(f64::NEG_INFINITY, |acc, k| acc.max(k.abs()));
        let outside = if npy::sum(&kappas) < 0.0 {
            Side::Left
        } else {
            Side::Right
        };

        if side == outside {
            for obs in considered.iter_mut() {
                let obs_len = py_mod(obs.s_end - obs.s_start, max_s);
                let enlongation = obs_len * max_kappa * (WIDTH_CAR + self.params.evasion_dist);
                let enlongation = py_min(enlongation, max_s * 0.15);
                obs.s_end += enlongation;
            }
        }

        let mut max_s_obs_end = 0.0;
        for obs in considered.iter() {
            if obs.s_end > max_s_obs_end {
                max_s_obs_end = obs.s_end;
            }
        }

        let start_avoidance = cur_s;
        let fwd_to_obs_end = py_mod(max_s_obs_end - cur_s, max_s);
        let avoidance_len = py_min(
            fwd_to_obs_end + self.params.back_to_raceline_after,
            max_s * 0.5,
        );
        let end_avoidance = start_avoidance + avoidance_len;

        let n = self.params.avoidance_resolution;
        let s_avoidance = npy::linspace(start_avoidance, end_avoidance, n);
        let delta_s = s_avoidance[1] - s_avoidance[0];
        let mut scaled_indices = Vec::with_capacity(n);
        for &s in &s_avoidance {
            let i = npy::argmin_abs_diff(&self.scaled_s, py_mod(s, max_s))
                .ok_or(SqpError::BadWaypoints)?;
            scaled_indices.push(i);
        }
        let bounds: Vec<(f64, f64)> = scaled_indices
            .iter()
            .map(|&i| {
                let w = &self.scaled_wpnts[i];
                (
                    -w.d_right + self.params.spline_bound_mindist,
                    w.d_left - self.params.spline_bound_mindist,
                )
            })
            .collect();

        let mut obs_indices: Vec<usize> = Vec::new();
        let mut obs_center_d: Vec<f64> = Vec::new();
        let mut obs_min_dist: Vec<f64> = Vec::new();
        for obs in considered.iter() {
            let i0 =
                npy::argmin_abs_diff(&s_avoidance, obs.s_start).ok_or(SqpError::BadWaypoints)?;
            let mut i1 =
                npy::argmin_abs_diff(&s_avoidance, obs.s_end).ok_or(SqpError::BadWaypoints)?;
            if i0 + 2 >= n {
                // The original only logs here.
                continue;
            }
            if obs.is_static || i1 == i0 {
                if i1 == i0 {
                    i1 = i0 + 1;
                }
                // np.full raises on a negative count; one short of i0 gives an empty range.
                if i1 + 1 < i0 {
                    return Err(SqpError::NegativeObstacleSpan);
                }
                for i in i0..=i1 {
                    obs_indices.push(i);
                    obs_center_d.push((obs.d_left + obs.d_right) / 2.0);
                    obs_min_dist.push(
                        (obs.d_left - obs.d_right) / 2.0 + WIDTH_CAR + self.params.evasion_dist,
                    );
                }
            } else {
                if i1 + 1 < i0 {
                    return Err(SqpError::NegativeObstacleSpan);
                }
                for (i, s_i) in s_avoidance.iter().enumerate().take(i1 + 1).skip(i0) {
                    let opp = self
                        .opponent
                        .as_ref()
                        .ok_or(SqpError::MissingOpponentTrajectory)?;
                    obs_indices.push(i);
                    // The original's `% max_opp_idx` divides metres by an index count.
                    let divisor = if wrap_fix { max_s } else { self.max_opp_idx };
                    let target = py_mod(*s_i, divisor);
                    let j = npy::argmin_abs_diff(&self.opponent_s, target)
                        .ok_or(SqpError::MissingOpponentTrajectory)?;
                    obs_center_d.push(opp[j].d_m);
                    obs_min_dist.push(WIDTH_CAR + self.params.evasion_dist);
                }
            }
        }

        // The updated waypoints only feed min_radius, which nothing reads, but the original
        // raises without them.
        if self.wpnts_updated.is_empty() || self.max_idx_updated <= 0 {
            return Err(SqpError::MissingUpdatedWaypoints);
        }
        let clipped_speed = if self.frenet.vx < 1.0 {
            1.0
        } else {
            self.frenet.vx
        };
        let idx = (scaled_indices[0] as i64).rem_euclid(self.max_idx_updated) as usize;
        let updated = self.wpnts_updated.get(idx).ok_or(SqpError::BadWaypoints)?;
        let radius_speed = py_min(clipped_speed, updated.vx_mps);
        if let Some(r) = npy::interp(radius_speed, &[1.0, 6.0, 7.0], &[0.2, 2.0, 4.0]) {
            self.min_radius = r;
        }

        let x0 = if self.past_avoidance_d.is_empty() {
            vec![initial_apex; n]
        } else {
            self.past_avoidance_d.clone()
        };

        let yaw = self.cur_yaw.ok_or(SqpError::MissingFrenetState)?;
        let (cur_x, cur_y) = self.cur_xy.ok_or(SqpError::NotReady)?;
        let e_psi = self.converter.e_psi(cur_x, cur_y, yaw);
        let mut problem = SqpProblem::new(
            n,
            delta_s,
            self.frenet.y,
            e_psi.tan() * delta_s,
            self.frenet.vx,
            side,
            obs_indices,
            obs_center_d,
            obs_min_dist,
        );
        problem.signed_desired_dd = self.params.fix_sqp_desired_dd;
        if self.params.fix_sqp_consecutive_constraint {
            problem.consecutive = ConsecutiveForm::Product;
        }
        let opts = Options {
            ftol: 1e-1,
            maxiter: 20,
            eps: slsqp::DEFAULT_EPS,
        };
        let result = slsqp::minimize(
            &problem,
            &x0,
            &bounds,
            SqpProblem::MEQ,
            problem.m(),
            opts,
            &mut self.ws,
        )?;
        let x = self.ws.x().to_vec();
        let diag = SolveDiag {
            max_violation: problem.max_violation(&x, &bounds),
            x0,
            bounds,
            x: x.clone(),
            fun: result.fun,
            status: result.status,
            nit: result.nit,
            nfev: result.nfev,
            njev: result.njev,
            side,
            augmented: result.augmented,
            delta_s,
            desired_dd: problem.desired_dd,
            obs_indices: problem.obs_indices.clone(),
            obs_center_d: problem.obs_center_d.clone(),
            obs_min_dist: problem.obs_min_dist.clone(),
        };

        let mut msg = OtWpntArray {
            stamp: now,
            ..Default::default()
        };
        if result.success() {
            // The original raises on an infinite count, so a zero waypoint spacing stops here.
            let count = (end_avoidance - start_avoidance) / self.scaled_delta_s;
            if !count.is_finite() || count > MAX_PATH_POINTS {
                return Err(SqpError::BadWaypoints);
            }
            let n_global = count as usize;
            let s_array = npy::linspace(start_avoidance, end_avoidance, n_global);
            let mut samples = Vec::with_capacity(n_global);
            for &s in &s_array {
                let d = npy::interp(s, &s_avoidance, &x).ok_or(SqpError::BadWaypoints)?;
                let (px, py) = self.converter.get_cartesian(py_mod(s, max_s), d);
                samples.push([px, py]);
            }
            let smoothed = self.ccma.filter(&samples)?;
            let (psi, kappa) = calc_head_curv_open(&smoothed, 0.1).ok_or(SqpError::BadWaypoints)?;
            let downsampled_v: Vec<f64> = scaled_indices
                .iter()
                .map(|&i| self.scaled_wpnts[i].vx_mps)
                .collect();
            let mut evasion_d = Vec::with_capacity(smoothed.len());
            for (i, p) in smoothed.iter().enumerate() {
                let (s, d) = self.converter.get_frenet(p[0], p[1]);
                let v = npy::interp(s_array[i], &s_avoidance, &downsampled_v)
                    .ok_or(SqpError::BadWaypoints)?;
                evasion_d.push(d);
                msg.wpnts.push(Wpnt {
                    // The original's id is len() of the list being built by the comprehension,
                    // which is always 0.
                    id: 0,
                    s_m: s,
                    d_m: d,
                    x_m: p[0],
                    y_m: p[1],
                    psi_rad: psi[i] + std::f64::consts::FRAC_PI_2,
                    kappa_radpm: kappa[i],
                    vx_mps: v,
                    ..Default::default()
                });
            }
            self.past_avoidance_d = x;
            self.last_ot_side = if np_mean(&evasion_d) > 0.0 {
                "left"
            } else {
                "right"
            }
            .to_owned();
        } else {
            self.past_avoidance_d.clear();
        }
        Ok((msg, diag))
    }

    fn more_space(&self, obstacle: &Obstacle, gb_idxs: &[usize]) -> Result<(Side, f64), SqpError> {
        let near_idx = gb_idxs[gb_idxs.len() / 2];
        let w = self
            .scaled_wpnts
            .get(near_idx)
            .ok_or(SqpError::BadWaypoints)?;
        let (wall_left, wall_right) = (w.d_left, w.d_right);
        let left_gap = wall_left - obstacle.d_left;
        let right_gap = obstacle.d_right + wall_right;
        let min_space = self.params.evasion_dist + self.params.spline_bound_mindist;
        let left_ok = left_gap >= min_space;
        let right_ok = right_gap >= min_space;
        let side = if left_ok && !right_ok {
            Side::Left
        } else if right_ok && !left_ok {
            Side::Right
        } else if left_gap >= right_gap {
            Side::Left
        } else {
            Side::Right
        };
        Ok(match side {
            Side::Left => {
                let apex = py_max(obstacle.d_left + self.params.evasion_dist, 0.0);
                (
                    side,
                    py_min(apex, wall_left - self.params.spline_bound_mindist),
                )
            }
            Side::Right => {
                let apex = py_min(obstacle.d_right - self.params.evasion_dist, 0.0);
                (
                    side,
                    py_max(apex, -wall_right + self.params.spline_bound_mindist),
                )
            }
        })
    }
}

/// `group_objects`: widens the first obstacle to cover all of them, in place.
fn group_objects(obstacles: &mut [Obstacle]) {
    let mut first = obstacles[0].clone();
    for obs in obstacles.iter() {
        if obs.d_left > first.d_left {
            first.d_left = obs.d_left;
        }
        if obs.d_right < first.d_right {
            first.d_right = obs.d_right;
        }
        if obs.s_start < first.s_start {
            first.s_start = obs.s_start;
        }
        if obs.s_end > first.s_end {
            first.s_end = obs.s_end;
        }
    }
    first.s_center = (first.s_start + first.s_end) / 2.0;
    obstacles[0] = first;
}
