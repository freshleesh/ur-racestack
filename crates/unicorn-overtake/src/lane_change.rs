//! `lane_change_planner/change_avoidance_node.py`: switches to a pre-built lane around the
//! opponent, with cosine ramps in and out.

use crate::ccma::{Ccma, CcmaError};
use crate::grid_filter::{GridError, GridFilter, OccupancyGrid};
use crate::head_curv::calc_head_curv_open;
use crate::npy;
use crate::sqp::Side;
use std::f64::consts::{FRAC_PI_2, PI};
use unicorn_core::frenet::FrenetConverter;
use unicorn_core::math::{np_mean, py_mod};
use unicorn_core::msgs::{Obstacle, OtWpntArray, PredictionArray};
use unicorn_core::spline::SplineError;
use unicorn_core::wpnt::Wpnt;

const WIDTH_CAR: f64 = 0.30;
const SIDE_SWITCH_FRAMES: u32 = 10;
const CLEAR_AFTER_FRAMES: u32 = 5;
const DOWN_SAMPLED_DELTA_S: f64 = 0.1;
/// Far beyond any real path. Stops a corrupt waypoint spacing from asking for a huge allocation.
const MAX_PATH_POINTS: f64 = 1e7;

/// Parameters, with the defaults the node declares.
#[derive(Debug, Clone, PartialEq)]
pub struct LaneChangeParams {
    pub evasion_dist: f64,
    pub safety_margin: f64,
    pub back_to_raceline_before: f64,
    pub back_to_raceline_after: f64,
    pub obs_traj_tresh: f64,
    pub spline_bound_mindist: f64,
    pub lane_offset: f64,
    pub pred_timeout: f64,
    pub max_evasion_start_offset: f64,
    /// Not declared as a parameter in the original; `self.lookahead` stays 15.
    pub lookahead: f64,
    /// Plans on copies of the prediction obstacles, so `s_end` elongation cannot accumulate between
    /// prediction messages. Original lines 422, 591, 1001.
    pub fix_lane_prediction_mutation: bool,
    /// Votes for a side from each obstacle's own gaps, at the waypoint beside that obstacle, and
    /// averages only the gaps of the obstacles voting for that side. Original lines 449-450, 622,
    /// 642.
    pub fix_lane_gap_average: bool,
}

impl Default for LaneChangeParams {
    fn default() -> Self {
        Self {
            evasion_dist: 0.3,
            safety_margin: 0.1,
            back_to_raceline_before: 3.0,
            back_to_raceline_after: 3.0,
            obs_traj_tresh: 2.0,
            spline_bound_mindist: 0.3,
            lane_offset: 0.35,
            pred_timeout: 0.5,
            max_evasion_start_offset: 0.8,
            lookahead: 15.0,
            fix_lane_prediction_mutation: false,
            fix_lane_gap_average: false,
        }
    }
}

/// Each variant marks a point where the original raises an exception.
#[derive(Debug, thiserror::Error)]
pub enum LaneChangeError {
    #[error("required messages have not arrived")]
    NotReady,
    #[error("waypoint list is too short or has bad ids")]
    BadWaypoints,
    #[error("the centerline has not arrived, so there are no lanes")]
    NoLanes,
    #[error(transparent)]
    Ccma(#[from] CcmaError),
    #[error(transparent)]
    Spline(#[from] SplineError),
    #[error(transparent)]
    Grid(#[from] GridError),
}

/// What one `loop()` publishes.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaneChangeOutput {
    /// `/planner/avoidance/otwpnts`. `Some` with waypoints on success, `Some` with no waypoints
    /// from `clear_all_markers`, and `None` when nothing is published.
    pub evasion: Option<OtWpntArray>,
    /// `/planner/avoidance/merger`.
    pub merger: Option<[f64; 2]>,
    /// `clear_all_markers` ran.
    pub cleared: bool,
    /// For debug markers, present with a successful path.
    pub debug: Option<LaneChangeDebug>,
}

/// What the original draws on its debug marker topics.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaneChangeDebug {
    /// `/spline_sample_points`: the path before smoothing.
    pub samples: Vec<[f64; 2]>,
    /// `/planner/avoidance/start_end_markers`, on the raceline: path start, obstacle start,
    /// obstacle end, path end.
    pub start_end: [[f64; 2]; 4],
}

/// A generated lane.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Lanes {
    pub outer: Vec<Wpnt>,
    pub inner: Vec<Wpnt>,
}

// In the original the considered list holds references. Perception obstacles come from a deep
// copy, but prediction obstacles are the node's own objects, so planning edits them in place
// and the edits persist until the next prediction message. This index preserves that.
#[derive(Debug, Clone, Copy)]
enum ObsRef {
    Local(usize),
    Prediction(usize),
}

/// `ChangeAvoidanceNode`: callbacks are methods and the timer body is [`LaneChange::step`].
#[derive(Debug, Clone)]
pub struct LaneChange {
    pub params: LaneChangeParams,
    converter: FrenetConverter,
    ccma: Ccma,
    pub map_filter: GridFilter,

    center_wpnts: Vec<Wpnt>,
    lanes: Option<Lanes>,

    obs_perception: Vec<Obstacle>,
    obs_prediction: Vec<Obstacle>,
    obs_prediction_pred_id: i32,
    last_pred_stamp: Option<f64>,
    force_trailing: bool,

    current_s: Option<f64>,
    current_d: Option<f64>,
    have_cartesian: bool,
    have_local_wpnts: bool,

    scaled_wpnts: Vec<Wpnt>,
    scaled_s: Vec<f64>,
    scaled_vmax: Option<f64>,
    scaled_max_idx: i64,
    scaled_max_s: f64,
    scaled_delta_s: f64,

    committed_side: Option<Side>,
    pending_side: Option<Side>,
    pending_count: u32,
    no_evasion_count: u32,
}

impl LaneChange {
    pub fn new(
        params: LaneChangeParams,
        global_waypoints: &[Wpnt],
    ) -> Result<Self, LaneChangeError> {
        let x: Vec<f64> = global_waypoints.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = global_waypoints.iter().map(|w| w.y_m).collect();
        Ok(Self {
            params,
            converter: FrenetConverter::new(&x, &y, None)?,
            ccma: Ccma::new(10, 5),
            map_filter: GridFilter::new(7),
            center_wpnts: Vec::new(),
            lanes: None,
            obs_perception: Vec::new(),
            obs_prediction: Vec::new(),
            obs_prediction_pred_id: 0,
            last_pred_stamp: None,
            force_trailing: true,
            current_s: None,
            current_d: None,
            have_cartesian: false,
            have_local_wpnts: false,
            scaled_wpnts: Vec::new(),
            scaled_s: Vec::new(),
            scaled_vmax: None,
            scaled_max_idx: 0,
            scaled_max_s: 0.0,
            scaled_delta_s: 0.0,
            committed_side: None,
            pending_side: None,
            pending_count: 0,
            no_evasion_count: 0,
        })
    }

    /// `/tracking/obstacles`.
    pub fn obs_perception_cb(&mut self, obstacles: &[Obstacle]) {
        self.obs_perception = obstacles.iter().filter(|o| !o.is_static).cloned().collect();
    }

    /// `/opponent_prediction/obstacles`.
    pub fn obs_prediction_cb(&mut self, obstacles: &[Obstacle]) {
        self.obs_prediction = obstacles.to_vec();
    }

    /// `/opponent_prediction/obstacles_pred`. `now` is the receive time in seconds.
    pub fn obstacle_prediction_cb(&mut self, data: &PredictionArray, now: f64) {
        self.obs_prediction_pred_id = data.id;
        if !data.predictions.is_empty() {
            self.last_pred_stamp = Some(now);
        }
    }

    /// `/opponent_prediction/force_trailing`.
    pub fn force_trailing_cb(&mut self, value: bool) {
        self.force_trailing = value;
    }

    /// `/car_state/odom_frenet`, as position `(s, d)`.
    pub fn state_frenet_cb(&mut self, s: f64, d: f64) {
        self.current_s = Some(s);
        self.current_d = Some(d);
    }

    /// `/car_state/odom`.
    pub fn state_cartesian_cb(&mut self) {
        self.have_cartesian = true;
    }

    /// `/global_waypoints_scaled`.
    pub fn scaled_wpnts_cb(&mut self, wpnts: &[Wpnt]) -> Result<(), LaneChangeError> {
        if wpnts.len() < 2 {
            return Err(LaneChangeError::BadWaypoints);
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

    /// `/behavior_strategy`. The original only stores the local waypoints; they gate startup.
    pub fn behavior_cb(&mut self) {
        self.have_local_wpnts = true;
    }

    /// `/centerline_waypoints`. Generates the lanes the first time, as the constructor does.
    pub fn center_wpnts_cb(&mut self, wpnts: &[Wpnt]) -> Result<(), LaneChangeError> {
        self.center_wpnts = wpnts.to_vec();
        if self.lanes.is_none() {
            self.generate_lanes()?;
        }
        Ok(())
    }

    /// `/map`.
    pub fn map_cb(&mut self, grid: &OccupancyGrid) -> Result<(), LaneChangeError> {
        self.map_filter.map_callback(grid)?;
        Ok(())
    }

    /// `lane_offset` as set through `dyn_param_cb`: regenerates the lanes if it changed.
    pub fn set_lane_offset(&mut self, value: f64) -> Result<(), LaneChangeError> {
        let changed = value != self.params.lane_offset;
        self.params.lane_offset = value;
        if changed && !self.center_wpnts.is_empty() {
            self.generate_lanes()?;
        }
        Ok(())
    }

    pub fn lanes(&self) -> Option<&Lanes> {
        self.lanes.as_ref()
    }

    pub fn committed_side(&self) -> Option<Side> {
        self.committed_side
    }

    /// All the messages the constructor blocks on have arrived.
    pub fn ready(&self) -> bool {
        self.lanes.is_some()
            && !self.scaled_wpnts.is_empty()
            && self.have_cartesian
            && self.have_local_wpnts
            && self.current_s.is_some()
    }

    fn prediction_is_fresh(&self, now: f64) -> bool {
        match self.last_pred_stamp {
            None => false,
            Some(stamp) => now - stamp <= self.params.pred_timeout,
        }
    }

    /// The timer body at 20 Hz. `now` is the clock in seconds.
    pub fn step(&mut self, now: f64) -> Result<LaneChangeOutput, LaneChangeError> {
        if !self.ready() {
            return Err(LaneChangeError::NotReady);
        }
        let mut out = LaneChangeOutput::default();
        let mut local = self.obs_perception.clone();
        let considered = self.obstacle_preprocessing(&mut local);

        let mut evasion_ok = false;
        if !considered.is_empty() && self.prediction_is_fresh(now) && !self.force_trailing {
            if let Some((msg, debug)) = self.lane_change(&considered, &mut local, now)? {
                if let Some(last) = msg.wpnts.last() {
                    evasion_ok = true;
                    let end = self.obs(&local, considered[considered.len() - 1]).s_end;
                    out.merger = Some([
                        py_mod(end, self.scaled_max_s),
                        py_mod(last.s_m, self.scaled_max_s),
                    ]);
                }
                out.evasion = Some(msg);
                out.debug = Some(debug);
            }
        }

        if evasion_ok {
            self.no_evasion_count = 0;
        } else {
            self.no_evasion_count += 1;
            if self.no_evasion_count == CLEAR_AFTER_FRAMES {
                out.cleared = true;
                out.evasion = Some(OtWpntArray {
                    stamp: now,
                    ..Default::default()
                });
                self.committed_side = None;
                self.pending_side = None;
                self.pending_count = 0;
            }
        }
        Ok(out)
    }

    fn obs<'a>(&'a self, local: &'a [Obstacle], r: ObsRef) -> &'a Obstacle {
        match r {
            ObsRef::Local(i) => &local[i],
            ObsRef::Prediction(i) => &self.obs_prediction[i],
        }
    }

    fn obs_mut<'a>(&'a mut self, local: &'a mut [Obstacle], r: ObsRef) -> &'a mut Obstacle {
        match r {
            ObsRef::Local(i) => &mut local[i],
            ObsRef::Prediction(i) => &mut self.obs_prediction[i],
        }
    }

    fn obstacle_preprocessing(&self, local: &mut Vec<Obstacle>) -> Vec<ObsRef> {
        local.sort_by(|a, b| {
            a.s_start
                .partial_cmp(&b.s_start)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let (Some(cur_s), Some(cur_d)) = (self.current_s, self.current_d) else {
            return Vec::new();
        };
        let mut considered = Vec::new();
        for i in 0..local.len() {
            let obs = &local[i];
            if py_mod(obs.s_start - cur_s, self.scaled_max_s) < self.params.lookahead
                && (obs.d_center - cur_d).abs() < self.params.obs_traj_tresh
            {
                if obs.id == self.obs_prediction_pred_id && !self.obs_prediction.is_empty() {
                    if self.params.fix_lane_prediction_mutation {
                        considered.extend(
                            (0..self.obs_prediction.len()).map(|j| ObsRef::Local(local.len() + j)),
                        );
                        local.extend_from_slice(&self.obs_prediction);
                    } else {
                        considered.extend((0..self.obs_prediction.len()).map(ObsRef::Prediction));
                    }
                } else {
                    considered.push(ObsRef::Local(i));
                }
            }
        }
        considered
    }

    fn apply_side_hysteresis(&mut self, raw: Side) -> Side {
        match self.committed_side {
            None => {
                self.committed_side = Some(raw);
                self.pending_side = None;
                self.pending_count = 0;
                raw
            }
            Some(committed) if committed == raw => {
                self.pending_side = None;
                self.pending_count = 0;
                committed
            }
            Some(committed) => {
                if self.pending_side == Some(raw) {
                    self.pending_count += 1;
                } else {
                    self.pending_side = Some(raw);
                    self.pending_count = 1;
                }
                if self.pending_count >= SIDE_SWITCH_FRAMES {
                    self.committed_side = Some(raw);
                    self.pending_side = None;
                    self.pending_count = 0;
                    raw
                } else {
                    committed
                }
            }
        }
    }

    /// `more_space`: `(side, left_gap, right_gap)`. The original's apex goes into an initial
    /// guess that nothing reads, so it is not computed.
    fn more_space(&self, obstacle: &Obstacle, wp: &Wpnt) -> (Option<Side>, f64, f64) {
        let left_gap = wp.d_left - obstacle.d_left;
        let right_gap = wp.d_right + obstacle.d_right;
        let min_space =
            self.params.spline_bound_mindist + WIDTH_CAR / 2.0 + self.params.safety_margin;
        let side = if right_gap > min_space && left_gap < min_space {
            Some(Side::Right)
        } else if left_gap > min_space && right_gap < min_space {
            Some(Side::Left)
        } else if left_gap < min_space && right_gap < min_space {
            None
        } else if left_gap >= right_gap {
            Some(Side::Left)
        } else {
            Some(Side::Right)
        };
        (side, left_gap, right_gap)
    }

    fn unwrap_forward(&self, s: f64, ref_s: f64) -> f64 {
        let mut fwd = py_mod(s - ref_s, self.scaled_max_s);
        if fwd > self.scaled_max_s - 1.0 {
            fwd = 0.0;
        }
        ref_s + fwd
    }

    /// Returns `None` where the original returns without publishing.
    fn lane_change(
        &mut self,
        considered: &[ObsRef],
        local: &mut [Obstacle],
        now: f64,
    ) -> Result<Option<(OtWpntArray, LaneChangeDebug)>, LaneChangeError> {
        let max_s = self.scaled_max_s;
        let max_idx = self.scaled_max_idx;
        if max_idx <= 0 {
            return Err(LaneChangeError::BadWaypoints);
        }
        let current_s = self.current_s.ok_or(LaneChangeError::NotReady)?;
        let current_d = self.current_d.ok_or(LaneChangeError::NotReady)?;

        for &r in considered {
            let (s_start, s_end, s_center) = {
                let o = self.obs(local, r);
                (
                    self.unwrap_forward(o.s_start, current_s),
                    self.unwrap_forward(o.s_end, current_s),
                    self.unwrap_forward(o.s_center, current_s),
                )
            };
            let o = self.obs_mut(local, r);
            o.s_start = s_start;
            o.s_end = s_end;
            o.s_center = s_center;
            if o.s_end < o.s_start {
                o.s_end += max_s;
            }
        }

        let first = self.obs(local, considered[0]).clone();
        let last_end = self.obs(local, considered[considered.len() - 1]).s_end;
        let start_idx = npy::argmin_abs_diff(&self.scaled_s, py_mod(first.s_start, max_s))
            .ok_or(LaneChangeError::BadWaypoints)? as i64;
        let end_idx = npy::argmin_abs_diff(&self.scaled_s, py_mod(last_end, max_s))
            .ok_or(LaneChangeError::BadWaypoints)? as i64;
        let span = (end_idx - start_idx).rem_euclid(max_idx);
        let mut gb_idxs: Vec<usize> = (start_idx..start_idx + span)
            .map(|i| i.rem_euclid(max_idx) as usize)
            .collect();
        if gb_idxs.len() < 20 {
            gb_idxs = (0..20)
                .map(|i| {
                    ((first.s_center / self.scaled_delta_s + i as f64) as i64).rem_euclid(max_idx)
                        as usize
                })
                .collect();
        }
        let gap_wp = *self
            .scaled_wpnts
            .get(gb_idxs[0])
            .ok_or(LaneChangeError::BadWaypoints)?;

        let (side, _, _) = self.more_space(&first, &gap_wp);
        let mut kappas = Vec::with_capacity(gb_idxs.len());
        for &i in &gb_idxs {
            kappas.push(
                self.scaled_wpnts
                    .get(i)
                    .ok_or(LaneChangeError::BadWaypoints)?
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

        if side == Some(outside) {
            let (evasion, cap) = (self.params.evasion_dist, max_s * 0.15);
            for &r in considered {
                let o = self.obs_mut(local, r);
                let obs_len = o.s_end - o.s_start;
                let enlongation = obs_len * max_kappa * (WIDTH_CAR + evasion);
                let enlongation = if cap < enlongation { cap } else { enlongation };
                o.s_end += enlongation;
            }
        }

        let mut obs_start_u = f64::INFINITY;
        let mut obs_end_u = f64::NEG_INFINITY;
        for &r in considered {
            let o = self.obs(local, r);
            if o.s_start < obs_start_u {
                obs_start_u = o.s_start;
            }
            if o.s_end > obs_end_u {
                obs_end_u = o.s_end;
            }
        }

        // s_avoidance: only its size is used once the unread initial guess is removed.
        let count =
            ((obs_end_u + DOWN_SAMPLED_DELTA_S - obs_start_u) / DOWN_SAMPLED_DELTA_S).ceil();
        if count.is_nan() || count <= 0.0 {
            return Ok(None);
        }

        let (mut left_count, mut right_count) = (0u32, 0u32);
        let (mut left_gap_sum, mut right_gap_sum) = (0.0, 0.0);
        for &r in considered {
            let o = self.obs(local, r);
            let gap_fix = self.params.fix_lane_gap_average;
            let wp = if gap_fix {
                let at = npy::argmin_abs_diff(&self.scaled_s, py_mod(o.s_center, max_s));
                at.map_or(gap_wp, |i| self.scaled_wpnts[i])
            } else {
                gap_wp
            };
            let (side, left_gap, right_gap) = self.more_space(o, &wp);
            if !gap_fix {
                left_gap_sum += left_gap;
                right_gap_sum += right_gap;
            }
            match side {
                Some(Side::Left) => {
                    left_count += 1;
                    if gap_fix {
                        left_gap_sum += left_gap;
                    }
                }
                Some(Side::Right) => {
                    right_count += 1;
                    if gap_fix {
                        right_gap_sum += right_gap;
                    }
                }
                None => {}
            }
        }
        let left_gap_avg = if left_count > 0 {
            left_gap_sum / f64::from(left_count)
        } else {
            0.0
        };
        let right_gap_avg = if right_count > 0 {
            right_gap_sum / f64::from(right_count)
        } else {
            0.0
        };

        let raw_side =
            if left_count > right_count && left_gap_avg > right_gap_avg && left_gap_avg > WIDTH_CAR
            {
                Side::Left
            } else if right_count > left_count
                && right_gap_avg > left_gap_avg
                && right_gap_avg > WIDTH_CAR
            {
                Side::Right
            } else {
                return Ok(None);
            };
        let preferred = self.apply_side_hysteresis(raw_side);

        let lanes = self.lanes.as_ref().ok_or(LaneChangeError::NoLanes)?;
        let target = if preferred == Side::Left {
            &lanes.outer
        } else {
            &lanes.inner
        };

        let start_s = current_s;
        let end_s = (obs_end_u + self.params.back_to_raceline_after).min(start_s + max_s * 0.5);
        // The original raises on an infinite count, so a zero waypoint spacing stops here.
        let count = (end_s - start_s) / self.scaled_delta_s;
        if count.is_infinite() || count > MAX_PATH_POINTS {
            return Err(LaneChangeError::BadWaypoints);
        }
        let n_samples = (count as i64).max(5) as usize;
        let s_lin = npy::linspace(start_s, end_s, n_samples);
        let lane_d = lane_d_at_s(target, &s_lin, max_s)?;

        let ramp_in = self.params.back_to_raceline_before;
        let ramp_out = self.params.back_to_raceline_after;
        let mut samples = Vec::with_capacity(n_samples);
        for (i, &s) in s_lin.iter().enumerate() {
            let w = if s < obs_start_u - ramp_in || s > obs_end_u + ramp_out {
                0.0
            } else if s < obs_start_u {
                0.5 * (1.0 - (PI * (s - (obs_start_u - ramp_in)) / ramp_in).cos())
            } else if s > obs_end_u {
                0.5 * (1.0 + (PI * (s - obs_end_u) / ramp_out).cos())
            } else {
                1.0
            };
            let (x, y) = self
                .converter
                .get_cartesian(py_mod(s, max_s), w * lane_d[i]);
            samples.push([x, y]);
        }
        if samples.len() < 3
            || samples
                .iter()
                .any(|p| !p[0].is_finite() || !p[1].is_finite())
        {
            return Ok(None);
        }
        if samples
            .iter()
            .any(|p| !self.map_filter.is_point_inside(p[0], p[1]))
        {
            return Ok(None);
        }

        let smoothed = self.ccma.filter(&samples)?;

        let mut rows: Vec<([f64; 2], f64, f64)> = Vec::with_capacity(smoothed.len());
        let mut last_s = f64::NEG_INFINITY;
        for p in &smoothed {
            let (raw_s, d) = self.converter.get_frenet(p[0], p[1]);
            let s = start_s + py_mod(raw_s - start_s, max_s);
            if s - last_s > 1e-4 {
                last_s = s;
                rows.push((*p, s, d));
            }
        }
        // The drop mask compares each point with its predecessor before any are removed.
        if rows.len() >= 2 {
            let mut kept = Vec::with_capacity(rows.len());
            kept.push(rows[0]);
            for pair in rows.windows(2) {
                let (a, b) = (pair[0].0, pair[1].0);
                if ((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])).sqrt() > 1e-6 {
                    kept.push(pair[1]);
                }
            }
            rows = kept;
        }
        if rows.len() < 3
            || rows
                .iter()
                .any(|r| !r.0[0].is_finite() || !r.0[1].is_finite())
        {
            return Ok(None);
        }

        let coords: Vec<[f64; 2]> = rows.iter().map(|r| r.0).collect();
        let (psi, kappa) =
            calc_head_curv_open(&coords, 0.1).ok_or(LaneChangeError::BadWaypoints)?;

        let wrapped: Vec<f64> = rows.iter().map(|r| py_mod(r.1, max_s)).collect();
        let temp_idx =
            npy::argmin_abs_diff(&wrapped, current_s).ok_or(LaneChangeError::BadWaypoints)?;
        if (current_d - rows[temp_idx].2).abs() > self.params.max_evasion_start_offset {
            return Ok(None);
        }

        let mut msg = OtWpntArray {
            stamp: now,
            ..Default::default()
        };
        msg.wpnts.reserve(rows.len());
        for (i, r) in rows.iter().enumerate() {
            msg.wpnts.push(Wpnt {
                // The original's id is len() of an empty list, so always 0.
                id: 0,
                s_m: wrapped[i],
                d_m: r.2,
                x_m: r.0[0],
                y_m: r.0[1],
                psi_rad: psi[i] + FRAC_PI_2,
                kappa_radpm: kappa[i],
                vx_mps: 0.0,
                ..Default::default()
            });
        }
        let on_raceline = |s: f64| {
            let (x, y) = self.converter.get_cartesian(py_mod(s, max_s), 0.0);
            [x, y]
        };
        let debug = LaneChangeDebug {
            start_end: [
                on_raceline(start_s),
                on_raceline(obs_start_u),
                on_raceline(obs_end_u),
                on_raceline(end_s),
            ],
            samples,
        };
        Ok(Some((msg, debug)))
    }

    /// `generate_lanes`.
    pub fn generate_lanes(&mut self) -> Result<(), LaneChangeError> {
        if self.center_wpnts.len() < 2 {
            return Err(LaneChangeError::NoLanes);
        }
        let offset = self.params.lane_offset;
        let mut outer_xy = Vec::with_capacity(self.center_wpnts.len());
        let mut inner_xy = Vec::with_capacity(self.center_wpnts.len());
        for w in &self.center_wpnts {
            let (nx, ny) = (w.psi_rad.sin(), -w.psi_rad.cos());
            outer_xy.push([w.x_m + nx * offset, w.y_m + ny * offset]);
            inner_xy.push([w.x_m - nx * offset, w.y_m - ny * offset]);
        }
        let mut outer = resample_lane(&outer_xy, 0.1);
        let mut inner = resample_lane(&inner_xy, 0.1);
        let frenet = |pts: &[[f64; 2]]| -> (Vec<f64>, Vec<f64>) {
            pts.iter()
                .map(|p| self.converter.get_frenet(p[0], p[1]))
                .unzip()
        };
        let (mut outer_s, mut outer_d) = frenet(&outer);
        let (mut inner_s, mut inner_d) = frenet(&inner);
        if np_mean(&outer_d) < np_mean(&inner_d) {
            std::mem::swap(&mut outer, &mut inner);
            std::mem::swap(&mut outer_s, &mut inner_s);
            std::mem::swap(&mut outer_d, &mut inner_d);
        }
        let build = |xy: &[[f64; 2]], s: &[f64], d: &[f64]| -> Result<Vec<Wpnt>, LaneChangeError> {
            let (psi, kappa) = calc_head_curv_open(xy, 0.1).ok_or(LaneChangeError::BadWaypoints)?;
            Ok((0..xy.len())
                .map(|i| Wpnt {
                    id: i as i32,
                    x_m: xy[i][0],
                    y_m: xy[i][1],
                    s_m: s[i],
                    d_m: d[i],
                    psi_rad: psi[i] + FRAC_PI_2,
                    kappa_radpm: kappa[i],
                    ..Default::default()
                })
                .collect())
        };
        self.lanes = Some(Lanes {
            outer: build(&outer, &outer_s, &outer_d)?,
            inner: build(&inner, &inner_s, &inner_d)?,
        });
        Ok(())
    }
}

/// `resample_lane`.
fn resample_lane(xy: &[[f64; 2]], resolution: f64) -> Vec<[f64; 2]> {
    let mut s = Vec::with_capacity(xy.len());
    s.push(0.0);
    let mut total = 0.0;
    for pair in xy.windows(2) {
        total += (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
        s.push(total);
    }
    let xs: Vec<f64> = xy.iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = xy.iter().map(|p| p[1]).collect();
    // np.arange(0, stop, step).
    let count = (total / resolution).ceil().max(0.0) as usize;
    (0..count)
        .filter_map(|i| {
            let q = i as f64 * resolution;
            Some([npy::interp(q, &s, &xs)?, npy::interp(q, &s, &ys)?])
        })
        .collect()
}

/// `_lane_d_at_s`.
fn lane_d_at_s(lane: &[Wpnt], s_query: &[f64], max_s: f64) -> Result<Vec<f64>, LaneChangeError> {
    let mut order: Vec<usize> = (0..lane.len()).collect();
    order.sort_by(|&a, &b| {
        lane[a]
            .s_m
            .partial_cmp(&lane[b].s_m)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut ls: Vec<f64> = order.iter().map(|&i| lane[i].s_m).collect();
    let mut ld: Vec<f64> = order.iter().map(|&i| lane[i].d_m).collect();
    let n = ls.len();
    ls.extend_from_within(..n);
    ld.extend_from_within(..n);
    for v in &mut ls[n..] {
        *v += max_s;
    }
    s_query
        .iter()
        .map(|&s| npy::interp(s, &ls, &ld).ok_or(LaneChangeError::NoLanes))
        .collect()
}
