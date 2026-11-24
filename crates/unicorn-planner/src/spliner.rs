//! `planner/spliner/spliner/spliner_node.py`: pre/post-apex spline in Frenet coordinates.
//! `race.launch.xml` does not start this node; the launch runs start v2, static and recovery.

use crate::common::{converter_from, GbMeta};
use crate::error::PlannerError;
use crate::interp::InterpolatedUnivariateSpline;
use crate::np::{arange, py_imod, py_int, s_to_index};
use unicorn_core::math::{np_clip, py_mod};
use unicorn_core::msgs::{Obstacle, OtWpntArray};
use unicorn_core::{FrenetConverter, Wpnt};

const LOOKAHEAD: f64 = 10.0;
const SPLINE_RESOLUTION: f64 = 0.1;

/// Declared parameters, unrounded, with the defaults from `declare_all_parameters`.
#[derive(Debug, Clone, PartialEq)]
pub struct SplinerParams {
    pub kernel_size: i64,
    pub post_sampling_dist: f64,
    pub post_min_dist: f64,
    pub post_max_dist: f64,
    pub spline_scale: f64,
    pub evasion_dist: f64,
    pub obs_traj_tresh: f64,
    pub spline_bound_mindist: f64,
    pub pre_apex_dist0: f64,
    pub pre_apex_dist1: f64,
    pub pre_apex_dist2: f64,
    pub post_apex_dist0: f64,
    pub post_apex_dist1: f64,
    pub post_apex_dist2: f64,
    pub kd_obs_pred: f64,
    pub fixed_pred_time: f64,
    /// Predicts on a copy, so a held message is not advanced again on every tick
    /// (`spliner_node.py:514,580`).
    pub fix_spliner_obs_propagation: bool,
    /// Keeps `pre_apex_dist0 > dist1 > dist2`, so the spline knots always increase
    /// (`spliner_node.py:213-214`).
    pub fix_spliner_pre_apex: bool,
}

impl Default for SplinerParams {
    fn default() -> Self {
        Self {
            kernel_size: 8,
            post_sampling_dist: 5.0,
            post_min_dist: 1.5,
            post_max_dist: 5.0,
            spline_scale: 0.8,
            evasion_dist: 0.6,
            obs_traj_tresh: 1.0,
            spline_bound_mindist: 0.30,
            pre_apex_dist0: 4.0,
            pre_apex_dist1: 3.0,
            pre_apex_dist2: 2.0,
            post_apex_dist0: 4.5,
            post_apex_dist1: 5.0,
            post_apex_dist2: 5.5,
            kd_obs_pred: 1.0,
            fixed_pred_time: 0.15,
            fix_spliner_obs_propagation: false,
            fix_spliner_pre_apex: false,
        }
    }
}

/// Values `dyn_param_cb` derives from the parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SplinerTuning {
    /// `[pre_apex_0, pre_apex_1, pre_apex_2, 0, post_apex_0, post_apex_1, post_apex_2]`
    pub spline_params: [f64; 7],
    pub evasion_dist: f64,
    pub obs_traj_tresh: f64,
    pub spline_bound_mindist: f64,
    pub kd_obs_pred: f64,
    pub fixed_pred_time: f64,
}

impl SplinerParams {
    /// Rounding and ordering from `dyn_param_cb`, including its reversed `min` on the pre-apex
    /// distances: see the report's bug list.
    pub fn tuning(&self) -> SplinerTuning {
        let r = |v: f64, f: f64| (v * f).round_ties_even() / f;
        let (pre0, pre1, pre2) = if self.fix_spliner_pre_apex {
            // Half-metre steps, and the last knot (-dist2 + 0.1) stays before the apex.
            let pre0 = py_max2(r(self.pre_apex_dist0, 2.0), 1.5);
            let pre1 = py_max2(r(py_min2(pre0 - 0.5, self.pre_apex_dist1), 2.0), 1.0);
            let pre2 = py_max2(r(py_min2(pre1 - 0.5, self.pre_apex_dist2), 2.0), 0.5);
            (pre0, pre1, pre2)
        } else {
            let pre0 = r(self.pre_apex_dist0, 2.0);
            let pre1 = r(py_min2(pre0 + 0.5, self.pre_apex_dist1), 2.0);
            let pre2 = r(py_min2(pre1 + 0.5, self.pre_apex_dist2), 2.0);
            (pre0, pre1, pre2)
        };
        let post0 = r(self.post_apex_dist0, 2.0);
        let post1 = r(py_max2(post0 + 0.5, self.post_apex_dist1), 2.0);
        let post2 = r(py_max2(post1 + 0.5, self.post_apex_dist2), 2.0);
        SplinerTuning {
            spline_params: [-pre0, -pre1, -pre2 + 0.1, 0.0, post0, post1, post2],
            evasion_dist: r(self.evasion_dist, 20.0),
            obs_traj_tresh: r(self.obs_traj_tresh, 20.0),
            spline_bound_mindist: r(self.spline_bound_mindist, 20.0),
            kd_obs_pred: r(self.kd_obs_pred, 20.0),
            fixed_pred_time: r(self.fixed_pred_time, 100.0),
        }
    }
}

impl SplinerParams {
    /// `dyn_param_cb` builds its next values from the stored, already derived ones rather than
    /// from what was requested. Call this after applying a change to keep that behaviour.
    pub fn rebase_on(&mut self, t: &SplinerTuning) {
        self.pre_apex_dist0 = t.spline_params[0].abs();
        self.pre_apex_dist1 = t.spline_params[1].abs();
        self.pre_apex_dist2 = (t.spline_params[2] - 0.1).abs();
        self.post_apex_dist0 = t.spline_params[4];
        self.post_apex_dist1 = t.spline_params[5];
        self.post_apex_dist2 = t.spline_params[6];
        self.evasion_dist = t.evasion_dist;
        self.obs_traj_tresh = t.obs_traj_tresh;
        self.spline_bound_mindist = t.spline_bound_mindist;
        self.kd_obs_pred = t.kd_obs_pred;
        self.fixed_pred_time = t.fixed_pred_time;
    }
}

fn py_min2(a: f64, b: f64) -> f64 {
    unicorn_core::math::py_min(a, b)
}

fn py_max2(a: f64, b: f64) -> f64 {
    unicorn_core::math::py_max(a, b)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

impl Side {
    pub fn name(self) -> &'static str {
        match self {
            Side::Left => "left",
            Side::Right => "right",
        }
    }
}

pub struct ObstacleSpliner {
    tuning: SplinerTuning,
    obstacles: Vec<Obstacle>,
    gb: Option<GbMeta>,
    converter: Option<FrenetConverter>,
    scaled: Vec<Wpnt>,
    cur_s: Option<f64>,
    cur_d: f64,
    cur_vs: f64,
    last_switch_time: f64,
    last_ot_side: String,
    fix_obs_propagation: bool,
    last_predicted_s: Option<f64>,
}

impl ObstacleSpliner {
    /// `now` stands in for the clock read in `__init__` that seeds `last_switch_time`.
    pub fn new(params: &SplinerParams, now: f64) -> Self {
        Self {
            tuning: params.tuning(),
            obstacles: Vec::new(),
            gb: None,
            converter: None,
            scaled: Vec::new(),
            cur_s: None,
            cur_d: 0.0,
            cur_vs: 0.0,
            last_switch_time: now,
            last_ot_side: String::new(),
            fix_obs_propagation: params.fix_spliner_obs_propagation,
            last_predicted_s: None,
        }
    }

    pub fn set_params(&mut self, params: &SplinerParams) {
        self.tuning = params.tuning();
    }

    /// `s_center` of the obstacle planned around on the last tick, after prediction.
    pub fn last_predicted_s(&self) -> Option<f64> {
        self.last_predicted_s
    }

    pub fn tuning(&self) -> &SplinerTuning {
        &self.tuning
    }

    pub fn on_obstacles(&mut self, obstacles: Vec<Obstacle>) {
        self.obstacles = obstacles;
    }

    pub fn on_odom_frenet(&mut self, s: f64, d: f64, vs: f64) {
        self.cur_s = Some(s);
        self.cur_d = d;
        self.cur_vs = vs;
    }

    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
        if self.gb.is_none() {
            self.gb = Some(GbMeta::from_wpnts(wpnts)?);
        }
        if self.converter.is_none() {
            self.converter = Some(converter_from(wpnts, true)?);
        }
        Ok(())
    }

    pub fn on_global_waypoints_scaled(&mut self, wpnts: Vec<Wpnt>) {
        self.scaled = wpnts;
    }

    /// The obstacle list as the node holds it. `step` advances it in place: see the report.
    pub fn obstacles(&self) -> &[Obstacle] {
        &self.obstacles
    }

    pub fn last_ot_side(&self) -> &str {
        &self.last_ot_side
    }

    pub fn last_switch_time(&self) -> f64 {
        self.last_switch_time
    }

    /// The 20 Hz `loop`.
    pub fn step(&mut self, now: f64) -> Result<OtWpntArray, PlannerError> {
        let cur_s = self
            .cur_s
            .ok_or(PlannerError::NotReady("/car_state/odom_frenet"))?;
        let gb = self.gb.ok_or(PlannerError::NotReady("/global_waypoints"))?;
        if self.scaled.is_empty() {
            return Err(PlannerError::NotReady("/global_waypoints_scaled"));
        }
        if self.obstacles.is_empty() {
            return Ok(OtWpntArray::default());
        }
        self.do_spline(now, cur_s, gb)
    }

    fn filter_obstacles(&mut self, cur_s: f64, max_s: f64) -> Option<Obstacle> {
        let mut closest: Option<(f64, Obstacle)> = None;
        let SplinerTuning {
            obs_traj_tresh,
            fixed_pred_time,
            ..
        } = self.tuning;
        let copy_first = self.fix_obs_propagation;
        for held in &mut self.obstacles {
            let mut copy;
            let obs = if copy_first {
                copy = held.clone();
                &mut copy
            } else {
                held
            };
            // Written so that a NaN d_center is skipped, as the original's list filter does.
            #[allow(clippy::neg_cmp_op_on_partial_ord)]
            if !(obs.d_center.abs() < obs_traj_tresh) {
                continue;
            }
            // The Python mutates the stored message here, so an obstacle is propagated again
            // on every tick until a new message replaces it. That is preserved.
            if py_mod(obs.s_center - cur_s, max_s) < 10.0 {
                let delta_s = fixed_pred_time * obs.vs;
                let delta_d = fixed_pred_time * obs.vd;
                obs.s_start = py_mod(obs.s_start + delta_s, max_s);
                obs.s_center = py_mod(obs.s_center + delta_s, max_s);
                obs.s_end = py_mod(obs.s_end + delta_s, max_s);
                obs.d_left += delta_d;
                obs.d_center += delta_d;
                obs.d_right += delta_d;
            }
            let dist = py_mod(obs.s_center - cur_s, max_s);
            if dist < LOOKAHEAD && closest.as_ref().is_none_or(|(best, _)| dist < *best) {
                closest = Some((dist, obs.clone()));
            }
        }
        closest.map(|(_, o)| o)
    }

    fn more_space(&self, obstacle: &Obstacle, wpnt: &Wpnt) -> (Side, f64) {
        let t = &self.tuning;
        let left_gap = (wpnt.d_left - obstacle.d_left).abs();
        let right_gap = (wpnt.d_right + obstacle.d_right).abs();
        let min_space = t.evasion_dist + t.spline_bound_mindist;
        let right = |d: f64| if d > 0.0 { 0.0 } else { d };
        let left = |d: f64| if d < 0.0 { 0.0 } else { d };
        if right_gap > min_space && left_gap < min_space {
            (Side::Right, right(obstacle.d_right - t.evasion_dist))
        } else if left_gap > min_space && right_gap < min_space {
            (Side::Left, left(obstacle.d_left + t.evasion_dist))
        } else {
            let cand_left = obstacle.d_left + t.evasion_dist;
            let cand_right = obstacle.d_right - t.evasion_dist;
            if cand_left.abs() <= cand_right.abs() {
                (Side::Left, left(cand_left))
            } else {
                (Side::Right, right(cand_right))
            }
        }
    }

    fn do_spline(&mut self, now: f64, cur_s: f64, gb: GbMeta) -> Result<OtWpntArray, PlannerError> {
        let wpnt_dist = crate::common::wpnt_spacing(&self.scaled)?;
        let mut out = OtWpntArray::default();
        let closest = self.filter_obstacles(cur_s, gb.max_s);
        self.last_predicted_s = closest.as_ref().map(|o| o.s_center);
        let Some(closest) = closest else {
            return Ok(out);
        };

        let s_apex = if closest.s_end < closest.s_start {
            (closest.s_end + gb.max_s + closest.s_start) / 2.0
        } else {
            (closest.s_end + closest.s_start) / 2.0
        };
        let mut gb_first = 0;
        let mut kappa_sum = 0.0;
        for i in 0..20 {
            let idx = py_imod(
                py_int(s_apex / wpnt_dist + f64::from(i), "gb_idxs")?,
                gb.max_idx,
                "gb_idxs",
            )?;
            if i == 0 {
                gb_first = idx;
            }
            kappa_sum += crate::common::wpnt_at(&self.scaled, idx, "gb_wpnts[gb_idx]")?.kappa_radpm;
        }
        let outside = if kappa_sum < 0.0 {
            Side::Left
        } else {
            Side::Right
        };
        let first = *crate::common::wpnt_at(&self.scaled, gb_first, "gb_wpnts[gb_idxs[0]]")?;
        let (more_space, d_apex) = self.more_space(&closest, &first);

        let scale = np_clip(1.0 + self.cur_vs / gb.vmax, 1.0, 1.5);
        let mut si = [0.0; 7];
        let mut di = [0.0; 7];
        for (i, &param) in self.tuning.spline_params.iter().enumerate() {
            let dst = param * scale;
            si[i] = if outside == more_space {
                s_apex + dst * 1.75
            } else {
                s_apex + dst
            };
            di[i] = if dst == 0.0 { d_apex } else { 0.0 };
        }
        let spline = InterpolatedUnivariateSpline::new(&si, &di)?;
        let mut evasion_s = arange(si[0], si[6], SPLINE_RESOLUTION)?;
        let evasion_d: Vec<f64> = evasion_s
            .iter()
            .map(|&s| {
                let v = spline.eval(s);
                if d_apex < 0.0 {
                    np_clip(v, d_apex, 0.0)
                } else {
                    np_clip(v, 0.0, d_apex)
                }
            })
            .collect();
        for s in &mut evasion_s {
            *s = py_mod(*s, gb.max_s);
        }

        let converter = self
            .converter
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let mut danger = self.cur_d.abs() > 0.25 && more_space.name() != self.last_ot_side;
        out.wpnts.reserve(evasion_s.len());
        for (i, (&s, &d)) in evasion_s.iter().zip(&evasion_d).enumerate() {
            let gb_i = s_to_index(s, wpnt_dist, gb.max_idx, "gb_wpnt_i")?;
            let w = crate::common::wpnt_at(&self.scaled, gb_i, "gb_wpnts[gb_wpnt_i]")?;
            if d.abs() > SPLINE_RESOLUTION {
                let tb = if more_space == Side::Left {
                    w.d_left
                } else {
                    w.d_right
                };
                if d.abs() > tb.abs() - self.tuning.spline_bound_mindist {
                    danger = true;
                    break;
                }
            }
            let vi = if outside == more_space {
                w.vx_mps
            } else {
                w.vx_mps * 0.9
            };
            let (x, y) = converter.get_cartesian(s, d);
            out.wpnts.push(Wpnt {
                id: i as i32,
                x_m: x,
                y_m: y,
                s_m: s,
                d_m: d,
                vx_mps: vi,
                ..Wpnt::default()
            });
        }

        out.stamp = now;
        if !danger {
            out.ot_side = more_space.name().to_string();
            out.ot_line = outside.name().to_string();
            let switched = self.last_ot_side != more_space.name();
            out.side_switch = switched;
            out.last_switch_time = self.last_switch_time;
            if switched {
                self.last_switch_time = now;
            }
            self.last_ot_side = more_space.name().to_string();
        } else {
            out.wpnts.clear();
            // Fools the state machine into cooling down, as the original's comment says.
            out.side_switch = true;
            self.last_switch_time = now;
        }
        Ok(out)
    }
}
