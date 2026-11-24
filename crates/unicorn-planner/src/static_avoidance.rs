//! `planner/spliner/spliner/static_avoidance_node.py`: Hermite spline around a static obstacle,
//! Savitzky-Golay smoothing, and a blend back to the raceline. Launched by `race.launch.xml`.

use crate::common::{
    converter_from, hermite_samples, samples_to_wpnts, unit_vector, wpnt_at, wpnt_spacing, GbMeta,
    PathSpeed,
};
use crate::error::PlannerError;
use crate::grid_filter::{GridFilter, OccupancyGrid};
use crate::np::{py_floordiv, py_imod, py_int};
use crate::savgol::savgol_filter_quadratic;
use crate::spliner::Side;
use unicorn_core::math::{py_max, py_min, py_mod};
use unicorn_core::msgs::{BehaviorStrategy, Obstacle, OtWpntArray};
use unicorn_core::{FrenetConverter, Wpnt};

const SMOOTH_OTWPNTS_WINDOW: usize = 51;
const GB_BLEND_LEN: usize = 40;
const N_ADDITIONAL: i64 = 100;

/// Declared parameters that this node reads.
#[derive(Debug, Clone, PartialEq)]
pub struct StaticParams {
    pub kernel_size: i64,
    pub post_sampling_dist: f64,
    pub post_min_dist: f64,
    pub post_max_dist: f64,
    pub spline_scale: f64,
    pub evasion_dist: f64,
    pub obs_traj_tresh: f64,
    pub spline_bound_mindist: f64,
    pub kd_obs_pred: f64,
    pub fixed_pred_time: f64,
}

impl Default for StaticParams {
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
            kd_obs_pred: 1.0,
            fixed_pred_time: 0.15,
        }
    }
}

impl StaticParams {
    /// Rounding from `dyn_param_cb`. `obs_traj_tresh`, `kd_obs_pred` and `fixed_pred_time` are
    /// only used by code the node never calls, so they have no effect here either.
    fn rounded(&self) -> Self {
        let r = |v: f64, f: f64| (v * f).round_ties_even() / f;
        Self {
            evasion_dist: r(self.evasion_dist, 20.0),
            obs_traj_tresh: r(self.obs_traj_tresh, 20.0),
            spline_bound_mindist: r(self.spline_bound_mindist, 20.0),
            kd_obs_pred: r(self.kd_obs_pred, 20.0),
            fixed_pred_time: r(self.fixed_pred_time, 100.0),
            ..self.clone()
        }
    }
}

pub struct StaticAvoidance {
    params: StaticParams,
    map: GridFilter,
    gb: Option<GbMeta>,
    converter: Option<FrenetConverter>,
    scaled: Vec<Wpnt>,
    obs_in_interest: Option<Obstacle>,
    cur_s: Option<f64>,
    pose: Option<[f64; 3]>,
}

impl StaticAvoidance {
    pub fn new(params: &StaticParams) -> Result<Self, PlannerError> {
        let mut map = GridFilter::new();
        map.set_erosion_kernel_size(params.kernel_size)?;
        Ok(Self {
            params: params.rounded(),
            map,
            gb: None,
            converter: None,
            scaled: Vec::new(),
            obs_in_interest: None,
            cur_s: None,
            pose: None,
        })
    }

    pub fn set_params(&mut self, params: &StaticParams) -> Result<(), PlannerError> {
        self.map.set_erosion_kernel_size(params.kernel_size)?;
        self.params = params.rounded();
        Ok(())
    }

    pub fn on_map(&mut self, msg: &OccupancyGrid) -> Result<(), PlannerError> {
        self.map.map_callback(msg)
    }

    pub fn on_behavior(&mut self, msg: &BehaviorStrategy) {
        self.obs_in_interest = msg.overtaking_targets.first().cloned();
    }

    pub fn on_odom_frenet(&mut self, s: f64) {
        self.cur_s = Some(s);
    }

    pub fn on_odom(&mut self, x: f64, y: f64, yaw: f64) {
        self.pose = Some([x, y, yaw]);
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

    fn more_space(&self, obstacle: &Obstacle, wp: &Wpnt) -> (Side, f64) {
        let radius = obstacle.size / 2.0;
        let pos_gap = wp.d_left - (obstacle.d_center + radius);
        let neg_gap = (obstacle.d_center - radius) + wp.d_right;
        let min_space = self.params.evasion_dist + self.params.spline_bound_mindist;
        let (pos_ok, neg_ok) = (pos_gap >= min_space, neg_gap >= min_space);
        let side = if pos_ok && !neg_ok {
            Side::Left
        } else if neg_ok && !pos_ok {
            Side::Right
        } else if pos_gap >= neg_gap {
            Side::Left
        } else {
            Side::Right
        };
        let d_apex = match side {
            Side::Left => {
                let d = obstacle.d_center + radius + self.params.evasion_dist;
                py_min(if d < 0.0 { 0.0 } else { d }, wp.d_left)
            }
            Side::Right => {
                let d = obstacle.d_center - radius - self.params.evasion_dist;
                py_max(if d > 0.0 { 0.0 } else { d }, -wp.d_right)
            }
        };
        (side, d_apex)
    }

    /// The 20 Hz `loop`.
    pub fn step(&mut self, now: f64) -> Result<OtWpntArray, PlannerError> {
        let cur_s = self
            .cur_s
            .ok_or(PlannerError::NotReady("/car_state/odom_frenet"))?;
        let pose = self.pose.ok_or(PlannerError::NotReady("/car_state/odom"))?;
        let gb = self.gb.ok_or(PlannerError::NotReady("/global_waypoints"))?;
        if self.scaled.is_empty() {
            return Err(PlannerError::NotReady("/global_waypoints_scaled"));
        }
        let Some(obs) = self.obs_in_interest.clone() else {
            return Ok(OtWpntArray::default());
        };
        let mut out = OtWpntArray {
            stamp: now,
            ..OtWpntArray::default()
        };
        let wpnt_dist = wpnt_spacing(&self.scaled)?;
        if !obs.is_static {
            return Ok(out);
        }
        let pre_dist = py_mod(obs.s_center - cur_s, gb.max_s);
        if pre_dist < 0.5 || pre_dist > gb.max_s / 2.0 {
            return Ok(out);
        }
        let obs_s_idx = py_imod(
            py_int(obs.s_center / wpnt_dist, "obs_s_idx")?,
            gb.max_idx,
            "obs_s_idx",
        )?;
        let (_, d_apex) = self.more_space(
            &obs,
            wpnt_at(&self.scaled, obs_s_idx, "gb_wpnts[obs_s_idx]")?,
        );

        let p = &self.params;
        let post_dist = py_min(
            py_min(py_max(pre_dist, p.post_min_dist), p.post_max_dist),
            gb.max_s / 2.0,
        );
        let num_post_ref = py_int(
            py_floordiv(
                post_dist,
                p.post_sampling_dist,
                "post_dist // sampling_dist",
            )?,
            "num_post_ref",
        )? + 1;

        let mut s_list = vec![obs.s_center];
        let mut d_list = vec![d_apex];
        for i in 0..num_post_ref {
            let f = (i + 1) as f64 / num_post_ref as f64;
            s_list.push(obs.s_center + post_dist * f);
            d_list.push(d_apex * (1.0 - f));
        }

        let converter = self
            .converter
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let mut points = Vec::with_capacity(s_list.len() + 1);
        let mut tangents = Vec::with_capacity(s_list.len() + 1);
        points.push([pose[0], pose[1]]);
        tangents.push(unit_vector(pose[2]));
        let mut last_idx = 0;
        for (s, d) in s_list.iter().zip(&d_list) {
            let s = py_mod(*s, gb.max_s);
            let idx = np_round_index(s / wpnt_dist, gb.max_idx)?;
            let (x, y) = converter.get_cartesian(s, *d);
            points.push([x, y]);
            tangents.push(unit_vector(
                wpnt_at(&self.scaled, idx, "gb_wpnts[s_idx]")?.psi_rad,
            ));
            last_idx = idx;
        }

        let mut samples = hermite_samples(&points, &tangents, p.spline_scale, wpnt_dist)?;
        if samples.len() >= SMOOTH_OTWPNTS_WINDOW {
            smooth_samples(&mut samples)?;
        }

        // Quadratic ease of the spline tail onto the raceline.
        if !samples.is_empty() {
            let n = samples.len();
            let blend = GB_BLEND_LEN.min(n - 1);
            for bi in 0..blend {
                let idx = n - blend + bi;
                let t = (bi + 1) as f64 / (blend + 1) as f64;
                let w = t * t;
                let gi = py_imod(
                    last_idx - blend as i64 + bi as i64 + 1,
                    gb.max_idx,
                    "gb_idx_for_blend",
                )?;
                let target = wpnt_at(&self.scaled, gi, "gb_wpnts[gb_idx_for_blend]")?;
                samples[idx][0] = samples[idx][0] * (1.0 - w) + target.x_m * w;
                samples[idx][1] = samples[idx][1] * (1.0 - w) + target.y_m * w;
            }
        }
        for i in 0..N_ADDITIONAL {
            let gi = py_imod(last_idx + i + 1, gb.max_idx, "xy_additional")?;
            let w = wpnt_at(&self.scaled, gi, "xy_additional")?;
            samples.push([w.x_m, w.y_m]);
        }

        if let Some(wpnts) = samples_to_wpnts(
            &samples,
            converter,
            &self.map,
            &self.scaled,
            wpnt_dist,
            gb.max_idx,
            PathSpeed::Constant(2.0),
        )? {
            out.wpnts = wpnts;
        }
        Ok(out)
    }
}

/// `np.round(s / dist).astype(int) % max_idx`. NaN casts to `i64::MIN`, as on x86-64.
pub(crate) fn np_round_index(v: f64, max_idx: i64) -> Result<i64, PlannerError> {
    let r = v.round_ties_even();
    let i = if r.is_finite() { r as i64 } else { i64::MIN };
    py_imod(i, max_idx, "s_idx")
}

fn smooth_samples(samples: &mut [[f64; 2]]) -> Result<(), PlannerError> {
    let n = samples.len();
    let start = samples[0];
    let end = samples[n - 1];
    let xs: Vec<f64> = samples.iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = samples.iter().map(|p| p[1]).collect();
    let fx = savgol_filter_quadratic(&xs, SMOOTH_OTWPNTS_WINDOW)?;
    let fy = savgol_filter_quadratic(&ys, SMOOTH_OTWPNTS_WINDOW)?;
    for (p, (x, y)) in samples.iter_mut().zip(fx.iter().zip(&fy)) {
        *p = [*x, *y];
    }
    let blend = 5.min(n - 1);
    for (bi, p) in samples.iter_mut().enumerate().take(blend) {
        let w = bi as f64 / blend as f64;
        p[0] = start[0] * (1.0 - w) + p[0] * w;
        p[1] = start[1] * (1.0 - w) + p[1] * w;
    }
    samples[0] = start;
    for bi in 0..blend {
        let idx = n - blend + bi;
        let w = bi as f64 / blend as f64;
        samples[idx][0] = samples[idx][0] * (1.0 - w) + end[0] * w;
        samples[idx][1] = samples[idx][1] * (1.0 - w) + end[1] * w;
    }
    samples[n - 1] = end;
    Ok(())
}
