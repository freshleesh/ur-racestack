//! `creating_autonomous_car/planner/planner/local_planning.py`.
//!
//! The file is a partial student skeleton. `cluster`, `l_shape_fitting`, `tracking` and `trailing`
//! contain `### Write your code ###`, so as written the perception never produces an obstacle and
//! `trailing` returns `base_speed`. Those stubs are reproduced in `SkeletonPerception`; no new
//! perception is added here. Everything else (Frenet spline, builders, spline avoidance) is complete
//! in the original and is ported. A real perception plugs in through the `Perception` trait.

use crate::error::PlannerError;
use crate::interp::PiecewiseCubic;
use crate::np::{linspace, np_minimum, py_int};
use serde::Deserialize;
use std::f64::consts::PI;
use unicorn_core::math::{np_argmin, py_max, py_min, py_mod};
use unicorn_core::msgs::LaserScan;
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Free,
    Trailing,
    SplineAvoid,
}

fn default_mode() -> String {
    "spline_avoid".into()
}
fn d_local_horizon() -> f64 {
    5.0
}
fn d_ds_step() -> f64 {
    0.25
}
fn d_s_blend() -> f64 {
    3.0
}
fn d_d_safe() -> f64 {
    0.7
}
fn d_s_in() -> f64 {
    2.0
}
fn d_s_out() -> f64 {
    2.5
}
fn d_trigger_range() -> f64 {
    8.0
}
fn d_margin() -> f64 {
    0.2
}
fn d_obs_radius() -> f64 {
    0.4
}
fn d_track_half_w() -> f64 {
    0.8
}
fn d_a_lat_max() -> f64 {
    6.0
}
fn d_vx_scale_avoid() -> f64 {
    0.5
}
fn d_dyn_speed_thresh() -> f64 {
    0.5
}
fn d_true() -> bool {
    true
}
fn d_clamp_buffer() -> f64 {
    0.05
}

/// Names and code defaults from `gp(...)`. `stack_master/config/local_planning.yaml` overrides
/// `trigger_range` (10.0) and `margin` (0.1); use `from_ros_yaml` to get what the launch runs.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct LocalPlanningParams {
    #[serde(default = "default_mode")]
    pub mode: String,
    #[serde(default = "d_local_horizon")]
    pub local_horizon: f64,
    #[serde(default = "d_ds_step")]
    pub ds_step: f64,
    #[serde(default = "d_s_blend")]
    pub s_blend: f64,
    #[serde(default = "d_d_safe")]
    pub d_safe: f64,
    #[serde(default = "d_s_in")]
    pub s_in: f64,
    #[serde(default = "d_s_out")]
    pub s_out: f64,
    #[serde(default = "d_trigger_range")]
    pub trigger_range: f64,
    #[serde(default = "d_margin")]
    pub margin: f64,
    #[serde(default = "d_obs_radius")]
    pub obs_radius: f64,
    #[serde(default = "d_track_half_w")]
    pub track_half_w: f64,
    #[serde(default = "d_a_lat_max")]
    pub a_lat_max: f64,
    #[serde(default = "d_vx_scale_avoid")]
    pub vx_scale_avoid: f64,
    #[serde(default = "d_dyn_speed_thresh")]
    pub dyn_speed_thresh: f64,
    #[serde(default = "d_true")]
    pub clamp_to_walls: bool,
    #[serde(default = "d_clamp_buffer")]
    pub clamp_buffer: f64,
}

impl Default for LocalPlanningParams {
    fn default() -> Self {
        serde_yaml::from_str("{}").expect("all fields have serde defaults")
    }
}

impl LocalPlanningParams {
    /// Parses a ROS 2 parameter file with a `local_planning.ros__parameters` section.
    pub fn from_ros_yaml(text: &str) -> Result<Self, PlannerError> {
        let doc: serde_yaml::Value =
            serde_yaml::from_str(text).map_err(|e| PlannerError::Yaml(e.to_string()))?;
        let section = doc
            .get("local_planning")
            .and_then(|c| c.get("ros__parameters"))
            .ok_or_else(|| {
                PlannerError::Yaml("no local_planning.ros__parameters section".into())
            })?;
        serde_yaml::from_value(section.clone()).map_err(|e| PlannerError::Yaml(e.to_string()))
    }
}

/// The tracker's output: `state` is `[x, y, vx, vy]`. The covariance stays with the perception.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Track {
    pub state: [f64; 4],
    pub misses: u32,
}

/// The student-written part of the original pipeline.
pub trait Perception {
    /// `cluster`, `l_shape_fitting` and `tracking`: returns the new track.
    fn update(
        &mut self,
        xy: &ScanXy,
        angle_inc: f64,
        track: Option<Track>,
        dt: f64,
        ego: [f64; 3],
    ) -> Option<Track>;
    /// `trailing`: the speed cap.
    fn trailing(&self, track: Option<&Track>, ego: [f64; 3], ego_v: f64) -> f64;
}

/// The skeleton as written, with its TODOs left empty.
#[derive(Debug, Clone, Copy, Default)]
pub struct SkeletonPerception;

impl Perception for SkeletonPerception {
    fn update(
        &mut self,
        _xy: &ScanXy,
        _angle_inc: f64,
        track: Option<Track>,
        _dt: f64,
        _ego: [f64; 3],
    ) -> Option<Track> {
        const MAX_MISSES: u32 = 10;
        let mut t = track?;
        t.misses += 1;
        if t.misses > MAX_MISSES {
            None
        } else {
            Some(t)
        }
    }

    fn trailing(&self, _track: Option<&Track>, _ego: [f64; 3], _ego_v: f64) -> f64 {
        4.0
    }
}

/// `scan_to_xy` output: invalid beams are NaN.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ScanXy {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
}

/// `scan_to_xy` (provided in the skeleton).
pub fn scan_to_xy(ranges: &[f64], angle_min: f64, angle_inc: f64) -> ScanXy {
    const R_MIN: f64 = 0.05;
    const R_MAX: f64 = 10.0;
    let mut out = ScanXy {
        x: Vec::with_capacity(ranges.len()),
        y: Vec::with_capacity(ranges.len()),
    };
    for (i, &r) in ranges.iter().enumerate() {
        let a = angle_min + i as f64 * angle_inc;
        if r.is_finite() && (R_MIN..=R_MAX).contains(&r) {
            out.x.push(r * a.cos());
            out.y.push(r * a.sin());
        } else {
            out.x.push(f64::NAN);
            out.y.push(f64::NAN);
        }
    }
    out
}

/// `quaternion_to_yaw` (provided in the skeleton).
pub fn quaternion_to_yaw(qx: f64, qy: f64, qz: f64, qw: f64) -> f64 {
    (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz))
}

/// `geom_psi_kappa`: only `kappa` is read by the node.
pub fn geom_kappa(x: &[f64], y: &[f64]) -> Vec<f64> {
    let n = x.len();
    let mut kappa = vec![0.0; n];
    for i in 1..n.saturating_sub(1) {
        let dx = (x[i + 1] - x[i - 1]) * 0.5;
        let dy = (y[i + 1] - y[i - 1]) * 0.5;
        let ddx = x[i + 1] - 2.0 * x[i] + x[i - 1];
        let ddy = y[i + 1] - 2.0 * y[i] + y[i - 1];
        let denom = (dx * dx + dy * dy).powf(1.5);
        kappa[i] = (dx * ddy - dy * ddx) / py_max(denom, 1e-9);
    }
    kappa
}

struct FrenetSpline {
    sx: PiecewiseCubic,
    sy: PiecewiseCubic,
    vx: PiecewiseCubic,
    dl: PiecewiseCubic,
    dr: PiecewiseCubic,
    s_samples: Vec<f64>,
    x_samples: Vec<f64>,
    y_samples: Vec<f64>,
    s_total: f64,
}

/// A committed or candidate avoidance (`_avoid_state`).
#[derive(Debug, Clone)]
pub struct AvoidState {
    pub label: &'static str,
    pub d_avoid: f64,
    pub s_d: f64,
    pub ego_s_init: f64,
    pub ego_d_init: f64,
    cs: PiecewiseCubic,
}

/// Which builder produced the output (`used_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsedMode {
    Free,
    Trailing,
    SplineAvoid,
}

impl UsedMode {
    pub fn name(self) -> &'static str {
        match self {
            UsedMode::Free => "free",
            UsedMode::Trailing => "trailing",
            UsedMode::SplineAvoid => "spline_avoid",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LocalOutput {
    pub wpnts: Vec<Wpnt>,
    pub used_mode: UsedMode,
}

pub struct LocalPlanning<P: Perception = SkeletonPerception> {
    params: LocalPlanningParams,
    mode: Mode,
    perception: P,
    spline: Option<FrenetSpline>,
    pub track: Option<Track>,
    last_scan_t: Option<f64>,
    ego: [f64; 3],
    ev: f64,
    have_pose: bool,
    ego_s: f64,
    ego_d: f64,
    avoid: Option<AvoidState>,
}

impl LocalPlanning<SkeletonPerception> {
    pub fn new(params: &LocalPlanningParams) -> Self {
        Self::with_perception(params, SkeletonPerception)
    }
}

impl<P: Perception> LocalPlanning<P> {
    pub fn with_perception(params: &LocalPlanningParams, perception: P) -> Self {
        let mode = match params.mode.as_str() {
            "trailing" => Mode::Trailing,
            "spline_avoid" => Mode::SplineAvoid,
            // Unknown names warn and behave as 'free' in the original.
            _ => Mode::Free,
        };
        Self {
            params: params.clone(),
            mode,
            perception,
            spline: None,
            track: None,
            last_scan_t: None,
            ego: [0.0; 3],
            ev: 0.0,
            have_pose: false,
            ego_s: 0.0,
            ego_d: 0.0,
            avoid: None,
        }
    }

    /// Drops a committed avoidance.
    pub fn clear_avoid_state(&mut self) {
        self.avoid = None;
    }

    pub fn avoid_state(&self) -> Option<&AvoidState> {
        self.avoid.as_ref()
    }

    pub fn ego_frenet(&self) -> (f64, f64) {
        (self.ego_s, self.ego_d)
    }

    pub fn s_total(&self) -> Option<f64> {
        self.spline.as_ref().map(|s| s.s_total)
    }

    /// The odom topic. `yaw` comes from `quaternion_to_yaw`.
    pub fn on_odom(&mut self, x: f64, y: f64, yaw: f64, vx: f64) {
        self.ego = [x, y, yaw];
        self.ev = vx;
        self.have_pose = true;
    }

    /// `_build_frenet_spline`. Fewer than four waypoints are ignored, as in the original.
    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
        if wpnts.len() < 4 {
            return Ok(());
        }
        let mut x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let mut y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let mut vx: Vec<f64> = wpnts.iter().map(|w| w.vx_mps).collect();
        let mut dl: Vec<f64> = wpnts.iter().map(|w| w.d_left).collect();
        let mut dr: Vec<f64> = wpnts.iter().map(|w| w.d_right).collect();
        let n = x.len();
        if (x[0] - x[n - 1]).abs() > 1e-6 || (y[0] - y[n - 1]).abs() > 1e-6 {
            x.push(x[0]);
            y.push(y[0]);
            vx.push(vx[0]);
            dl.push(dl[0]);
            dr.push(dr[0]);
        }
        let mut s = Vec::with_capacity(x.len());
        s.push(0.0);
        for i in 1..x.len() {
            let dist = (x[i] - x[i - 1]).hypot(y[i] - y[i - 1]);
            s.push(s[i - 1] + dist);
        }
        let keep: Vec<usize> = (0..s.len())
            .filter(|&i| i == 0 || s[i] - s[i - 1] > 1e-9)
            .collect();
        let pick = |v: &[f64]| -> Vec<f64> { keep.iter().map(|&i| v[i]).collect() };
        let (s, x, y, vx, mut dl, mut dr) = (
            pick(&s),
            pick(&x),
            pick(&y),
            pick(&vx),
            pick(&dl),
            pick(&dr),
        );
        if dl.iter().all(|&v| v < 1e-3) {
            dl.fill(self.params.track_half_w);
        }
        if dr.iter().all(|&v| v < 1e-3) {
            dr.fill(self.params.track_half_w);
        }
        let m = s.len();
        self.spline = Some(FrenetSpline {
            sx: PiecewiseCubic::periodic(&s, &x)?,
            sy: PiecewiseCubic::periodic(&s, &y)?,
            vx: PiecewiseCubic::pchip(&s, &vx, false)?,
            dl: PiecewiseCubic::pchip(&s, &dl, false)?,
            dr: PiecewiseCubic::pchip(&s, &dr, false)?,
            s_samples: s[..m - 1].to_vec(),
            x_samples: x[..m - 1].to_vec(),
            y_samples: y[..m - 1].to_vec(),
            s_total: s[m - 1],
        });
        Ok(())
    }

    /// `_scan_cb`. Returns `None` until pose and waypoints have arrived, as the original skips.
    pub fn on_scan(
        &mut self,
        scan: &LaserScan,
        now: f64,
    ) -> Result<Option<LocalOutput>, PlannerError> {
        if !self.have_pose || self.spline.is_none() {
            return Ok(None);
        }
        let dt = match self.last_scan_t {
            None => 0.05,
            Some(t) => py_max(now - t, 1e-3),
        };
        self.last_scan_t = Some(now);
        let xy = scan_to_xy(&scan.ranges, scan.angle_min, scan.angle_increment);
        self.track = self
            .perception
            .update(&xy, scan.angle_increment, self.track, dt, self.ego);
        self.plan().map(Some)
    }

    /// Steps 2 to 4 of `_scan_cb`, without the perception.
    pub fn plan(&mut self) -> Result<LocalOutput, PlannerError> {
        let spline = self
            .spline
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let (s, d) = to_frenet(spline, self.ego[0], self.ego[1]);
        self.ego_s = s;
        self.ego_d = d;
        let (wpnts, used_mode) = match self.mode {
            Mode::Free => (self.build_passthrough()?, UsedMode::Free),
            Mode::Trailing => (self.build_trailing()?, UsedMode::Trailing),
            Mode::SplineAvoid => self.build_spline_avoid_or_fallback()?,
        };
        Ok(LocalOutput { wpnts, used_mode })
    }

    fn sp(&self) -> Result<&FrenetSpline, PlannerError> {
        self.spline
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))
    }

    fn n_pts(&self) -> Result<usize, PlannerError> {
        let n = py_int(
            self.params.local_horizon / self.params.ds_step,
            "local_horizon / ds_step",
        )? + 1;
        Ok(if n > 2 { n as usize } else { 2 })
    }

    /// `_make_local_wpnts`.
    fn make_local_wpnts(
        &self,
        target: &dyn Fn(f64) -> f64,
        v_cap: Option<f64>,
        use_curvature_cap: bool,
        vx_scale: f64,
        use_blend: bool,
    ) -> Result<Vec<Wpnt>, PlannerError> {
        let sp = self.sp()?;
        let p = &self.params;
        let n = self.n_pts()?;
        let delta = if use_blend {
            self.ego_d - target(self.ego_s)
        } else {
            0.0
        };
        let mut s_arr = Vec::with_capacity(n);
        let mut d_arr = Vec::with_capacity(n);
        for k in 0..n {
            let s_off = k as f64 * p.ds_step;
            let s = py_mod(self.ego_s + s_off, sp.s_total);
            let t = target(s);
            let d = if !use_blend || s_off >= p.s_blend {
                t
            } else {
                t + delta * (0.5 * (1.0 + (PI * s_off / p.s_blend).cos()))
            };
            s_arr.push(s);
            d_arr.push(d);
        }
        let mut xs = Vec::with_capacity(n);
        let mut ys = Vec::with_capacity(n);
        for (s, d) in s_arr.iter().zip(&d_arr) {
            let (x, y) = to_cartesian(sp, *s, *d);
            xs.push(x);
            ys.push(y);
        }
        let mut vx: Vec<f64> = s_arr
            .iter()
            .map(|&s| sp.vx.eval(py_mod(s, sp.s_total)))
            .collect();
        if let Some(cap) = v_cap {
            for v in &mut vx {
                *v = np_minimum(*v, cap);
            }
        }
        if use_curvature_cap {
            let kappa = geom_kappa(&xs, &ys);
            for (v, k) in vx.iter_mut().zip(&kappa) {
                // np.maximum: NaN propagates.
                let bounded = if k.is_nan() {
                    f64::NAN
                } else {
                    k.abs().max(1e-6)
                };
                let curv = (p.a_lat_max / bounded).sqrt();
                *v = np_minimum(*v, curv);
            }
        }
        if vx_scale != 1.0 {
            for v in &mut vx {
                *v *= vx_scale;
            }
        }
        Ok((0..n)
            .map(|k| {
                let (psi, kp) = psi_kappa_at(sp, s_arr[k]);
                Wpnt {
                    id: k as i32,
                    s_m: s_arr[k],
                    d_m: d_arr[k],
                    x_m: xs[k],
                    y_m: ys[k],
                    psi_rad: psi,
                    kappa_radpm: kp,
                    vx_mps: vx[k],
                    ..Wpnt::default()
                }
            })
            .collect())
    }

    fn build_passthrough(&self) -> Result<Vec<Wpnt>, PlannerError> {
        self.make_local_wpnts(&|_| 0.0, None, false, 1.0, true)
    }

    fn build_trailing(&self) -> Result<Vec<Wpnt>, PlannerError> {
        let cap = self
            .perception
            .trailing(self.track.as_ref(), self.ego, self.ev);
        self.make_local_wpnts(&|_| 0.0, Some(cap), false, 1.0, true)
    }

    fn build_from_avoid_state(&self, st: &AvoidState) -> Result<Vec<Wpnt>, PlannerError> {
        let total = self.sp()?.s_total;
        self.make_local_wpnts(
            &|s| avoid_d_at(st, s, total),
            None,
            true,
            self.params.vx_scale_avoid,
            false,
        )
    }

    fn build_spline_avoid_or_fallback(&mut self) -> Result<(Vec<Wpnt>, UsedMode), PlannerError> {
        let total = self.sp()?.s_total;
        if let Some(st) = &self.avoid {
            if py_mod(st.s_d - self.ego_s, total) > total / 2.0 {
                self.avoid = None;
            } else {
                return Ok((self.build_from_avoid_state(st)?, UsedMode::SplineAvoid));
            }
        }
        let Some(track) = self.track else {
            return Ok((self.build_passthrough()?, UsedMode::Free));
        };
        let [ox, oy, vx_obs, vy_obs] = track.state;
        let opp_speed = vx_obs.hypot(vy_obs);
        let sp = self.sp()?;
        let (s_obs, d_obs) = to_frenet(sp, ox, oy);
        let gap = py_mod(s_obs - self.ego_s, total);
        let dl_obs = sp.dl.eval(py_mod(s_obs, total));
        let dr_obs = sp.dr.eval(py_mod(s_obs, total));
        let in_front = 0.0 < gap && gap < self.params.trigger_range;
        let on_track = -dr_obs < d_obs && d_obs < dl_obs;
        if !(in_front && on_track) {
            return Ok((self.build_passthrough()?, UsedMode::Free));
        }
        if opp_speed > self.params.dyn_speed_thresh || gap < self.params.s_in {
            return Ok((self.build_trailing()?, UsedMode::Trailing));
        }

        let s_obs_rel = self.ego_s + gap;
        let mut best: Option<(f64, AvoidState)> = None;
        for (d_avoid, label) in [(self.params.d_safe, "left"), (-self.params.d_safe, "right")] {
            let Some(st) = self.make_avoidance_state(s_obs_rel, d_avoid, label, d_obs)? else {
                continue;
            };
            if let Some(cost) = self.evaluate_state(&st, ox, oy) {
                if best.as_ref().is_none_or(|(c, _)| cost < *c) {
                    best = Some((cost, st));
                }
            }
        }
        match best {
            None => Ok((self.build_trailing()?, UsedMode::Trailing)),
            Some((_, st)) => {
                let wpnts = self.build_from_avoid_state(&st)?;
                self.avoid = Some(st);
                Ok((wpnts, UsedMode::SplineAvoid))
            }
        }
    }

    /// `_make_avoidance_state`. `None` when the control points are not increasing.
    pub fn make_avoidance_state(
        &self,
        s_obs_rel: f64,
        d_avoid: f64,
        label: &'static str,
        d_obs: f64,
    ) -> Result<Option<AvoidState>, PlannerError> {
        let sp = self.sp()?;
        let p = &self.params;
        let s_d = s_obs_rel + p.s_out;
        let s_ctrl = [self.ego_s, s_obs_rel, s_d];
        if !(s_ctrl[1] - s_ctrl[0] > 1e-3 && s_ctrl[2] - s_ctrl[1] > 1e-3) {
            return Ok(None);
        }
        let raw = PiecewiseCubic::natural(&s_ctrl, &[self.ego_d, d_avoid, 0.0])?;
        let cs = if p.clamp_to_walls {
            let s_seq = linspace(self.ego_s, s_d, 40);
            let inset = p.margin + p.clamp_buffer;
            let safety = p.obs_radius + p.margin;
            let side = if d_avoid > 0.0 { 1.0 } else { -1.0 };
            let d_seq: Vec<f64> = s_seq
                .iter()
                .map(|&s| {
                    let mut d = raw.eval(s);
                    let ds_obs = s - s_obs_rel;
                    if ds_obs.abs() < safety {
                        let lat = (safety * safety - ds_obs * ds_obs).sqrt();
                        let target = d_obs + side * lat;
                        d = if side > 0.0 {
                            py_max(d, target)
                        } else {
                            py_min(d, target)
                        };
                    }
                    let dl = sp.dl.eval(py_mod(s, sp.s_total)) - inset;
                    let dr = -sp.dr.eval(py_mod(s, sp.s_total)) + inset;
                    if dl < dr {
                        0.5 * (dl + dr)
                    } else {
                        py_min(py_max(d, dr), dl)
                    }
                })
                .collect();
            PiecewiseCubic::pchip(&s_seq, &d_seq, false)?
        } else {
            raw
        };
        Ok(Some(AvoidState {
            label,
            d_avoid,
            s_d,
            ego_s_init: self.ego_s,
            ego_d_init: self.ego_d,
            cs,
        }))
    }

    /// `_evaluate_state`: the cost, or `None` when infeasible.
    pub fn evaluate_state(&self, st: &AvoidState, obs_x: f64, obs_y: f64) -> Option<f64> {
        let sp = self.spline.as_ref()?;
        let p = &self.params;
        let s_seq = linspace(st.ego_s_init, st.s_d, 60);
        let d_seq: Vec<f64> = s_seq
            .iter()
            .map(|&s| avoid_d_at(st, s, sp.s_total))
            .collect();
        for (&s, &d) in s_seq.iter().zip(&d_seq) {
            let dl = sp.dl.eval(py_mod(s, sp.s_total)) - p.margin;
            let dr = -sp.dr.eval(py_mod(s, sp.s_total)) + p.margin;
            if d > dl || d < dr {
                return None;
            }
        }
        let mut obs_dist = f64::INFINITY;
        for (&s, &d) in s_seq.iter().zip(&d_seq) {
            let (x, y) = to_cartesian(sp, s, d);
            let dist = (x - obs_x).hypot(y - obs_y);
            // np.min: NaN wins.
            obs_dist = if dist.is_nan() || obs_dist.is_nan() {
                f64::NAN
            } else {
                obs_dist.min(dist)
            };
        }
        let safety = p.obs_radius + p.margin;
        if obs_dist < safety {
            return None;
        }
        let mean_abs = d_seq.iter().map(|d| d.abs()).sum::<f64>() / d_seq.len() as f64;
        Some(5.0 / py_max(obs_dist - safety, 0.05) + mean_abs)
    }

    /// `_avoid_d_at`, for inspecting a candidate.
    pub fn avoid_d_at(&self, st: &AvoidState, s: f64) -> Option<f64> {
        self.spline.as_ref().map(|sp| avoid_d_at(st, s, sp.s_total))
    }

    /// `to_frenet` on the node's own periodic spline.
    pub fn to_frenet(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        self.spline.as_ref().map(|sp| to_frenet(sp, x, y))
    }

    /// `to_cartesian` on the node's own periodic spline.
    pub fn to_cartesian(&self, s: f64, d: f64) -> Option<(f64, f64)> {
        self.spline.as_ref().map(|sp| to_cartesian(sp, s, d))
    }
}

fn avoid_d_at(st: &AvoidState, s: f64, total: f64) -> f64 {
    let s_abs = st.ego_s_init + py_mod(s - st.ego_s_init, total);
    if s_abs <= st.ego_s_init {
        st.ego_d_init
    } else if s_abs >= st.s_d {
        0.0
    } else {
        st.cs.eval(s_abs)
    }
}

fn psi_kappa_at(sp: &FrenetSpline, s: f64) -> (f64, f64) {
    let s = py_mod(s, sp.s_total);
    let (dx, dy) = (sp.sx.eval_nu(s, 1), sp.sy.eval_nu(s, 1));
    let (ddx, ddy) = (sp.sx.eval_nu(s, 2), sp.sy.eval_nu(s, 2));
    let denom = (dx * dx + dy * dy).powf(1.5);
    (
        dy.atan2(dx),
        if denom > 1e-12 {
            (dx * ddy - dy * ddx) / denom
        } else {
            0.0
        },
    )
}

fn to_frenet(sp: &FrenetSpline, x: f64, y: f64) -> (f64, f64) {
    let i = np_argmin(
        sp.x_samples
            .iter()
            .zip(&sp.y_samples)
            .map(|(a, b)| (a - x) * (a - x) + (b - y) * (b - y)),
    )
    .unwrap_or(0);
    let mut s = sp.s_samples[i];
    for _ in 0..5 {
        let (rx, ry) = (sp.sx.eval(s) - x, sp.sy.eval(s) - y);
        let (dx, dy) = (sp.sx.eval_nu(s, 1), sp.sy.eval_nu(s, 1));
        let (ddx, ddy) = (sp.sx.eval_nu(s, 2), sp.sy.eval_nu(s, 2));
        let g = rx * dx + ry * dy;
        let gp = dx * dx + dy * dy + rx * ddx + ry * ddy;
        if gp.abs() < 1e-12 {
            break;
        }
        s = py_mod(s - g / gp, sp.s_total);
    }
    let (dx, dy) = (sp.sx.eval_nu(s, 1), sp.sy.eval_nu(s, 1));
    let nrm = dx.hypot(dy);
    if nrm < 1e-12 {
        return (s, 0.0);
    }
    (
        s,
        (x - sp.sx.eval(s)) * (-dy / nrm) + (y - sp.sy.eval(s)) * (dx / nrm),
    )
}

fn to_cartesian(sp: &FrenetSpline, s: f64, d: f64) -> (f64, f64) {
    let s = py_mod(s, sp.s_total);
    let (x0, y0) = (sp.sx.eval(s), sp.sy.eval(s));
    let (dx, dy) = (sp.sx.eval_nu(s, 1), sp.sy.eval_nu(s, 1));
    let nrm = dx.hypot(dy);
    if nrm < 1e-12 {
        return (x0, y0);
    }
    (x0 + d * (-dy / nrm), y0 + d * (dx / nrm))
}
