//! Overtaking line interpolation (`overtaking_sector_tuner/ot_interpolator.py`) and the computation
//! of the matplotlib picker (`overtaking_sector_tuner/ot_sector_slicer.py`).
//!
//! The original's `InterpolatedUnivariateSpline` is a cubic not-a-knot interpolant, as is
//! `unicorn_core::CubicSpline`; the two agree to the tolerance stated in the report.

use serde::Deserialize;
use std::path::Path;
use unicorn_core::spline::SplineError;
use unicorn_core::{CubicSpline, FrenetConverter, Wpnt};

use crate::frenet_conversion_server::converter_from_wpnts;
use crate::numpy::py_repr;
use crate::sector_tuner::{field, ros_parameters, yaml_float, SectorError, SlicerState};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub struct OtSector {
    pub start: i64,
    pub end: i64,
    #[serde(default)]
    pub ot_flag: bool,
}

/// The `ot_sector_tuner` parameters as declared from `ot_sectors.yaml`.
#[derive(Debug, Clone, PartialEq)]
pub struct OtParams {
    pub n_sectors: usize,
    pub yeet_factor: f64,
    /// `int(spline_len)`. The save path writes it as a float, so both spellings must load.
    pub spline_len: i64,
    pub ot_sector_begin: f64,
    pub sectors: Vec<OtSector>,
    pub save_params: bool,
    pub save_yaml_path: String,
}

impl OtParams {
    pub fn from_yaml(text: &str) -> Result<Self, SectorError> {
        let p = ros_parameters(text, "ot_sector_tuner")?;
        let n_sectors: usize = field(&p, "n_sectors")?;
        let sectors = (0..n_sectors)
            .map(|i| field(&p, &format!("Overtaking_sector{i}")))
            .collect::<Result<Vec<OtSector>, _>>()?;
        Ok(Self {
            n_sectors,
            yeet_factor: field(&p, "yeet_factor")?,
            spline_len: field::<f64>(&p, "spline_len")? as i64,
            ot_sector_begin: p
                .get("ot_sector_begin")
                .and_then(serde_yaml::Value::as_f64)
                .unwrap_or(0.5),
            sectors,
            save_params: p
                .get("save_params")
                .and_then(serde_yaml::Value::as_bool)
                .unwrap_or(false),
            save_yaml_path: p
                .get("save_yaml_path")
                .and_then(serde_yaml::Value::as_str)
                .unwrap_or("")
                .to_string(),
        })
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self, SectorError> {
        Self::from_yaml(&std::fs::read_to_string(path)?)
    }
}

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum OtError {
    /// `InterpolatedUnivariateSpline` raises on non-increasing `s` or fewer than four points.
    #[error("cannot fit a spline to {0}: {1}")]
    Spline(&'static str, String),
    /// NumPy raises `IndexError`: a sector plus `spline_len` reaches past the schedule.
    #[error("schedule index {index} out of bounds for {len} waypoints")]
    ScheduleIndex { index: i64, len: usize },
    #[error("sector table has {have} sectors, n_sectors is {want}")]
    SectorCount { have: usize, want: usize },
    #[error("no converter or waypoints yet")]
    NotReady,
}

fn fit(what: &'static str, s: &[f64], y: &[f64]) -> Result<CubicSpline, OtError> {
    if s.len() < 4 {
        return Err(OtError::Spline(
            what,
            format!("{} points, need at least 4", s.len()),
        ));
    }
    CubicSpline::new(s, y).map_err(|e: SplineError| OtError::Spline(what, e.to_string()))
}

/// `schedule[i] = v`, with Python's negative indexing.
fn set_index(schedule: &mut [f64], i: i64, v: f64) -> Result<(), OtError> {
    let len = schedule.len();
    let j = if i < 0 { i + len as i64 } else { i };
    let slot = usize::try_from(j).ok().and_then(|j| schedule.get_mut(j));
    *slot.ok_or(OtError::ScheduleIndex { index: i, len })? = v;
    Ok(())
}

/// `schedule[a:b] = 1`, with Python's slice clamping and negative bounds.
fn set_slice(schedule: &mut [f64], a: i64, b: i64) {
    let len = schedule.len() as i64;
    let norm = |v: i64| (if v < 0 { v + len } else { v }).clamp(0, len) as usize;
    let (a, b) = (norm(a), norm(b));
    if a < b {
        schedule[a..b].fill(1.0);
    }
}

/// `interpolating_function(..., mode='sigmoid')`.
pub fn sigmoid(idx: i64, schedule_len: i64) -> f64 {
    let sig_scale = 4.0;
    let sigmoid_idx = (idx as f64 / schedule_len as f64) * sig_scale * 2.0 - sig_scale;
    1.0 / (1.0 + (-sigmoid_idx).exp())
}

/// `get_interpolating_schedule`.
pub fn interpolating_schedule(p: &OtParams, length_wpnts: usize) -> Result<Vec<f64>, OtError> {
    if p.sectors.len() < p.n_sectors {
        return Err(OtError::SectorCount {
            have: p.sectors.len(),
            want: p.n_sectors,
        });
    }
    let mut schedule = vec![0.0; length_wpnts];
    let sw = p.spline_len;
    let n = p.n_sectors;
    for i in 0..n {
        let sec = p.sectors[i];
        if !sec.ot_flag {
            continue;
        }
        let prev = p.sectors[if i == 0 { n - 1 } else { i - 1 }].ot_flag;
        let next = p.sectors[if i == n - 1 { 0 } else { i + 1 }].ot_flag;
        if prev {
            set_slice(&mut schedule, sec.start, sec.start + sw - 1);
        } else {
            for j in 0..sw {
                set_index(&mut schedule, sec.start + j, sigmoid(j, sw))?;
            }
        }
        if next {
            set_slice(&mut schedule, sec.end - sw + 1, sec.end + 1);
        } else {
            for j in 1..=sw {
                set_index(&mut schedule, sec.end - j, sigmoid(j, sw))?;
            }
        }
        set_slice(&mut schedule, sec.start + sw - 1, sec.end - sw + 1);
    }
    Ok(schedule)
}

#[derive(Debug, Clone)]
struct XySplines {
    x: CubicSpline,
    y: CubicSpline,
}

impl XySplines {
    fn new(wpnts: &[Wpnt], what: &'static str) -> Result<Self, OtError> {
        let s: Vec<f64> = wpnts.iter().map(|w| w.s_m).collect();
        let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        Ok(Self {
            x: fit(what, &s, &x)?,
            y: fit(what, &s, &y)?,
        })
    }
}

/// The inner forward and backward searches of `interpolate_line`.
fn search_perpendicular(
    ot: &XySplines,
    start: f64,
    step: f64,
    coord: [f64; 2],
    dir: [f64; 2],
) -> (f64, [f64; 2]) {
    let mut idx = start;
    let mut min_perp: Option<f64> = None;
    let mut point = [0.0; 2];
    for _ in 0..50 {
        let p = [ot.x.eval(idx / 10.0), ot.y.eval(idx / 10.0)];
        let v = [p[0] - coord[0], p[1] - coord[1]];
        let norm = (v[0] * v[0] + v[1] * v[1]).sqrt();
        let v = [v[0] / norm, v[1] / norm];
        let perp = (dir[0] * v[0] + dir[1] * v[1]).abs();
        match min_perp {
            None => {
                min_perp = Some(perp);
                point = p;
            }
            Some(m) if perp < m => {
                min_perp = Some(perp);
                point = p;
            }
            Some(_) => break,
        }
        idx += step;
    }
    (min_perp.unwrap_or(f64::NAN), point)
}

/// `recalculate_ot_s`: resamples the blended line at 0.1 m and fills in curvature and Frenet
/// coordinates. As in the original the output's `psi_rad`, `d_right`, `d_left` and `ax_mps2` stay 0.
pub fn recalculate_ot_s(
    interp_wpnts: &[Wpnt],
    converter: &FrenetConverter,
) -> Result<Vec<Wpnt>, OtError> {
    let n = interp_wpnts.len();
    let (mut cs, mut cx, mut cy, mut cv) = (
        Vec::with_capacity(n),
        Vec::with_capacity(n),
        Vec::with_capacity(n),
        Vec::with_capacity(n),
    );
    let mut s = 0.0;
    for (k, w) in interp_wpnts.iter().enumerate() {
        if k == 0 {
            cs.push(s);
            cx.push(w.x_m);
            cy.push(w.y_m);
            cv.push(w.vx_mps);
        } else {
            let (dx, dy) = (w.x_m - cx[cx.len() - 1], w.y_m - cy[cy.len() - 1]);
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.0 {
                s += dist;
                cs.push(s);
                cx.push(w.x_m);
                cy.push(w.y_m);
                cv.push(w.vx_mps);
            }
        }
    }
    if cs.is_empty() {
        return Err(OtError::NotReady);
    }
    let last = cs.len() - 1;
    let (dx, dy) = (cx[0] - cx[last], cy[0] - cy[last]);
    let tot_len = s + (dx * dx + dy * dy).sqrt();

    let spline_x = fit("recalculated x", &cs, &cx)?;
    let spline_y = fit("recalculated y", &cs, &cy)?;
    let spline_v = fit("recalculated speed", &cs, &cv)?;

    let count = (tot_len * 10.0) as i64;
    let mut out = Vec::with_capacity(count.max(0) as usize);
    for i in 0..count {
        let t = i as f64 / 10.0;
        let (x, y) = (spline_x.eval(t), spline_y.eval(t));
        let (x_d, x_dd, y_d, y_dd) = (
            spline_x.deriv(t),
            spline_x.deriv2(t),
            spline_y.deriv(t),
            spline_y.deriv2(t),
        );
        let kappa = (x_d * y_dd - y_d * x_dd).abs() / (x_d * x_d + y_d * y_d).powf(1.5);
        let (s_m, d_m) = converter.get_frenet(x, y);
        out.push(Wpnt {
            id: i as i32,
            x_m: x,
            y_m: y,
            vx_mps: spline_v.eval(t),
            kappa_radpm: kappa,
            s_m,
            d_m,
            ..Wpnt::default()
        });
    }
    Ok(out)
}

/// The node.
#[derive(Debug, Clone)]
pub struct OvertakingInterpolator {
    params: OtParams,
    og: Option<Vec<Wpnt>>,
    scaled: Option<Vec<Wpnt>>,
    sp: Option<Vec<Wpnt>>,
    glb_spline: Option<XySplines>,
    ot_spline: Option<XySplines>,
    ot_np: Vec<[f64; 2]>,
    converter: Option<FrenetConverter>,
    need_to_reinterpolate: bool,
    interp_wpnt: Option<Vec<Wpnt>>,
    max_gb_speed: f64,
}

impl OvertakingInterpolator {
    pub fn new(params: OtParams) -> Self {
        Self {
            params,
            og: None,
            scaled: None,
            sp: None,
            glb_spline: None,
            ot_spline: None,
            ot_np: Vec::new(),
            converter: None,
            need_to_reinterpolate: true,
            interp_wpnt: None,
            max_gb_speed: 10.0,
        }
    }

    /// Scale for the markers' height, which the node layer may draw.
    pub fn max_gb_speed(&self) -> f64 {
        self.max_gb_speed
    }

    /// `/global_waypoints`.
    pub fn on_global_waypoints(&mut self, wpnts: Vec<Wpnt>) {
        self.max_gb_speed = wpnts
            .iter()
            .map(|w| w.vx_mps)
            .fold(f64::NEG_INFINITY, f64::max);
        self.og = Some(wpnts);
    }

    /// `/global_waypoints_scaled`.
    pub fn on_scaled(&mut self, wpnts: Vec<Wpnt>) -> Result<(), OtError> {
        // The original stores the message before fitting, so a bad message is both stored and raises.
        let splines = XySplines::new(&wpnts, "scaled waypoints");
        self.scaled = Some(wpnts);
        self.glb_spline = Some(splines?);
        Ok(())
    }

    /// `/global_waypoints/shortest_path`.
    pub fn on_shortest_path(&mut self, wpnts: Vec<Wpnt>) -> Result<(), OtError> {
        // ot_spline_speed is fitted in the original but never read, so it has no counterpart.
        let splines = XySplines::new(&wpnts, "shortest path");
        self.ot_np = wpnts.iter().map(|w| [w.x_m, w.y_m]).collect();
        self.sp = Some(wpnts);
        self.ot_spline = Some(splines?);
        Ok(())
    }

    /// `dyn_param_cb` for a `/speed_sector_tuner` event: forget the scaled line until a new one
    /// arrives, then reinterpolate.
    pub fn on_speed_sector_params_changed(&mut self) {
        self.need_to_reinterpolate = true;
        self.scaled = None;
    }

    /// `dyn_param_cb` for a `/ot_sector_tuner` event. `n_sectors` stays what it was at startup.
    /// Returns the yaml text to save when requested.
    pub fn on_params(&mut self, mut raw: OtParams) -> Option<String> {
        raw.n_sectors = self.params.n_sectors;
        self.params = raw;
        let saved = (self.params.save_params && !self.params.save_yaml_path.is_empty()).then(|| {
            let p = &self.params;
            let mut out = format!(
                "ot_sector_tuner:\n  ros__parameters:\n    save_params: false\n    n_sectors: {}\n    yeet_factor: {}\n    spline_len: {}\n    ot_sector_begin: {}\n",
                p.n_sectors,
                yaml_float(p.yeet_factor),
                py_repr(p.spline_len as f64),
                yaml_float(p.ot_sector_begin)
            );
            for (i, s) in p.sectors.iter().take(p.n_sectors).enumerate() {
                out.push_str(&format!("    Overtaking_sector{i}:\n      start: {}\n      end: {}\n      ot_flag: {}\n", s.start, s.end, s.ot_flag));
            }
            out
        });
        self.need_to_reinterpolate = true;
        saved
    }

    /// The blended waypoints before resampling (`interpolate_line`).
    pub fn interpolate_line(&self, schedule: &[f64]) -> Result<Vec<Wpnt>, OtError> {
        let (Some(scaled), Some(glb), Some(ot)) = (
            self.scaled.as_deref(),
            self.glb_spline.as_ref(),
            self.ot_spline.as_ref(),
        ) else {
            return Err(OtError::NotReady);
        };
        if scaled.len() > schedule.len() {
            return Err(OtError::ScheduleIndex {
                index: schedule.len() as i64,
                len: schedule.len(),
            });
        }
        let mut out = scaled.to_vec();
        for (i, (w, &sch)) in out.iter_mut().zip(schedule).enumerate() {
            if sch <= 0.0 || sch.is_nan() {
                continue;
            }
            let coord = [scaled[i].x_m, scaled[i].y_m];
            let t = i as f64 / 10.0;
            let (dx, dy) = (glb.x.deriv(t), glb.y.deriv(t));
            let norm = (dx * dx + dy * dy).sqrt();
            let dir = [dx / norm, dy / norm];

            let nearest = unicorn_core::math::np_argmin(self.ot_np.iter().map(|p| {
                let (a, b) = (p[0] - coord[0], p[1] - coord[1]);
                (a * a + b * b).sqrt()
            }))
            .ok_or(OtError::NotReady)? as f64;

            let (perp_fwd, point_fwd) = search_perpendicular(ot, nearest, 0.01, coord, dir);
            let (perp_bwd, point_bwd) = search_perpendicular(ot, nearest, -0.01, coord, dir);
            let chosen = if perp_bwd < perp_fwd {
                point_bwd
            } else {
                point_fwd
            };

            w.x_m = sch * chosen[0] + (1.0 - sch) * coord[0];
            w.y_m = sch * chosen[1] + (1.0 - sch) * coord[1];
            w.vx_mps = scaled[i].vx_mps * self.params.yeet_factor;
        }
        Ok(out)
    }

    /// One 2 Hz timer tick. The first tick with all three inputs only builds the converter and
    /// publishes nothing, as `wait_for_message_callback` does. Later ticks return the array for
    /// `/global_waypoints/overtaking`, reinterpolating when needed.
    pub fn step(&mut self) -> Result<Option<&[Wpnt]>, OtError> {
        if self.converter.is_none() {
            if let (Some(og), Some(_), Some(_)) = (&self.og, &self.scaled, &self.sp) {
                let c = converter_from_wpnts(og)
                    .map_err(|e| OtError::Spline("global waypoints", e.to_string()))?;
                self.converter = Some(c);
            }
            return Ok(None);
        }
        if self.scaled.is_some() && self.need_to_reinterpolate {
            let n = self.og.as_ref().map_or(0, Vec::len);
            let schedule = interpolating_schedule(&self.params, n)?;
            let blended = self.interpolate_line(&schedule)?;
            let converter = self.converter.as_ref().ok_or(OtError::NotReady)?;
            self.interp_wpnt = Some(recalculate_ot_s(&blended, converter)?);
            self.need_to_reinterpolate = false;
        }
        // The original publishes None and raises if this runs before the first interpolation.
        Ok(self.interp_wpnt.as_deref())
    }
}

/// `OvertakingSectorSlicer.sectors_to_yaml`'s `ot_sectors.yaml` text.
pub fn ot_slicer_yaml(state: &mut SlicerState, n_wpnts: usize) -> String {
    let bounds = state.sector_bounds(n_wpnts);
    let mut out = format!(
        "ot_sector_tuner:\n  ros__parameters:\n    save_params: false\n    n_sectors: {}\n    yeet_factor: 1.25\n    spline_len: 30\n    ot_sector_begin: 0.5\n",
        bounds.len()
    );
    for (i, (start, end)) in bounds.iter().enumerate() {
        out.push_str(&format!("    Overtaking_sector{i}:\n      start: {start}\n      end: {end}\n      ot_flag: false\n"));
    }
    out
}
