//! `odom_calib/gt.py`: ground-truth motion from the tracked pose.

use super::{CalibError, PoseSeries};
use crate::numpy::{median, savgol_filter, unwrap};
use std::f64::consts::{PI, TAU};
use unicorn_core::math::py_mod;

#[derive(Debug, Clone, Default)]
pub struct GtMotion {
    pub t: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub yaw: Vec<f64>,
    pub yaw_unwrapped: Vec<f64>,
    pub vx_world: Vec<f64>,
    pub vy_world: Vec<f64>,
    pub v_body: Vec<f64>,
    pub v_lat: Vec<f64>,
    pub speed: Vec<f64>,
    pub yaw_rate: Vec<f64>,
}

/// `_savgol_deriv`, keeping its window arithmetic.
fn savgol_deriv(
    x: &[f64],
    dt: f64,
    window: usize,
    poly: usize,
) -> Result<(Vec<f64>, Vec<f64>), CalibError> {
    let n = x.len();
    let usable = if n % 2 == 1 { n } else { n.saturating_sub(1) };
    let mut w = window.min(usable);
    if w < poly + 2 {
        w = poly + 2 + usize::from((poly + 2).is_multiple_of(2));
        w = w.min(if n.is_multiple_of(2) {
            n.saturating_sub(1)
        } else {
            n
        });
    }
    if w % 2 == 0 {
        w = w.saturating_sub(1);
    }
    w = w.max((poly + 2) | 1);
    let err = CalibError::Window { window: w, len: n };
    let smooth =
        savgol_filter(x, w, poly, 0, 1.0).ok_or(CalibError::Window { window: w, len: n })?;
    let deriv = savgol_filter(x, w, poly, 1, dt).ok_or(err)?;
    Ok((smooth, deriv))
}

/// `compute_gt_motion` with the original's defaults `smooth_window = 0.15`, `poly = 2`.
pub fn compute_gt_motion(gt: &PoseSeries) -> Result<GtMotion, CalibError> {
    compute_gt_motion_with(gt, 0.15, 2)
}

pub fn compute_gt_motion_with(
    gt: &PoseSeries,
    smooth_window: f64,
    poly: usize,
) -> Result<GtMotion, CalibError> {
    if gt.t.len() != gt.x.len() || gt.t.len() != gt.y.len() || gt.t.len() != gt.yaw.len() {
        return Err(CalibError::Columns("gt"));
    }
    if gt.t.len() < 2 {
        return Err(CalibError::NoSamples("gt"));
    }
    let diffs: Vec<f64> = gt.t.windows(2).map(|w| w[1] - w[0]).collect();
    let dt = median(&diffs);
    // Python's round() is half-to-even, while f64::round is half-away.
    let rounded = (smooth_window / dt).round_ties_even() as i64;
    let mut win = rounded.max(poly as i64 + 2) as usize;
    if win.is_multiple_of(2) {
        win += 1;
    }
    let (xs, vx) = savgol_deriv(&gt.x, dt, win, poly)?;
    let (ys, vy) = savgol_deriv(&gt.y, dt, win, poly)?;
    let (yaw_s, yaw_rate) = savgol_deriv(&unwrap(&gt.yaw), dt, win, poly)?;

    let n = gt.t.len();
    let (mut v_body, mut v_lat, mut speed) = (
        Vec::with_capacity(n),
        Vec::with_capacity(n),
        Vec::with_capacity(n),
    );
    for i in 0..n {
        let (sin, cos) = (yaw_s[i].sin(), yaw_s[i].cos());
        v_body.push(vx[i] * cos + vy[i] * sin);
        v_lat.push(-vx[i] * sin + vy[i] * cos);
        speed.push(vx[i].hypot(vy[i]));
    }
    Ok(GtMotion {
        t: gt.t.clone(),
        x: xs,
        y: ys,
        yaw: yaw_s.iter().map(|y| py_mod(y + PI, TAU) - PI).collect(),
        yaw_unwrapped: yaw_s,
        vx_world: vx,
        vy_world: vy,
        v_body,
        v_lat,
        speed,
        yaw_rate,
    })
}
