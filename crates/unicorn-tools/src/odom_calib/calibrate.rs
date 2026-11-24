//! `odom_calib/calibrate.py`: robust identification of the VESC gains.

use super::gt::GtMotion;
use super::util::interp;
use super::{BagData, CalibError};
use crate::numpy::{corrcoef, lstsq, median, percentile};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq)]
pub struct RobustFit {
    pub slope: f64,
    /// 0 for a through-origin fit.
    pub intercept: f64,
    pub weights: Vec<f64>,
    pub r2: f64,
    pub r2_in: f64,
    pub inlier_frac: f64,
}

/// `robust_linfit` with the original's `iters = 12`, `huber_k = 1.345`.
pub fn robust_linfit(x: &[f64], y: &[f64], intercept: bool) -> RobustFit {
    robust_linfit_with(x, y, intercept, 12, 1.345)
}

pub fn robust_linfit_with(
    x: &[f64],
    y: &[f64],
    intercept: bool,
    iters: usize,
    huber_k: f64,
) -> RobustFit {
    // Mismatched lengths use the common prefix rather than index out of bounds.
    let n = y.len().min(x.len());
    let k_cols = if intercept { 2 } else { 1 };
    let mut w = vec![1.0_f64; n];
    let mut p = vec![0.0; k_cols];
    let predict = |p: &[f64], i: usize| {
        if intercept {
            x[i] * p[0] + p[1]
        } else {
            x[i] * p[0]
        }
    };
    let mut cols: Vec<Vec<f64>> = vec![vec![0.0; n]; k_cols];
    let mut rhs = vec![0.0; n];
    let mut r = vec![0.0; n];
    let mut abs_dev = vec![0.0; n];
    for _ in 0..iters {
        for i in 0..n {
            let sw = w[i].sqrt();
            cols[0][i] = x[i] * sw;
            if intercept {
                cols[1][i] = sw;
            }
            rhs[i] = y[i] * sw;
        }
        p = lstsq(&cols, &rhs);
        for i in 0..n {
            r[i] = predict(&p, i) - y[i];
        }
        let med = median(&r);
        for i in 0..n {
            abs_dev[i] = (r[i] - med).abs();
        }
        let s = 1.4826 * median(&abs_dev) + 1e-12;
        let k = huber_k * s;
        for i in 0..n {
            let a = r[i].abs();
            w[i] = if a <= k { 1.0 } else { k / a };
        }
    }
    let pred: Vec<f64> = (0..n).map(|i| predict(&p, i)).collect();
    let r2_of = |mask: &dyn Fn(usize) -> bool| {
        let (mut sum, mut m) = (0.0, 0usize);
        for i in (0..n).filter(|&i| mask(i)) {
            sum += y[i];
            m += 1;
        }
        let mean = sum / m as f64;
        let (mut res, mut tot) = (0.0, 0.0);
        for i in (0..n).filter(|&i| mask(i)) {
            res += (y[i] - pred[i]) * (y[i] - pred[i]);
            tot += (y[i] - mean) * (y[i] - mean);
        }
        1.0 - res / (tot + 1e-12)
    };
    let inliers = w.iter().filter(|&&v| v > 0.5).count();
    let r2 = r2_of(&|_| true);
    let r2_in = if inliers > 2 {
        r2_of(&|i| w[i] > 0.5)
    } else {
        r2
    };
    RobustFit {
        slope: p[0],
        intercept: if intercept { p[1] } else { 0.0 },
        r2,
        r2_in,
        inlier_frac: inliers as f64 / n as f64,
        weights: w,
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpeedCal {
    pub gain: f64,
    pub offset: f64,
    pub gain_dist: f64,
    pub gain_ratio: f64,
    pub gain_offsetfit: f64,
    pub offset_offsetfit: f64,
    pub r2: f64,
    pub n: usize,
    pub rms_old: f64,
    pub rms_new: f64,
    pub erpm: Vec<f64>,
    pub v_gt: Vec<f64>,
    pub weights: Vec<f64>,
}

fn path_length(x: &[f64], y: &[f64]) -> f64 {
    (1..x.len().min(y.len()))
        .map(|i| (x[i] - x[i - 1]).hypot(y[i] - y[i - 1]))
        .sum()
}

fn rms(v: impl Iterator<Item = f64>) -> f64 {
    let (mut s, mut n) = (0.0, 0usize);
    for e in v {
        s += e * e;
        n += 1;
    }
    (s / n as f64).sqrt()
}

/// `calibrate_speed`.
pub fn calibrate_speed(
    data: &BagData,
    gtm: &GtMotion,
    v_min: f64,
    old_gain: f64,
    old_offset: f64,
) -> Result<SpeedCal, CalibError> {
    data.validate()?;
    let t = &data.core.t;
    let erpm = &data.core.erpm;
    let v_gt = interp(t, &gtm.t, &gtm.v_body);
    let mut e = Vec::new();
    let mut v = Vec::new();
    for i in 0..t.len() {
        if v_gt[i].abs() > v_min {
            e.push(erpm[i]);
            v.push(v_gt[i]);
        }
    }
    if e.is_empty() {
        return Err(CalibError::NoSamples("speed fit"));
    }
    let fit0 = robust_linfit(&e, &v, false);
    let gain = 1.0 / fit0.slope;
    let fit = robust_linfit(&e, &v, true);
    let gain_off = 1.0 / fit.slope;
    let off_erpm = -fit.intercept / fit.slope;

    let odom_dist_unit: f64 = (0..t.len().saturating_sub(1))
        .map(|i| erpm[i].abs() * (t[i + 1] - t[i]))
        .sum();
    let gt_len = path_length(&gtm.x, &gtm.y);
    let gain_dist = if gt_len > 0.0 {
        odom_dist_unit / gt_len
    } else {
        f64::NAN
    };

    let threshold = if 1.0 > v_min { 1.0 } else { v_min };
    let ratios: Vec<f64> = e
        .iter()
        .zip(&v)
        .filter(|(_, b)| b.abs() > threshold)
        .map(|(a, b)| a / b)
        .collect();
    let gain_ratio = if ratios.is_empty() {
        gain
    } else {
        median(&ratios)
    };

    let rms_old = rms(e
        .iter()
        .zip(&v)
        .map(|(a, b)| (a - old_offset) / old_gain - b));
    let rms_new = rms(e.iter().zip(&v).map(|(a, b)| a / gain - b));
    Ok(SpeedCal {
        gain,
        offset: 0.0,
        gain_dist,
        gain_ratio,
        gain_offsetfit: gain_off,
        offset_offsetfit: off_erpm,
        r2: fit0.r2_in,
        n: e.len(),
        rms_old,
        rms_new,
        erpm: e,
        v_gt: v,
        weights: fit0.weights,
    })
}

#[derive(Debug, Clone, PartialEq)]
pub struct SteerCal {
    pub gain: f64,
    pub offset: f64,
    pub sign: i32,
    pub response_ratio: f64,
    pub corr: f64,
    pub lag_s: f64,
    /// `"command"` or `"gt"`.
    pub method: &'static str,
    pub gain_gt: f64,
    pub rms_old: f64,
    pub rms_new: f64,
    pub n: usize,
    pub max_steer_deg: f64,
    pub delta_gt: Vec<f64>,
    pub servo: Vec<f64>,
    pub weights: Vec<f64>,
}

/// `np.arange(-lag_range, lag_range + 1e-9, lag_step)`.
fn lag_grid(lag_range: f64, lag_step: f64) -> Vec<f64> {
    let (start, stop) = (-lag_range, lag_range + 1e-9);
    let n = ((stop - start) / lag_step).ceil() as usize;
    let delta = (start + lag_step) - start;
    (0..n).map(|i| start + i as f64 * delta).collect()
}

/// `_best_lag`.
fn best_lag(t_ref: &[f64], reference: &[f64], gtm: &GtMotion, wheelbase: f64, v_min: f64) -> f64 {
    let (mut best_lag, mut best) = (0.0, f64::NEG_INFINITY);
    let (mut delta, mut r) = (
        Vec::with_capacity(t_ref.len()),
        Vec::with_capacity(t_ref.len()),
    );
    for lag in lag_grid(0.4, 0.01) {
        delta.clear();
        r.clear();
        for (&t, &rv) in t_ref.iter().zip(reference) {
            let q = t + lag;
            let v = crate::numpy::interp(q, &gtm.t, &gtm.v_body);
            if v.abs() > v_min {
                let wz = crate::numpy::interp(q, &gtm.t, &gtm.yaw_rate);
                delta.push((wz * wheelbase / v).atan());
                r.push(rv);
            }
        }
        if delta.len() < 20 {
            continue;
        }
        let sc = corrcoef(&delta, &r).abs();
        if sc > best {
            best = sc;
            best_lag = lag;
        }
    }
    best_lag
}

/// `(delta_gt, selected reference values)` at a lag, for samples with `|v| > v_min`.
fn gt_steer(
    t: &[f64],
    reference: &[f64],
    lag: f64,
    gtm: &GtMotion,
    wheelbase: f64,
    v_min: f64,
) -> (Vec<f64>, Vec<f64>) {
    let (mut d, mut s) = (Vec::new(), Vec::new());
    for (&ti, &ri) in t.iter().zip(reference) {
        let q = ti + lag;
        let v = crate::numpy::interp(q, &gtm.t, &gtm.v_body);
        if v.abs() > v_min {
            let wz = crate::numpy::interp(q, &gtm.t, &gtm.yaw_rate);
            d.push((wz * wheelbase / v).atan());
            s.push(ri);
        }
    }
    (d, s)
}

/// `calibrate_steering`.
pub fn calibrate_steering(
    data: &BagData,
    gtm: &GtMotion,
    wheelbase: f64,
    v_min: f64,
    old_gain: f64,
    old_offset: f64,
    find_lag: bool,
) -> Result<SteerCal, CalibError> {
    data.validate()?;
    let (servo_t, servo) = (&data.servo.t, &data.servo.servo);
    let mut lag = if find_lag {
        best_lag(servo_t, servo, gtm, wheelbase, v_min)
    } else {
        0.0
    };
    let (delta_gt, sv) = gt_steer(servo_t, servo, lag, gtm, wheelbase, v_min);
    if delta_gt.is_empty() {
        return Err(CalibError::NoSamples("steering fit"));
    }
    let fit_gt = robust_linfit(&delta_gt, &sv, true);
    let abs_delta: Vec<f64> = delta_gt.iter().map(|d| d.abs()).collect();
    let max_steer_deg = percentile(&abs_delta, 98.0).to_degrees();

    let (gain, offset, sign, corr, ratio, method);
    if data.ack.t.is_empty() {
        gain = fit_gt.slope;
        offset = fit_gt.intercept;
        sign = np_sign(fit_gt.slope);
        corr = if fit_gt.r2 > 0.0 {
            fit_gt.r2.sqrt()
        } else {
            0.0
        };
        ratio = 1.0;
        method = "gt";
    } else {
        let (ack_t, steer) = (&data.ack.t, &data.ack.ack_steer);
        let servo_at = interp(ack_t, servo_t, servo);
        let (mut sm, mut am) = (Vec::new(), Vec::new());
        for (s, a) in steer.iter().zip(&servo_at) {
            if s.abs() > 0.02 {
                sm.push(*s);
                am.push(*a);
            }
        }
        if sm.is_empty() {
            return Err(CalibError::NoSamples("commanded steering fit"));
        }
        let fit_cmd = robust_linfit(&sm, &am, true);
        corr = corrcoef(&sm, &am);
        let lag_r = best_lag(ack_t, steer, gtm, wheelbase, v_min);
        let (d_gt, steer_mm) = gt_steer(ack_t, steer, lag_r, gtm, wheelbase, v_min);
        if d_gt.is_empty() {
            return Err(CalibError::NoSamples("steering response"));
        }
        let r = robust_linfit(&steer_mm, &d_gt, true).slope;
        ratio = if r.abs() > 1e-3 { r } else { 1.0 };
        gain = fit_cmd.slope;
        offset = fit_cmd.intercept;
        sign = np_sign(gain);
        method = "command";
        lag = lag_r;
    }

    let rms_old = rms(sv
        .iter()
        .zip(&delta_gt)
        .map(|(s, d)| (s - old_offset) / old_gain - d))
    .to_degrees();
    let rms_new = rms(sv
        .iter()
        .zip(&delta_gt)
        .map(|(s, d)| (s - offset) / gain - d))
    .to_degrees();
    Ok(SteerCal {
        gain,
        offset,
        sign,
        response_ratio: ratio,
        corr,
        lag_s: lag,
        method,
        gain_gt: fit_gt.slope,
        rms_old,
        rms_new,
        n: delta_gt.len(),
        max_steer_deg,
        delta_gt,
        servo: sv,
        weights: fit_gt.weights,
    })
}

fn np_sign(x: f64) -> i32 {
    if x > 0.0 {
        1
    } else if x < 0.0 {
        -1
    } else {
        0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DistCheck {
    pub gt_len: f64,
    pub odom_len_old: f64,
    pub odom_len_new: f64,
    pub vesc_odom_rec_len: f64,
    pub decim_lengths: BTreeMap<usize, f64>,
}

/// `distance_check`.
pub fn distance_check(data: &BagData, gtm: &GtMotion, old_gain: f64, new_gain: f64) -> DistCheck {
    let t = &data.core.t;
    let iu: f64 = t
        .windows(2)
        .zip(&data.core.erpm)
        .map(|(w, e)| e.abs() * (w[1] - w[0]))
        .sum();
    let vesc_odom_rec_len = if data.vo.t.is_empty() {
        f64::NAN
    } else {
        path_length(&data.vo.x, &data.vo.y)
    };
    let mut decim_lengths = BTreeMap::new();
    for d in [1usize, 5, 10, 20] {
        let xs: Vec<f64> = data.gt.x.iter().step_by(d).copied().collect();
        let ys: Vec<f64> = data.gt.y.iter().step_by(d).copied().collect();
        decim_lengths.insert(d, path_length(&xs, &ys));
    }
    DistCheck {
        gt_len: path_length(&gtm.x, &gtm.y),
        odom_len_old: iu / old_gain,
        odom_len_new: iu / new_gain,
        vesc_odom_rec_len,
        decim_lengths,
    }
}
