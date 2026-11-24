//! `odom_calib/fusion.py`: dead-reckoning from different heading sources.

use super::calibrate::{SpeedCal, SteerCal};
use super::gt::GtMotion;
use super::util::{align_yaw_offset, circular_mean, interp, interp_angle, wrap};
use super::{BagData, CalibError};
use crate::numpy::{interp as np_interp, unwrap};

#[derive(Debug, Clone, PartialEq)]
pub struct Traj {
    pub name: String,
    pub t: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub yaw: Vec<f64>,
}

fn integrate(t: &[f64], v: &[f64], yaw: &[f64], x0: f64, y0: f64) -> (Vec<f64>, Vec<f64>) {
    let n = t.len();
    let (mut x, mut y) = (vec![0.0; n], vec![0.0; n]);
    if n == 0 {
        return (x, y);
    }
    x[0] = x0;
    y[0] = y0;
    for k in 0..n - 1 {
        let dt = t[k + 1] - t[k];
        x[k + 1] = x[k] + v[k] * yaw[k].cos() * dt;
        y[k + 1] = y[k] + v[k] * yaw[k].sin() * dt;
    }
    (x, y)
}

fn integrate_yaw(t: &[f64], yaw_rate: &[f64], yaw0: f64) -> Vec<f64> {
    let n = t.len();
    let mut yaw = vec![yaw0; n];
    let mut sum = 0.0;
    for k in 0..n.saturating_sub(1) {
        sum += yaw_rate[k] * (t[k + 1] - t[k]);
        yaw[k + 1] = yaw0 + sum;
    }
    yaw
}

fn complementary(t: &[f64], gyro: &[f64], ahrs_heading: &[f64], yaw0: f64, tau: f64) -> Vec<f64> {
    let n = t.len();
    let mut yaw = vec![yaw0; n];
    for k in 0..n.saturating_sub(1) {
        let dt = t[k + 1] - t[k];
        let pred = yaw[k] + gyro[k] * dt;
        let alpha = tau / (tau + dt);
        let err = wrap(ahrs_heading[k + 1] - pred);
        yaw[k + 1] = pred + (1.0 - alpha) * err;
    }
    yaw
}

/// `build_estimators` with `init_align_s = 2.0`.
#[allow(clippy::too_many_arguments)] // The original's signature.
pub fn build_estimators(
    data: &BagData,
    gtm: &GtMotion,
    speed: &SpeedCal,
    steer: &SteerCal,
    wheelbase: f64,
    old_gain: f64,
    old_servo_gain: f64,
    old_servo_off: f64,
) -> Result<Vec<Traj>, CalibError> {
    data.validate()?;
    let init_align_s = 2.0;
    let t = &data.core.t;
    let Some(&t0) = t.first() else {
        return Err(CalibError::NoSamples("core"));
    };
    let x0 = np_interp(t0, &gtm.t, &gtm.x);
    let y0 = np_interp(t0, &gtm.t, &gtm.y);
    let yaw0 = interp_angle(&[t0], &gtm.t, &gtm.yaw)[0];

    let erpm = &data.core.erpm;
    let servo = interp(t, &data.servo.t, &data.servo.servo);
    let gyro = interp(t, &data.imu.t, &data.imu.gyro_z);
    let ahrs = interp_angle(t, &data.imu.t, &data.imu.yaw);

    let v_old: Vec<f64> = erpm.iter().map(|e| (e - 0.0) / old_gain).collect();
    let v_new: Vec<f64> = erpm
        .iter()
        .map(|e| (e - speed.offset) / speed.gain)
        .collect();

    let yaw_rate = |v: &[f64], gain: f64, off: f64| -> Vec<f64> {
        v.iter()
            .zip(&servo)
            .map(|(vi, s)| vi * ((s - off) / gain).tan() / wheelbase)
            .collect()
    };
    let wz_old = yaw_rate(&v_old, old_servo_gain, old_servo_off);
    let wz_new = yaw_rate(&v_new, steer.gain, steer.offset);

    let init_end = t0 + init_align_s;
    let init_t: Vec<f64> = t.iter().copied().filter(|&v| v <= init_end).collect();
    let gt_init_yaw = interp_angle(&init_t, &gtm.t, &gtm.yaw);
    let gt_all = interp_angle(t, &gtm.t, &gtm.yaw);
    let (_, sign) = align_yaw_offset(&ahrs, &gt_all);
    let ahrs_init: Vec<f64> = t
        .iter()
        .zip(&ahrs)
        .filter(|(&v, _)| v <= init_end)
        .map(|(_, a)| *a)
        .collect();
    let (gu, au) = (unwrap(&gt_init_yaw), unwrap(&ahrs_init));
    let diff: Vec<f64> = gu.iter().zip(&au).map(|(g, a)| g - sign * a).collect();
    let off = circular_mean(&diff);
    let ahrs_heading: Vec<f64> = unwrap(&ahrs).iter().map(|a| wrap(sign * a + off)).collect();

    let yaw_comp = complementary(t, &gyro, &ahrs_heading, yaw0, 1.0);

    let add = |name: &str, v: &[f64], yaw: Vec<f64>| {
        let (x, y) = integrate(t, v, &yaw, x0, y0);
        Traj {
            name: name.to_string(),
            t: t.clone(),
            x,
            y,
            yaw,
        }
    };
    Ok(vec![
        add("kin_old", &v_old, integrate_yaw(t, &wz_old, yaw0)),
        add("kin_calib", &v_new, integrate_yaw(t, &wz_new, yaw0)),
        add("gyro", &v_new, integrate_yaw(t, &gyro, yaw0)),
        add("ahrs", &v_new, ahrs_heading),
        add("ahrs_gyro", &v_new, yaw_comp),
    ])
}
