//! `odom_calib/util.py`.

use crate::numpy::{interp as np_interp, unwrap};
use std::f64::consts::{PI, TAU};
use unicorn_core::math::py_mod;

/// `wrap`: `(a + pi) % (2 pi) - pi`.
pub fn wrap(a: f64) -> f64 {
    py_mod(a + PI, TAU) - PI
}

/// `interp` for several queries.
pub fn interp(q: &[f64], t: &[f64], x: &[f64]) -> Vec<f64> {
    q.iter().map(|&v| np_interp(v, t, x)).collect()
}

/// `interp_angle`: unwrap, interpolate, wrap.
pub fn interp_angle(q: &[f64], t: &[f64], ang: &[f64]) -> Vec<f64> {
    let u = unwrap(ang);
    q.iter().map(|&v| wrap(np_interp(v, t, &u))).collect()
}

/// Result of [`se2_align`]: rotation angle, translation, scale, aligned points.
#[derive(Debug, Clone, PartialEq)]
pub struct Se2 {
    pub theta: f64,
    pub t: [f64; 2],
    pub s: f64,
    pub aligned: Vec<[f64; 2]>,
}

/// `se2_align`. The original takes an SVD; for 2-D rigid alignment the optimum has the closed form
/// used here, so the rotation agrees to rounding rather than bit for bit.
pub fn se2_align(src: &[[f64; 2]], dst: &[[f64; 2]], with_scale: bool) -> Se2 {
    let n = src.len() as f64;
    let mean = |v: &[[f64; 2]], i: usize| v.iter().map(|p| p[i]).sum::<f64>() / n;
    let (ms, md) = ([mean(src, 0), mean(src, 1)], [mean(dst, 0), mean(dst, 1)]);
    // cov = dst_c.T @ src_c / n
    let mut c = [[0.0; 2]; 2];
    let mut var_s = 0.0;
    for (p, q) in src.iter().zip(dst) {
        let (sx, sy) = (p[0] - ms[0], p[1] - ms[1]);
        let (dx, dy) = (q[0] - md[0], q[1] - md[1]);
        c[0][0] += dx * sx;
        c[0][1] += dx * sy;
        c[1][0] += dy * sx;
        c[1][1] += dy * sy;
        var_s += sx * sx + sy * sy;
    }
    let (a, b) = (c[0][0] + c[1][1], c[1][0] - c[0][1]);
    let theta = b.atan2(a);
    let s = if with_scale { a.hypot(b) / var_s } else { 1.0 };
    let (sin, cos) = theta.sin_cos();
    let t = [
        md[0] - s * (cos * ms[0] - sin * ms[1]),
        md[1] - s * (sin * ms[0] + cos * ms[1]),
    ];
    let aligned = src
        .iter()
        .map(|p| {
            [
                s * (cos * p[0] - sin * p[1]) + t[0],
                s * (sin * p[0] + cos * p[1]) + t[1],
            ]
        })
        .collect();
    Se2 {
        theta,
        t,
        s,
        aligned,
    }
}

/// `align_yaw_offset`: `(offset, sign)`.
pub fn align_yaw_offset(src_yaw: &[f64], dst_yaw: &[f64]) -> (f64, f64) {
    let (s, d) = (unwrap(src_yaw), unwrap(dst_yaw));
    let dot: f64 = s
        .windows(2)
        .zip(d.windows(2))
        .map(|(a, b)| (a[1] - a[0]) * (b[1] - b[0]))
        .sum();
    let sign = if dot >= 0.0 { 1.0 } else { -1.0 };
    let diff: Vec<f64> = d.iter().zip(&s).map(|(a, b)| a - sign * b).collect();
    (circular_mean(&diff), sign)
}

/// `np.arctan2(np.sin(diff).mean(), np.cos(diff).mean())`.
pub fn circular_mean(diff: &[f64]) -> f64 {
    let n = diff.len() as f64;
    let (s, c) = diff
        .iter()
        .fold((0.0, 0.0), |(s, c), v| (s + v.sin(), c + v.cos()));
    (s / n).atan2(c / n)
}
