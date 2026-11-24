//! Trajectory metrics: ATE (optionally after SE(2) alignment), RPE over travelled distance,
//! latency statistics, and t-based confidence intervals.

use crate::dataset::interpolate;
use serde::Serialize;
use unicorn_slam::geometry::normalize_angle;
use unicorn_slam::Pose2;

#[derive(Debug, Clone, Serialize, Default)]
pub struct TrajMetrics {
    pub n: usize,
    pub ate_rmse_m: f64,
    pub ate_mean_m: f64,
    pub ate_p95_m: f64,
    pub ate_max_m: f64,
    pub yaw_rmse_deg: f64,
    pub yaw_max_deg: f64,
    /// RPE translation per segment length, as % of segment length, and yaw deg/m.
    pub rpe_1m_pct: f64,
    pub rpe_10m_pct: f64,
    pub rpe_1m_yaw_deg: f64,
    /// Fraction of poses with position error > 0.5 m (divergence indicator).
    pub frac_err_gt_0_5m: f64,
    pub aligned: bool,
}

/// Least-squares SE(2) transform `T` minimising `sum |T * est_i - truth_i|^2`.
pub fn align_se2(est: &[Pose2], truth: &[Pose2]) -> Pose2 {
    let n = est.len() as f64;
    let (mut me, mut mt) = ([0.0; 2], [0.0; 2]);
    for (e, t) in est.iter().zip(truth) {
        me[0] += e.x / n;
        me[1] += e.y / n;
        mt[0] += t.x / n;
        mt[1] += t.y / n;
    }
    let (mut sxx, mut sxy) = (0.0, 0.0);
    for (e, t) in est.iter().zip(truth) {
        let (ex, ey) = (e.x - me[0], e.y - me[1]);
        let (tx, ty) = (t.x - mt[0], t.y - mt[1]);
        sxx += ex * tx + ey * ty;
        sxy += ex * ty - ey * tx;
    }
    let th = sxy.atan2(sxx);
    let (s, c) = th.sin_cos();
    Pose2::new(
        mt[0] - (c * me[0] - s * me[1]),
        mt[1] - (s * me[0] + c * me[1]),
        th,
    )
}

fn pct(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[((v.len() - 1) as f64 * q).round() as usize]
}

/// `est`: estimated base poses with times; `truth`: ground truth trajectory.
pub fn evaluate(est: &[(f64, Pose2)], truth: &[(f64, Pose2)], align: bool) -> TrajMetrics {
    let mut e = Vec::new();
    let mut t = Vec::new();
    for (ti, p) in est {
        if let Some(g) = interpolate(truth, *ti) {
            e.push(*p);
            t.push(g);
        }
    }
    let mut m = TrajMetrics {
        n: e.len(),
        aligned: align,
        ..Default::default()
    };
    if e.len() < 2 {
        return m;
    }
    if align {
        let a = align_se2(&e, &t);
        for p in &mut e {
            *p = a.compose(p);
        }
    }
    let mut errs: Vec<f64> = e
        .iter()
        .zip(&t)
        .map(|(a, b)| (a.x - b.x).hypot(a.y - b.y))
        .collect();
    let yaw: Vec<f64> = e
        .iter()
        .zip(&t)
        .map(|(a, b)| normalize_angle(a.theta - b.theta).abs().to_degrees())
        .collect();
    let n = errs.len() as f64;
    m.ate_rmse_m = (errs.iter().map(|v| v * v).sum::<f64>() / n).sqrt();
    m.ate_mean_m = errs.iter().sum::<f64>() / n;
    m.ate_max_m = errs.iter().cloned().fold(0.0, f64::max);
    m.frac_err_gt_0_5m = errs.iter().filter(|&&v| v > 0.5).count() as f64 / n;
    m.ate_p95_m = pct(&mut errs, 0.95);
    m.yaw_rmse_deg = (yaw.iter().map(|v| v * v).sum::<f64>() / n).sqrt();
    m.yaw_max_deg = yaw.iter().cloned().fold(0.0, f64::max);
    // RPE over travelled distance along the truth.
    let mut dist = vec![0.0];
    for w in t.windows(2) {
        dist.push(dist.last().unwrap() + (w[1].x - w[0].x).hypot(w[1].y - w[0].y));
    }
    let rpe = |seg: f64| -> (f64, f64) {
        let (mut st, mut sr, mut k) = (0.0, 0.0, 0usize);
        let mut j = 0;
        for i in 0..t.len() {
            while j < t.len() && dist[j] - dist[i] < seg {
                j += 1;
            }
            if j >= t.len() {
                break;
            }
            let de = e[i].between(&e[j]);
            let dt = t[i].between(&t[j]);
            let err = dt.between(&de);
            st += err.norm() / (dist[j] - dist[i]) * 100.0;
            sr += err.theta.abs().to_degrees() / (dist[j] - dist[i]);
            k += 1;
        }
        if k == 0 {
            (f64::NAN, f64::NAN)
        } else {
            (st / k as f64, sr / k as f64)
        }
    };
    let (a, b) = rpe(1.0);
    m.rpe_1m_pct = a;
    m.rpe_1m_yaw_deg = b;
    m.rpe_10m_pct = rpe(10.0).0;
    m
}

/// Mean and half-width of the 95 % t confidence interval.
pub fn mean_ci95(v: &[f64]) -> (f64, f64) {
    let n = v.len();
    if n == 0 {
        return (f64::NAN, f64::NAN);
    }
    let mean = v.iter().sum::<f64>() / n as f64;
    if n == 1 {
        return (mean, f64::NAN);
    }
    let var = v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / (n - 1) as f64;
    const T: [f64; 30] = [
        12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160,
        2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056,
        2.052, 2.048, 2.045, 2.042,
    ];
    let tq = if n - 1 <= 30 { T[n - 2] } else { 1.96 };
    (mean, tq * (var / n as f64).sqrt())
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct Latency {
    pub n: usize,
    pub mean_ms: f64,
    pub p50_ms: f64,
    pub p99_ms: f64,
    pub max_ms: f64,
}

pub fn latency(ns: &[u64]) -> Latency {
    let mut v: Vec<f64> = ns.iter().map(|&x| x as f64 / 1e6).collect();
    if v.is_empty() {
        return Latency::default();
    }
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    Latency {
        n: v.len(),
        mean_ms: mean,
        p50_ms: pct(&mut v, 0.5),
        p99_ms: pct(&mut v, 0.99),
        max_ms: *v.last().unwrap(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alignment_recovers_transform() {
        let truth: Vec<(f64, Pose2)> = (0..50)
            .map(|i| {
                (
                    i as f64,
                    Pose2::new(i as f64 * 0.3, (i as f64 * 0.2).sin(), 0.1 * i as f64),
                )
            })
            .collect();
        let off = Pose2::new(1.0, -2.0, 0.7);
        let est: Vec<(f64, Pose2)> = truth.iter().map(|(t, p)| (*t, off.compose(p))).collect();
        let m = evaluate(&est, &truth, true);
        assert!(m.ate_rmse_m < 1e-9, "{}", m.ate_rmse_m);
        let m2 = evaluate(&est, &truth, false);
        assert!(m2.ate_rmse_m > 1.0);
        assert!(m.rpe_1m_pct < 1e-6);
    }
}
