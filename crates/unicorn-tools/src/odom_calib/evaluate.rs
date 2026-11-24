//! `odom_calib/evaluate.py` and the metrics of `ros/analyze_ekf.py`.

use super::fusion::Traj;
use super::gt::GtMotion;
use super::util::{interp, interp_angle, se2_align, wrap};
use super::{CalibError, PoseSeries};
use crate::numpy::{interp as np_interp, median};

#[derive(Debug, Clone, PartialEq)]
pub struct TrajMetrics {
    pub name: String,
    pub ape_rmse: f64,
    pub ape_mean: f64,
    pub ape_median: f64,
    pub ape_max: f64,
    pub final_drift: f64,
    pub path_len: f64,
    pub drift_pct: f64,
    pub yaw_rmse_deg: f64,
    pub rpe_rmse: f64,
    pub n: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Align {
    Anchor,
    Umeyama,
}

/// `_rpe` with `seg = 1.0`.
fn rpe(ex: &[f64], ey: &[f64], gx: &[f64], gy: &[f64]) -> f64 {
    let n = gx.len();
    let mut gd = Vec::with_capacity(n);
    let mut acc = 0.0;
    gd.push(0.0);
    for i in 1..n {
        acc += (gx[i] - gx[i - 1]).hypot(gy[i] - gy[i - 1]);
        gd.push(acc);
    }
    let (mut sum, mut count) = (0.0, 0usize);
    let mut j = 0;
    for i in 0..n {
        while j < n && gd[j] - gd[i] < 1.0 {
            j += 1;
        }
        if j >= n {
            break;
        }
        let dg = (gx[j] - gx[i]).hypot(gy[j] - gy[i]);
        let de = (ex[j] - ex[i]).hypot(ey[j] - ey[i]);
        sum += (de - dg) * (de - dg);
        count += 1;
    }
    if count == 0 {
        f64::NAN
    } else {
        (sum / count as f64).sqrt()
    }
}

/// `evaluate`.
pub fn evaluate(traj: &Traj, gtm: &GtMotion, align: Align) -> Result<TrajMetrics, CalibError> {
    let (Some(&first), Some(&last)) = (gtm.t.first(), gtm.t.last()) else {
        return Err(CalibError::NoSamples("gt"));
    };
    let n = traj.t.len();
    if traj.x.len() != n || traj.y.len() != n || traj.yaw.len() != n {
        return Err(CalibError::Columns("trajectory"));
    }
    let idx: Vec<usize> = (0..traj.t.len())
        .filter(|&i| traj.t[i] >= first && traj.t[i] <= last)
        .collect();
    if idx.is_empty() {
        return Err(CalibError::NoSamples("trajectory overlap with gt"));
    }
    let pick = |v: &[f64]| idx.iter().map(|&i| v[i]).collect::<Vec<_>>();
    let t = pick(&traj.t);
    let (mut ex, mut ey, eyaw) = (pick(&traj.x), pick(&traj.y), pick(&traj.yaw));
    let gx = interp(&t, &gtm.t, &gtm.x);
    let gy = interp(&t, &gtm.t, &gtm.y);
    let gyaw = interp_angle(&t, &gtm.t, &gtm.yaw);

    if align == Align::Umeyama {
        let src: Vec<[f64; 2]> = ex.iter().zip(&ey).map(|(a, b)| [*a, *b]).collect();
        let dst: Vec<[f64; 2]> = gx.iter().zip(&gy).map(|(a, b)| [*a, *b]).collect();
        let al = se2_align(&src, &dst, false);
        ex = al.aligned.iter().map(|p| p[0]).collect();
        ey = al.aligned.iter().map(|p| p[1]).collect();
    }

    let err: Vec<f64> = (0..t.len())
        .map(|i| (ex[i] - gx[i]).hypot(ey[i] - gy[i]))
        .collect();
    let path_len: f64 = (1..t.len())
        .map(|i| (gx[i] - gx[i - 1]).hypot(gy[i] - gy[i - 1]))
        .sum();
    let final_drift = err[err.len() - 1];
    let yaw_err: Vec<f64> = (0..t.len())
        .map(|i| wrap(eyaw[i] - gyaw[i]).abs().to_degrees())
        .collect();
    let n = t.len() as f64;
    Ok(TrajMetrics {
        name: traj.name.clone(),
        ape_rmse: (err.iter().map(|e| e * e).sum::<f64>() / n).sqrt(),
        ape_mean: err.iter().sum::<f64>() / n,
        ape_median: median(&err),
        ape_max: err.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        final_drift,
        path_len,
        drift_pct: if path_len > 0.0 {
            final_drift / path_len * 100.0
        } else {
            f64::NAN
        },
        yaw_rmse_deg: (yaw_err.iter().map(|e| e * e).sum::<f64>() / n).sqrt(),
        rpe_rmse: rpe(&ex, &ey, &gx, &gy),
        n: t.len(),
    })
}

/// `write_tum`: the text of a TUM trajectory file.
pub fn tum_text(t: &[f64], x: &[f64], y: &[f64], yaw: &[f64]) -> String {
    let n = t.len().min(x.len()).min(y.len()).min(yaw.len());
    let mut out = String::with_capacity(n * 80);
    for i in 0..n {
        let (qz, qw) = ((yaw[i] / 2.0).sin(), (yaw[i] / 2.0).cos());
        out.push_str(&format!(
            "{:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}\n",
            t[i], x[i], y[i], 0.0, 0.0, 0.0, qz, qw
        ));
    }
    out
}

/// Start-anchored drift from `ros/analyze_ekf.py`'s `anchor`.
#[derive(Debug, Clone, PartialEq)]
pub struct AnchorMetrics {
    pub drift_rmse: f64,
    pub final_err: f64,
    pub max_err: f64,
    pub yaw_rmse_deg: f64,
}

/// `anchor` from `analyze_ekf.py`, with its `SETTLE = 0.3` s. Both series are on the same clock.
pub fn anchor_metrics(est: &PoseSeries, gt: &PoseSeries) -> Result<AnchorMetrics, CalibError> {
    est.validate("est")?;
    gt.validate("gt")?;
    let (Some(&gt0), Some(&gt_last), Some(&t0)) = (gt.t.first(), gt.t.last(), est.t.first()) else {
        return Err(CalibError::NoSamples("anchor"));
    };
    let ta = (if t0 > gt0 { t0 } else { gt0 }) + 0.3;
    let at = |q: f64, s: &PoseSeries| {
        (
            np_interp(q, &s.t, &s.x),
            np_interp(q, &s.t, &s.y),
            interp_angle(&[q], &s.t, &s.yaw)[0],
        )
    };
    let (gx0, gy0, gyaw0) = at(ta, gt);
    let (ex0, ey0, eyaw0) = at(ta, est);
    let dyaw = wrap(gyaw0 - eyaw0);
    let (s, c) = dyaw.sin_cos();
    let q: Vec<f64> = est
        .t
        .iter()
        .copied()
        .filter(|&v| v >= ta && v <= gt_last)
        .collect();
    if q.is_empty() {
        return Err(CalibError::NoSamples("anchor window"));
    }
    let gx = interp(&q, &gt.t, &gt.x);
    let gy = interp(&q, &gt.t, &gt.y);
    let gyaw = interp_angle(&q, &gt.t, &gt.yaw);
    let (mut perr, mut herr) = (Vec::with_capacity(q.len()), Vec::with_capacity(q.len()));
    let mut k = 0;
    for i in 0..est.t.len() {
        if est.t[i] >= ta && est.t[i] <= gt_last {
            let (dx, dy) = (est.x[i] - ex0, est.y[i] - ey0);
            let ax = c * dx - s * dy + gx0;
            let ay = s * dx + c * dy + gy0;
            let ayaw = wrap(est.yaw[i] + dyaw);
            perr.push((ax - gx[k]).hypot(ay - gy[k]));
            herr.push(wrap(ayaw - gyaw[k]).abs().to_degrees());
            k += 1;
        }
    }
    let n = perr.len() as f64;
    Ok(AnchorMetrics {
        drift_rmse: (perr.iter().map(|e| e * e).sum::<f64>() / n).sqrt(),
        final_err: perr[perr.len() - 1],
        max_err: perr.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        yaw_rmse_deg: (herr.iter().map(|e| e * e).sum::<f64>() / n).sqrt(),
    })
}

/// `umeyama_ape` from `analyze_ekf.py`.
pub fn umeyama_ape(est: &PoseSeries, gt: &PoseSeries) -> Result<f64, CalibError> {
    est.validate("est")?;
    gt.validate("gt")?;
    let (Some(&gt0), Some(&gt_last)) = (gt.t.first(), gt.t.last()) else {
        return Err(CalibError::NoSamples("umeyama"));
    };
    let idx: Vec<usize> = (0..est.t.len())
        .filter(|&i| est.t[i] >= gt0 && est.t[i] <= gt_last)
        .collect();
    if idx.is_empty() {
        return Err(CalibError::NoSamples("umeyama window"));
    }
    let q: Vec<f64> = idx.iter().map(|&i| est.t[i]).collect();
    let gx = interp(&q, &gt.t, &gt.x);
    let gy = interp(&q, &gt.t, &gt.y);
    let src: Vec<[f64; 2]> = idx.iter().map(|&i| [est.x[i], est.y[i]]).collect();
    let dst: Vec<[f64; 2]> = gx.iter().zip(&gy).map(|(a, b)| [*a, *b]).collect();
    let al = se2_align(&src, &dst, false);
    let sum: f64 = al
        .aligned
        .iter()
        .zip(&dst)
        .map(|(a, d)| (a[0] - d[0]).powi(2) + (a[1] - d[1]).powi(2))
        .sum();
    Ok((sum / q.len() as f64).sqrt())
}
