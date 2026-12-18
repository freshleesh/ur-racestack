//! ④ The lidar odometry's local map placed on the curve map as one rigid piece: find T (map <- O) that brings its
//! points onto the track boundary, by Gauss-Newton on their signed distances. The result is a measurement for ⑤.

use crate::field::CurveField;
use crate::lo::{spread, Pts};
use crate::params::CurveMatchParams;
use crate::{solve3, wrap, Frame, Normal, Pose, M3};

/// Points of the local map in O (newest frames first, up to pts_per_frame each, one per vox cell, the newest wins),
/// each with the lidar position it was seen from.
pub struct Submap {
    pub pts: Vec<(f64, f64)>,
    pub origins: Vec<(f64, f64)>,
}

impl Submap {
    pub fn from_frames(frames: &[(f64, Pose, Pts)], laser: &Pose, p: &CurveMatchParams) -> Self {
        let (lx, ly) = (laser[0], laser[1]);
        let mut seen = std::collections::HashSet::new();
        let (mut pts, mut origins) = (vec![], vec![]);
        for (_, x, fp) in frames.iter().rev() {
            let fr = Frame::of(x);
            let o = fr.apply(lx, ly);
            for i in spread(fp.0.len(), p.pts_per_frame) {
                let g = fr.apply(fp.0[i], fp.1[i]);
                if seen.insert(((g.0 / p.vox).floor() as i64, (g.1 / p.vox).floor() as i64)) {
                    pts.push(g);
                    origins.push(o);
                }
            }
        }
        Self { pts, origins }
    }
}

#[derive(Debug, Clone, Copy)]
/// The match: T, the information of the fit (Σ w JᵀJ, scaled to n_eff points), and the number of points used.
pub struct Match {
    pub t: Pose,
    pub h: M3,
    pub used: usize,
}

/// Gauss-Newton from t0. Each point counts if it lies within the gate of a curve (gate shrinks per iteration) and the
/// lidar saw that curve's face from the front (cos between the face normal and the ray > cos_min). Weight: Cauchy on
/// the distance x incidence ramp x (range / 2 m)^range_weight.
pub fn solve(sub: &Submap, f: &CurveField, t0: &Pose, p: &CurveMatchParams) -> Match {
    let n = sub.pts.len();
    let k = p.n_eff / n as f64 / (p.sig_scan * p.sig_scan);
    let mut tm = *t0;
    let mut ne = Normal::default();
    let mut used = 0usize;
    for it in 0..p.iters.max(1) {
        let gate = p.gate_end.max(p.gate0 * p.gate_shrink.powi(it as i32));
        let fr = Frame::of(&tm);
        ne = Normal::default();
        used = 0;
        for i in 0..n {
            let ((px, py), (sx, sy)) = (sub.pts[i], sub.origins[i]);
            let (mx, my) = fr.apply(px, py);
            let (ox, oy) = fr.apply(sx, sy);
            let (d, nx, ny) = f.query(mx, my);
            let (ux, uy) = (ox - mx, oy - my);
            let cs = (nx * ux + ny * uy) / ux.hypot(uy).max(1e-6);
            if !(d.abs() < gate && cs > p.cos_min) {
                continue;
            }
            used += 1;
            let mut w = 1.0 / (1.0 + (d / p.cauchy).powi(2)) * ((cs - p.cos_min) / (p.cos_full - p.cos_min)).clamp(0.0, 1.0);
            if p.range_weight != 0.0 {
                w *= ((px - sx).hypot(py - sy) / 2.0).powf(p.range_weight);
            }
            ne.add(w * k, &fr.jacobian(nx, ny, px, py), d);
        }
        let mut a = ne.h;
        for q in 0..3 {
            a[q][q] += 1e-6;
        }
        let Some(st) = solve3(&a, &ne.g) else { break };
        let st = [(-st[0]).clamp(-p.max_step_xy, p.max_step_xy), (-st[1]).clamp(-p.max_step_xy, p.max_step_xy), (-st[2]).clamp(-p.max_step_yaw, p.max_step_yaw)];
        tm = [tm[0] + st[0], tm[1] + st[1], wrap(tm[2] + st[2])];
    }
    Match { t: tm, h: ne.h, used }
}

/// Fraction of the points within 3 cm of the curves when placed with t (diagnostics: "map fit").
pub fn fit(sub: &Submap, f: &CurveField, t: &Pose) -> f64 {
    let fr = Frame::of(t);
    let good = sub.pts.iter().filter(|&&(px, py)| {
        let (x, y) = fr.apply(px, py);
        f.query(x, y).0.abs() < 0.03
    });
    good.count() as f64 / sub.pts.len() as f64
}
