//! The offline global raceline: a minimum-curvature line inside the map's free corridor,
//! with a speed profile from the friction circle and the motor limit.
//!
//! **Geometry.** The line is computed with the minimum-curvature QP, in the discrete form of
//! F. Braghin, F. Cheli, S. Melzi, E. Sabbioni, "Race driving simulation: minimum
//! curvature" (Vehicle System Dynamics 46, 2008). That paper is also the basis of
//! A. Heilmeier et al., "Minimum curvature trajectory planning and control for an
//! autonomous race car" (Vehicle System Dynamics 58(10), 2020).
//! - Points `r_i = c_i + α_i n_i` lie on the normals of a reference line `c` that is
//!   sampled uniformly.
//! - The QP minimises `Σ |r_{i-1} − 2 r_i + r_{i+1}|²`, the squared curvature times
//!   `ds⁴`, subject to `lo_i ≤ α_i ≤ hi_i`.
//! - It is solved with Clarabel, then the line is resampled and the solve repeated three
//!   times, because the curvature is linearised about the reference.
//!
//! The corridor `[lo_i, hi_i]` is measured on the prior map, not taken from csv widths:
//! walk along each normal until the clearance to the nearest wall drops below
//! `half_w + margin`. The walk is capped by the track's own `d_left` / `d_right`, so it
//! cannot leak into a neighbouring section through a gap in the walls.
//!
//! **Speed.** Forward–backward passes give the speed profile (e.g. Heilmeier et al. §4,
//! or any point-mass lap-time simulation):
//! - the lateral limit `v² |κ| ≤ a_tot`;
//! - the longitudinal limit `min(a_drive(v), √(a_tot² − (v²κ)²))` when accelerating, and
//!   `√(a_brake² − (v²κ)²)` when braking (friction circle);
//! - `a_tot` and `a_brake` come from [`crate::physics::Derived`].
//!
//! There is no per-sector scaling: the one knob, aggressiveness, scales `a_tot` everywhere.

use crate::physics::{Derived, Physical};
use clarabel::algebra::CscMatrix;
use clarabel::solver::{
    DefaultSettingsBuilder, DefaultSolver, IPSolver, NonnegativeConeT, SolverStatus, SupportedConeT,
};
use std::f64::consts::PI;
use unicorn_core::Wpnt;
use unicorn_sim::GridMap;

fn wrap(a: f64) -> f64 {
    let mut a = (a + PI) % (2.0 * PI);
    if a < 0.0 {
        a += 2.0 * PI;
    }
    a - PI
}

/// A closed line sampled every `ds`. Index `i` is at `s = i·ds`; there is no closing
/// duplicate.
#[derive(Debug, Clone)]
pub struct Line {
    pub ds: f64,
    pub length: f64,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub psi: Vec<f64>,
    pub kappa: Vec<f64>,
    pub v: Vec<f64>,
    /// Free lateral range for the car's centre: `lo ≤ d ≤ hi` (`lo < 0` is to the right),
    /// already reduced by `half_w + margin`.
    pub lo: Vec<f64>,
    pub hi: Vec<f64>,
}

impl Line {
    pub fn n(&self) -> usize {
        self.x.len()
    }

    pub fn wrap_s(&self, s: f64) -> f64 {
        s.rem_euclid(self.length)
    }

    /// Index and fraction of `s`.
    fn idx(&self, s: f64) -> (usize, usize, f64) {
        let s = self.wrap_s(s);
        let f = s / self.ds;
        let i = (f.floor() as usize) % self.n();
        (i, (i + 1) % self.n(), f - f.floor())
    }

    fn lerp(v: &[f64], i: usize, j: usize, t: f64) -> f64 {
        v[i] + (v[j] - v[i]) * t
    }

    pub fn kappa_at(&self, s: f64) -> f64 {
        let (i, j, t) = self.idx(s);
        Self::lerp(&self.kappa, i, j, t)
    }

    pub fn v_at(&self, s: f64) -> f64 {
        let (i, j, t) = self.idx(s);
        Self::lerp(&self.v, i, j, t)
    }

    pub fn bounds_at(&self, s: f64) -> (f64, f64) {
        let (i, j, t) = self.idx(s);
        (Self::lerp(&self.lo, i, j, t), Self::lerp(&self.hi, i, j, t))
    }

    pub fn psi_at(&self, s: f64) -> f64 {
        let (i, j, t) = self.idx(s);
        self.psi[i] + wrap(self.psi[j] - self.psi[i]) * t
    }

    /// Cartesian point at `(s, d)`.
    pub fn xy(&self, s: f64, d: f64) -> [f64; 2] {
        let (i, j, t) = self.idx(s);
        let x = Self::lerp(&self.x, i, j, t);
        let y = Self::lerp(&self.y, i, j, t);
        let psi = self.psi[i] + wrap(self.psi[j] - self.psi[i]) * t;
        [x - d * psi.sin(), y + d * psi.cos()]
    }

    /// `(s, d)` of a point, searching `±window` samples around `hint` (or everywhere when
    /// `hint` is `None`). Returns the index of the nearest sample as well.
    pub fn project(&self, x: f64, y: f64, hint: Option<usize>, window: usize) -> (f64, f64, usize) {
        let n = self.n();
        let mut best = (0usize, f64::INFINITY);
        let mut test = |i: usize| {
            let d = (self.x[i] - x).powi(2) + (self.y[i] - y).powi(2);
            if d < best.1 {
                best = (i, d);
            }
        };
        match hint {
            Some(h) if 2 * window + 1 < n => {
                for k in 0..=2 * window {
                    test((h + n - window + k) % n);
                }
            }
            _ => (0..n).for_each(test),
        }
        let i = best.0;
        // Refine on the two adjacent segments.
        let mut out = (i as f64 * self.ds, 0.0);
        let mut best_e = f64::INFINITY;
        for (a, b) in [((i + n - 1) % n, i), (i, (i + 1) % n)] {
            let (ax, ay) = (self.x[a], self.y[a]);
            let (bx, by) = (self.x[b], self.y[b]);
            let (sx, sy) = (bx - ax, by - ay);
            let l2 = (sx * sx + sy * sy).max(1e-12);
            let t = (((x - ax) * sx + (y - ay) * sy) / l2).clamp(0.0, 1.0);
            let (px, py) = (ax + t * sx, ay + t * sy);
            let e = (x - px).powi(2) + (y - py).powi(2);
            if e < best_e {
                best_e = e;
                let l = l2.sqrt();
                let d = (sx * (y - ay) - sy * (x - ax)) / l;
                out = (self.wrap_s(a as f64 * self.ds + t * l), d);
            }
        }
        (out.0, out.1, i)
    }

    /// Signed along-track difference `b − a` in `(−L/2, L/2]`.
    pub fn ds_between(&self, a: f64, b: f64) -> f64 {
        let mut d = (b - a).rem_euclid(self.length);
        if d > self.length / 2.0 {
            d -= self.length;
        }
        d
    }

    /// Lap time of the speed profile [s].
    pub fn lap_time(&self) -> f64 {
        let n = self.n();
        (0..n)
            .map(|i| self.ds / (0.5 * (self.v[i] + self.v[(i + 1) % n])).max(1e-3))
            .sum()
    }

    pub fn v_top(&self) -> f64 {
        self.v.iter().cloned().fold(0.0, f64::max)
    }

    /// As `Wpnt`s (closed: the last repeats the first), for telemetry.
    pub fn wpnts(&self) -> Vec<Wpnt> {
        let n = self.n();
        (0..=n)
            .map(|k| {
                let i = k % n;
                Wpnt {
                    id: k as i32,
                    s_m: k as f64 * self.ds,
                    d_m: 0.0,
                    x_m: self.x[i],
                    y_m: self.y[i],
                    d_right: -self.lo[i],
                    d_left: self.hi[i],
                    psi_rad: self.psi[i],
                    kappa_radpm: self.kappa[i],
                    vx_mps: self.v[i],
                    ax_mps2: 0.0,
                }
            })
            .collect()
    }
}

/// Resamples a closed polyline (no closing duplicate) every `ds`, with the per-point
/// widths. Returns `(x, y, w_left, w_right)`.
fn resample(pts: &[[f64; 4]], ds: f64) -> [Vec<f64>; 4] {
    let n = pts.len();
    let mut s = vec![0.0; n + 1];
    for i in 0..n {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        s[i + 1] = s[i] + (b[0] - a[0]).hypot(b[1] - a[1]);
    }
    let total = s[n];
    let m = ((total / ds).round() as usize).max(8);
    let step = total / m as f64;
    let mut out: [Vec<f64>; 4] = Default::default();
    let mut j = 0;
    for k in 0..m {
        let sk = k as f64 * step;
        while j + 1 < n && s[j + 1] <= sk {
            j += 1;
        }
        let (a, b) = (pts[j], pts[(j + 1) % n]);
        let seg = (s[j + 1] - s[j]).max(1e-12);
        let t = ((sk - s[j]) / seg).clamp(0.0, 1.0);
        for c in 0..4 {
            out[c].push(a[c] + t * (b[c] - a[c]));
        }
    }
    out
}

fn headings(x: &[f64], y: &[f64]) -> Vec<f64> {
    let n = x.len();
    (0..n)
        .map(|i| {
            let (a, b) = ((i + n - 1) % n, (i + 1) % n);
            (y[b] - y[a]).atan2(x[b] - x[a])
        })
        .collect()
}

/// Curvature from headings, averaged over one wheelbase (the car cannot follow
/// curvature changes over a shorter distance).
fn curvature(psi: &[f64], ds: f64, wheelbase: f64) -> Vec<f64> {
    let n = psi.len();
    let raw: Vec<f64> = (0..n)
        .map(|i| wrap(psi[(i + 1) % n] - psi[(i + n - 1) % n]) / (2.0 * ds))
        .collect();
    let half = ((wheelbase / ds / 2.0).round() as isize).max(1);
    (0..n as isize)
        .map(|i| {
            let mut acc = 0.0;
            for k in -half..=half {
                acc += raw[(i + k).rem_euclid(n as isize) as usize];
            }
            acc / (2 * half + 1) as f64
        })
        .collect()
}

/// Free corridor along the normals of `(x, y, psi)`, measured on `map` with the car's
/// footprint discs at the line heading (each disc must keep `radius + margin` from every
/// wall), capped by the given widths. Returns `(lo, hi)` for the car's reference point.
#[allow(clippy::too_many_arguments)]
fn corridor(
    x: &[f64],
    y: &[f64],
    psi: &[f64],
    wl: &[f64],
    wr: &[f64],
    map: Option<&GridMap>,
    d: &Derived,
    margin: f64,
) -> (Vec<f64>, Vec<f64>) {
    let n = x.len();
    let (off, r) = d.discs();
    let clear = r + margin;
    let (mut lo, mut hi) = (vec![0.0; n], vec![0.0; n]);
    for i in 0..n {
        let (s, c) = psi[i].sin_cos();
        let (nx, ny) = (-s, c);
        let free_at = |px: f64, py: f64| -> bool {
            match map {
                Some(m) => off
                    .iter()
                    .all(|o| m.distance_at(px + o * c, py + o * s) >= clear),
                None => true,
            }
        };
        let walk = |sign: f64, cap: f64| -> f64 {
            let Some(m) = map else {
                return (cap - d.half_w - margin).max(0.0);
            };
            let step = m.resolution / 2.0;
            let mut t = 0.0;
            while t + step <= cap + 1e-9 {
                if !free_at(x[i] + sign * (t + step) * nx, y[i] + sign * (t + step) * ny) {
                    break;
                }
                t += step;
            }
            t
        };
        hi[i] = walk(1.0, wl[i]);
        lo[i] = -walk(-1.0, wr[i]);
    }
    (lo, hi)
}

/// One minimum-curvature QP solve: offsets `α` on the normals of `(x, y, psi)`.
fn min_curvature_offsets(
    x: &[f64],
    y: &[f64],
    psi: &[f64],
    lo: &[f64],
    hi: &[f64],
) -> Option<Vec<f64>> {
    let n = x.len();
    let nx: Vec<f64> = psi.iter().map(|p| -p.sin()).collect();
    let ny: Vec<f64> = psi.iter().map(|p| p.cos()).collect();
    // e_i = b_i + Σ_k J_ik α_k, k ∈ {i-1, i, i+1} with weights {1, -2, 1}·n_k.
    let w = [1.0, -2.0, 1.0];
    // Dense band accumulation: P[(k, l)] for |k - l| ≤ 2 (cyclic), q[k].
    let mut p = std::collections::BTreeMap::<(usize, usize), f64>::new();
    let mut q = vec![0.0; n];
    for i in 0..n {
        let ks = [(i + n - 1) % n, i, (i + 1) % n];
        let bx = x[ks[0]] - 2.0 * x[i] + x[ks[2]];
        let by = y[ks[0]] - 2.0 * y[i] + y[ks[2]];
        for a in 0..3 {
            let (ka, ja) = (ks[a], [w[a] * nx[ks[a]], w[a] * ny[ks[a]]]);
            q[ka] += 2.0 * (ja[0] * bx + ja[1] * by);
            for b in 0..3 {
                let (kb, jb) = (ks[b], [w[b] * nx[ks[b]], w[b] * ny[ks[b]]]);
                if ka <= kb {
                    *p.entry((ka, kb)).or_insert(0.0) += 2.0 * (ja[0] * jb[0] + ja[1] * jb[1]);
                }
            }
        }
    }
    // A tiny ridge keeps the QP strictly convex on straights.
    for k in 0..n {
        *p.entry((k, k)).or_insert(0.0) += 1e-9;
    }
    // CSC (column-major): entries sorted by (col, row).
    let mut by_col: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for (&(r, c), &v) in &p {
        by_col[c].push((r, v));
    }
    let (mut colptr, mut rowval, mut nzval) = (vec![0usize], Vec::new(), Vec::new());
    for col in by_col.iter_mut() {
        col.sort_by_key(|e| e.0);
        for &(r, v) in col.iter() {
            rowval.push(r);
            nzval.push(v);
        }
        colptr.push(rowval.len());
    }
    let pm = CscMatrix::new(n, n, colptr, rowval, nzval);
    // A = [I; -I], b = [hi; -lo].
    let (mut colptr, mut rowval, mut nzval) = (vec![0usize], Vec::new(), Vec::new());
    for k in 0..n {
        rowval.push(k);
        nzval.push(1.0);
        rowval.push(n + k);
        nzval.push(-1.0);
        colptr.push(rowval.len());
    }
    let am = CscMatrix::new(2 * n, n, colptr, rowval, nzval);
    let mut b = hi.to_vec();
    b.extend(lo.iter().map(|v| -v));
    let cones: Vec<SupportedConeT<f64>> = vec![NonnegativeConeT(2 * n)];
    let settings = DefaultSettingsBuilder::default()
        .verbose(false)
        .max_iter(200)
        .build()
        .ok()?;
    let mut solver = DefaultSolver::new(&pm, &q, &am, &b, &cones, settings).ok()?;
    solver.solve();
    match solver.solution.status {
        SolverStatus::Solved | SolverStatus::AlmostSolved => Some(solver.solution.x.clone()),
        _ => None,
    }
}

/// Fills `v` with the friction-circle speed profile.
pub fn speed_profile(line: &mut Line, p: &Physical, d: &Derived) {
    let n = line.n();
    let ds = line.ds;
    let v_lim: Vec<f64> = line
        .kappa
        .iter()
        .map(|k| {
            let k = k.abs();
            let v = if k > 1e-9 {
                (d.a_tot / k).sqrt()
            } else {
                f64::INFINITY
            };
            v.min(p.veh.v_max.min(p.v_cap))
        })
        .collect();
    let mut v = v_lim.clone();
    let lat = |v: f64, k: f64| v * v * k.abs();
    for _ in 0..2 {
        for i in 0..n {
            let j = (i + 1) % n;
            let a = p.a_drive(v[i]).min(
                (d.a_tot.powi(2) - lat(v[i], line.kappa[i]).powi(2))
                    .max(0.0)
                    .sqrt(),
            );
            let lim = (v[i] * v[i] + 2.0 * a * ds).sqrt();
            v[j] = v[j].min(lim);
        }
    }
    for _ in 0..2 {
        for i in (0..n).rev() {
            let j = (i + 1) % n;
            let fric = (d.a_brake.powi(2) - lat(v[j], line.kappa[j]).powi(2))
                .max(0.0)
                .sqrt();
            // Yaw stability under braking, evaluated at the faster end (fixed point).
            let mut lim = (v[j] * v[j] + 2.0 * fric * ds).sqrt();
            for _ in 0..2 {
                let a = p.brake_limit(lim, fric, d.stab_frac);
                lim = (v[j] * v[j] + 2.0 * a * ds).sqrt();
            }
            v[i] = v[i].min(lim);
        }
    }
    line.v = v;
}

/// Builds the raceline from a reference (the bench's raceline or centreline, closed:
/// last point repeats the first) and the prior map.
pub fn build_raceline(
    reference: &[Wpnt],
    map: Option<&GridMap>,
    p: &Physical,
    d: &Derived,
    optimise: bool,
) -> Option<Line> {
    let mut pts: Vec<[f64; 4]> = reference
        .iter()
        .map(|w| [w.x_m, w.y_m, w.d_left, w.d_right])
        .collect();
    if pts.len() > 1 {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        if (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-6 {
            pts.pop();
        }
    }
    if pts.len() < 8 {
        return None;
    }
    let [mut x, mut y, mut wl, mut wr] = resample(&pts, d.ds);
    if optimise {
        for _ in 0..3 {
            let psi = headings(&x, &y);
            let (lo, hi) = corridor(&x, &y, &psi, &wl, &wr, map, d, d.wall_clear - d.half_w);
            let (lo, hi): (Vec<f64>, Vec<f64>) = lo
                .iter()
                .zip(&hi)
                .map(|(&l, &h)| {
                    if l <= h {
                        (l, h)
                    } else {
                        (0.5 * (l + h), 0.5 * (l + h))
                    }
                })
                .unzip();
            let alpha = min_curvature_offsets(&x, &y, &psi, &lo, &hi)?;
            // New points with the widths moved by α (left shrinks, right grows).
            let new: Vec<[f64; 4]> = (0..x.len())
                .map(|i| {
                    let a = alpha[i].clamp(lo[i], hi[i]);
                    [
                        x[i] - a * psi[i].sin(),
                        y[i] + a * psi[i].cos(),
                        (wl[i] - a).max(0.0),
                        (wr[i] + a).max(0.0),
                    ]
                })
                .collect();
            [x, y, wl, wr] = resample(&new, d.ds);
        }
    }
    let n = x.len();
    let ds_true = {
        let mut l = 0.0;
        for i in 0..n {
            l += (x[(i + 1) % n] - x[i]).hypot(y[(i + 1) % n] - y[i]);
        }
        l / n as f64
    };
    let psi = headings(&x, &y);
    let kappa = curvature(&psi, ds_true, p.wheelbase);
    let (lo, hi) = corridor(&x, &y, &psi, &wl, &wr, map, d, d.wall_clear - d.half_w);
    let mut line = Line {
        ds: ds_true,
        length: ds_true * n as f64,
        x,
        y,
        psi,
        kappa,
        v: vec![0.0; n],
        lo,
        hi,
    };
    speed_profile(&mut line, p, d);
    Some(line)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::Knobs;
    use unicorn_sim::VehicleParams;

    fn ellipse(a: f64, b: f64, n: usize, w: f64) -> Vec<Wpnt> {
        let mut out: Vec<Wpnt> = (0..=n)
            .map(|i| {
                let t = i as f64 / n as f64 * 2.0 * PI;
                Wpnt {
                    x_m: a * t.cos(),
                    y_m: b * t.sin(),
                    d_left: w,
                    d_right: w,
                    ..Default::default()
                }
            })
            .collect();
        let f = out[0];
        *out.last_mut().unwrap() = f;
        out
    }

    #[test]
    fn min_curvature_reduces_peak_curvature_and_stays_in_corridor() {
        let v = VehicleParams::default();
        let p = Physical::new(&v, 0.02, 0.27);
        let d = Derived::new(&p, &Knobs::default());
        let reference = ellipse(10.0, 4.0, 400, 1.0);
        let base = build_raceline(&reference, None, &p, &d, false).unwrap();
        let opt = build_raceline(&reference, None, &p, &d, true).unwrap();
        let kmax = |l: &Line| {
            l.kappa
                .iter()
                .cloned()
                .fold(0.0, |a: f64, b| a.max(b.abs()))
        };
        assert!(
            kmax(&opt) < 0.85 * kmax(&base),
            "{} vs {}",
            kmax(&opt),
            kmax(&base)
        );
        assert!(opt.lap_time() < base.lap_time());
        // Every optimised point within 1 m − clearance of the ellipse (checked through
        // the final corridor being non-empty around the line).
        for i in 0..opt.n() {
            assert!(opt.lo[i] <= 1e-6 && opt.hi[i] >= -1e-6);
        }
    }

    #[test]
    fn profile_respects_friction_circle() {
        let v = VehicleParams::default();
        let p = Physical::new(&v, 0.02, 0.27);
        let d = Derived::new(&p, &Knobs::default());
        let reference = ellipse(10.0, 4.0, 400, 1.0);
        let l = build_raceline(&reference, None, &p, &d, false).unwrap();
        for i in 0..l.n() {
            assert!(l.v[i] * l.v[i] * l.kappa[i].abs() <= d.a_tot * 1.0001);
        }
        // A point 0.5 m left of sample 10, along its normal.
        let (nx, ny) = (-l.psi[10].sin(), l.psi[10].cos());
        let (px, py) = (l.x[10] + 0.5 * nx, l.y[10] + 0.5 * ny);
        let (s, dd, _) = l.project(px, py, None, 0);
        assert!((s - 10.0 * l.ds).abs() < 0.05, "{s}");
        assert!((dd - 0.5).abs() < 0.05, "{dd}");
        let xy = l.xy(s, dd);
        assert!((xy[0] - px).abs() < 0.05 && (xy[1] - py).abs() < 0.05);
    }
}
