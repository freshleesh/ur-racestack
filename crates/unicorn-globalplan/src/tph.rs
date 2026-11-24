//! Port of the `trajectory_planning_helpers` 0.79 functions on the default path.
//!
//! Only closed tracks are ported: `create_raceline` and the optimizer never build an open spline.

#![allow(clippy::needless_range_loop)]

use crate::fitpack::{splprep_periodic, FitpackError};
use crate::nelder_mead::fmin1;
use crate::np::{amax, interp, interp1, linspace, sign};
use crate::qp::{solve_qp, QpError};
use std::time::Instant;

pub type P2 = [f64; 2];
/// `[x, y, w_tr_right, w_tr_left]`.
pub type Track = [f64; 4];

#[derive(Debug, thiserror::Error)]
pub enum TphError {
    #[error(transparent)]
    Qp(#[from] QpError),
    #[error(transparent)]
    Fitpack(#[from] FitpackError),
    #[error("Headings must be provided for unclosed spline calculation!")]
    NotClosed,
    #[error("need at least 3 points for a closed spline, got {0}")]
    TooFewPoints(usize),
    #[error("spline system produced non-finite values (repeated points in the path?)")]
    NonFinite,
    #[error("Problem not solvable, track might be too small to run with current safety distance!")]
    TrackTooNarrow,
    #[error("IQP did not reach curv_error_allowed in {0} iterations")]
    IqpIterationLimit(usize),
    #[error("Array size of reftrack should be the same as normvectors!")]
    SizeMismatch,
}

fn dists_cum_closed(track: &[[f64; 2]]) -> Vec<f64> {
    let mut d = Vec::with_capacity(track.len() + 1);
    d.push(0.0);
    let mut acc = 0.0;
    for w in track.windows(2) {
        acc += ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
        d.push(acc);
    }
    d
}

/// `tph.interp_track` and `helper_funcs_glob.interp_track` compute the same thing: linear resampling
/// of a closed track, returned unclosed.
pub fn interp_track(track: &[Track], stepsize: f64) -> Vec<Track> {
    let mut cl = track.to_vec();
    cl.push(track[0]);
    let xy: Vec<P2> = cl.iter().map(|p| [p[0], p[1]]).collect();
    let cum = dists_cum_closed(&xy);
    let total = cum[cum.len() - 1];
    let n = (total / stepsize).ceil() as usize + 1;
    let at = linspace(0.0, total, n);
    let cols: Vec<Vec<f64>> = (0..4)
        .map(|c| {
            let fp: Vec<f64> = cl.iter().map(|p| p[c]).collect();
            interp(&at, &cum, &fp)
        })
        .collect();
    (0..n - 1)
        .map(|i| [cols[0][i], cols[1][i], cols[2][i], cols[3][i]])
        .collect()
}

/// Linear resampling of bare points.
pub fn interp_points(points: &[P2], stepsize: f64) -> Vec<P2> {
    let t: Vec<Track> = points.iter().map(|p| [p[0], p[1], 0.0, 0.0]).collect();
    interp_track(&t, stepsize)
        .iter()
        .map(|p| [p[0], p[1]])
        .collect()
}

/// `tph.spline_approximation.spline_approximation`.
pub fn spline_approximation(
    track: &[Track],
    k_reg: usize,
    s_reg: f64,
    stepsize_prep: f64,
    stepsize_reg: f64,
) -> Result<Vec<Track>, TphError> {
    let mut track_interp: Vec<P2> = interp_track(track, stepsize_prep)
        .iter()
        .map(|p| [p[0], p[1]])
        .collect();
    track_interp.push(track_interp[0]);

    let mut track_cl = track.to_vec();
    track_cl.push(track[0]);
    let n_cl = track_cl.len();
    let xy_cl: Vec<P2> = track_cl.iter().map(|p| [p[0], p[1]]).collect();
    let dists_cum_cl = dists_cum_closed(&xy_cl);
    let total = dists_cum_cl[n_cl - 1];

    let tck = splprep_periodic(&track_interp, k_reg, s_reg)?;

    let n_len = total.ceil() as usize * 4;
    let tmp: Vec<P2> = linspace(0.0, 1.0, n_len)
        .iter()
        .map(|&t| tck.eval(t))
        .collect();
    let len_smoothed: f64 = tmp
        .windows(2)
        .map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt())
        .sum();

    let n_reg = (len_smoothed / stepsize_reg).ceil() as usize + 1;
    let t_reg = linspace(0.0, 1.0, n_reg);

    let mut dists = vec![0.0; n_cl];
    let mut closest_point = vec![[0.0; 2]; n_cl];
    let mut closest_t = vec![0.0; n_cl];
    for i in 0..n_cl {
        let guess = dists_cum_cl[i] / total;
        let p = xy_cl[i];
        let t = fmin1(
            |t| {
                let s = tck.eval(t);
                let (dx, dy) = (p[0] - s[0], p[1] - s[1]);
                (dx * dx + dy * dy).sqrt()
            },
            guess,
        );
        closest_t[i] = t;
        closest_point[i] = tck.eval(t);
        dists[i] =
            ((closest_point[i][0] - p[0]).powi(2) + (closest_point[i][1] - p[1]).powi(2)).sqrt();
    }

    // Side of the smoothed line relative to the input; the closing element reuses sides[0].
    let mut sides = vec![0.0; n_cl];
    for i in 0..n_cl - 1 {
        let (a, b, z) = (xy_cl[i], xy_cl[i + 1], closest_point[i]);
        sides[i] = sign((b[0] - a[0]) * (z[1] - a[1]) - (b[1] - a[1]) * (z[0] - a[0]));
    }
    sides[n_cl - 1] = sides[0];

    let w_r: Vec<f64> = (0..n_cl)
        .map(|i| track_cl[i][2] + sides[i] * dists[i])
        .collect();
    let w_l: Vec<f64> = (0..n_cl)
        .map(|i| track_cl[i][3] - sides[i] * dists[i])
        .collect();
    let w_r_s = interp(&t_reg, &closest_t, &w_r);
    let w_l_s = interp(&t_reg, &closest_t, &w_l);

    Ok((0..n_reg - 1)
        .map(|i| {
            let p = tck.eval(t_reg[i]);
            [p[0], p[1], w_r_s[i], w_l_s[i]]
        })
        .collect())
}

/// The spline equation system of `tph.calc_splines` for a closed path.
///
/// TPH inverts the dense 4N x 4N matrix `M`. For closed splines `a_i` is the point, and `c_i`, `d_i`
/// eliminate to a cyclic tridiagonal system in the first derivatives `b_i`:
/// `b_i + (2 s_i + 2 s_i^2) b_{i+1} + s_i^2 s_{i+1} b_{i+2} = 3 d_i + 3 s_i^2 d_{i+1}`, where `d_i` is
/// `x_{i+1} - x_i` and `s_i` is the element length ratio. Solutions are compared with numpy's in the tests.
#[derive(Debug, Clone)]
pub struct SplineSystem {
    pub scaling: Vec<f64>,
    // Thomas factors for the matrix with its corners moved to a rank-one update (Sherman-Morrison).
    cp: Vec<f64>,
    dp_inv: Vec<f64>,
    sub: Vec<f64>,
    sm_z: Vec<f64>,
    sm_fact: f64,
    sm_v0: f64,
    sm_vn: f64,
}

impl SplineSystem {
    pub fn new(scaling: Vec<f64>) -> Result<Self, TphError> {
        let n = scaling.len();
        if n < 3 {
            return Err(TphError::TooFewPoints(n));
        }
        // Row j is centred on b_j, with i = j - 1 in the equation above.
        let mut sub = vec![0.0; n];
        let mut diag = vec![0.0; n];
        let mut sup = vec![0.0; n];
        for j in 0..n {
            let i = (j + n - 1) % n;
            let (si, sj) = (scaling[i], scaling[j]);
            sub[j] = 1.0;
            diag[j] = 2.0 * si + 2.0 * si * si;
            sup[j] = si * si * sj;
        }
        let corner_low = sub[0]; // A[0][n-1]
        let corner_high = sup[n - 1]; // A[n-1][0]
        let gamma = -diag[0];
        let mut d = diag.clone();
        d[0] -= gamma;
        d[n - 1] -= corner_low * corner_high / gamma;
        let mut cp = vec![0.0; n];
        let mut dp_inv = vec![0.0; n];
        dp_inv[0] = 1.0 / d[0];
        cp[0] = sup[0] * dp_inv[0];
        for j in 1..n {
            let den = d[j] - sub[j] * cp[j - 1];
            dp_inv[j] = 1.0 / den;
            cp[j] = sup[j] * dp_inv[j];
        }
        let mut sys = Self {
            scaling,
            cp,
            dp_inv,
            sub,
            sm_z: Vec::new(),
            sm_fact: 0.0,
            sm_v0: 1.0,
            sm_vn: corner_low / gamma,
        };
        let mut u = vec![0.0; n];
        u[0] = gamma;
        u[n - 1] = corner_high;
        sys.thomas(&mut u);
        sys.sm_fact = 1.0 / (1.0 + sys.sm_v0 * u[0] + sys.sm_vn * u[n - 1]);
        sys.sm_z = u;
        if !sys.sm_fact.is_finite() || sys.dp_inv.iter().any(|v| !v.is_finite()) {
            return Err(TphError::NonFinite);
        }
        Ok(sys)
    }

    fn thomas(&self, x: &mut [f64]) {
        let n = x.len();
        x[0] *= self.dp_inv[0];
        for j in 1..n {
            x[j] = (x[j] - self.sub[j] * x[j - 1]) * self.dp_inv[j];
        }
        for j in (0..n - 1).rev() {
            x[j] -= self.cp[j] * x[j + 1];
        }
    }

    pub fn len(&self) -> usize {
        self.scaling.len()
    }

    pub fn is_empty(&self) -> bool {
        self.scaling.is_empty()
    }

    /// Writes `b` and `c`. `x` holds one coordinate per spline start; the path closes on `x[0]`.
    pub fn solve_bc(&self, x: &[f64], b: &mut [f64], c: &mut [f64]) {
        let n = x.len();
        let delta = |i: usize| x[(i + 1) % n] - x[i];
        for j in 0..n {
            let i = (j + n - 1) % n;
            let s2 = self.scaling[i] * self.scaling[i];
            b[j] = 3.0 * delta(i) + 3.0 * s2 * delta(j);
        }
        self.thomas(b);
        let f = (self.sm_v0 * b[0] + self.sm_vn * b[n - 1]) * self.sm_fact;
        for (bj, z) in b.iter_mut().zip(&self.sm_z) {
            *bj -= f * z;
        }
        for i in 0..n {
            c[i] = 3.0 * delta(i) - 2.0 * b[i] - self.scaling[i] * b[(i + 1) % n];
        }
    }
}

#[derive(Debug, Clone)]
pub struct Splines {
    pub coeffs_x: Vec<[f64; 4]>,
    pub coeffs_y: Vec<[f64; 4]>,
    pub normvec: Vec<P2>,
    pub system: SplineSystem,
}

/// `tph.calc_splines` for a closed `path` (`path[0]` close to `path[last]`).
pub fn calc_splines(path: &[P2], use_dist_scaling: bool) -> Result<Splines, TphError> {
    let closeto = |a: f64, b: f64| (a - b).abs() <= 1e-8 + 1e-5 * b.abs();
    let last = path[path.len() - 1];
    if !(closeto(path[0][0], last[0]) && closeto(path[0][1], last[1])) {
        return Err(TphError::NotClosed);
    }
    let n = path.len() - 1;
    if n < 3 {
        return Err(TphError::TooFewPoints(n));
    }
    let scaling: Vec<f64> = if use_dist_scaling {
        let mut el: Vec<f64> = path
            .windows(2)
            .map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt())
            .collect();
        el.push(el[0]);
        el.windows(2).map(|w| w[0] / w[1]).collect()
    } else {
        vec![1.0; n]
    };
    let system = SplineSystem::new(scaling)?;
    let xs: Vec<f64> = path[..n].iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = path[..n].iter().map(|p| p[1]).collect();
    let (mut bx, mut cx, mut by, mut cy) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    system.solve_bc(&xs, &mut bx, &mut cx);
    system.solve_bc(&ys, &mut by, &mut cy);
    let mut coeffs_x = Vec::with_capacity(n);
    let mut coeffs_y = Vec::with_capacity(n);
    let mut normvec = Vec::with_capacity(n);
    for i in 0..n {
        // The last spline ends on path[n]; numpy solves with that value, not with path[0].
        let dx = path[i + 1][0] - path[i][0];
        let dy = path[i + 1][1] - path[i][1];
        coeffs_x.push([xs[i], bx[i], cx[i], dx - bx[i] - cx[i]]);
        coeffs_y.push([ys[i], by[i], cy[i], dy - by[i] - cy[i]]);
        let (nx, ny) = (by[i], -bx[i]);
        let f = 1.0 / (nx * nx + ny * ny).sqrt();
        normvec.push([f * nx, f * ny]);
    }
    if normvec
        .iter()
        .any(|v| !v[0].is_finite() || !v[1].is_finite())
    {
        return Err(TphError::NonFinite);
    }
    Ok(Splines {
        coeffs_x,
        coeffs_y,
        normvec,
        system,
    })
}

/// `tph.calc_spline_lengths` with the default 15 sample points.
pub fn calc_spline_lengths(coeffs_x: &[[f64; 4]], coeffs_y: &[[f64; 4]]) -> Vec<f64> {
    const N: usize = 15;
    let ts: Vec<f64> = linspace(0.0, 1.0, N);
    coeffs_x
        .iter()
        .zip(coeffs_y)
        .map(|(cx, cy)| {
            let eval = |c: &[f64; 4], t: f64| c[0] + c[1] * t + c[2] * (t * t) + c[3] * t.powf(3.0);
            let mut len = 0.0;
            let mut prev = [eval(cx, ts[0]), eval(cy, ts[0])];
            for &t in &ts[1..] {
                let cur = [eval(cx, t), eval(cy, t)];
                len += ((cur[0] - prev[0]).powi(2) + (cur[1] - prev[1]).powi(2)).sqrt();
                prev = cur;
            }
            len
        })
        .collect()
}

#[derive(Debug, Clone)]
pub struct InterpSplines {
    pub path: Vec<P2>,
    pub spline_inds: Vec<usize>,
    pub t_values: Vec<f64>,
    pub dists: Vec<f64>,
}

/// `tph.interp_splines` with `stepsize_approx` and `incl_last_point=False`.
pub fn interp_splines(
    coeffs_x: &[[f64; 4]],
    coeffs_y: &[[f64; 4]],
    lengths: &[f64],
    stepsize: f64,
) -> InterpSplines {
    let mut cum = Vec::with_capacity(lengths.len());
    let mut acc = 0.0;
    for &l in lengths {
        acc += l;
        cum.push(acc);
    }
    let total = acc;
    let n = (total / stepsize).ceil() as usize + 1;
    let mut dists = linspace(0.0, total, n);
    dists.pop();
    let mut path = Vec::with_capacity(n - 1);
    let mut inds = Vec::with_capacity(n - 1);
    let mut ts = Vec::with_capacity(n - 1);
    let mut j = 0usize;
    for &d in &dists {
        // np.argmax(d < dists_cum): first spline ending past d. dists only grows, so the search resumes.
        while j < cum.len() && d >= cum[j] {
            j += 1;
        }
        let jj = if j < cum.len() { j } else { 0 };
        let t = if jj > 0 {
            (d - cum[jj - 1]) / lengths[jj]
        } else {
            d / lengths[0]
        };
        let (cx, cy) = (&coeffs_x[jj], &coeffs_y[jj]);
        let pow2 = t * t;
        let pow3 = t.powf(3.0);
        path.push([
            cx[0] + cx[1] * t + cx[2] * pow2 + cx[3] * pow3,
            cy[0] + cy[1] * t + cy[2] * pow2 + cy[3] * pow3,
        ]);
        inds.push(jj);
        ts.push(t);
    }
    InterpSplines {
        path,
        spline_inds: inds,
        t_values: ts,
        dists,
    }
}

#[derive(Debug, Clone)]
pub struct Raceline {
    pub interp: InterpSplines,
    pub coeffs_x: Vec<[f64; 4]>,
    pub coeffs_y: Vec<[f64; 4]>,
    pub spline_lengths: Vec<f64>,
    /// Closed element lengths: one per point.
    pub el_lengths: Vec<f64>,
}

/// `tph.create_raceline`.
pub fn create_raceline(
    refline: &[P2],
    normvec: &[P2],
    alpha: &[f64],
    stepsize: f64,
) -> Result<Raceline, TphError> {
    let mut cl: Vec<P2> = refline
        .iter()
        .zip(normvec)
        .zip(alpha)
        .map(|((p, n), a)| [p[0] + a * n[0], p[1] + a * n[1]])
        .collect();
    cl.push(cl[0]);
    let spl = calc_splines(&cl, false)?;
    let lengths = calc_spline_lengths(&spl.coeffs_x, &spl.coeffs_y);
    let interp = interp_splines(&spl.coeffs_x, &spl.coeffs_y, &lengths, stepsize);
    let total: f64 = lengths.iter().sum();
    let mut el: Vec<f64> = interp.dists.windows(2).map(|w| w[1] - w[0]).collect();
    el.push(total - interp.dists[interp.dists.len() - 1]);
    Ok(Raceline {
        interp,
        coeffs_x: spl.coeffs_x,
        coeffs_y: spl.coeffs_y,
        spline_lengths: lengths,
        el_lengths: el,
    })
}

/// `tph.normalize_psi` for one value.
pub fn normalize_psi(psi: f64) -> f64 {
    let m = std::f64::consts::TAU;
    let mut out = sign(psi) * psi.abs().rem_euclid(m);
    if out >= std::f64::consts::PI {
        out -= m;
    } else if out < -std::f64::consts::PI {
        out += m;
    }
    out
}

/// `tph.calc_head_curv_an` without the third derivative: `(psi, kappa)`.
pub fn calc_head_curv_an(
    coeffs_x: &[[f64; 4]],
    coeffs_y: &[[f64; 4]],
    inds: &[usize],
    ts: &[f64],
) -> (Vec<f64>, Vec<f64>) {
    let mut psi = Vec::with_capacity(ts.len());
    let mut kappa = Vec::with_capacity(ts.len());
    for (&j, &t) in inds.iter().zip(ts) {
        let (cx, cy) = (&coeffs_x[j], &coeffs_y[j]);
        let t2 = t * t;
        let xd = cx[1] + 2.0 * cx[2] * t + 3.0 * cx[3] * t2;
        let yd = cy[1] + 2.0 * cy[2] * t + 3.0 * cy[3] * t2;
        psi.push(normalize_psi(yd.atan2(xd) - std::f64::consts::FRAC_PI_2));
        let xdd = 2.0 * cx[2] + 6.0 * cx[3] * t;
        let ydd = 2.0 * cy[2] + 6.0 * cy[3] * t;
        kappa.push((xd * ydd - yd * xdd) / (xd * xd + yd * yd).powf(1.5));
    }
    (psi, kappa)
}

/// `tph.calc_head_curv_num` for `is_closed=False`, the only way the planner calls it. The preview and
/// review distances are unused on this branch.
pub fn calc_head_curv_num_open(path: &[P2], el_lengths: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let n = path.len();
    let mut psi = vec![0.0; n];
    let heading = |dx: f64, dy: f64| normalize_psi(dy.atan2(dx) - std::f64::consts::FRAC_PI_2);
    for i in 0..n {
        let (a, b) = if i == 0 {
            (path[0], path[1])
        } else if i == n - 1 {
            (path[n - 2], path[n - 1])
        } else {
            (path[i - 1], path[i + 1])
        };
        psi[i] = heading(b[0] - a[0], b[1] - a[1]);
    }
    let mut kappa = vec![0.0; n];
    for i in 0..n {
        kappa[i] = if i == 0 {
            normalize_psi(psi[1] - psi[0]) / el_lengths[0]
        } else if i == n - 1 {
            normalize_psi(psi[n - 1] - psi[n - 2]) / el_lengths[n - 2]
        } else {
            normalize_psi(psi[i + 1] - psi[i - 1]) / (el_lengths[i] + el_lengths[i - 1])
        };
    }
    (psi, kappa)
}

/// `tph.interp_track_widths` with `incl_last_point=False`.
pub fn interp_track_widths(w: &[[f64; 2]], inds: &[usize], ts: &[f64]) -> Vec<[f64; 2]> {
    let n = w.len();
    let xp = [0.0, 1.0];
    inds.iter()
        .zip(ts)
        .map(|(&j, &t)| {
            let (a, b) = (w[j], w[(j + 1) % n]);
            [
                interp1(t, &xp, &[a[0], b[0]]),
                interp1(t, &xp, &[a[1], b[1]]),
            ]
        })
        .collect()
}

#[derive(Debug, Clone)]
pub struct MinCurvResult {
    pub alpha: Vec<f64>,
    pub curv_error_max: f64,
    pub qp_iterations: [usize; 2],
    pub qp_solve_s: f64,
}

/// `tph.opt_min_curv` with `closed=True`.
///
/// The original forms `T_c`, `M_x`, `P_xx` and so on as dense matrix products. With `E` the matrix TPH calls
/// `E_kappa` and `k` its `k_kappa_ref`, these reduce algebraically to `H = E'E` and `f = 2 E'k` (checked
/// numerically against TPH by `baseline/gen_globalplan_units.py`), which avoids the 4N x 4N inverse.
pub fn opt_min_curv(
    reftrack: &[Track],
    normvec: &[P2],
    sys: &SplineSystem,
    kappa_bound: f64,
    w_veh: f64,
) -> Result<MinCurvResult, TphError> {
    opt_min_curv_with(reftrack, normvec, sys, kappa_bound, w_veh, false)
}

/// `opt_min_curv` with `fix_tph_objective`. TPH's `H` and `f` come from the cost `x'Hx + f'x`, but quadprog
/// minimises `0.5 x'Hx + f'x`, so the original drives the curvature `k + Ex` toward `-k`. With the flag on,
/// `f = E'k`, which minimises `|Ex + k|^2`: the summed squared curvature the function is named after.
pub fn opt_min_curv_with(
    reftrack: &[Track],
    normvec: &[P2],
    sys: &SplineSystem,
    kappa_bound: f64,
    w_veh: f64,
    fix_tph_objective: bool,
) -> Result<MinCurvResult, TphError> {
    let n = reftrack.len();
    if n != normvec.len() || n != sys.len() {
        return Err(TphError::SizeMismatch);
    }
    let xs: Vec<f64> = reftrack.iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = reftrack.iter().map(|p| p[1]).collect();
    let (mut xp, mut xc, mut yp, mut yc) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    sys.solve_bc(&xs, &mut xp, &mut xc);
    sys.solve_bc(&ys, &mut yp, &mut yc);
    let xpp: Vec<f64> = xc.iter().map(|c| 2.0 * c).collect();
    let ypp: Vec<f64> = yc.iter().map(|c| 2.0 * c).collect();

    // T_c restricted to point coordinates: t[i * n + k] = d(2 c_i) / d(x_k).
    let mut t = vec![0.0; n * n];
    let (mut e_k, mut bk, mut ck) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    for k in 0..n {
        e_k[k] = 1.0;
        sys.solve_bc(&e_k, &mut bk, &mut ck);
        e_k[k] = 0.0;
        for i in 0..n {
            t[i * n + k] = 2.0 * ck[i];
        }
    }

    let cp: Vec<f64> = (0..n)
        .map(|i| {
            let den = (xp[i] * xp[i] + yp[i] * yp[i]).powf(1.5);
            if den != 0.0 {
                1.0 / den
            } else {
                0.0
            }
        })
        .collect();
    // E_kappa, row-major.
    let mut e = vec![0.0; n * n];
    for i in 0..n {
        let (qy, qx) = (cp[i] * xp[i], cp[i] * yp[i]);
        for k in 0..n {
            e[i * n + k] = t[i * n + k] * (qy * normvec[k][1] - qx * normvec[k][0]);
        }
    }
    let k_ref: Vec<f64> = (0..n)
        .map(|i| cp[i] * xp[i] * ypp[i] - cp[i] * yp[i] * xpp[i])
        .collect();

    // H = E'E (upper triangle, then mirrored) and f = 2 E'k, or E'k with the fix.
    let f_factor = if fix_tph_objective { 1.0 } else { 2.0 };
    let mut h = vec![0.0; n * n];
    let mut f = vec![0.0; n];
    for i in 0..n {
        let row = &e[i * n..(i + 1) * n];
        for a in 0..n {
            let ra = row[a];
            f[a] += f_factor * ra * k_ref[i];
            let dst = &mut h[a * n + a..(a + 1) * n];
            for (d, rb) in dst.iter_mut().zip(&row[a..]) {
                *d += ra * rb;
            }
        }
    }
    for a in 0..n {
        for b in 0..a {
            h[a * n + b] = h[b * n + a];
        }
    }

    let dev_r: Vec<f64> = reftrack.iter().map(|p| p[2] - w_veh / 2.0).collect();
    let dev_l: Vec<f64> = reftrack.iter().map(|p| p[3] - w_veh / 2.0).collect();
    if (0..n).any(|i| -dev_r[i] > dev_l[i] || -dev_l[i] > dev_r[i]) {
        return Err(TphError::TrackTooNarrow);
    }

    // quadprog.solve_qp(H, -f, -G.T, -h, 0), G = [I; -I; E; -E], column i of C being -G[i, :].
    let q = 4 * n;
    let mut c = vec![0.0; n * q];
    let mut b = vec![0.0; q];
    for i in 0..n {
        c[i * n + i] = -1.0;
        b[i] = -dev_r[i];
        c[(n + i) * n + i] = 1.0;
        b[n + i] = -dev_l[i];
        for k in 0..n {
            let v = e[i * n + k];
            c[(2 * n + i) * n + k] = -v;
            c[(3 * n + i) * n + k] = v;
        }
        b[2 * n + i] = -(kappa_bound - k_ref[i]);
        b[3 * n + i] = -(kappa_bound + k_ref[i]);
    }
    let a: Vec<f64> = f.iter().map(|v| -v).collect();
    let t_qp = Instant::now();
    let sol = solve_qp(&h, &a, &c, &b, 0)?;
    let qp_solve_s = t_qp.elapsed().as_secs_f64();
    let alpha = sol.x;

    // Curvature with the original linearisation and with one around the solution.
    let xs_new: Vec<f64> = (0..n).map(|i| xs[i] + normvec[i][0] * alpha[i]).collect();
    let ys_new: Vec<f64> = (0..n).map(|i| ys[i] + normvec[i][1] * alpha[i]).collect();
    let (mut xp2, mut xc2, mut yp2, mut yc2) =
        (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    sys.solve_bc(&xs_new, &mut xp2, &mut xc2);
    sys.solve_bc(&ys_new, &mut yp2, &mut yc2);
    let errs: Vec<f64> = (0..n)
        .map(|i| {
            let (xdd, ydd) = (2.0 * xc2[i], 2.0 * yc2[i]);
            let orig = (xp[i] * ydd - yp[i] * xdd) / (xp[i] * xp[i] + yp[i] * yp[i]).powf(1.5);
            let solv =
                (xp2[i] * ydd - yp2[i] * xdd) / (xp2[i] * xp2[i] + yp2[i] * yp2[i]).powf(1.5);
            (solv - orig).abs()
        })
        .collect();
    Ok(MinCurvResult {
        alpha,
        curv_error_max: amax(&errs),
        qp_iterations: sol.iterations,
        qp_solve_s,
    })
}

#[derive(Debug, Clone)]
pub struct IqpIteration {
    /// The QP solution before the first-iterations damping.
    pub alpha: Vec<f64>,
    pub curv_error_max: f64,
    pub qp_iterations: [usize; 2],
    pub qp_solve_s: f64,
}

#[derive(Debug, Clone)]
pub struct IqpResult {
    pub alpha: Vec<f64>,
    pub reftrack: Vec<Track>,
    pub normvec: Vec<P2>,
    pub iterations: Vec<IqpIteration>,
}

/// `tph.iqp_handler`. The original loops forever if the curvature error never drops; this stops with an
/// error after `MAX_IQP_ITERS`. It also skips the spline lengths, psi, kappa and dkappa of each iteration,
/// which the handler only passes back and `trajectory_optimizer` discards.
#[allow(clippy::too_many_arguments)]
pub fn iqp_handler(
    reftrack: &[Track],
    normvec: &[P2],
    sys: &SplineSystem,
    kappa_bound: f64,
    w_veh: f64,
    stepsize_interp: f64,
    iters_min: usize,
    curv_error_allowed: f64,
) -> Result<IqpResult, TphError> {
    iqp_handler_with(
        reftrack,
        normvec,
        sys,
        kappa_bound,
        w_veh,
        stepsize_interp,
        iters_min,
        curv_error_allowed,
        false,
    )
}

/// `iqp_handler` with `fix_tph_objective`, see [`opt_min_curv_with`].
#[allow(clippy::too_many_arguments)]
pub fn iqp_handler_with(
    reftrack: &[Track],
    normvec: &[P2],
    sys: &SplineSystem,
    kappa_bound: f64,
    w_veh: f64,
    stepsize_interp: f64,
    iters_min: usize,
    curv_error_allowed: f64,
    fix_tph_objective: bool,
) -> Result<IqpResult, TphError> {
    const MAX_IQP_ITERS: usize = 1000;
    let mut reftrack_tmp = reftrack.to_vec();
    let mut normvec_tmp = normvec.to_vec();
    let mut sys_tmp = sys.clone();
    let mut iterations = Vec::new();
    let mut iter_cur = 0usize;
    loop {
        iter_cur += 1;
        if iter_cur > MAX_IQP_ITERS {
            return Err(TphError::IqpIterationLimit(MAX_IQP_ITERS));
        }
        let r = opt_min_curv_with(
            &reftrack_tmp,
            &normvec_tmp,
            &sys_tmp,
            kappa_bound,
            w_veh,
            fix_tph_objective,
        )?;
        iterations.push(IqpIteration {
            alpha: r.alpha.clone(),
            curv_error_max: r.curv_error_max,
            qp_iterations: r.qp_iterations,
            qp_solve_s: r.qp_solve_s,
        });
        let mut alpha = r.alpha;
        if iter_cur < iters_min {
            let f = iter_cur as f64 * 1.0 / iters_min as f64;
            alpha.iter_mut().for_each(|a| *a *= f);
        }
        if iter_cur >= iters_min && r.curv_error_max <= curv_error_allowed {
            return Ok(IqpResult {
                alpha,
                reftrack: reftrack_tmp,
                normvec: normvec_tmp,
                iterations,
            });
        }
        let refline: Vec<P2> = reftrack_tmp.iter().map(|p| [p[0], p[1]]).collect();
        let rl = create_raceline(&refline, &normvec_tmp, &alpha, stepsize_interp)?;
        let widths: Vec<[f64; 2]> = reftrack_tmp
            .iter()
            .zip(&alpha)
            .map(|(p, a)| [p[2] - a, p[3] + a])
            .collect();
        let ws = interp_track_widths(&widths, &rl.interp.spline_inds, &rl.interp.t_values);
        reftrack_tmp = rl
            .interp
            .path
            .iter()
            .zip(&ws)
            .map(|(p, w)| [p[0], p[1], w[0], w[1]])
            .collect();
        let mut cl: Vec<P2> = rl.interp.path.clone();
        cl.push(cl[0]);
        let spl = calc_splines(&cl, false)?;
        normvec_tmp = spl.normvec;
        sys_tmp = spl.system;
    }
}

/// `tph.opt_shortest_path`, keeping its asymmetric `=` / `+=` matrix assembly.
pub fn opt_shortest_path(
    reftrack: &[Track],
    normvec: &[P2],
    w_veh: f64,
) -> Result<Vec<f64>, TphError> {
    let n = reftrack.len();
    if n != normvec.len() {
        return Err(TphError::SizeMismatch);
    }
    if n < 2 {
        return Err(TphError::TooFewPoints(n));
    }
    let mut h = vec![0.0; n * n];
    let mut f = vec![0.0; n];
    let (nv, r) = (normvec, reftrack);
    for i in 0..n {
        if i < n - 1 {
            h[i * n + i] += 2.0 * (nv[i][0] * nv[i][0] + nv[i][1] * nv[i][1]);
            let off = 0.5 * 2.0 * (-2.0 * nv[i][0] * nv[i + 1][0] - 2.0 * nv[i][1] * nv[i + 1][1]);
            h[i * n + i + 1] = off;
            h[(i + 1) * n + i] = off;
            h[(i + 1) * n + i + 1] =
                2.0 * (nv[i + 1][0] * nv[i + 1][0] + nv[i + 1][1] * nv[i + 1][1]);
            f[i] += 2.0 * nv[i][0] * r[i][0] - 2.0 * nv[i][0] * r[i + 1][0]
                + 2.0 * nv[i][1] * r[i][1]
                - 2.0 * nv[i][1] * r[i + 1][1];
            f[i + 1] = -2.0 * nv[i + 1][0] * r[i][0] - 2.0 * nv[i + 1][1] * r[i][1]
                + 2.0 * nv[i + 1][0] * r[i + 1][0]
                + 2.0 * nv[i + 1][1] * r[i + 1][1];
        } else {
            h[i * n + i] += 2.0 * (nv[i][0] * nv[i][0] + nv[i][1] * nv[i][1]);
            let off = 0.5 * 2.0 * (-2.0 * nv[i][0] * nv[0][0] - 2.0 * nv[i][1] * nv[0][1]);
            h[i * n] = off;
            h[i] = off;
            h[0] += 2.0 * (nv[0][0] * nv[0][0] + nv[0][1] * nv[0][1]);
            f[i] += 2.0 * nv[i][0] * r[i][0] - 2.0 * nv[i][0] * r[0][0] + 2.0 * nv[i][1] * r[i][1]
                - 2.0 * nv[i][1] * r[0][1];
            f[0] += -2.0 * nv[0][0] * r[i][0] - 2.0 * nv[0][1] * r[i][1]
                + 2.0 * nv[0][0] * r[0][0]
                + 2.0 * nv[0][1] * r[0][1];
        }
    }
    let q = 2 * n;
    let mut c = vec![0.0; n * q];
    let mut b = vec![0.0; q];
    for i in 0..n {
        let dev_r = r[i][2] - w_veh / 2.0;
        let dev_l = r[i][3] - w_veh / 2.0;
        c[i * n + i] = -1.0;
        b[i] = -(if dev_r < 0.001 { 0.001 } else { dev_r });
        c[(n + i) * n + i] = 1.0;
        b[n + i] = -(if dev_l < 0.001 { 0.001 } else { dev_l });
    }
    let a: Vec<f64> = f.iter().map(|v| -v).collect();
    Ok(solve_qp(&h, &a, &c, &b, 0)?.x)
}

/// `tph.calc_ax_profile` with `eq_length_output=False`. `vx_cl` has one element more than `el_lengths`.
pub fn calc_ax_profile(vx_cl: &[f64], el_lengths: &[f64]) -> Vec<f64> {
    (0..el_lengths.len())
        .map(|i| (vx_cl[i + 1] * vx_cl[i + 1] - vx_cl[i] * vx_cl[i]) / (2.0 * el_lengths[i]))
        .collect()
}

/// `tph.calc_t_profile`. `None` where the original's `math.sqrt` would raise on a negative argument.
pub fn calc_t_profile(vx: &[f64], ax: &[f64], el_lengths: &[f64]) -> Option<Vec<f64>> {
    let mut t = Vec::with_capacity(el_lengths.len() + 1);
    let mut acc = 0.0;
    t.push(acc);
    for i in 0..el_lengths.len() {
        let step = if ax[i] != 0.0 {
            let rad = vx[i] * vx[i] + 2.0 * ax[i] * el_lengths[i];
            if rad < 0.0 {
                return None;
            }
            (-vx[i] + rad.sqrt()) / ax[i]
        } else {
            el_lengths[i] / vx[i]
        };
        acc += step;
        t.push(acc);
    }
    Some(t)
}
