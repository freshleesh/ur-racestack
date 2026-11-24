//! Sequential Least Squares Programming, ported from scipy 1.18.1 (`optimize/src/slsqp.c` and
//! `_slsqp_py.py`), including its forward-difference Jacobians.
//!
//! Constraints are grouped as one vector, equalities first. scipy evaluates each constraint
//! function separately; the values and differences are identical because they are deterministic.

// Index loops are kept to stay line-for-line comparable with the C and LAPACK sources.
#![allow(clippy::needless_range_loop)]
use crate::lsq::{lsq, LsqInput, LsqWork};
use crate::nnls::{dot, nrm2};
use unicorn_core::math::np_clip;

/// `np.sqrt(np.finfo(float).eps)`, scipy's `_epsilon`.
pub const DEFAULT_EPS: f64 = 1.4901161193847656e-08;

/// Objective and constraints, `minimize f(x)` subject to `c_i(x) = 0` for `i < meq`, and
/// `c_i(x) >= 0` otherwise.
pub trait Problem {
    fn objective(&self, x: &[f64]) -> f64;
    fn constraints(&self, x: &[f64], out: &mut [f64]);
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    pub ftol: f64,
    pub maxiter: usize,
    pub eps: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            ftol: 1e-6,
            maxiter: 100,
            eps: DEFAULT_EPS,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    pub fun: f64,
    /// scipy's `status`. 0 is success, 4 incompatible constraints, 8 a positive directional
    /// derivative in the line search, 9 the iteration limit.
    pub status: i64,
    pub nit: usize,
    /// Objective evaluations, including finite differences, like scipy's `nfev`.
    pub nfev: usize,
    pub njev: usize,
    /// Iterations whose linearized constraints were inconsistent, so the problem was augmented
    /// with a slack variable. These subproblems are close to degenerate.
    pub augmented: usize,
}

impl Outcome {
    pub fn success(&self) -> bool {
        self.status == 0
    }
}

/// Cases where scipy raises instead of returning a result.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SlsqpError {
    #[error("bounds and x0 have different lengths ({bounds} vs {n})")]
    BoundsLength { bounds: usize, n: usize },
    #[error("constraint counts are inconsistent: meq {meq}, m {m}")]
    ConstraintCount { meq: usize, m: usize },
    #[error("lb > ub in bounds at index {0}")]
    LbGtUb(usize),
}

/// Solver buffers, reusable between calls so a planning tick does not allocate them again.
#[derive(Debug, Clone, Default)]
pub struct Workspace {
    x: Vec<f64>,
    x0: Vec<f64>,
    xl: Vec<f64>,
    xu: Vec<f64>,
    lb: Vec<f64>,
    ub: Vec<f64>,
    g: Vec<f64>,
    c: Vec<f64>,
    d: Vec<f64>,
    d_plus: Vec<f64>,
    trial: Vec<f64>,
    bfgs: Vec<f64>,
    mu: Vec<f64>,
    s: Vec<f64>,
    u: Vec<f64>,
    v: Vec<f64>,
    mult: Vec<f64>,
    lsq: LsqWork,
}

impl Workspace {
    /// The solution of the last call.
    pub fn x(&self) -> &[f64] {
        &self.x
    }
}

fn resize(v: &mut Vec<f64>, n: usize) {
    v.clear();
    v.resize(n, 0.0);
}

/// The step from `approx_derivative(method='2-point', abs_step=eps, bounds=...)`.
fn fd_step(x0: f64, eps: f64, lb: f64, ub: f64) -> f64 {
    let mut h = eps;
    if (x0 + h) - x0 == 0.0 {
        let sign = if x0 >= 0.0 { 1.0 } else { -1.0 };
        h = DEFAULT_EPS * sign * x0.abs().max(1.0);
    }
    if lb == f64::NEG_INFINITY && ub == f64::INFINITY {
        return h;
    }
    let lower = x0 - lb;
    let upper = ub - x0;
    let x = x0 + h;
    let violated = x < lb || x > ub;
    let fitting = h.abs() <= lower.max(upper);
    if violated && fitting {
        h = -h;
    }
    if !fitting {
        h = if upper >= lower { upper } else { -lower };
    }
    h
}

/// Gradient and constraint normals at `x`, by forward differences.
#[allow(clippy::too_many_arguments)]
fn differentiate<P: Problem>(
    p: &P,
    x: &[f64],
    f0: f64,
    d0: &[f64],
    lb: &[f64],
    ub: &[f64],
    eps: f64,
    g: &mut [f64],
    c: &mut [f64],
    d_plus: &mut [f64],
    trial: &mut Vec<f64>,
) {
    let m = d0.len();
    trial.clear();
    trial.extend_from_slice(x);
    for i in 0..x.len() {
        let h = fd_step(x[i], eps, lb[i], ub[i]);
        let xi = x[i] + h;
        let dx = xi - x[i];
        trial[i] = xi;
        g[i] = (p.objective(trial) - f0) / dx;
        if m > 0 {
            p.constraints(trial, d_plus);
            for r in 0..m {
                c[r + i * m] = (d_plus[r] - d0[r]) / dx;
            }
        }
        trial[i] = x[i];
    }
}

fn violation(d: &[f64], meq: usize) -> f64 {
    let mut total = 0.0;
    for (j, &dj) in d.iter().enumerate() {
        let h = if j < meq { dj } else { 0.0 };
        total += c_fmax(-dj, h);
    }
    total
}

/// C's `fmax`: a NaN argument loses to the other one.
#[inline]
fn c_fmax(a: f64, b: f64) -> f64 {
    a.max(b)
}

/// `out := grad - C' mult`.
fn lagrangian_grad(g: &[f64], c: &[f64], mult: &[f64], m: usize, out: &mut [f64]) {
    for (i, oi) in out.iter_mut().enumerate().take(g.len()) {
        let mut v = 0.0;
        for r in 0..m {
            v += mult[r] * c[r + i * m];
        }
        *oi = g[i] - v;
    }
}

/// `ldl_update`: the composite-t rank-one update of a packed LDL' factorization.
fn ldl_update(n: usize, a: &mut [f64], z: &mut [f64], sigma: f64, w: &mut [f64]) {
    const EPSMACH: f64 = 2.220446049250313e-16;
    if sigma == 0.0 {
        return;
    }
    let mut ij = 0usize;
    let mut t = 1.0 / sigma;
    if sigma <= 0.0 {
        w[..n].copy_from_slice(&z[..n]);
        for i in 0..n {
            let v = w[i];
            t += v * v / a[ij];
            for j in i + 1..n {
                ij += 1;
                w[j] -= v * a[ij];
            }
            ij += 1;
        }
        if t >= 0.0 {
            t = EPSMACH / sigma;
        }
        for i in 0..n {
            let j = n - i - 1;
            ij -= i + 1;
            let u = w[j];
            w[j] = t;
            t -= u * u / a[ij];
        }
    }
    for i in 0..n {
        let v = z[i];
        let delta = v / a[ij];
        let tp = if sigma < 0.0 { w[i] } else { t + delta * v };
        let alpha = tp / t;
        a[ij] *= alpha;
        if i == n - 1 {
            return;
        }
        let beta = delta / tp;
        if alpha <= 4.0 {
            for j in i + 1..n {
                ij += 1;
                z[j] -= v * a[ij];
                a[ij] += beta * z[j];
            }
        } else {
            let gamma = t / tp;
            for j in i + 1..n {
                ij += 1;
                let u = a[ij];
                a[ij] = gamma * u + beta * z[j];
                z[j] -= v * u;
            }
        }
        ij += 1;
        t = tp;
    }
}

/// `scipy.optimize.minimize(method='SLSQP')` with forward-difference derivatives (absolute step
/// `opts.eps`). `bounds` holds one `(lower, upper)` per variable, and non-finite values mean
/// no bound. The solution is in [`Workspace::x`].
pub fn minimize<P: Problem>(
    p: &P,
    x0: &[f64],
    bounds: &[(f64, f64)],
    meq: usize,
    m: usize,
    opts: Options,
    ws: &mut Workspace,
) -> Result<Outcome, SlsqpError> {
    let n = x0.len();
    if bounds.len() != n {
        return Err(SlsqpError::BoundsLength {
            bounds: bounds.len(),
            n,
        });
    }
    if meq > m {
        return Err(SlsqpError::ConstraintCount { meq, m });
    }
    let n1 = n + 1;
    let n2 = n1 * n / 2;
    for v in [&mut ws.xl, &mut ws.xu, &mut ws.u, &mut ws.v, &mut ws.s] {
        resize(v, n1);
    }
    for v in [&mut ws.lb, &mut ws.ub, &mut ws.g, &mut ws.x0, &mut ws.x] {
        resize(v, n);
    }
    resize(&mut ws.c, m * n);
    resize(&mut ws.d, m);
    resize(&mut ws.d_plus, m);
    resize(&mut ws.mu, m);
    resize(&mut ws.bfgs, n2);
    resize(&mut ws.mult, m.max(1) + 2 * n + 2);

    for (i, &(lo, up)) in bounds.iter().enumerate() {
        if lo > up {
            return Err(SlsqpError::LbGtUb(i));
        }
        ws.lb[i] = if lo.is_nan() { f64::NEG_INFINITY } else { lo };
        ws.ub[i] = if up.is_nan() { f64::INFINITY } else { up };
        ws.xl[i] = if lo.is_finite() { lo } else { f64::NAN };
        ws.xu[i] = if up.is_finite() { up } else { f64::NAN };
        ws.x[i] = np_clip(x0[i], ws.lb[i], ws.ub[i]);
    }

    let mut funx = p.objective(&ws.x);
    if m > 0 {
        p.constraints(&ws.x, &mut ws.d);
    }
    let mut outcome = Outcome {
        fun: funx,
        status: 0,
        nit: 0,
        nfev: 1,
        njev: 0,
        augmented: 0,
    };
    differentiate(
        p,
        &ws.x,
        funx,
        &ws.d,
        &ws.lb,
        &ws.ub,
        opts.eps,
        &mut ws.g,
        &mut ws.c,
        &mut ws.d_plus,
        &mut ws.trial,
    );
    outcome.nfev += n;
    outcome.njev += 1;

    let acc = opts.ftol.abs();
    let tol = 10.0 * acc;
    let mut f0 = 0.0;
    let mut reset = 0;
    let mut iter = 0usize;
    let mut mode: i64;
    let mut badlin = false;
    const ALFMIN: f64 = 0.1;

    'reset: loop {
        reset += 1;
        if reset > 5 {
            let h3 = violation(&ws.d, meq);
            let small_step = (funx - f0).abs() < tol || nrm2(&ws.s[..n]) < tol;
            mode = if small_step && h3 < tol && !badlin && !funx.is_nan() {
                0
            } else {
                8
            };
            break 'reset;
        }
        ws.bfgs.fill(0.0);
        let mut j = 0;
        for i in 0..n {
            ws.bfgs[j] = 1.0;
            j += n - i;
        }

        loop {
            mode = 9;
            if iter >= opts.maxiter {
                break 'reset;
            }
            iter += 1;

            for i in 0..n {
                ws.u[i] = -ws.x[i] + ws.xl[i];
                ws.v[i] = -ws.x[i] + ws.xu[i];
            }

            let mut h4 = 1.0;
            let mut input = LsqInput {
                m,
                meq,
                n,
                augment: None,
                lf: &ws.bfgs,
                gradx: &ws.g,
                c: &ws.c,
                d: &ws.d,
            };
            mode = lsq(
                &input,
                &mut ws.u,
                &mut ws.v,
                &mut ws.s,
                &mut ws.mult,
                &mut ws.lsq,
            );

            badlin = false;
            if mode == 6 && n == meq {
                mode = 4;
            }
            if mode == 4 {
                outcome.augmented += 1;
                badlin = true;
                ws.s[..n].fill(0.0);
                let mut rho = 100.0;
                let mut inconsistent = 0;
                loop {
                    input.augment = Some(rho);
                    mode = lsq(
                        &input,
                        &mut ws.u,
                        &mut ws.v,
                        &mut ws.s,
                        &mut ws.mult,
                        &mut ws.lsq,
                    );
                    h4 = 1.0 - ws.s[n];
                    if mode == 4 {
                        rho *= 10.0;
                        inconsistent += 1;
                        if inconsistent > 5 {
                            break 'reset;
                        }
                        continue;
                    } else if mode != 1 {
                        break 'reset;
                    }
                    break;
                }
            } else if mode != 1 {
                break 'reset;
            }

            // Multipliers for the L1 test.
            lagrangian_grad(&ws.g, &ws.c, &ws.mult, m, &mut ws.v);
            f0 = funx;
            ws.x0.copy_from_slice(&ws.x);
            let gs = dot(&ws.g, &ws.s[..n]);
            let mut h1 = gs.abs();
            let mut h2 = 0.0;
            for j in 0..m {
                let h = if j < meq { ws.d[j] } else { 0.0 };
                h2 += c_fmax(-ws.d[j], h);
                let am = ws.mult[j].abs();
                ws.mu[j] = c_fmax(am, (ws.mu[j] + am) / 2.0);
                h1 += am * ws.d[j].abs();
            }

            if h1 < acc && h2 < acc && !badlin && !funx.is_nan() {
                mode = 0;
                break 'reset;
            }
            h1 = 0.0;
            for j in 0..m {
                let h = if j < meq { ws.d[j] } else { 0.0 };
                h1 += ws.mu[j] * c_fmax(-ws.d[j], h);
            }
            let t0 = funx + h1;
            let mut h3 = gs - h1 * h4;
            if h3 >= 0.0 {
                continue 'reset;
            }

            // Inexact line search with an L1 merit function.
            let mut line = 0;
            let mut alpha = 1.0;
            loop {
                line += 1;
                h3 *= alpha;
                for v in &mut ws.s[..n] {
                    *v *= alpha;
                }
                for i in 0..n {
                    ws.x[i] = ws.x0[i] + ws.s[i];
                    // `_slsqpmodule.c` clamps after every return to Python, since the step can
                    // pass a bound by a few ULPs.
                    if !ws.xl[i].is_nan() && ws.x[i] < ws.xl[i] {
                        ws.x[i] = ws.xl[i];
                    } else if !ws.xu[i].is_nan() && ws.x[i] > ws.xu[i] {
                        ws.x[i] = ws.xu[i];
                    }
                }

                funx = p.objective(&ws.x);
                outcome.nfev += 1;
                if m > 0 {
                    p.constraints(&ws.x, &mut ws.d);
                }

                let mut t = funx;
                for j in 0..m {
                    let h = if j < meq { ws.d[j] } else { 0.0 };
                    t += ws.mu[j] * c_fmax(-ws.d[j], h);
                }
                let h1 = t - t0;
                if h1 <= h3 / 10.0 || line > 10 {
                    break;
                }
                alpha = c_fmax(h3 / (2.0 * (h3 - h1)), ALFMIN);
            }

            // scipy's `badlin` is a local of the C function, and the function returned to Python
            // for each line-search evaluation, so it reads as false from here on. Keeping that:
            // an inconsistent linearization can still terminate as converged at this check.
            badlin = false;

            let h3 = violation(&ws.d, meq);
            if ((funx - f0).abs() < acc || nrm2(&ws.s[..n]) < acc)
                && h3 < acc
                && !badlin
                && !funx.is_nan()
            {
                mode = 0;
                break 'reset;
            }

            // Gradient at the new point.
            differentiate(
                p,
                &ws.x,
                funx,
                &ws.d,
                &ws.lb,
                &ws.ub,
                opts.eps,
                &mut ws.g,
                &mut ws.c,
                &mut ws.d_plus,
                &mut ws.trial,
            );
            outcome.nfev += n;
            outcome.njev += 1;

            // BFGS update of the LDL' factors.
            lagrangian_grad(&ws.g, &ws.c, &ws.mult, m, &mut ws.u);
            for i in 0..n {
                ws.u[i] -= ws.v[i];
            }
            ws.v[..n].copy_from_slice(&ws.s[..n]);
            tpmv_lt(n, &ws.bfgs, &mut ws.v);
            let mut j = 0;
            for i in 0..n {
                ws.v[i] *= ws.bfgs[j];
                j += n - i;
            }
            tpmv_ln(n, &ws.bfgs, &mut ws.v);

            let mut h1 = dot(&ws.s[..n], &ws.u[..n]);
            let h2 = dot(&ws.s[..n], &ws.v[..n]);
            let h3 = 0.2 * h2;
            if h1 < h3 {
                let h4 = (h2 - h3) / (h2 - h1);
                h1 = h3;
                let rest = 1.0 - h4;
                for i in 0..n {
                    ws.u[i] = ws.u[i] * h4 + rest * ws.v[i];
                }
            }
            if h1 == 0.0 || h2 == 0.0 {
                continue 'reset;
            }
            ldl_update(n, &mut ws.bfgs, &mut ws.u, 1.0 / h1, &mut ws.v);
            ldl_update(n, &mut ws.bfgs, &mut ws.v, -1.0 / h2, &mut ws.u);
        }
    }

    outcome.fun = funx;
    outcome.status = mode;
    outcome.nit = iter;
    Ok(outcome)
}

/// `dtpmv("L", "T", "U")`.
fn tpmv_lt(n: usize, ap: &[f64], v: &mut [f64]) {
    let mut kk = 0;
    for j in 0..n {
        let mut t = v[j];
        for i in j + 1..n {
            t += ap[kk + i - j] * v[i];
        }
        v[j] = t;
        kk += n - j;
    }
}

/// `dtpmv("L", "N", "U")`.
fn tpmv_ln(n: usize, ap: &[f64], v: &mut [f64]) {
    let mut kk = n * (n + 1) / 2;
    for j in (0..n).rev() {
        kk -= n - j;
        let t = v[j];
        for i in j + 1..n {
            v[i] += t * ap[kk + i - j];
        }
    }
}
