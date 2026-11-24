//! Gaussian-process regression, equal to the way `gaussian_process_opp_traj.py` uses sklearn:
//! `GaussianProcessRegressor(kernel, optimizer=fmin_l_bfgs_b wrapper)` with the default
//! `alpha=1e-10`, `normalize_y=False`, `n_restarts_optimizer=0`. Each fit restarts from the
//! kernel's initial hyperparameters because sklearn clones the kernel, so a fit is deterministic.
//!
//! Kernel: `C1 * k(s, s'; l) + C2 * White(n)`, with `k` either RBF or Matern(nu=3/2).
//! `theta = [ln C1, ln l, ln C2, ln n]`, in sklearn's order.
//!
//! Inputs are one-dimensional, so kernels are computed from `|x_i - x_j|`. Only the lower
//! triangles are stored. `dK/dln C2` and `dK/dln n` are both `C2*n*I`, so their gradient terms
//! need only the diagonal of `K^-1`.

use crate::lbfgsb::{minimize, Options, Solution, Status};

/// sklearn's `GaussianProcessRegressor.alpha` default.
pub const ALPHA: f64 = 1e-10;
pub const N_THETA: usize = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kernel {
    /// `ConstantKernel(0.5, (1e-6, 1e3)) * RBF(1.0) + ConstantKernel(0.2, (1e-6, 1e3)) * WhiteKernel(1)`, used for `vs`.
    Rbf,
    /// The same with `Matern(1.0, nu=3/2)`, used for `d`.
    Matern32,
}

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum GpError {
    #[error("GP input is empty")]
    Empty,
    #[error("GP x and y lengths differ: {0} and {1}")]
    LengthMismatch(usize, usize),
    #[error("GP input contains NaN or infinity")]
    NonFinite,
    #[error("kernel matrix is not positive definite at the fitted hyperparameters")]
    NotPositiveDefinite,
    #[error("predict called before a successful fit")]
    NotFitted,
}

/// Initial hyperparameters of both kernels.
pub fn initial_theta() -> [f64; N_THETA] {
    [0.5f64.ln(), 1.0f64.ln(), 0.2f64.ln(), 1.0f64.ln()]
}

/// Start values scaled to the data, for `fix_gp_sanity`. The original starts at `C1 = 0.5` whatever
/// `y` is. The GP has zero mean, so with `y` near 8 m/s the first gradient is large, and the first
/// L-BFGS step (unscaled, because every variable is boxed) lands on a bound.
pub fn scaled_start(x: &[f64], y: &[f64]) -> [f64; N_THETA] {
    let (lo, hi) = theta_bounds();
    let n = y.len().max(1) as f64;
    let mean = y.iter().sum::<f64>() / n;
    let second_moment = y.iter().map(|v| v * v).sum::<f64>() / n;
    let variance = y.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / n;
    let (xmin, xmax) = x
        .iter()
        .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
    let clamp = |v: f64, i: usize| v.max(1e-300).ln().max(lo[i]).min(hi[i]);
    [
        clamp(second_moment, 0),
        clamp((xmax - xmin) / 20.0, 1),
        clamp(0.1 * variance, 2),
        0.0,
    ]
}

/// Whether a prediction stays within the observed range of `y`, widened by a quarter of that range on
/// each side (at least 1e-3). Only points of `grid` inside the data's span count: past the data, the
/// zero-mean GP falls towards 0 whatever the quality of the fit. `fix_gp_sanity` rejects a fit that fails.
pub fn prediction_in_range(prediction: &[f64], grid: &[f64], x: &[f64], y: &[f64]) -> bool {
    let (ymin, ymax) = y
        .iter()
        .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
    let (xmin, xmax) = x
        .iter()
        .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
    let margin = (0.25 * (ymax - ymin)).max(1e-3);
    prediction
        .iter()
        .zip(grid)
        .filter(|(_, &g)| g >= xmin && g <= xmax)
        .all(|(&p, _)| p >= ymin - margin && p <= ymax + margin)
}

/// `(lower, upper)`, as sklearn's `kernel.bounds`.
pub fn theta_bounds() -> ([f64; N_THETA], [f64; N_THETA]) {
    (
        [1e-6f64.ln(), 1e-5f64.ln(), 1e-6f64.ln(), 1e-5f64.ln()],
        [1e3f64.ln(), 1e5f64.ln(), 1e3f64.ln(), 1e5f64.ln()],
    )
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FitReport {
    pub theta: [f64; N_THETA],
    /// Log marginal likelihood at `theta`, as returned by the optimizer.
    pub lml: f64,
    pub nit: usize,
    pub nfev: usize,
    pub status: Status,
}

#[inline]
fn axpy(alpha: f64, x: &[f64], y: &mut [f64]) {
    for (yi, xi) in y.iter_mut().zip(x) {
        *yi += alpha * xi;
    }
}

/// Dot product written so that LLVM can use SIMD, which it may not do for a plain float sum.
#[inline]
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut acc = [0.0f64; 4];
    let (ca, ra) = a.as_chunks::<4>();
    let (cb, rb) = b.as_chunks::<4>();
    for (x, y) in ca.iter().zip(cb) {
        acc[0] += x[0] * y[0];
        acc[1] += x[1] * y[1];
        acc[2] += x[2] * y[2];
        acc[3] += x[3] * y[3];
    }
    let mut s = acc[0] + acc[1] + acc[2] + acc[3];
    for (x, y) in ra.iter().zip(rb) {
        s += x * y;
    }
    s
}

/// In-place lower Cholesky of a column-major `n x n` matrix (only the lower triangle is read).
/// Returns `false` for a non-positive or NaN pivot, as LAPACK's `dpotrf` does.
pub fn cholesky_lower(a: &mut [f64], n: usize) -> bool {
    for j in 0..n {
        let (left, right) = a.split_at_mut(j * n);
        let col_j = &mut right[j..n];
        for k in 0..j {
            let col_k = &left[k * n + j..(k + 1) * n];
            axpy(-col_k[0], col_k, col_j);
        }
        let pivot = col_j[0];
        if pivot.is_nan() || pivot <= 0.0 {
            return false;
        }
        let root = pivot.sqrt();
        col_j[0] = root;
        for v in &mut col_j[1..] {
            *v /= root;
        }
    }
    true
}

/// Solves `L x = b` in place.
#[inline]
fn forward_solve(l: &[f64], n: usize, b: &mut [f64]) {
    for k in 0..n {
        let col = &l[k * n + k..(k + 1) * n];
        b[k] /= col[0];
        let bk = b[k];
        axpy(-bk, &col[1..], &mut b[k + 1..]);
    }
}

/// Solves `L' x = b` in place.
#[inline]
fn backward_solve(l: &[f64], n: usize, b: &mut [f64]) {
    for k in (0..n).rev() {
        let col = &l[k * n + k..(k + 1) * n];
        let s = dot(&col[1..], &b[k + 1..]);
        b[k] = (b[k] - s) / col[0];
    }
}

/// Reusable fit state. All buffers keep their capacity across fits.
#[derive(Debug, Clone)]
pub struct Gp {
    kernel: Kernel,
    n: usize,
    x: Vec<f64>,
    /// `x / length_scale` at the latest evaluation.
    scaled: Vec<f64>,
    y: Vec<f64>,
    theta: [f64; N_THETA],
    fitted: bool,
    /// `C1 * k(x_i, x_j)`, column-major, lower triangle.
    k1: Vec<f64>,
    /// `d(C1 * k)/d ln l`, column-major, lower triangle.
    dk: Vec<f64>,
    /// Cholesky factor of the training covariance.
    l: Vec<f64>,
    /// `L^-1`, then used to build `K^-1`.
    linv: Vec<f64>,
    alpha: Vec<f64>,
    work: Vec<f64>,
}

impl Gp {
    pub fn new(kernel: Kernel) -> Self {
        Self {
            kernel,
            n: 0,
            x: Vec::new(),
            scaled: Vec::new(),
            y: Vec::new(),
            theta: initial_theta(),
            fitted: false,
            k1: Vec::new(),
            dk: Vec::new(),
            l: Vec::new(),
            linv: Vec::new(),
            alpha: Vec::new(),
            work: Vec::new(),
        }
    }

    fn set_data(&mut self, x: &[f64], y: &[f64]) -> Result<(), GpError> {
        self.fitted = false;
        if x.is_empty() {
            return Err(GpError::Empty);
        }
        if x.len() != y.len() {
            return Err(GpError::LengthMismatch(x.len(), y.len()));
        }
        if x.iter().chain(y).any(|v| !v.is_finite()) {
            return Err(GpError::NonFinite);
        }
        let n = x.len();
        self.n = n;
        self.x.clear();
        self.x.extend_from_slice(x);
        self.y.clear();
        self.y.extend_from_slice(y);
        for buf in [&mut self.k1, &mut self.dk, &mut self.l, &mut self.linv] {
            buf.resize(n * n, 0.0);
        }
        self.alpha.resize(n, 0.0);
        self.work.resize(n, 0.0);
        Ok(())
    }

    /// Fills `k1`, `dk` and factors the covariance. `false` if it is not positive definite.
    fn factor(&mut self, theta: &[f64; N_THETA], with_grad: bool) -> bool {
        let n = self.n;
        let (c1, ls, c2, noise) = (
            theta[0].exp(),
            theta[1].exp(),
            theta[2].exp(),
            theta[3].exp(),
        );
        let diag = c1 + c2 * noise + ALPHA;
        // Same order of operations as sklearn's `pdist(X / l)`, to stay close in rounding.
        self.scaled.clear();
        self.scaled.extend(self.x.iter().map(|v| v / ls));
        for j in 0..n {
            let xj = self.scaled[j];
            self.l[j * n + j] = diag;
            self.k1[j * n + j] = c1;
            self.dk[j * n + j] = 0.0;
            for i in j + 1..n {
                let r = self.scaled[i] - xj;
                let d2 = r * r;
                let (k, g) = match self.kernel {
                    Kernel::Rbf => {
                        let k = (-0.5 * d2).exp();
                        (k, k * d2)
                    }
                    Kernel::Matern32 => {
                        let a = d2.sqrt() * 3f64.sqrt();
                        (
                            (1.0 + a) * (-a).exp(),
                            3.0 * d2 * (-(3.0 * d2).sqrt()).exp(),
                        )
                    }
                };
                let k = c1 * k;
                self.k1[j * n + i] = k;
                self.l[j * n + i] = k;
                if with_grad {
                    self.dk[j * n + i] = c1 * g;
                }
            }
        }
        cholesky_lower(&mut self.l, n)
    }

    /// Log marginal likelihood and gradient with respect to `theta`, as
    /// `GaussianProcessRegressor.log_marginal_likelihood(theta, eval_gradient=True)`. A
    /// non-positive-definite covariance gives `(-inf, 0)`, as in sklearn.
    pub fn log_marginal_likelihood(&mut self, theta: &[f64; N_THETA]) -> (f64, [f64; N_THETA]) {
        let n = self.n;
        if !self.factor(theta, true) {
            return (f64::NEG_INFINITY, [0.0; N_THETA]);
        }
        self.alpha.copy_from_slice(&self.y);
        forward_solve(&self.l, n, &mut self.alpha);
        backward_solve(&self.l, n, &mut self.alpha);
        let mut logdet = 0.0;
        for i in 0..n {
            logdet += self.l[i * n + i].ln();
        }
        let lml = -0.5 * dot(&self.y, &self.alpha)
            - logdet
            - n as f64 / 2.0 * (2.0 * std::f64::consts::PI).ln();

        // L^-1 by columns.
        for j in 0..n {
            let col = &mut self.linv[j * n..(j + 1) * n];
            col[..j].fill(0.0);
            col[j] = 1.0;
            col[j + 1..].fill(0.0);
            for k in j..n {
                let lcol = &self.l[k * n + k..(k + 1) * n];
                col[k] /= lcol[0];
                let v = col[k];
                axpy(-v, &lcol[1..], &mut col[k + 1..]);
            }
        }
        // K^-1 = L^-T L^-1. Entry (i, j), i >= j, is the dot of columns i and j from row i down.
        let (mut g_c1, mut g_l, mut trace_inv) = (0.0, 0.0, 0.0);
        let mut alpha_sq = 0.0;
        for j in 0..n {
            let aj = self.alpha[j];
            let col_j = &self.linv[j * n..(j + 1) * n];
            let kii = dot(&col_j[j..], &col_j[j..]);
            trace_inv += kii;
            alpha_sq += aj * aj;
            let inner = aj * aj - kii;
            g_c1 += inner * self.k1[j * n + j];
            for i in j + 1..n {
                let col_i = &self.linv[i * n + i..(i + 1) * n];
                let kij = dot(col_i, &col_j[i..]);
                let inner = self.alpha[i] * aj - kij;
                g_c1 += 2.0 * inner * self.k1[j * n + i];
                g_l += 2.0 * inner * self.dk[j * n + i];
            }
        }
        let white = theta[2].exp() * theta[3].exp();
        let g_white = 0.5 * (alpha_sq - trace_inv) * white;
        (lml, [0.5 * g_c1, 0.5 * g_l, g_white, g_white])
    }

    /// One L-BFGS-B run from `start` within `[lower, upper]`, in `theta` space.
    pub fn fit_from(
        &mut self,
        x: &[f64],
        y: &[f64],
        start: &[f64; N_THETA],
        lower: &[f64; N_THETA],
        upper: &[f64; N_THETA],
    ) -> Result<FitReport, GpError> {
        self.set_data(x, y)?;
        let Solution {
            x: best,
            f,
            nit,
            nfev,
            status,
        } = minimize(
            |t, g| {
                let theta = [t[0], t[1], t[2], t[3]];
                let (lml, grad) = self.log_marginal_likelihood(&theta);
                for (gi, v) in g.iter_mut().zip(grad) {
                    *gi = -v;
                }
                -lml
            },
            start,
            lower,
            upper,
            Options::default(),
        );
        let theta = [best[0], best[1], best[2], best[3]];
        self.finish_fit(&theta)?;
        Ok(FitReport {
            theta,
            lml: -f,
            nit,
            nfev,
            status,
        })
    }

    /// `fit` with the original's optimizer: one L-BFGS-B run from the initial hyperparameters.
    pub fn fit(&mut self, x: &[f64], y: &[f64]) -> Result<FitReport, GpError> {
        self.set_data(x, y)?;
        let (lo, hi) = theta_bounds();
        let Solution {
            x: best,
            f,
            nit,
            nfev,
            status,
        } = minimize(
            |t, g| {
                let theta = [t[0], t[1], t[2], t[3]];
                let (lml, grad) = self.log_marginal_likelihood(&theta);
                for (gi, v) in g.iter_mut().zip(grad) {
                    *gi = -v;
                }
                -lml
            },
            &initial_theta(),
            &lo,
            &hi,
            Options::default(),
        );
        let theta = [best[0], best[1], best[2], best[3]];
        self.finish_fit(&theta)?;
        Ok(FitReport {
            theta,
            lml: -f,
            nit,
            nfev,
            status,
        })
    }

    /// Fit at fixed hyperparameters, as sklearn with `optimizer=None`.
    pub fn fit_fixed(
        &mut self,
        x: &[f64],
        y: &[f64],
        theta: &[f64; N_THETA],
    ) -> Result<(), GpError> {
        self.set_data(x, y)?;
        self.finish_fit(theta)
    }

    fn finish_fit(&mut self, theta: &[f64; N_THETA]) -> Result<(), GpError> {
        if !self.factor(theta, false) {
            return Err(GpError::NotPositiveDefinite);
        }
        self.alpha.copy_from_slice(&self.y);
        forward_solve(&self.l, self.n, &mut self.alpha);
        backward_solve(&self.l, self.n, &mut self.alpha);
        self.theta = *theta;
        self.fitted = true;
        Ok(())
    }

    /// Posterior mean and standard deviation, `predict(X, return_std=True)`. The standard
    /// deviation includes the white-noise term, as sklearn's does. Negative variances are 0.
    pub fn predict(
        &mut self,
        xs: &[f64],
        mean: &mut Vec<f64>,
        std: &mut Vec<f64>,
    ) -> Result<(), GpError> {
        if !self.fitted {
            return Err(GpError::NotFitted);
        }
        if xs.iter().any(|v| !v.is_finite()) {
            return Err(GpError::NonFinite);
        }
        let n = self.n;
        let (c1, ls, c2, noise) = (
            self.theta[0].exp(),
            self.theta[1].exp(),
            self.theta[2].exp(),
            self.theta[3].exp(),
        );
        let prior = c1 + c2 * noise;
        mean.clear();
        std.clear();
        for &xq in xs {
            let xq = xq / ls;
            for (w, &xi) in self.work.iter_mut().zip(&self.x) {
                let r = xq - xi / ls;
                *w = match self.kernel {
                    Kernel::Rbf => c1 * (-0.5 * (r * r)).exp(),
                    Kernel::Matern32 => {
                        let a = r.abs() * 3f64.sqrt();
                        c1 * ((1.0 + a) * (-a).exp())
                    }
                };
            }
            mean.push(dot(&self.work, &self.alpha));
            forward_solve(&self.l, n, &mut self.work);
            let var = prior - dot(&self.work, &self.work);
            std.push(if var < 0.0 { 0.0 } else { var.sqrt() });
        }
        Ok(())
    }

    pub fn theta(&self) -> &[f64; N_THETA] {
        &self.theta
    }
}
