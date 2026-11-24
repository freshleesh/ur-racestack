//! The SciPy interpolators the planners use that `unicorn_core::CubicSpline` does not cover.
//!
//! - `BPolyCubic`: `BPoly.from_derivatives` with value and first derivative at each knot.
//! - `InterpolatedUnivariateSpline`: `k=3, ext=0`. FITPACK's interpolating knot choice with
//!   `k=3` drops `x[1]` and `x[-2]`, which is the not-a-knot spline, so this wraps
//!   `unicorn_core::CubicSpline` and adds the original's argument checks.
//! - `PiecewiseCubic`: `CubicSpline(bc_type='natural' | 'periodic')` and `PchipInterpolator`.

use crate::error::PlannerError;
use crate::np::np_sign;
use unicorn_core::spline::{CubicSpline, SplineError};

/// `BPoly.from_derivatives(xi, [[y, dy], ...])` evaluated with `extrapolate=True`.
#[derive(Debug, Clone)]
pub struct BPolyCubic {
    x: Vec<f64>,
    c: Vec<[f64; 4]>,
}

impl BPolyCubic {
    /// Applies SciPy's check literally: `np.any(xi[1:] - xi[:1] <= 0)`. It compares every knot
    /// with the FIRST one, so repeated later knots are accepted and form zero-width intervals.
    pub fn from_derivatives(xi: &[f64], yi: &[[f64; 2]]) -> Result<Self, PlannerError> {
        if xi.len() != yi.len() {
            return Err(PlannerError::Spline(SplineError::LengthMismatch(
                xi.len(),
                yi.len(),
            )));
        }
        if xi.len() < 2 {
            return Err(PlannerError::TooFewPoints {
                what: "BPoly",
                need: 2,
                got: xi.len(),
            });
        }
        if xi.iter().any(|v| v.is_nan()) {
            return Err(PlannerError::NonFinite("BPoly knots"));
        }
        if xi[1..].iter().any(|&v| v - xi[0] <= 0.0) {
            return Err(PlannerError::BPolyNotIncreasing);
        }
        if xi.windows(2).any(|w| w[1] < w[0]) {
            return Err(PlannerError::BPolyNotIncreasing);
        }
        let c = xi
            .windows(2)
            .zip(yi.windows(2))
            .map(|(x, y)| {
                let h = x[1] - x[0];
                [
                    y[0][0],
                    y[0][0] + y[0][1] * h / 3.0,
                    y[1][0] - y[1][1] * h / 3.0,
                    y[1][0],
                ]
            })
            .collect();
        Ok(Self { x: xi.to_vec(), c })
    }

    pub fn eval(&self, t: f64) -> f64 {
        let i = find_interval(&self.x, t);
        let s = (t - self.x[i]) / (self.x[i + 1] - self.x[i]);
        let s1 = 1.0 - s;
        let c = &self.c[i];
        s1 * s1 * s1 * c[0] + 3.0 * s1 * s1 * s * c[1] + 3.0 * s1 * s * s * c[2] + s * s * s * c[3]
    }
}

/// Interval for `t`, extrapolating from the end intervals. A `t` equal to the last knot uses the
/// last interval even if it has zero width, as `find_interval_ascending` does.
#[inline]
fn find_interval(x: &[f64], t: f64) -> usize {
    x.partition_point(|&v| v <= t)
        .saturating_sub(1)
        .min(x.len() - 2)
}

/// `scipy.interpolate.InterpolatedUnivariateSpline(x, y)` (`k=3`, `ext=0`).
#[derive(Debug, Clone)]
pub struct InterpolatedUnivariateSpline {
    inner: CubicSpline,
}

impl InterpolatedUnivariateSpline {
    pub fn new(x: &[f64], y: &[f64]) -> Result<Self, PlannerError> {
        if x.len() != y.len() {
            return Err(SplineError::LengthMismatch(x.len(), y.len()).into());
        }
        // FITPACK needs m > k.
        if x.len() <= 3 {
            return Err(PlannerError::TooFewPoints {
                what: "InterpolatedUnivariateSpline",
                need: 4,
                got: x.len(),
            });
        }
        Ok(Self {
            inner: CubicSpline::new(x, y)?,
        })
    }

    #[inline]
    pub fn eval(&self, t: f64) -> f64 {
        self.inner.eval(t)
    }
}

/// What a `PPoly` does outside its breakpoints.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Extrapolate {
    Yes,
    /// `extrapolate=False`: NaN outside the range.
    No,
    Periodic,
}

/// Piecewise cubic in the local power basis, like `CubicHermiteSpline`.
#[derive(Debug, Clone)]
pub struct PiecewiseCubic {
    x: Vec<f64>,
    c: Vec<[f64; 4]>,
    extrapolate: Extrapolate,
}

fn check_knots(x: &[f64], y: &[f64]) -> Result<(), PlannerError> {
    if x.len() != y.len() {
        return Err(SplineError::LengthMismatch(x.len(), y.len()).into());
    }
    if x.len() < 2 {
        return Err(SplineError::TooFewPoints(x.len()).into());
    }
    for i in 1..x.len() {
        // Written so that NaN fails too.
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(x[i] > x[i - 1]) || !x[i].is_finite() {
            return Err(SplineError::NotIncreasing(i).into());
        }
    }
    Ok(())
}

impl PiecewiseCubic {
    fn from_slopes(x: &[f64], y: &[f64], s: &[f64], extrapolate: Extrapolate) -> Self {
        let c = (0..x.len() - 1)
            .map(|i| {
                let h = x[i + 1] - x[i];
                let m = (y[i + 1] - y[i]) / h;
                let t = (s[i] + s[i + 1] - 2.0 * m) / h;
                [t / h, (m - s[i]) / h - t, s[i], y[i]]
            })
            .collect();
        Self {
            x: x.to_vec(),
            c,
            extrapolate,
        }
    }

    /// `CubicSpline(x, y, bc_type='natural')`.
    pub fn natural(x: &[f64], y: &[f64]) -> Result<Self, PlannerError> {
        check_knots(x, y)?;
        let n = x.len();
        let dx: Vec<f64> = x.windows(2).map(|w| w[1] - w[0]).collect();
        let slope: Vec<f64> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / dx[i]).collect();
        let mut lower = vec![0.0; n - 1];
        let mut diag = vec![0.0; n];
        let mut upper = vec![0.0; n - 1];
        let mut b = vec![0.0; n];
        for i in 1..n - 1 {
            diag[i] = 2.0 * (dx[i - 1] + dx[i]);
            upper[i] = dx[i - 1];
            lower[i - 1] = dx[i];
            b[i] = 3.0 * (dx[i] * slope[i - 1] + dx[i - 1] * slope[i]);
        }
        diag[0] = 2.0 * dx[0];
        upper[0] = dx[0];
        b[0] = 3.0 * (y[1] - y[0]);
        diag[n - 1] = 2.0 * dx[n - 2];
        lower[n - 2] = dx[n - 2];
        b[n - 1] = 3.0 * (y[n - 1] - y[n - 2]);
        let s = solve_tridiagonal(lower, diag, upper, b);
        Ok(Self::from_slopes(x, y, &s, Extrapolate::Yes))
    }

    /// `CubicSpline(x, y, bc_type='periodic')`, including its `y[0] == y[-1]` check.
    pub fn periodic(x: &[f64], y: &[f64]) -> Result<Self, PlannerError> {
        check_knots(x, y)?;
        let n = x.len();
        if !allclose_periodic(y[0], y[n - 1]) {
            return Err(PlannerError::BadWaypoints(
                "periodic spline needs y[0] == y[-1]",
            ));
        }
        let dx: Vec<f64> = x.windows(2).map(|w| w[1] - w[0]).collect();
        let slope: Vec<f64> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / dx[i]).collect();

        let s: Vec<f64> = if n == 2 {
            vec![slope[0], slope[0]]
        } else if n == 3 {
            let t = (slope[0] / dx[0] + slope[1] / dx[1]) / (1.0 / dx[0] + 1.0 / dx[1]);
            vec![t; 3]
        } else {
            // Condensed (n-2) system, as in SciPy.
            let m = n - 2;
            let mut diag = vec![0.0; m];
            let mut upper = vec![0.0; m - 1];
            let mut lower = vec![0.0; m - 1];
            let mut b1 = vec![0.0; m];
            diag[0] = 2.0 * (dx[n - 2] + dx[0]);
            for i in 1..m {
                diag[i] = 2.0 * (dx[i - 1] + dx[i]);
                b1[i] = 3.0 * (dx[i] * slope[i - 1] + dx[i - 1] * slope[i]);
            }
            if m > 1 {
                upper[0] = dx[n - 2];
                upper[1..m - 1].copy_from_slice(&dx[..m - 2]);
                lower[..m - 1].copy_from_slice(&dx[1..m]);
            }
            b1[0] = 3.0 * (dx[0] * slope[n - 2] + dx[n - 2] * slope[0]);
            let mut b2 = vec![0.0; m];
            b2[0] = -dx[0];
            b2[m - 1] += -dx[n - 4];
            let s1 = solve_tridiagonal(lower.clone(), diag.clone(), upper.clone(), b1);
            let s2 = solve_tridiagonal(lower, diag, upper, b2);
            let (a_m1_0, a_m1_m2, a_m1_m1) = (dx[n - 3], dx[n - 2], 2.0 * (dx[n - 2] + dx[n - 3]));
            let b_last = 3.0 * (dx[n - 2] * slope[n - 3] + dx[n - 3] * slope[n - 2]);
            let s_m1 = (b_last - a_m1_0 * s1[0] - a_m1_m2 * s1[m - 1])
                / (a_m1_m1 + a_m1_0 * s2[0] + a_m1_m2 * s2[m - 1]);
            let mut s = vec![0.0; n];
            for i in 0..m {
                s[i] = s1[i] + s_m1 * s2[i];
            }
            s[n - 2] = s_m1;
            s[n - 1] = s[0];
            s
        };
        Ok(Self::from_slopes(x, y, &s, Extrapolate::Periodic))
    }

    /// `PchipInterpolator(x, y, extrapolate=...)`.
    pub fn pchip(x: &[f64], y: &[f64], extrapolate: bool) -> Result<Self, PlannerError> {
        check_knots(x, y)?;
        let n = x.len();
        let h: Vec<f64> = x.windows(2).map(|w| w[1] - w[0]).collect();
        let m: Vec<f64> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / h[i]).collect();
        let mut d = vec![0.0; n];
        if n == 2 {
            d[0] = m[0];
            d[1] = m[0];
        } else {
            for i in 1..n - 1 {
                let (m0, m1) = (m[i - 1], m[i]);
                let same_sign = np_sign(m1) == np_sign(m0);
                if !same_sign || m1 == 0.0 || m0 == 0.0 {
                    d[i] = 0.0;
                } else {
                    let w1 = 2.0 * h[i] + h[i - 1];
                    let w2 = h[i] + 2.0 * h[i - 1];
                    d[i] = 1.0 / ((w1 / m0 + w2 / m1) / (w1 + w2));
                }
            }
            d[0] = pchip_edge(h[0], h[1], m[0], m[1]);
            d[n - 1] = pchip_edge(h[n - 2], h[n - 3], m[n - 2], m[n - 3]);
        }
        let mode = if extrapolate {
            Extrapolate::Yes
        } else {
            Extrapolate::No
        };
        Ok(Self::from_slopes(x, y, &d, mode))
    }

    /// `self(t, nu)` for `nu` in `0..=2`.
    pub fn eval_nu(&self, t: f64, nu: u8) -> f64 {
        let n = self.x.len();
        let (a, b) = (self.x[0], self.x[n - 1]);
        let t = match self.extrapolate {
            Extrapolate::Yes => t,
            Extrapolate::No => {
                if !(t >= a && t <= b) {
                    return f64::NAN;
                }
                t
            }
            Extrapolate::Periodic => {
                let r = (t - a) % (b - a);
                let w = a + r;
                if w < a {
                    w + (b - a)
                } else {
                    w
                }
            }
        };
        let i = find_interval(&self.x, t);
        let h = t - self.x[i];
        let c = &self.c[i];
        match nu {
            0 => ((c[0] * h + c[1]) * h + c[2]) * h + c[3],
            1 => (3.0 * c[0] * h + 2.0 * c[1]) * h + c[2],
            _ => 6.0 * c[0] * h + 2.0 * c[1],
        }
    }

    #[inline]
    pub fn eval(&self, t: f64) -> f64 {
        self.eval_nu(t, 0)
    }
}

/// `np.allclose(y[0], y[-1], rtol=1e-15, atol=1e-15)`, the check in `_validate_bc`.
fn allclose_periodic(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-15 + 1e-15 * b.abs()
}

fn pchip_edge(h0: f64, h1: f64, m0: f64, m1: f64) -> f64 {
    let d = ((2.0 * h0 + h1) * m0 - h0 * m1) / (h0 + h1);
    if np_sign(d) != np_sign(m0) {
        0.0
    } else if np_sign(m0) != np_sign(m1) && d.abs() > 3.0 * m0.abs() {
        3.0 * m0
    } else {
        d
    }
}

/// Gaussian elimination with partial pivoting, as `solve_banded((1, 1), ...)`.
fn solve_tridiagonal(
    mut dl: Vec<f64>,
    mut d: Vec<f64>,
    mut du: Vec<f64>,
    mut b: Vec<f64>,
) -> Vec<f64> {
    let n = d.len();
    if n == 1 {
        b[0] /= d[0];
        return b;
    }
    let mut du2 = vec![0.0; n.saturating_sub(2)];
    for i in 0..n - 1 {
        if dl[i].abs() > d[i].abs() {
            std::mem::swap(&mut d[i], &mut dl[i]);
            std::mem::swap(&mut d[i + 1], &mut du[i]);
            if i + 2 < n {
                du2[i] = du[i + 1];
                du[i + 1] = 0.0;
            }
            b.swap(i, i + 1);
        }
        let m = dl[i] / d[i];
        d[i + 1] -= m * du[i];
        if i + 2 < n {
            du[i + 1] -= m * du2[i];
        }
        b[i + 1] -= m * b[i];
    }
    b[n - 1] /= d[n - 1];
    b[n - 2] = (b[n - 2] - du[n - 2] * b[n - 1]) / d[n - 2];
    for i in (0..n.saturating_sub(2)).rev() {
        b[i] = (b[i] - du[i] * b[i + 1] - du2[i] * b[i + 2]) / d[i];
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hermite_hits_values_and_slopes() {
        let p = BPolyCubic::from_derivatives(&[0.0, 2.0], &[[1.0, 0.5], [3.0, -1.0]]).unwrap();
        assert!((p.eval(0.0) - 1.0).abs() < 1e-12);
        assert!((p.eval(2.0) - 3.0).abs() < 1e-12);
        let e = 1e-6;
        assert!(((p.eval(e) - p.eval(0.0)) / e - 0.5).abs() < 1e-4);
    }

    #[test]
    fn bpoly_rejects_coincident_first_knots_only() {
        let y = [[0.0, 0.0]; 3];
        assert_eq!(
            BPolyCubic::from_derivatives(&[0.0, 0.0, 1.0], &y).unwrap_err(),
            PlannerError::BPolyNotIncreasing
        );
        // SciPy compares with xi[0] only, so a later repeat is accepted.
        assert!(BPolyCubic::from_derivatives(&[0.0, 1.0, 1.0], &y).is_ok());
    }

    #[test]
    fn ius_needs_four_points() {
        assert!(InterpolatedUnivariateSpline::new(&[0.0, 1.0, 2.0], &[0.0, 1.0, 2.0]).is_err());
        assert!(InterpolatedUnivariateSpline::new(&[0.0, 1.0, 2.0, 2.0], &[0.0; 4]).is_err());
    }

    #[test]
    fn periodic_rejects_open_data() {
        assert!(PiecewiseCubic::periodic(&[0.0, 1.0, 2.0, 3.0], &[0.0, 1.0, 0.0, 1.0]).is_err());
    }

    #[test]
    fn pchip_nan_outside_when_not_extrapolating() {
        let p = PiecewiseCubic::pchip(&[0.0, 1.0, 2.0], &[0.0, 1.0, 4.0], false).unwrap();
        assert!(p.eval(-0.1).is_nan());
        assert!(p.eval(2.1).is_nan());
        assert!((p.eval(2.0) - 4.0).abs() < 1e-12);
    }
}
