//! Not-a-knot cubic spline, equivalent to `scipy.interpolate.CubicSpline` with its
//! default boundary condition and extrapolation.

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum SplineError {
    #[error("x and y must have the same length (got {0} and {1})")]
    LengthMismatch(usize, usize),
    #[error("a spline needs at least 2 points (got {0})")]
    TooFewPoints(usize),
    #[error("x must be strictly increasing and finite (violated at index {0})")]
    NotIncreasing(usize),
}

#[derive(Debug, Clone)]
pub struct CubicSpline {
    x: Vec<f64>,
    /// Per-interval coefficients, highest power first, in `(t - x[i])`.
    c: Vec<[f64; 4]>,
}

impl CubicSpline {
    pub fn new(x: &[f64], y: &[f64]) -> Result<Self, SplineError> {
        if x.len() != y.len() {
            return Err(SplineError::LengthMismatch(x.len(), y.len()));
        }
        let n = x.len();
        if n < 2 {
            return Err(SplineError::TooFewPoints(n));
        }
        for i in 1..n {
            if !(x[i] > x[i - 1]) || !x[i].is_finite() {
                return Err(SplineError::NotIncreasing(i));
            }
        }
        let dx: Vec<f64> = x.windows(2).map(|w| w[1] - w[0]).collect();
        let slope: Vec<f64> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / dx[i]).collect();
        let s = solve_slopes(x, &dx, &slope);

        let c = (0..n - 1)
            .map(|i| {
                let t = (s[i] + s[i + 1] - 2.0 * slope[i]) / dx[i];
                [t / dx[i], (slope[i] - s[i]) / dx[i] - t, s[i], y[i]]
            })
            .collect();
        Ok(Self { x: x.to_vec(), c })
    }

    #[inline]
    fn interval(&self, t: f64) -> usize {
        // Values outside the range extrapolate from the end intervals.
        self.x
            .partition_point(|&v| v <= t)
            .saturating_sub(1)
            .min(self.c.len() - 1)
    }

    pub fn eval(&self, t: f64) -> f64 {
        let i = self.interval(t);
        let h = t - self.x[i];
        let c = &self.c[i];
        ((c[0] * h + c[1]) * h + c[2]) * h + c[3]
    }

    /// First derivative.
    pub fn deriv(&self, t: f64) -> f64 {
        let i = self.interval(t);
        let h = t - self.x[i];
        let c = &self.c[i];
        (3.0 * c[0] * h + 2.0 * c[1]) * h + c[2]
    }

    /// Second derivative.
    pub fn deriv2(&self, t: f64) -> f64 {
        let i = self.interval(t);
        let h = t - self.x[i];
        let c = &self.c[i];
        6.0 * c[0] * h + 2.0 * c[1]
    }

    pub fn knots(&self) -> &[f64] {
        &self.x
    }
}

fn solve_slopes(x: &[f64], dx: &[f64], slope: &[f64]) -> Vec<f64> {
    let n = x.len();
    if n == 2 {
        return vec![slope[0], slope[0]];
    }
    if n == 3 {
        // Both not-a-knot conditions reduce to a single parabola.
        let m = [
            [1.0, 1.0, 0.0],
            [dx[1], 2.0 * (dx[0] + dx[1]), dx[0]],
            [0.0, 1.0, 1.0],
        ];
        let b = [
            2.0 * slope[0],
            3.0 * (dx[0] * slope[1] + dx[1] * slope[0]),
            2.0 * slope[1],
        ];
        return solve3(m, b).to_vec();
    }

    let mut lower = vec![0.0; n - 1];
    let mut diag = vec![0.0; n];
    let mut upper = vec![0.0; n - 1];
    let mut b = vec![0.0; n];

    for i in 1..n - 1 {
        lower[i - 1] = dx[i];
        diag[i] = 2.0 * (dx[i - 1] + dx[i]);
        upper[i] = dx[i - 1];
        b[i] = 3.0 * (dx[i] * slope[i - 1] + dx[i - 1] * slope[i]);
    }
    let d0 = x[2] - x[0];
    diag[0] = dx[1];
    upper[0] = d0;
    b[0] = ((dx[0] + 2.0 * d0) * dx[1] * slope[0] + dx[0] * dx[0] * slope[1]) / d0;

    let d1 = x[n - 1] - x[n - 3];
    diag[n - 1] = dx[n - 3];
    lower[n - 2] = d1;
    b[n - 1] = (dx[n - 2] * dx[n - 2] * slope[n - 3]
        + (2.0 * d1 + dx[n - 2]) * dx[n - 3] * slope[n - 2])
        / d1;

    solve_tridiagonal(lower, diag, upper, b)
}

/// Gaussian elimination with partial pivoting; the not-a-knot rows are not
/// diagonally dominant, so plain Thomas elimination would lose accuracy.
fn solve_tridiagonal(
    mut dl: Vec<f64>,
    mut d: Vec<f64>,
    mut du: Vec<f64>,
    mut b: Vec<f64>,
) -> Vec<f64> {
    let n = d.len();
    let mut du2 = vec![0.0; n.saturating_sub(2)];
    for i in 0..n - 1 {
        if dl[i].abs() > d[i].abs() {
            // Swap rows i and i + 1.
            std::mem::swap(&mut d[i], &mut dl[i]);
            let old_d_next = d[i + 1];
            d[i + 1] = du[i];
            du[i] = old_d_next;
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

fn solve3(mut m: [[f64; 3]; 3], mut b: [f64; 3]) -> [f64; 3] {
    for col in 0..3 {
        let pivot = (col..3)
            .max_by(|&a, &c| m[a][col].abs().total_cmp(&m[c][col].abs()))
            .expect("non-empty range");
        m.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..3 {
            let f = m[row][col] / m[col][col];
            for k in col..3 {
                m[row][k] -= f * m[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    for row in (0..3).rev() {
        for k in row + 1..3 {
            b[row] -= m[row][k] * b[k];
        }
        b[row] /= m[row][row];
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reproduces_a_cubic_exactly() {
        // A not-a-knot spline through samples of a cubic is that cubic.
        let f = |t: f64| 2.0 * t * t * t - t * t + 3.0 * t - 1.0;
        let x = [0.0, 0.7, 1.1, 2.0, 2.3, 3.5, 4.0];
        let y: Vec<f64> = x.iter().map(|&t| f(t)).collect();
        let s = CubicSpline::new(&x, &y).unwrap();
        for k in -5..50 {
            let t = k as f64 * 0.1;
            assert!((s.eval(t) - f(t)).abs() < 1e-9, "t={t}");
            assert!((s.deriv(t) - (6.0 * t * t - 2.0 * t + 3.0)).abs() < 1e-9);
            assert!((s.deriv2(t) - (12.0 * t - 2.0)).abs() < 1e-8);
        }
    }

    #[test]
    fn small_inputs() {
        let line = CubicSpline::new(&[0.0, 2.0], &[1.0, 5.0]).unwrap();
        assert!((line.eval(1.0) - 3.0).abs() < 1e-12);
        let par = CubicSpline::new(&[0.0, 1.0, 3.0], &[0.0, 1.0, 9.0]).unwrap();
        assert!((par.eval(2.0) - 4.0).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_input() {
        assert_eq!(
            CubicSpline::new(&[0.0], &[0.0]).unwrap_err(),
            SplineError::TooFewPoints(1)
        );
        assert_eq!(
            CubicSpline::new(&[0.0, 0.0], &[0.0, 1.0]).unwrap_err(),
            SplineError::NotIncreasing(1)
        );
        assert_eq!(
            CubicSpline::new(&[0.0, 1.0], &[0.0]).unwrap_err(),
            SplineError::LengthMismatch(2, 1)
        );
    }
}
