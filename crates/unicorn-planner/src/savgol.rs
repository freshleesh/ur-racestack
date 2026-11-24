//! `scipy.signal.savgol_filter(x, window, 2)` with the default `mode='interp'`.
//!
//! SciPy solves least-squares problems at run time. For polyorder 2 the hat matrix has a
//! closed form in orthogonal polynomials on the centred window, used here for both the interior
//! kernel and the edge fits, so this is a different numerical route to the same values.

use crate::error::PlannerError;

/// Fitted-value weights: `value at u = sum_j w(u, j) * x[j]`, with `u, j` centred on the window.
struct QuadraticHat {
    half: i64,
    c: f64,
    norm0: f64,
    norm1: f64,
    norm2: f64,
}

impl QuadraticHat {
    fn new(window: usize) -> Self {
        let half = (window / 2) as i64;
        let h = half as f64;
        let c = h * (h + 1.0) / 3.0;
        let (mut norm1, mut norm2) = (0.0, 0.0);
        for j in -half..=half {
            let u = j as f64;
            norm1 += u * u;
            let p2 = u * u - c;
            norm2 += p2 * p2;
        }
        Self {
            half,
            c,
            norm0: window as f64,
            norm1,
            norm2,
        }
    }

    #[inline]
    fn weight(&self, u: f64, j: f64) -> f64 {
        1.0 / self.norm0 + u * j / self.norm1 + (u * u - self.c) * (j * j - self.c) / self.norm2
    }
}

/// Requires an odd `window` of at least 3 and `x.len() >= window`.
pub fn savgol_filter_quadratic(x: &[f64], window: usize) -> Result<Vec<f64>, PlannerError> {
    if window.is_multiple_of(2) || window < 3 {
        return Err(PlannerError::BadParameter(format!(
            "savgol window {window}"
        )));
    }
    if x.len() < window {
        return Err(PlannerError::TooFewPoints {
            what: "savgol_filter",
            need: window,
            got: x.len(),
        });
    }
    let hat = QuadraticHat::new(window);
    let half = hat.half as usize;
    let n = x.len();
    let kernel: Vec<f64> = (-hat.half..=hat.half)
        .map(|j| hat.weight(0.0, j as f64))
        .collect();
    let mut y = vec![0.0; n];
    for i in half..n - half {
        y[i] = kernel
            .iter()
            .zip(&x[i - half..=i + half])
            .map(|(k, v)| k * v)
            .sum();
    }
    let fit = |window_start: usize, i: usize| -> f64 {
        let u = i as f64 - window_start as f64 - half as f64;
        (0..window)
            .map(|j| hat.weight(u, j as f64 - half as f64) * x[window_start + j])
            .sum()
    };
    for (i, v) in y.iter_mut().enumerate().take(half) {
        *v = fit(0, i);
    }
    for (i, v) in y.iter_mut().enumerate().skip(n - half) {
        *v = fit(n - window, i);
    }
    Ok(y)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reproduces_a_parabola() {
        let x: Vec<f64> = (0..60)
            .map(|i| 0.5 * (i as f64) * (i as f64) - 3.0 * i as f64 + 1.0)
            .collect();
        let y = savgol_filter_quadratic(&x, 51).unwrap();
        for (a, b) in x.iter().zip(&y) {
            assert!((a - b).abs() < 1e-8);
        }
    }

    #[test]
    fn rejects_short_input() {
        assert!(savgol_filter_quadratic(&[1.0; 10], 51).is_err());
        assert!(savgol_filter_quadratic(&[1.0; 60], 50).is_err());
    }
}
