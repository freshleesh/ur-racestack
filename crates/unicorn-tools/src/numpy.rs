//! NumPy and SciPy routines the tools rely on, with matching edge cases.
//!
//! These are candidates to move to `unicorn_core::math`. Linear algebra uses one-sided Jacobi SVD
//! instead of LAPACK, so results agree with NumPy to a tolerance rather than bit for bit.

use std::f64::consts::{PI, TAU};
use unicorn_core::math::py_mod;

/// `np.interp` for one query. NumPy does not check that `xp` increases, and the tests of the upper
/// bound before the lower one are observable when it does not, so they keep NumPy's order.
pub fn interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let n = xp.len().min(fp.len());
    if n == 0 {
        return f64::NAN;
    }
    if x.is_nan() {
        return f64::NAN;
    }
    if n == 1 {
        return fp[0];
    }
    if x > xp[n - 1] {
        return fp[n - 1];
    }
    if x < xp[0] {
        return fp[0];
    }
    let j = xp[..n].partition_point(|&v| v <= x).saturating_sub(1);
    if j == n - 1 || xp[j] == x {
        return fp[j];
    }
    let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    let mut r = slope * (x - xp[j]) + fp[j];
    if r.is_nan() {
        r = slope * (x - xp[j + 1]) + fp[j + 1];
        if r.is_nan() && fp[j] == fp[j + 1] {
            r = fp[j];
        }
    }
    r
}

pub fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / v.len() as f64
}

/// `np.std` with `ddof=0`.
pub fn std(v: &[f64]) -> f64 {
    let m = mean(v);
    (v.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / v.len() as f64).sqrt()
}

/// `np.median`: NaN if any element is NaN or the input is empty.
pub fn median(v: &[f64]) -> f64 {
    percentile(v, 50.0)
}

/// `np.percentile` with the default linear method. NaN if any element is NaN or the input is empty.
pub fn percentile(v: &[f64], q: f64) -> f64 {
    if v.is_empty() || v.iter().any(|x| x.is_nan()) {
        return f64::NAN;
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    let pos = q / 100.0 * (s.len() - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = (lo + 1).min(s.len() - 1);
    let w = pos - lo as f64;
    // numpy's _lerp: a + (b - a) * t, with the exact endpoint when t >= 1 does not arise here.
    s[lo] + (s[hi] - s[lo]) * w
}

/// `np.unwrap` with the default `discont = pi`.
pub fn unwrap(p: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(p.len());
    let mut correction = 0.0;
    for (i, &v) in p.iter().enumerate() {
        if i > 0 {
            let dd = v - p[i - 1];
            let mut ddmod = py_mod(dd + PI, TAU) - PI;
            if ddmod == -PI && dd > 0.0 {
                ddmod = PI;
            }
            let mut ph = ddmod - dd;
            if dd.abs() < PI {
                ph = 0.0;
            }
            correction += ph;
        }
        out.push(v + correction);
    }
    out
}

/// `np.gradient(y, x)` for non-uniform `x`, with first-order edges. Needs at least two samples.
pub fn gradient(y: &[f64], x: &[f64]) -> Vec<f64> {
    let n = y.len().min(x.len());
    if n < 2 {
        return vec![f64::NAN; n];
    }
    let mut g = vec![0.0; n];
    g[0] = (y[1] - y[0]) / (x[1] - x[0]);
    g[n - 1] = (y[n - 1] - y[n - 2]) / (x[n - 1] - x[n - 2]);
    for i in 1..n - 1 {
        let (d1, d2) = (x[i] - x[i - 1], x[i + 1] - x[i]);
        let a = -d2 / (d1 * (d1 + d2));
        let b = (d2 - d1) / (d1 * d2);
        let c = d1 / (d2 * (d1 + d2));
        g[i] = a * y[i - 1] + b * y[i] + c * y[i + 1];
    }
    g
}

/// `np.corrcoef(x, y)[0, 1]`.
pub fn corrcoef(x: &[f64], y: &[f64]) -> f64 {
    let (mx, my) = (mean(x), mean(y));
    let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
    for (a, b) in x.iter().zip(y) {
        let (da, db) = (a - mx, b - my);
        sxx += da * da;
        syy += db * db;
        sxy += da * db;
    }
    let d = (x.len() as f64 - 1.0).max(0.0);
    let c = (sxy / d) / (sxx / d).sqrt() / (syy / d).sqrt();
    if c.is_nan() {
        c
    } else {
        c.clamp(-1.0, 1.0)
    }
}

/// Thin SVD of a column-major matrix by one-sided Jacobi: returns `(u_columns, s, v_columns)`.
fn jacobi_svd(mut cols: Vec<Vec<f64>>) -> (Vec<Vec<f64>>, Vec<f64>, Vec<Vec<f64>>) {
    let k = cols.len();
    let mut v: Vec<Vec<f64>> = (0..k)
        .map(|i| (0..k).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
        .collect();
    for _ in 0..60 {
        let mut rotated = false;
        for p in 0..k {
            for q in p + 1..k {
                let (mut alpha, mut beta, mut gamma) = (0.0, 0.0, 0.0);
                for (a, b) in cols[p].iter().zip(&cols[q]) {
                    alpha += a * a;
                    beta += b * b;
                    gamma += a * b;
                }
                if gamma == 0.0 || gamma.abs() <= 1e-16 * (alpha * beta).sqrt() {
                    continue;
                }
                rotated = true;
                let zeta = (beta - alpha) / (2.0 * gamma);
                let t = zeta.signum() / (zeta.abs() + (1.0 + zeta * zeta).sqrt());
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = c * t;
                for m in [&mut cols, &mut v] {
                    let (left, right) = m.split_at_mut(q);
                    for (a, b) in left[p].iter_mut().zip(right[0].iter_mut()) {
                        let (x, y) = (*a, *b);
                        *a = c * x - s * y;
                        *b = s * x + c * y;
                    }
                }
            }
        }
        if !rotated {
            break;
        }
    }
    let s: Vec<f64> = cols
        .iter()
        .map(|c| c.iter().map(|x| x * x).sum::<f64>().sqrt())
        .collect();
    for (c, sv) in cols.iter_mut().zip(&s) {
        if *sv > 0.0 {
            for x in c.iter_mut() {
                *x /= sv;
            }
        }
    }
    (cols, s, v)
}

/// Minimum-norm `np.linalg.lstsq` for `cols` (each a column), dropping singular values below
/// `rcond * s_max`.
pub fn lstsq_rcond(cols: &[Vec<f64>], b: &[f64], rcond: f64) -> Vec<f64> {
    let (u, s, v) = jacobi_svd(cols.to_vec());
    let smax = s.iter().copied().fold(0.0, f64::max);
    let mut x = vec![0.0; cols.len()];
    for i in 0..cols.len() {
        if s[i] > rcond * smax && s[i] > 0.0 {
            let c: f64 = u[i].iter().zip(b).map(|(a, b)| a * b).sum::<f64>() / s[i];
            for (xj, vj) in x.iter_mut().zip(&v[i]) {
                *xj += c * vj;
            }
        }
    }
    x
}

/// `np.linalg.lstsq(A, b, rcond=None)`.
pub fn lstsq(cols: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let m = cols.first().map_or(0, Vec::len);
    lstsq_rcond(cols, b, f64::EPSILON * m.max(cols.len()) as f64)
}

/// `np.polyfit(x, y, deg)`: coefficients, highest power first.
pub fn polyfit(x: &[f64], y: &[f64], deg: usize) -> Vec<f64> {
    let mut cols: Vec<Vec<f64>> = (0..=deg)
        .map(|p| x.iter().map(|v| v.powi((deg - p) as i32)).collect())
        .collect();
    let scale: Vec<f64> = cols
        .iter()
        .map(|c| c.iter().map(|v| v * v).sum::<f64>().sqrt())
        .collect();
    for (c, s) in cols.iter_mut().zip(&scale) {
        for v in c.iter_mut() {
            *v /= s;
        }
    }
    let sol = lstsq_rcond(&cols, y, x.len() as f64 * f64::EPSILON);
    sol.iter().zip(&scale).map(|(a, s)| a / s).collect()
}

fn polyval(c: &[f64], t: f64) -> f64 {
    c.iter().fold(0.0, |acc, a| acc * t + a)
}

fn polyder(c: &[f64], m: usize) -> Vec<f64> {
    let mut d = c.to_vec();
    for _ in 0..m {
        let n = d.len();
        if n <= 1 {
            return vec![0.0];
        }
        d = d[..n - 1]
            .iter()
            .enumerate()
            .map(|(i, a)| a * (n - 1 - i) as f64)
            .collect();
    }
    d
}

/// `scipy.signal.savgol_filter(x, window, poly, deriv, delta)` with the default `mode='interp'`.
/// `None` when the arguments would make SciPy raise (even or oversized window, `poly >= window`).
pub fn savgol_filter(
    x: &[f64],
    window: usize,
    poly: usize,
    deriv: usize,
    delta: f64,
) -> Option<Vec<f64>> {
    if window.is_multiple_of(2) || poly >= window || window > x.len() {
        return None;
    }
    let half = window / 2;
    // Convolution coefficients, in window order with the newest sample last.
    let offsets: Vec<f64> = (0..window).map(|i| i as f64 - half as f64).collect();
    let cols: Vec<Vec<f64>> = (0..=poly)
        .map(|p| offsets.iter().map(|o| o.powi(p as i32)).collect())
        .collect();
    let (u, s, v) = jacobi_svd(cols);
    let factorial: f64 = (1..=deriv).map(|d| d as f64).product();
    let target = factorial / delta.powi(deriv as i32);
    let smax = s.iter().copied().fold(0.0, f64::max);
    let mut coeffs = vec![0.0; window];
    if deriv <= poly {
        for i in 0..=poly {
            if s[i] > f64::EPSILON * window as f64 * smax {
                let c = v[i][deriv] * target / s[i];
                for (a, ui) in coeffs.iter_mut().zip(&u[i]) {
                    *a += c * ui;
                }
            }
        }
    }
    let n = x.len();
    let mut out = vec![0.0; n];
    for i in half..n - half {
        out[i] = coeffs
            .iter()
            .zip(&x[i - half..=i + half])
            .map(|(a, b)| a * b)
            .sum();
    }
    let t: Vec<f64> = (0..window).map(|i| i as f64).collect();
    let scale = delta.powi(deriv as i32);
    let left = polyder(&polyfit(&t, &x[..window], poly), deriv);
    for (i, o) in out.iter_mut().enumerate().take(half) {
        *o = polyval(&left, i as f64) / scale;
    }
    let right = polyder(&polyfit(&t, &x[n - window..], poly), deriv);
    for (i, o) in out.iter_mut().enumerate().skip(n - half) {
        *o = polyval(&right, (i - (n - window)) as f64) / scale;
    }
    Some(out)
}

/// `float.__repr__` / `str(float)`: Rust's `{:?}` with Python's exponent and NaN spelling.
pub fn py_repr(x: f64) -> String {
    if x.is_nan() {
        return "nan".into();
    }
    let s = format!("{x:?}");
    match s.split_once('e') {
        Some((m, e)) => {
            let (sign, digits) = match e.strip_prefix('-') {
                Some(d) => ('-', d),
                None => ('+', e),
            };
            format!("{m}e{sign}{digits:0>2}")
        }
        None => s,
    }
}

/// `round(x, digits)`: both Python and `format!` round the exact binary value correctly.
pub fn py_round(x: f64, digits: usize) -> f64 {
    format!("{x:.digits$}").parse().unwrap_or(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interp_clamps_and_propagates_nan() {
        let (xp, fp) = ([0.0, 1.0, 2.0], [0.0, 10.0, 20.0]);
        assert_eq!(interp(-1.0, &xp, &fp), 0.0);
        assert_eq!(interp(3.0, &xp, &fp), 20.0);
        assert_eq!(interp(0.5, &xp, &fp), 5.0);
        assert!(interp(f64::NAN, &xp, &fp).is_nan());
    }

    #[test]
    fn repr_matches_python_spelling() {
        assert_eq!(py_repr(1e16), "1e+16");
        assert_eq!(py_repr(1.5e-5), "1.5e-05");
        assert_eq!(py_repr(3.0), "3.0");
        assert_eq!(py_repr(f64::NAN), "nan");
        assert_eq!(py_repr(f64::INFINITY), "inf");
    }

    #[test]
    fn unwrap_removes_jumps() {
        let u = unwrap(&[3.0, -3.0]);
        assert!((u[1] - (-3.0 + TAU)).abs() < 1e-12);
    }
}
