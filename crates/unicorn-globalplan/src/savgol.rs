//! `scipy.signal.savgol_filter(x, window, polyorder, axis=0)` with the default `mode='interp'`.

#![allow(clippy::needless_range_loop)]

/// Solves the small symmetric system `a * x = b` by Gaussian elimination with partial pivoting.
fn solve_small<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> [f64; N] {
    for col in 0..N {
        let mut piv = col;
        for r in col + 1..N {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in col + 1..N {
            let f = a[r][col] / a[col][col];
            for c in col..N {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for r in (0..N).rev() {
        let mut s = b[r];
        for c in r + 1..N {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    x
}

/// Least-squares cubic through `y` at x = 0..n-1, evaluated at each of `at`.
fn polyfit3_eval(y: &[f64], at: impl Iterator<Item = usize>) -> Vec<f64> {
    let n = y.len();
    // x is scaled to [-1, 1] to keep the normal equations well conditioned.
    let c = (n as f64 - 1.0) / 2.0;
    let scale = if c > 0.0 { c } else { 1.0 };
    let map = |i: usize| (i as f64 - c) / scale;
    let mut ata = [[0.0; 4]; 4];
    let mut aty = [0.0; 4];
    for (i, &v) in y.iter().enumerate() {
        let x = map(i);
        let p = [1.0, x, x * x, x * x * x];
        for r in 0..4 {
            aty[r] += p[r] * v;
            for s in 0..4 {
                ata[r][s] += p[r] * p[s];
            }
        }
    }
    let w = solve_small(ata, aty);
    at.map(|i| {
        let x = map(i);
        w[0] + x * (w[1] + x * (w[2] + x * w[3]))
    })
    .collect()
}

/// The convolution coefficients for the centre of a window of odd length `window`, polynomial order 3.
fn coeffs3(window: usize) -> Vec<f64> {
    let half = (window / 2) as isize;
    let scale = half.max(1) as f64;
    let mut aat = [[0.0; 4]; 4];
    for k in -half..=half {
        let x = k as f64 / scale;
        let p = [1.0, x, x * x, x * x * x];
        for r in 0..4 {
            for s in 0..4 {
                aat[r][s] += p[r] * p[s];
            }
        }
    }
    let w = solve_small(aat, [1.0, 0.0, 0.0, 0.0]);
    (-half..=half)
        .map(|k| {
            let x = k as f64 / scale;
            w[0] + x * (w[1] + x * (w[2] + x * w[3]))
        })
        .collect()
}

/// Filters one column. `None` if `window` is even or longer than the data, which scipy rejects.
pub fn savgol3(x: &[f64], window: usize) -> Option<Vec<f64>> {
    if window.is_multiple_of(2) || window < 5 || window > x.len() {
        return None;
    }
    let h = coeffs3(window);
    let half = window / 2;
    let n = x.len();
    let mut y = vec![0.0; n];
    for i in half..n - half {
        y[i] = x[i - half..=i + half]
            .iter()
            .zip(&h)
            .map(|(a, b)| a * b)
            .sum();
    }
    // mode='interp': both edges come from a cubic fitted to the first / last full window.
    let first = polyfit3_eval(&x[..window], 0..half);
    y[..half].copy_from_slice(&first);
    let last = polyfit3_eval(&x[n - window..], window - half..window);
    y[n - half..].copy_from_slice(&last);
    Some(y)
}
