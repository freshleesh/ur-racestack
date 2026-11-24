//! NumPy and Python builtins the planners rely on, with their exact semantics.

use crate::error::PlannerError;
use unicorn_core::math::py_mod;

/// `np.arange(start, stop, step)`: `ceil((stop - start) / step)` values, each
/// `start + i * delta` with `delta = (start + step) - start`, as NumPy's fill loop does. The values
/// agree with this NumPy build to within a few ulps, not bit for bit: its vectorised fill rounds
/// differently at some indices.
pub fn arange(start: f64, stop: f64, step: f64) -> Result<Vec<f64>, PlannerError> {
    let len = ((stop - start) / step).ceil();
    if !len.is_finite() {
        return Err(PlannerError::NonFinite("np.arange length"));
    }
    if len <= 0.0 {
        return Ok(Vec::new());
    }
    let delta = (start + step) - start;
    let len = len as usize;
    let mut out = Vec::with_capacity(len);
    out.push(start);
    if len > 1 {
        out.push(start + step);
    }
    for i in 2..len {
        out.push(start + i as f64 * delta);
    }
    Ok(out)
}

/// `np.linspace(start, stop, num)`.
pub fn linspace(start: f64, stop: f64, num: usize) -> Vec<f64> {
    if num == 0 {
        return Vec::new();
    }
    if num == 1 {
        return vec![start];
    }
    let div = (num - 1) as f64;
    let step = (stop - start) / div;
    let mut out: Vec<f64> = (0..num)
        .map(|i| {
            if step == 0.0 {
                (i as f64 / div) * (stop - start) + start
            } else {
                i as f64 * step + start
            }
        })
        .collect();
    out[num - 1] = stop;
    out
}

/// Python's `int(x)`: truncates, and raises on NaN and infinity.
pub fn py_int(x: f64, what: &'static str) -> Result<i64, PlannerError> {
    if x.is_finite() {
        Ok(x as i64)
    } else {
        Err(PlannerError::NonFinite(what))
    }
}

/// Python's integer `%`, raising on a zero divisor.
pub fn py_imod(a: i64, m: i64, what: &'static str) -> Result<i64, PlannerError> {
    if m == 0 {
        return Err(PlannerError::ZeroDivision(what));
    }
    let r = a % m;
    Ok(if r != 0 && (r < 0) != (m < 0) {
        r + m
    } else {
        r
    })
}

/// `int((s / wpnt_dist) % max_idx)`, the original's waypoint lookup.
pub fn s_to_index(
    s: f64,
    wpnt_dist: f64,
    max_idx: i64,
    what: &'static str,
) -> Result<i64, PlannerError> {
    if max_idx == 0 {
        return Err(PlannerError::ZeroDivision(what));
    }
    py_int(py_mod(s / wpnt_dist, max_idx as f64), what)
}

/// Python's float `a // b`, which is not always `floor(a / b)`.
pub fn py_floordiv(a: f64, b: f64, what: &'static str) -> Result<f64, PlannerError> {
    if b == 0.0 {
        return Err(PlannerError::ZeroDivision(what));
    }
    let mut m = a % b;
    let mut div = (a - m) / b;
    if m != 0.0 && (b < 0.0) != (m < 0.0) {
        m += b;
        div -= 1.0;
    }
    let _ = m;
    if div != 0.0 {
        let mut floor = div.floor();
        if div - floor > 0.5 {
            floor += 1.0;
        }
        Ok(floor)
    } else {
        Ok(0.0_f64.copysign(a / b))
    }
}

/// `np.sign`: NaN stays NaN, and zero maps to zero.
pub fn np_sign(x: f64) -> f64 {
    if x.is_nan() {
        f64::NAN
    } else if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// `np.minimum`: NaN propagates from either side.
pub fn np_minimum(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if b < a {
        b
    } else {
        a
    }
}

/// `np.interp` on increasing knots: clamps outside, NaN stays NaN.
pub fn np_interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let n = xp.len();
    if x.is_nan() {
        return f64::NAN;
    }
    if x <= xp[0] {
        return fp[0];
    }
    if x >= xp[n - 1] {
        return fp[n - 1];
    }
    let i = xp.partition_point(|&v| v <= x) - 1;
    (fp[i + 1] - fp[i]) / (xp[i + 1] - xp[i]) * (x - xp[i]) + fp[i]
}

/// Sort key for tuples compared by Python's `<`. `-0.0` and `0.0` compare equal, so they are
/// normalised before `total_cmp`, which is used because it cannot panic the sort on NaN.
pub fn cmp_f64(a: f64, b: f64) -> std::cmp::Ordering {
    (a + 0.0).total_cmp(&(b + 0.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arange_handles_empty_and_negative() {
        assert!(arange(1.0, 1.0, 0.1).unwrap().is_empty());
        assert!(arange(2.0, 1.0, 0.1).unwrap().is_empty());
        assert_eq!(arange(0.0, 0.25, 0.1).unwrap().len(), 3);
        assert!(arange(f64::NAN, 1.0, 0.1).is_err());
    }

    #[test]
    fn linspace_small_counts() {
        assert!(linspace(0.0, 1.0, 0).is_empty());
        assert_eq!(linspace(3.0, 9.0, 1), vec![3.0]);
        assert_eq!(linspace(0.0, 1.0, 3), vec![0.0, 0.5, 1.0]);
    }

    #[test]
    fn py_int_truncates_and_rejects_nan() {
        assert_eq!(py_int(-1.7, "t").unwrap(), -1);
        assert!(py_int(f64::NAN, "t").is_err());
        assert_eq!(py_imod(-1, 5, "t").unwrap(), 4);
        assert!(py_imod(1, 0, "t").is_err());
    }

    #[test]
    fn interp_clamps() {
        let (x, y) = ([1.0, 6.0, 7.0], [0.2, 2.0, 4.0]);
        assert_eq!(np_interp(0.0, &x, &y), 0.2);
        assert_eq!(np_interp(9.0, &x, &y), 4.0);
        assert!((np_interp(6.5, &x, &y) - 3.0).abs() < 1e-12);
    }
}
