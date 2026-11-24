//! NumPy and Python numerics shared by the nodes.

/// Python's float `a // b` (`float_floor_div` in CPython), which differs from `(a / b).floor()`
/// near multiples of `b`.
pub fn py_floordiv(a: f64, b: f64) -> f64 {
    let m = a % b;
    let mut div = (a - m) / b;
    if m != 0.0 && ((b < 0.0) != (m < 0.0)) {
        div -= 1.0;
    }
    if div != 0.0 {
        let mut f = div.floor();
        if div - f > 0.5 {
            f += 1.0;
        }
        f
    } else {
        0.0f64.copysign(a / b)
    }
}

/// `np.interp` for increasing `xp`: clamps outside the range.
pub fn np_interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let n = xp.len();
    if n == 0 {
        return f64::NAN;
    }
    if x.is_nan() {
        return x;
    }
    if x < xp[0] {
        return fp[0];
    }
    if x > xp[n - 1] {
        return fp[n - 1];
    }
    if n == 1 {
        return fp[0];
    }
    // Rightmost j with xp[j] <= x.
    let j = xp.partition_point(|&v| v <= x) - 1;
    if j == n - 1 {
        return fp[j];
    }
    if xp[j] == x {
        return fp[j];
    }
    let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    let r = slope * (x - xp[j]) + fp[j];
    if r.is_nan() {
        let r2 = slope * (x - xp[j + 1]) + fp[j + 1];
        if r2.is_nan() && fp[j] == fp[j + 1] {
            return fp[j];
        }
        return r2;
    }
    r
}

/// `np.abs(a - v).argmin()`: first minimum, or `None` for an empty array.
pub fn abs_argmin(a: &[f64], v: f64) -> Option<usize> {
    unicorn_core::math::np_argmin(a.iter().map(|x| (x - v).abs()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floordiv_matches_python() {
        assert_eq!(py_floordiv(7.0, 2.0), 3.0);
        assert_eq!(py_floordiv(-7.0, 2.0), -4.0);
        // 1.0 // 0.05 is 19.0 in Python because 0.05 is slightly above 1/20.
        assert_eq!(py_floordiv(1.0, 0.05), 19.0);
        assert_eq!(py_floordiv(0.3, 0.05), 5.0);
    }

    #[test]
    fn interp_clamps_and_interpolates() {
        let xp = [0.0, 1.0, 2.0];
        let fp = [0.0, 10.0, 0.0];
        assert_eq!(np_interp(-1.0, &xp, &fp), 0.0);
        assert_eq!(np_interp(0.5, &xp, &fp), 5.0);
        assert_eq!(np_interp(2.0, &xp, &fp), 0.0);
        assert_eq!(np_interp(3.0, &xp, &fp), 0.0);
    }
}
