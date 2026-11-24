//! Numeric helpers with NumPy's semantics.
//!
//! The Python stack relies on NumPy's NaN handling, so its safety nets only behave as
//! written if these helpers keep it. `f64::clamp` is not a substitute: it panics when
//! `lo > hi`, while `np.clip` returns `hi`, and that case occurs in the L1 controller
//! when the lateral-error lower bound exceeds `t_clip_max`.

use std::f64::consts::{PI, TAU};

/// `np.clip`: NaN passes through, and `lo > hi` yields `hi`.
#[inline]
pub fn np_clip(x: f64, lo: f64, hi: f64) -> f64 {
    let y = if x < lo { lo } else { x };
    if y > hi {
        hi
    } else {
        y
    }
}

/// Python's `max(a, b)`: returns `a` unless `b > a`, so a NaN `b` is ignored.
#[inline]
pub fn py_max(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// Python's `min(a, b)`: returns `a` unless `b < a`.
#[inline]
pub fn py_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// Python's float `%` for a positive divisor; the result takes the divisor's sign.
#[inline]
pub fn py_mod(x: f64, m: f64) -> f64 {
    let r = x % m;
    if r != 0.0 && (r < 0.0) != (m < 0.0) {
        r + m
    } else {
        r
    }
}

/// Wraps to `[-pi, pi)` as `(a + pi) % (2 pi) - pi`.
#[inline]
pub fn wrap_angle(a: f64) -> f64 {
    py_mod(a + PI, TAU) - PI
}

/// `np.argmin`: the first NaN wins if there is one, otherwise the first minimum.
/// Returns `None` for an empty iterator.
pub fn np_argmin(values: impl IntoIterator<Item = f64>) -> Option<usize> {
    let mut best: Option<(usize, f64)> = None;
    for (i, v) in values.into_iter().enumerate() {
        if v.is_nan() {
            return Some(i);
        }
        match best {
            Some((_, b)) if v >= b => {}
            _ => best = Some((i, v)),
        }
    }
    best.map(|(i, _)| i)
}

/// Index of the nearest point, using the same metric as `Controller.nearest_waypoint`.
pub fn nearest_point(x: f64, y: f64, points: impl IntoIterator<Item = [f64; 2]>) -> Option<usize> {
    np_argmin(points.into_iter().map(|p| {
        let (dx, dy) = (x - p[0], y - p[1]);
        (dx * dx + dy * dy).sqrt()
    }))
}

/// `np.mean` over a slice: NaN for empty input, as NumPy returns.
pub fn np_mean(values: &[f64]) -> f64 {
    values.iter().sum::<f64>() / values.len() as f64
}

/// `np.searchsorted(sorted, v, side='left')`. NaN sorts last, so it maps to the end.
pub fn search_sorted_left(sorted: &[f64], v: f64) -> usize {
    if v.is_nan() {
        return sorted.iter().take_while(|c| !c.is_nan()).count();
    }
    sorted.partition_point(|&c| c < v)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clip_matches_numpy() {
        assert_eq!(np_clip(5.0, 0.0, 1.0), 1.0);
        assert!(np_clip(f64::NAN, 0.0, 1.0).is_nan());
        assert_eq!(np_clip(0.5, 2.0, 1.0), 1.0);
    }

    #[test]
    fn mod_matches_python() {
        assert_eq!(py_mod(-1.0, 3.0), 2.0);
        assert_eq!(py_mod(4.0, 3.0), 1.0);
    }

    #[test]
    fn argmin_returns_first_nan() {
        assert_eq!(np_argmin([3.0, f64::NAN, 1.0]), Some(1));
        assert_eq!(np_argmin([3.0, 1.0, 1.0]), Some(1));
        assert_eq!(np_argmin(std::iter::empty()), None);
    }

    #[test]
    fn searchsorted_nan_goes_last() {
        assert_eq!(search_sorted_left(&[1.0, 2.0, 3.0], f64::NAN), 3);
        assert_eq!(search_sorted_left(&[1.0, 2.0, 3.0], 2.0), 1);
    }

    #[test]
    fn empty_mean_is_nan() {
        assert!(np_mean(&[]).is_nan());
    }
}
