//! NumPy routines the planners rely on, beyond what `unicorn_core::math` provides.

/// `np.linspace(start, stop, num)`, endpoint included.
pub fn linspace(start: f64, stop: f64, num: usize) -> Vec<f64> {
    if num == 0 {
        return Vec::new();
    }
    if num == 1 {
        return vec![start];
    }
    let div = (num - 1) as f64;
    let delta = stop - start;
    let step = delta / div;
    let mut y: Vec<f64> = if step == 0.0 {
        (0..num).map(|i| i as f64 / div * delta + start).collect()
    } else {
        (0..num).map(|i| i as f64 * step + start).collect()
    };
    y[num - 1] = stop;
    y
}

/// `np.interp(x, xp, fp)` with `xp` increasing. `None` when `xp` is empty or lengths differ,
/// where NumPy raises.
pub fn interp(x: f64, xp: &[f64], fp: &[f64]) -> Option<f64> {
    let n = xp.len();
    if n == 0 || n != fp.len() {
        return None;
    }
    if x.is_nan() {
        return Some(x);
    }
    if n == 1 {
        return Some(fp[0]);
    }
    let j = xp.partition_point(|&v| v <= x);
    if j == 0 {
        return Some(fp[0]);
    }
    if j == n {
        return Some(fp[n - 1]);
    }
    let j = j - 1;
    if xp[j] == x {
        return Some(fp[j]);
    }
    let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    let mut r = slope * (x - xp[j]) + fp[j];
    if r.is_nan() {
        r = slope * (x - xp[j + 1]) + fp[j + 1];
        if r.is_nan() && fp[j] == fp[j + 1] {
            r = fp[j];
        }
    }
    Some(r)
}

/// `np.sum` of a double array, with NumPy's pairwise rounding, so objective values match bit for
/// bit. Checked against recorded values in `tests/sqp_parity.rs`.
pub fn sum(a: &[f64]) -> f64 {
    pairwise(a)
}

fn pairwise(a: &[f64]) -> f64 {
    let n = a.len();
    if n < 8 {
        return a.iter().fold(0.0, |acc, v| acc + v);
    }
    if n <= 128 {
        let mut r = [a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]];
        let blocks = n - n % 8;
        let mut i = 8;
        while i < blocks {
            for (j, rj) in r.iter_mut().enumerate() {
                *rj += a[i + j];
            }
            i += 8;
        }
        let mut res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
        for v in &a[i..] {
            res += v;
        }
        return res;
    }
    let mut half = n / 2;
    half -= half % 8;
    pairwise(&a[..half]) + pairwise(&a[half..])
}

/// `np.abs(values - target).argmin()`. `None` for an empty slice.
pub fn argmin_abs_diff(values: &[f64], target: f64) -> Option<usize> {
    unicorn_core::math::np_argmin(values.iter().map(|v| (v - target).abs()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linspace_hits_both_ends() {
        let y = linspace(1.0, 2.0, 5);
        assert_eq!(y, vec![1.0, 1.25, 1.5, 1.75, 2.0]);
        assert_eq!(linspace(3.0, 9.0, 1), vec![3.0]);
        assert!(linspace(3.0, 9.0, 0).is_empty());
    }

    #[test]
    fn interp_clamps_outside_the_range() {
        let (xp, fp) = ([0.0, 1.0, 2.0], [10.0, 20.0, 40.0]);
        assert_eq!(interp(-1.0, &xp, &fp), Some(10.0));
        assert_eq!(interp(3.0, &xp, &fp), Some(40.0));
        assert_eq!(interp(1.5, &xp, &fp), Some(30.0));
        assert_eq!(interp(1.0, &[], &[]), None);
    }
}
