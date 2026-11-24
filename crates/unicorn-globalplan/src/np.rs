//! NumPy helpers whose exact semantics the pipeline depends on. `unicorn_core::math` has no equivalents;
//! these could move there later.

/// `np.linspace(start, stop, n)`.
pub fn linspace(start: f64, stop: f64, n: usize) -> Vec<f64> {
    if n == 0 {
        return Vec::new();
    }
    if n == 1 {
        return vec![start];
    }
    let step = (stop - start) / (n - 1) as f64;
    let mut out: Vec<f64> = (0..n).map(|i| i as f64 * step + start).collect();
    out[n - 1] = stop;
    out
}

const LIKELY_SMALL_ARRAY_CUTOFF: usize = 4;

/// numpy's `binary_search_with_guess`. Copied branch for branch because `closest_t_glob_cl` in
/// `spline_approximation` is not guaranteed monotonic, and then the result depends on the search path.
fn binary_search_with_guess(key: f64, arr: &[f64], guess: isize) -> isize {
    let len = arr.len() as isize;
    let (mut imin, mut imax) = (0isize, len);
    let at = |i: isize| arr[i as usize];
    if key > at(len - 1) {
        return len;
    } else if key < at(0) {
        return -1;
    }
    if arr.len() <= LIKELY_SMALL_ARRAY_CUTOFF {
        let mut i = 1;
        while i < len && key >= at(i) {
            i += 1;
        }
        return i - 1;
    }
    let cutoff = LIKELY_SMALL_ARRAY_CUTOFF as isize;
    let mut guess = guess;
    if guess > len - 3 {
        guess = len - 3;
    }
    if guess < 1 {
        guess = 1;
    }
    if key < at(guess) {
        if key < at(guess - 1) {
            imax = guess - 1;
            if guess > cutoff && key >= at(guess - cutoff) {
                imin = guess - cutoff;
            }
        } else {
            return guess - 1;
        }
    } else if key < at(guess + 1) {
        return guess;
    } else if key < at(guess + 2) {
        return guess + 1;
    } else {
        imin = guess + 2;
        if guess < len - cutoff - 1 && key < at(guess + cutoff) {
            imax = guess + cutoff;
        }
    }
    while imin < imax {
        let imid = imin + ((imax - imin) >> 1);
        if key >= at(imid) {
            imin = imid + 1;
        } else {
            imax = imid;
        }
    }
    imin - 1
}

/// `np.interp(x, xp, fp)` for an array `x`. The search guess carries from one element to the next as in numpy.
///
/// Returns an empty vector when `xp` is empty; numpy raises there, and every caller has non-empty input.
pub fn interp(x: &[f64], xp: &[f64], fp: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(x.len());
    if xp.is_empty() || xp.len() != fp.len() {
        return out;
    }
    let (lval, rval) = (fp[0], fp[fp.len() - 1]);
    if xp.len() == 1 {
        for &v in x {
            out.push(if v.is_nan() {
                v
            } else if v < xp[0] {
                lval
            } else if v > xp[0] {
                rval
            } else {
                fp[0]
            });
        }
        return out;
    }
    let n = xp.len() as isize;
    let mut j = 0isize;
    for &v in x {
        if v.is_nan() {
            out.push(v);
            continue;
        }
        j = binary_search_with_guess(v, xp, j);
        out.push(if j == -1 {
            lval
        } else if j == n {
            rval
        } else if j == n - 1 || xp[j as usize] == v {
            fp[j as usize]
        } else {
            let k = j as usize;
            let slope = (fp[k + 1] - fp[k]) / (xp[k + 1] - xp[k]);
            let mut r = slope * (v - xp[k]) + fp[k];
            if r.is_nan() {
                r = slope * (v - xp[k + 1]) + fp[k + 1];
                if r.is_nan() && fp[k] == fp[k + 1] {
                    r = fp[k];
                }
            }
            r
        });
    }
    out
}

/// `np.interp` for a scalar `x`.
pub fn interp1(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    interp(&[x], xp, fp).first().copied().unwrap_or(f64::NAN)
}

/// `np.gradient(f)` with unit spacing and first-order edges. Inputs shorter than two give zeros
/// (numpy raises).
pub fn gradient(f: &[f64]) -> Vec<f64> {
    let n = f.len();
    let mut out = vec![0.0; n];
    if n < 2 {
        return out;
    }
    out[0] = f[1] - f[0];
    out[n - 1] = f[n - 1] - f[n - 2];
    for i in 1..n - 1 {
        out[i] = (f[i + 1] - f[i - 1]) / 2.0;
    }
    out
}

/// `np.sign`.
pub fn sign(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else if x == 0.0 {
        0.0
    } else {
        f64::NAN
    }
}

/// `np.amax`: NaN propagates. Empty input gives NaN (numpy raises).
pub fn amax(v: &[f64]) -> f64 {
    let mut m = f64::NEG_INFINITY;
    if v.is_empty() {
        return f64::NAN;
    }
    for &x in v {
        if x.is_nan() {
            return f64::NAN;
        }
        if x > m {
            m = x;
        }
    }
    m
}

/// `np.amin`: NaN propagates. Empty input gives NaN (numpy raises).
pub fn amin(v: &[f64]) -> f64 {
    let mut m = f64::INFINITY;
    if v.is_empty() {
        return f64::NAN;
    }
    for &x in v {
        if x.is_nan() {
            return f64::NAN;
        }
        if x < m {
            m = x;
        }
    }
    m
}

/// Python's `round(x, 4)` followed by `str()`, as used in the `map_info_str` f-strings.
pub fn py_round4_str(x: f64) -> String {
    let rounded: f64 = format!("{x:.4}").parse().unwrap_or(x);
    format!("{rounded:?}")
}
