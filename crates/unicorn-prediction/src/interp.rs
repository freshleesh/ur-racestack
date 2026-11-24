//! `np.interp`, including NumPy's search with a guess, so its result for an `xp` that is not
//! sorted is also reproduced (the original can pass one from `predictor_opponent_trajectory`).

const LIKELY_SMALL_WIDTH: usize = 8;

/// `binary_search_with_guess`: `-1` below the range, `len` above it, else the bracket index.
fn search(key: f64, arr: &[f64], guess: isize) -> isize {
    let len = arr.len();
    let (mut imin, mut imax) = (0usize, len);
    if key > arr[len - 1] {
        return len as isize;
    } else if key < arr[0] {
        return -1;
    }
    if len <= 4 {
        let mut i = 1;
        while i < len && key >= arr[i] {
            i += 1;
        }
        return i as isize - 1;
    }
    let guess = guess.min(len as isize - 3).max(1) as usize;
    if key < arr[guess] {
        if key < arr[guess - 1] {
            imax = guess - 1;
            if guess > LIKELY_SMALL_WIDTH && key >= arr[guess - LIKELY_SMALL_WIDTH] {
                imin = guess - LIKELY_SMALL_WIDTH;
            }
        } else {
            return guess as isize - 1;
        }
    } else if key < arr[guess + 1] {
        return guess as isize;
    } else if key < arr[guess + 2] {
        return guess as isize + 1;
    } else {
        imin = guess + 2;
        if guess < len - LIKELY_SMALL_WIDTH - 1 && key < arr[guess + LIKELY_SMALL_WIDTH] {
            imax = guess + LIKELY_SMALL_WIDTH;
        }
    }
    while imin < imax {
        let imid = imin + (imax - imin) / 2;
        if key >= arr[imid] {
            imin = imid + 1;
        } else {
            imax = imid;
        }
    }
    imin as isize - 1
}

/// `np.interp(x, xp, fp)`. Returns `None` for empty or mismatched `xp`/`fp`, where NumPy raises.
pub fn np_interp(x: &[f64], xp: &[f64], fp: &[f64]) -> Option<Vec<f64>> {
    if xp.is_empty() || xp.len() != fp.len() {
        return None;
    }
    let (left, right) = (fp[0], fp[fp.len() - 1]);
    let len = xp.len();
    if len == 1 {
        return Some(
            x.iter()
                .map(|&v| {
                    if v.is_nan() {
                        v
                    } else if v < xp[0] {
                        left
                    } else if v > xp[0] {
                        right
                    } else {
                        fp[0]
                    }
                })
                .collect(),
        );
    }
    let mut out = Vec::with_capacity(x.len());
    let mut j: isize = 0;
    for &v in x {
        if v.is_nan() {
            out.push(v);
            continue;
        }
        j = search(v, xp, j);
        let r = if j == -1 {
            left
        } else if j == len as isize {
            right
        } else if j == len as isize - 1 || xp[j as usize] == v {
            fp[j as usize]
        } else {
            let u = j as usize;
            let slope = (fp[u + 1] - fp[u]) / (xp[u + 1] - xp[u]);
            let mut r = slope * (v - xp[u]) + fp[u];
            if r.is_nan() {
                r = slope * (v - xp[u + 1]) + fp[u + 1];
                if r.is_nan() && fp[u] == fp[u + 1] {
                    r = fp[u];
                }
            }
            r
        };
        out.push(r);
    }
    Some(out)
}
