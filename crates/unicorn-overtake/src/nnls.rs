//! Non-negative least squares, ported from scipy 1.18.1 `optimize/src/nnls.c`.
//!
//! Matrices are column-major. The Householder and Givens helpers follow LAPACK's `dlarfgp`
//! and `dlartgp`, without their rescaling branches for values near the underflow limit.

// Index loops are kept to stay line-for-line comparable with the C and LAPACK sources.
#![allow(clippy::needless_range_loop)]
const EPS: f64 = 2.220446049250313e-16;

/// `dlarfgp`. `alpha` becomes the non-negative beta, `x` the reflector tail. Returns tau.
fn dlarfgp(alpha: &mut f64, x: &mut [f64]) -> f64 {
    let xnorm = nrm2(x);
    if xnorm <= EPS * alpha.abs() {
        if *alpha >= 0.0 {
            return 0.0;
        }
        x.fill(0.0);
        *alpha = -*alpha;
        return 2.0;
    }
    let mut beta = alpha.hypot(xnorm).copysign(*alpha);
    let save_alpha = *alpha;
    *alpha += beta;
    let tau;
    if beta < 0.0 {
        beta = -beta;
        tau = -*alpha / beta;
    } else {
        *alpha = xnorm * (xnorm / *alpha);
        tau = *alpha / beta;
        *alpha = -*alpha;
    }
    let smlnum = f64::MIN_POSITIVE / (EPS / 2.0);
    let tau = if tau.abs() <= smlnum {
        if save_alpha >= 0.0 {
            0.0
        } else {
            x.fill(0.0);
            beta = -save_alpha;
            2.0
        }
    } else {
        let scale = 1.0 / *alpha;
        for v in x.iter_mut() {
            *v *= scale;
        }
        tau
    };
    *alpha = beta;
    tau
}

/// `dlartgp`: `(c, s, r)` with `r >= 0`.
fn dlartgp(f: f64, g: f64) -> (f64, f64, f64) {
    if g == 0.0 {
        (1f64.copysign(f), 0.0, f.abs())
    } else if f == 0.0 {
        (0.0, 1f64.copysign(g), g.abs())
    } else {
        let r = (f * f + g * g).sqrt();
        (f / r, g / r, r)
    }
}

pub(crate) fn nrm2(x: &[f64]) -> f64 {
    x.iter().map(|v| v * v).sum::<f64>().sqrt()
}

pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// `dlarf("L", ...)` for one column: `c -= tau * v * (v' c)`.
fn apply_reflector(v: &[f64], tau: f64, c: &mut [f64]) {
    if tau == 0.0 {
        return;
    }
    let w = dot(v, c);
    let t = tau * w;
    for (ci, vi) in c.iter_mut().zip(v) {
        *ci -= t * vi;
    }
}

/// `dlarf` with the reflector stored in column `src` and the target in column `dst` of `a`.
fn apply_reflector_cols(a: &mut [f64], m: usize, src: usize, dst: usize, from: usize, tau: f64) {
    if tau == 0.0 {
        return;
    }
    let mut w = 0.0;
    for i in from..m {
        w += a[i + src * m] * a[i + dst * m];
    }
    let t = tau * w;
    for i in from..m {
        a[i + dst * m] -= t * a[i + src * m];
    }
}

/// Reusable buffers for [`nnls_core`].
#[derive(Debug, Clone, Default)]
pub(crate) struct NnlsWork {
    pub w: Vec<f64>,
    pub zz: Vec<f64>,
    pub indices: Vec<usize>,
}

/// Solves `min |a x - b|, x >= 0`. `a` (`m` x `n`, column-major) and `b` are overwritten.
/// Returns `(rnorm, info)`, where `info` is 1 on success, 2 for bad dimensions, 3 for the
/// iteration limit.
pub(crate) fn nnls_core(
    m: usize,
    n: usize,
    a: &mut [f64],
    b: &mut [f64],
    x: &mut [f64],
    work: &mut NnlsWork,
    maxiter: usize,
) -> (f64, i64) {
    if m == 0 || n == 0 {
        return (0.0, 2);
    }
    work.w.clear();
    work.w.resize(n, 0.0);
    work.zz.clear();
    work.zz.resize(m, 0.0);
    work.indices.clear();
    work.indices.extend(0..n);
    let w = &mut work.w;
    let zz = &mut work.zz;
    let indices = &mut work.indices;
    x[..n].fill(0.0);

    let mut info = 1;
    let mut indz = 0usize;
    let mut iteration = 0usize;
    let mut jj = 0usize;
    let mut izmax = 0usize;
    let mut tau;
    let mut pivot;

    'outer: while indz < m.min(n) {
        for &j in &indices[indz..n] {
            w[j] = dot(&a[indz + j * m..m + j * m], &b[indz..m]);
        }

        let j = loop {
            let mut wmax = 0.0;
            for (k, &j) in indices.iter().enumerate().take(n).skip(indz) {
                if w[j] > wmax {
                    wmax = w[j];
                    izmax = k;
                }
            }
            if wmax <= 0.0 {
                break 'outer;
            }
            let iz = izmax;
            let j = indices[iz];

            pivot = a[indz + j * m];
            tau = dlarfgp(&mut pivot, &mut a[indz + 1 + j * m..m + j * m]);

            let unorm = if indz > 0 {
                nrm2(&a[j * m..indz + j * m])
            } else {
                0.0
            };
            let spacing = if unorm > 0.0 {
                next_up(unorm) - unorm
            } else {
                0.0
            };

            if pivot.abs() > 100.0 * spacing {
                zz[..m].copy_from_slice(&b[..m]);
                let pivot2 = a[indz + j * m];
                a[indz + j * m] = 1.0;
                apply_reflector(&a[indz + j * m..m + j * m], tau, &mut zz[indz..m]);
                let ztest = zz[indz] / pivot;
                if ztest > 0.0 {
                    break j;
                }
                a[indz + j * m] = pivot2;
            }
            w[j] = 0.0;
        };

        let iz = izmax;
        b[..m].copy_from_slice(&zz[..m]);
        indices[iz] = indices[indz];
        indices[indz] = j;
        indz += 1;
        if indz < n {
            for k in indz..n {
                jj = indices[k];
                apply_reflector_cols(a, m, j, jj, indz - 1, tau);
            }
        }
        a[indz - 1 + j * m] = pivot;
        if indz < m {
            a[indz + j * m..m + j * m].fill(0.0);
        }
        w[j] = 0.0;

        solve_triangular(a, m, indices, indz, zz, &mut jj);

        loop {
            iteration += 1;
            if iteration >= maxiter {
                info = 3;
                break 'outer;
            }

            let mut alpha = 2.0;
            for ip in 0..indz {
                let k = indices[ip];
                if zz[ip] <= 0.0 {
                    let t = -x[k] / (zz[ip] - x[k]);
                    if alpha > t {
                        alpha = t;
                        jj = ip;
                    }
                }
            }
            if alpha == 2.0 {
                break;
            }

            for ip in 0..indz {
                let k = indices[ip];
                x[k] += alpha * (zz[ip] - x[k]);
            }

            let mut i = indices[jj];
            loop {
                x[i] = 0.0;
                if jj + 1 != indz {
                    jj += 1;
                    for j in jj..indz {
                        let ii = indices[j];
                        indices[j - 1] = ii;
                        let (cc, ss, r) = dlartgp(a[j - 1 + ii * m], a[j + ii * m]);
                        a[j - 1 + ii * m] = r;
                        a[j + ii * m] = 0.0;
                        for k in 0..n {
                            if k != ii {
                                let tmp = a[j - 1 + k * m];
                                a[j - 1 + k * m] = cc * tmp + ss * a[j + k * m];
                                a[j + k * m] = -ss * tmp + cc * a[j + k * m];
                            }
                        }
                        let tmp = b[j - 1];
                        b[j - 1] = cc * tmp + ss * b[j];
                        b[j] = -ss * tmp + cc * b[j];
                    }
                }
                indz -= 1;
                indices[indz] = i;

                // The C code would write indices[-1] if the passive set emptied here. The
                // choice of alpha rules that out in exact arithmetic; stop instead of panicking.
                if indz == 0 {
                    break;
                }
                let mut infeasible = false;
                for candidate in 0..indz {
                    jj = candidate;
                    i = indices[candidate];
                    if x[i] <= 0.0 {
                        infeasible = true;
                        break;
                    }
                }
                if !infeasible {
                    jj = indz;
                    break;
                }
            }

            zz[..m].copy_from_slice(&b[..m]);
            solve_triangular(a, m, indices, indz, zz, &mut jj);
        }

        for k in 0..indz {
            x[indices[k]] = zz[k];
        }
    }

    let rnorm = if indz < m {
        nrm2(&b[indz..m])
    } else {
        w[..n].fill(0.0);
        0.0
    };
    (rnorm, info)
}

fn solve_triangular(
    a: &[f64],
    m: usize,
    indices: &[usize],
    indz: usize,
    zz: &mut [f64],
    jj: &mut usize,
) {
    for k in 0..indz {
        let ip = indz - 1 - k;
        if k != 0 {
            let z = zz[ip + 1];
            for i in 0..=ip {
                zz[i] -= a[i + *jj * m] * z;
            }
        }
        *jj = indices[ip];
        zz[ip] /= a[ip + *jj * m];
    }
}

fn next_up(v: f64) -> f64 {
    // `v` is a positive finite norm here, or infinity, which stays put.
    if v.is_infinite() {
        v
    } else {
        f64::from_bits(v.to_bits() + 1)
    }
}

/// `scipy.optimize.nnls` for dense input with the default iteration limit (`3 * n`).
/// `a` is `m` x `n`, column-major. Returns `(x, rnorm, info)`.
pub fn nnls(m: usize, n: usize, a: &[f64], b: &[f64]) -> Option<(Vec<f64>, f64, i64)> {
    if a.len() != m * n || b.len() != m {
        return None;
    }
    let (mut a, mut b, mut x) = (a.to_vec(), b.to_vec(), vec![0.0; n]);
    let mut work = NnlsWork::default();
    let (rnorm, info) = nnls_core(m, n, &mut a, &mut b, &mut x, &mut work, 3 * n);
    Some((x, rnorm, info))
}
