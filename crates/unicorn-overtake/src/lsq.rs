//! The least-squares subproblems of SLSQP (`lsq`, `lsei`, `lsi`, `ldp` in scipy 1.18.1's
//! `optimize/src/slsqp.c`), with the unblocked LAPACK routines they call.
//!
//! All matrices are column-major with an explicit row count. `dgelsy`, used only when a
//! problem has neither inequality constraints nor bounds, is replaced by a pivoted QR with a
//! diagonal-ratio rank test, as its full-rank solution is the same. The planners always have
//! bounds, so they do not reach that path.

// Index loops are kept to stay line-for-line comparable with the C and LAPACK sources.
#![allow(clippy::needless_range_loop)]
// `!(a >= b)` is deliberate: as in the C code, a NaN must take the failure branch.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::nnls::{dot, nnls_core, nrm2, NnlsWork};

const EPSMACH: f64 = 2.220446049250313e-16;

/// `dlarfg` on `alpha` and `x`. Returns tau.
fn dlarfg(alpha: &mut f64, x: &mut [f64]) -> f64 {
    let xnorm = nrm2(x);
    if xnorm == 0.0 {
        return 0.0;
    }
    let beta = -alpha.hypot(xnorm).copysign(*alpha);
    let tau = (beta - *alpha) / beta;
    let scale = 1.0 / (*alpha - beta);
    for v in x.iter_mut() {
        *v *= scale;
    }
    *alpha = beta;
    tau
}

/// `dgeqr2`: Householder QR of the `m` x `n` matrix `a`.
fn dgeqr2(m: usize, n: usize, a: &mut [f64], tau: &mut [f64]) {
    for i in 0..m.min(n) {
        let (head, tail) = a[i + i * m..m + i * m].split_at_mut(1);
        tau[i] = dlarfg(&mut head[0], tail);
        if i + 1 < n && tau[i] != 0.0 {
            let (left, right) = a.split_at_mut((i + 1) * m);
            let tail = &left[i + 1 + i * m..m + i * m];
            for j in 0..n - i - 1 {
                let col = &mut right[i + j * m..m + j * m];
                let t = tau[i] * (col[0] + dot(tail, &col[1..]));
                col[0] -= t;
                for (c, v) in col[1..].iter_mut().zip(tail) {
                    *c -= t * v;
                }
            }
        }
    }
}

/// `dorm2r("L", "T", ...)` on a single column `c`.
fn dorm2r_lt(m: usize, k: usize, a: &[f64], tau: &[f64], c: &mut [f64]) {
    for i in 0..k {
        if tau[i] == 0.0 {
            continue;
        }
        let tail = &a[i + 1 + i * m..m + i * m];
        let t = tau[i] * (c[i] + dot(tail, &c[i + 1..m]));
        c[i] -= t;
        for (ci, v) in c[i + 1..m].iter_mut().zip(tail) {
            *ci -= t * v;
        }
    }
}

/// `dgerq2`: RQ factorization of the `m` x `n` matrix `a`, `m <= n` or not.
fn dgerq2(m: usize, n: usize, a: &mut [f64], tau: &mut [f64]) {
    let k = m.min(n);
    for i in (0..k).rev() {
        let row = m - k + i;
        let col = n - k + i;
        // Reflector from row `row`, columns 0..=col. dlarfg's x is the row left of the pivot.
        let mut alpha = a[row + col * m];
        let mut xnorm2 = 0.0;
        for j in 0..col {
            xnorm2 += a[row + j * m] * a[row + j * m];
        }
        let xnorm = xnorm2.sqrt();
        let t = if xnorm == 0.0 {
            0.0
        } else {
            let beta = -alpha.hypot(xnorm).copysign(alpha);
            let t = (beta - alpha) / beta;
            let scale = 1.0 / (alpha - beta);
            for j in 0..col {
                a[row + j * m] *= scale;
            }
            alpha = beta;
            t
        };
        tau[i] = t;
        a[row + col * m] = 1.0;
        // Apply H(i) from the right to rows 0..row, columns 0..=col.
        if t != 0.0 {
            for r in 0..row {
                let mut w = 0.0;
                for j in 0..=col {
                    w += a[r + j * m] * a[row + j * m];
                }
                let w = w * t;
                for j in 0..=col {
                    a[r + j * m] -= w * a[row + j * m];
                }
            }
        }
        a[row + col * m] = alpha;
    }
}

/// `dormr2("R", "T", ...)`: `c := c * Q'`, with `c` `mc` x `n`, and `Q` from [`dgerq2`] of the
/// `k` x `n` matrix `e`.
fn dormr2_rt(mc: usize, n: usize, k: usize, e: &[f64], tau: &[f64], c: &mut [f64]) {
    for i in (0..k).rev() {
        if tau[i] == 0.0 {
            continue;
        }
        let ni = n - k + i;
        for r in 0..mc {
            let mut w = c[r + ni * mc];
            for j in 0..ni {
                w += c[r + j * mc] * e[i + j * k];
            }
            let w = w * tau[i];
            c[r + ni * mc] -= w;
            for j in 0..ni {
                c[r + j * mc] -= w * e[i + j * k];
            }
        }
    }
}

/// `dormr2("L", "T", ...)` on the single column `x` of length `n`.
fn dormr2_lt(n: usize, k: usize, e: &[f64], tau: &[f64], x: &mut [f64]) {
    for i in 0..k {
        if tau[i] == 0.0 {
            continue;
        }
        let ni = n - k + i;
        let mut w = x[ni];
        for j in 0..ni {
            w += e[i + j * k] * x[j];
        }
        let w = w * tau[i];
        x[ni] -= w;
        for j in 0..ni {
            x[j] -= w * e[i + j * k];
        }
    }
}

/// Reusable buffers for one [`lsq`] call.
#[derive(Debug, Clone, Default)]
pub(crate) struct LsqWork {
    a: Vec<f64>,
    b: Vec<f64>,
    e: Vec<f64>,
    f: Vec<f64>,
    g: Vec<f64>,
    h: Vec<f64>,
    tau: Vec<f64>,
    a2: Vec<f64>,
    g2: Vec<f64>,
    wb: Vec<f64>,
    gmults: Vec<f64>,
    emults: Vec<f64>,
    qr_tau: Vec<f64>,
    ldp_a: Vec<f64>,
    ldp_b: Vec<f64>,
    ldp_y: Vec<f64>,
    nnls: NnlsWork,
}

fn zeroed(v: &mut Vec<f64>, n: usize) {
    v.clear();
    v.resize(n, 0.0);
}

/// Inputs to [`lsq`] that stay fixed over one call.
pub(crate) struct LsqInput<'a> {
    pub m: usize,
    pub meq: usize,
    pub n: usize,
    /// Weight of the slack variable when solving the augmented problem; `None` for the plain one.
    pub augment: Option<f64>,
    pub lf: &'a [f64],
    pub gradx: &'a [f64],
    /// Constraint normals, `m` x `n`, column-major.
    pub c: &'a [f64],
    pub d: &'a [f64],
}

/// The `lsq` routine. `xl`, `xu` and `x` must have room for `n + 1` values, `y` for
/// `m + 2 n + 2`. Returns the exit mode, where 1 means success.
pub(crate) fn lsq(
    input: &LsqInput<'_>,
    xl: &mut [f64],
    xu: &mut [f64],
    x: &mut [f64],
    y: &mut [f64],
    work: &mut LsqWork,
) -> i64 {
    let LsqInput {
        m,
        meq,
        n: orign,
        augment,
        lf,
        gradx,
        c,
        d,
    } = *input;
    let mineq = m - meq;
    let mut n = orign;
    let ld = if augment.is_some() { n + 1 } else { n };
    if augment.is_some() {
        x[n] = 1.0;
        xl[n] = 0.0;
        xu[n] = 1.0;
    }

    zeroed(&mut work.a, ld * ld);
    zeroed(&mut work.b, ld);

    let mut cursor = 0;
    for j in 0..n {
        let diag = lf[cursor].sqrt();
        cursor += 1;
        work.a[j + j * ld] = diag;
        for i in j + 1..n {
            work.a[j + i * ld] = lf[cursor] * diag;
            cursor += 1;
        }
    }

    work.b[..n].copy_from_slice(&gradx[..n]);
    // dtpsv("L", "N", "U", ...): forward substitution with the packed unit lower factor.
    let mut k = 0;
    for j in 0..n {
        let t = work.b[j];
        for i in j + 1..n {
            work.b[i] -= t * lf[k + i - j];
        }
        k += n - j;
    }
    cursor = 0;
    for i in 0..n {
        work.b[i] /= -lf[cursor].sqrt();
        cursor += n - i;
    }

    if let Some(weight) = augment {
        work.a[ld * ld - 1] = weight;
        n += 1;
    }

    zeroed(&mut work.e, n * meq);
    zeroed(&mut work.f, meq);
    if meq > 0 {
        for j in 0..orign {
            for i in 0..meq {
                work.e[i + j * meq] = c[i + j * m];
            }
        }
        if augment.is_some() {
            for i in 0..meq {
                work.e[i + (n - 1) * meq] = -d[i];
            }
        }
        for i in 0..meq {
            work.f[i] = -d[i];
        }
    }

    // Bounds become +I and -I rows of G; NaN marks an absent bound.
    let nancount = xl[..n]
        .iter()
        .chain(&xu[..n])
        .filter(|v| v.is_nan())
        .count();
    let mg = mineq + 2 * n - nancount;
    zeroed(&mut work.g, mg * n);
    zeroed(&mut work.h, mg);
    for i in 0..mineq {
        work.h[i] = -d[meq + i];
    }
    let mut nrow = mineq;
    for v in &xl[..n] {
        if !v.is_nan() {
            work.h[nrow] = *v;
            nrow += 1;
        }
    }
    for v in &xu[..n] {
        if !v.is_nan() {
            work.h[nrow] = -*v;
            nrow += 1;
        }
    }
    for j in 0..orign {
        for i in 0..mineq {
            work.g[i + j * mg] = c[meq + i + j * m];
        }
    }
    if augment.is_some() {
        for i in 0..mineq {
            work.g[i + orign * mg] = (-d[meq + i]).max(0.0);
        }
    }
    nrow = mineq;
    for i in 0..n {
        if !xl[i].is_nan() {
            work.g[nrow + i * mg] = 1.0;
            nrow += 1;
        }
    }
    for i in 0..n {
        if !xu[i].is_nan() {
            work.g[nrow + i * mg] = -1.0;
            nrow += 1;
        }
    }

    let mode = lsei(ld, meq, mg, n, x, work);

    if mode == 1 {
        y[..meq].copy_from_slice(&work.emults[..meq]);
        y[meq..meq + mineq].copy_from_slice(&work.gmults[..mineq]);
        for v in &mut y[m..m + 2 * n] {
            *v = f64::NAN;
        }
    }

    for i in 0..n {
        if !xl[i].is_nan() && x[i] < xl[i] {
            x[i] = xl[i];
        } else if !xu[i].is_nan() && x[i] > xu[i] {
            x[i] = xu[i];
        }
    }
    mode
}

/// `min |A x - b|` subject to `E x = f`, `G x >= h`, with the data in `work`.
fn lsei(ma: usize, me: usize, mg: usize, n: usize, x: &mut [f64], work: &mut LsqWork) -> i64 {
    x[..n].fill(0.0);
    zeroed(&mut work.gmults, mg);
    zeroed(&mut work.emults, me);
    if me > n {
        return 2;
    }
    let nvars = n - me;
    zeroed(&mut work.tau, me);
    dgerq2(me, n, &mut work.e, &mut work.tau);
    dormr2_rt(ma, n, me, &work.e, &work.tau, &mut work.a);
    dormr2_rt(mg, n, me, &work.e, &work.tau, &mut work.g);

    for i in 0..me {
        if !(work.e[i + (nvars + i) * me].abs() >= EPSMACH) {
            return 6;
        }
    }

    // Solve the upper-triangular R xe = f.
    x[nvars..n].copy_from_slice(&work.f[..me]);
    for j in (0..me).rev() {
        x[nvars + j] /= work.e[j + (nvars + j) * me];
        let t = x[nvars + j];
        for i in 0..j {
            x[nvars + i] -= t * work.e[i + (nvars + j) * me];
        }
    }

    let mut mode = 1;
    if me < n {
        zeroed(&mut work.wb, ma);
        work.wb.copy_from_slice(&work.b[..ma]);
        for j in 0..me {
            let t = x[nvars + j];
            for i in 0..ma {
                work.wb[i] -= t * work.a[i + (nvars + j) * ma];
            }
        }
        work.a2.clear();
        work.a2.extend_from_slice(&work.a[..ma * nvars]);
        work.g2.clear();
        work.g2.extend_from_slice(&work.g[..mg * nvars]);

        if mg == 0 {
            if !pivoted_lstsq(ma, nvars, work, x) {
                return 7;
            }
        } else {
            for j in 0..me {
                let t = x[nvars + j];
                for i in 0..mg {
                    work.h[i] -= t * work.g[i + (nvars + j) * mg];
                }
            }
            mode = lsi(ma, mg, nvars, x, work);
            if me == 0 || mode != 1 {
                return mode;
            }
        }
    }

    // Back to the original basis. b := A x - b.
    for (i, bi) in work.b.iter_mut().enumerate().take(ma) {
        let mut v = -*bi;
        for j in 0..n {
            v += work.a[i + j * ma] * x[j];
        }
        *bi = v;
    }
    // f := A1' b - G1' gmults
    for j in 0..me {
        let col = nvars + j;
        let mut v = 0.0;
        for i in 0..ma {
            v += work.a[i + col * ma] * work.b[i];
        }
        for i in 0..mg {
            v -= work.g[i + col * mg] * work.gmults[i];
        }
        work.f[j] = v;
    }
    dormr2_lt(n, me, &work.e, &work.tau, x);
    // Solve R' emults = f.
    work.emults[..me].copy_from_slice(&work.f[..me]);
    for j in 0..me {
        let mut t = work.emults[j];
        for i in 0..j {
            t -= work.e[i + (nvars + j) * me] * work.emults[i];
        }
        work.emults[j] = t / work.e[j + (nvars + j) * me];
    }
    mode
}

/// Stand-in for `dgelsy` on `a2 x = wb`. Returns false if rank deficient.
fn pivoted_lstsq(ma: usize, n: usize, work: &mut LsqWork, x: &mut [f64]) -> bool {
    let a = &mut work.a2;
    let b = &mut work.wb;
    let mut perm: Vec<usize> = (0..n).collect();
    let tol = EPSMACH.sqrt();
    let mut first = 0.0;
    for k in 0..n.min(ma) {
        let best = (k..n)
            .map(|j| (j, nrm2(&a[k + j * ma..ma + j * ma])))
            .fold((k, -1.0), |acc, cur| if cur.1 > acc.1 { cur } else { acc });
        if best.0 != k {
            for i in 0..ma {
                a.swap(i + k * ma, i + best.0 * ma);
            }
            perm.swap(k, best.0);
        }
        let (head, tail) = a[k + k * ma..ma + k * ma].split_at_mut(1);
        let t = dlarfg(&mut head[0], tail);
        let diag = head[0];
        if k == 0 {
            first = diag.abs();
        }
        if diag.abs() <= tol * first || diag == 0.0 {
            return false;
        }
        let (left, right) = a.split_at_mut((k + 1) * ma);
        let v = &left[k + 1 + k * ma..ma + k * ma];
        for j in 0..n - k - 1 {
            let col = &mut right[k + j * ma..ma + j * ma];
            let w = t * (col[0] + dot(v, &col[1..]));
            col[0] -= w;
            for (c, vi) in col[1..].iter_mut().zip(v) {
                *c -= w * vi;
            }
        }
        let w = t * (b[k] + dot(v, &b[k + 1..ma]));
        b[k] -= w;
        for (c, vi) in b[k + 1..ma].iter_mut().zip(v) {
            *c -= w * vi;
        }
    }
    if ma < n {
        return false;
    }
    for k in (0..n).rev() {
        let mut v = b[k];
        for j in k + 1..n {
            v -= a[k + j * ma] * b[j];
        }
        b[k] = v / a[k + k * ma];
    }
    for k in 0..n {
        x[perm[k]] = b[k];
    }
    true
}

/// `min |A x - b|` subject to `G x >= h`, with `a2`, `wb`, `g2`, `h` from `work`.
fn lsi(ma: usize, mg: usize, n: usize, x: &mut [f64], work: &mut LsqWork) -> i64 {
    let k = ma.min(n);
    zeroed(&mut work.qr_tau, k);
    dgeqr2(ma, n, &mut work.a2, &mut work.qr_tau);
    dorm2r_lt(ma, k, &work.a2, &work.qr_tau, &mut work.wb);

    for i in 0..k {
        if !(work.a2[i + i * ma].abs() >= EPSMACH) {
            return 5;
        }
    }

    // dtrsm("R", "U", "N", "N"): G := G * inv(R), column by column. As in the C code, this
    // assumes ma >= n, which holds here because A is square and n only shrinks.
    for j in 0..n {
        for l in 0..j {
            let t = work.a2[l + j * ma];
            if t != 0.0 {
                for i in 0..mg {
                    work.g2[i + j * mg] -= t * work.g2[i + l * mg];
                }
            }
        }
        let d = 1.0 / work.a2[j + j * ma];
        for i in 0..mg {
            work.g2[i + j * mg] *= d;
        }
    }
    // h := h - G b
    for j in 0..n {
        let t = work.wb[j];
        for i in 0..mg {
            work.h[i] -= t * work.g2[i + j * mg];
        }
    }

    let mode = ldp(mg, n, x, work);
    if mode != 1 {
        return mode;
    }

    for i in 0..n {
        x[i] += work.wb[i];
    }
    for j in (0..n).rev() {
        x[j] /= work.a2[j + j * ma];
        let t = x[j];
        for i in 0..j {
            x[i] -= t * work.a2[i + j * ma];
        }
    }
    1
}

/// `min |x|` subject to `G x >= h`, with `g2` and `h` from `work`; multipliers go to `gmults`.
fn ldp(m: usize, n: usize, x: &mut [f64], work: &mut LsqWork) -> i64 {
    if n == 0 {
        return 2;
    }
    x[..n].fill(0.0);
    if m == 0 {
        return 1;
    }
    let lda = n + 1;
    zeroed(&mut work.ldp_a, m * lda);
    zeroed(&mut work.ldp_b, lda);
    zeroed(&mut work.ldp_y, m);
    for j in 0..m {
        for i in 0..n {
            work.ldp_a[i + j * lda] = work.g2[j + i * m];
        }
        work.ldp_a[n + j * lda] = work.h[j];
    }
    work.ldp_b[n] = 1.0;

    let (rnorm, mode) = nnls_core(
        lda,
        m,
        &mut work.ldp_a,
        &mut work.ldp_b,
        &mut work.ldp_y,
        &mut work.nnls,
        3 * m,
    );
    if mode != 1 {
        return mode;
    }
    if rnorm <= 0.0 {
        return 4;
    }
    let fac = 1.0 - dot(&work.h[..m], &work.ldp_y);
    if !((1.0 + fac) - 1.0 > 0.0) {
        return 4;
    }
    let fac = 1.0 / fac;
    for i in 0..n {
        let mut v = 0.0;
        for j in 0..m {
            v += work.g2[j + i * m] * work.ldp_y[j];
        }
        x[i] = fac * v;
    }
    for i in 0..m {
        work.gmults[i] = fac * work.ldp_y[i];
    }
    1
}
