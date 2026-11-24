//! Goldfarb-Idnani dual active-set QP: a line-by-line port of `quadprog` 0.1.x (`solve.QP.c`,
//! `qr-update.c`, `linear-algebra.c`), which is the solver TPH calls.
//!
//! Solves `min 1/2 x'Gx - a'x` subject to `C1'x = b1`, `C2'x >= b2`. Matrices are column-major.
//! `factorized` input is not ported: TPH never uses it.

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum QpError {
    /// quadprog: `ValueError('constraints are inconsistent, no solution')`.
    #[error("constraints are inconsistent, no solution")]
    Infeasible,
    /// quadprog: `ValueError('matrix G is not positive definite')`.
    #[error("matrix G is not positive definite")]
    NotPositiveDefinite,
    #[error("QP dimensions do not match")]
    Dimensions,
    /// Not in quadprog, which has no limit: a guard so bad numerics cannot hang the planner.
    #[error("QP did not finish within {0} iterations")]
    IterationLimit(usize),
}

#[derive(Debug, Clone)]
pub struct QpSolution {
    pub x: Vec<f64>,
    /// Value of the objective at the solution.
    pub obj: f64,
    /// Unconstrained minimiser.
    pub x_unconstrained: Vec<f64>,
    /// `[constraints added, constraints dropped]`.
    pub iterations: [usize; 2],
    pub lagrangian: Vec<f64>,
    /// 1-based indices of the active constraints, as quadprog returns them.
    pub active: Vec<usize>,
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn axpy(a: f64, x: &[f64], y: &mut [f64]) {
    for (yi, xi) in y.iter_mut().zip(x) {
        *yi += a * xi;
    }
}

fn calculate_vsmall() -> f64 {
    let mut v = 1e-60f64;
    loop {
        v += v;
        if !(v * 0.1 + 1.0 <= 1.0 || v * 0.2 + 1.0 <= 1.0) {
            return v;
        }
    }
}

fn cholesky(n: usize, a: &mut [f64]) -> bool {
    for j in 0..n {
        for k in 0..j {
            let (left, right) = a.split_at_mut(j * n);
            let d = dot(&left[k * n..k * n + k], &right[..k]);
            right[k] = (right[k] - d) / left[k + k * n];
        }
        let col = &a[j * n..j * n + j];
        let s = a[j + j * n] - dot(col, col);
        if s <= 0.0 {
            return false;
        }
        a[j + j * n] = s.sqrt();
    }
    true
}

fn triangular_solve(n: usize, a: &[f64], b: &mut [f64]) {
    for k in (0..n).rev() {
        b[k] /= a[k + k * n];
        let bk = b[k];
        axpy(-bk, &a[k * n..k * n + k], &mut b[..k]);
    }
}

fn triangular_solve_transpose(n: usize, a: &[f64], b: &mut [f64]) {
    for k in 0..n {
        b[k] -= dot(&a[k * n..k * n + k], &b[..k]);
        b[k] /= a[k + k * n];
    }
}

fn triangular_invert(n: usize, a: &mut [f64]) {
    for k in 0..n {
        a[k + k * n] = 1.0 / a[k + k * n];
        let akk = a[k + k * n];
        for v in &mut a[k * n..k * n + k] {
            *v *= -akk;
        }
        for j in k + 1..n {
            let (left, right) = a.split_at_mut(j * n);
            let akj = right[k];
            axpy(akj, &left[k * n..k * n + k], &mut right[..k]);
            right[k] *= left[k + k * n];
        }
    }
}

/// `qr_insert`, with `r` the new active-set size.
fn qr_insert(n: usize, r: usize, a: &mut [f64], q: &mut [f64], rr: &mut [f64]) {
    let mut i = n;
    while i > r {
        i -= 1;
        if a[i] == 0.0 {
            continue;
        }
        let (left, right) = q.split_at_mut(i * n);
        let qa = &mut left[(i - 1) * n..];
        let qb = &mut right[..n];
        if a[i - 1] == 0.0 {
            a[i - 1] = a[i];
            qa.swap_with_slice(qb);
        } else {
            let mut h = a[i - 1].hypot(a[i]);
            if a[i - 1] < 0.0 {
                h = -h;
            }
            let gc = a[i - 1] / h;
            let gs = a[i] / h;
            let nu = a[i] / (a[i - 1] + h);
            a[i - 1] = h;
            for (x, y) in qa.iter_mut().zip(qb.iter_mut()) {
                let temp = gc * *x + gs * *y;
                *y = nu * (*x + temp) - *y;
                *x = temp;
            }
        }
    }
    let base = (r - 1) * r / 2;
    rr[base..base + r].copy_from_slice(&a[..r]);
}

/// `qr_delete`, with `col` the 1-based column dropped and `r` the old active-set size.
fn qr_delete(n: usize, r: usize, col: usize, q: &mut [f64], rr: &mut [f64]) {
    for i in col..r {
        let mut l = (i + 1) * (i + 2) / 2 - 1;
        if rr[l] == 0.0 {
            continue;
        }
        let (left, right) = q.split_at_mut(i * n);
        let qa = &mut left[(i - 1) * n..];
        let qb = &mut right[..n];
        if rr[l - 1] == 0.0 {
            for j in i + 1..=r {
                rr.swap(l - 1, l);
                l += j;
            }
            qa.swap_with_slice(qb);
        } else {
            let mut h = rr[l - 1].hypot(rr[l]);
            if rr[l - 1] < 0.0 {
                h = -h;
            }
            let gc = rr[l - 1] / h;
            let gs = rr[l] / h;
            let nu = rr[l] / (rr[l - 1] + h);
            for j in i + 1..=r {
                let temp = gc * rr[l - 1] + gs * rr[l];
                rr[l] = nu * (rr[l - 1] + temp) - rr[l];
                rr[l - 1] = temp;
                l += j;
            }
            for (x, y) in qa.iter_mut().zip(qb.iter_mut()) {
                let temp = gc * *x + gs * *y;
                *y = nu * (*x + temp) - *y;
                *x = temp;
            }
        }
        for j in 0..i {
            rr[(i - 1) * i / 2 + j] = rr[i * (i + 1) / 2 + j];
        }
    }
}

/// `quadprog.solve_qp(G, a, C, b, meq)`. `g` (n*n) and `c` (n*q) are column-major.
pub fn solve_qp(
    g: &[f64],
    a: &[f64],
    c: &[f64],
    b: &[f64],
    meq: usize,
) -> Result<QpSolution, QpError> {
    let n = a.len();
    let q = b.len();
    if g.len() != n * n || c.len() != n * q || meq > q {
        return Err(QpError::Dimensions);
    }
    let vsmall = calculate_vsmall();
    let r = n.min(q);
    let mut j = g.to_vec();
    let mut av = a.to_vec();
    let mut xv = a.to_vec();
    let mut dv = vec![0.0; n];
    let mut zv = vec![0.0; n];
    let mut rv = vec![0.0; r];
    let mut uv = vec![0.0; r];
    let mut rr = vec![0.0; r * (r + 1) / 2 + n + 1];
    let mut sv = vec![0.0; q];
    let mut iact = vec![0usize; q];
    let mut lagr = vec![0.0; q];

    if !cholesky(n, &mut j) {
        return Err(QpError::NotPositiveDefinite);
    }
    triangular_solve_transpose(n, &j, &mut xv);
    triangular_solve(n, &j, &mut xv);
    triangular_invert(n, &mut j);
    for col in 0..n {
        for row in col + 1..n {
            j[row + col * n] = 0.0;
        }
    }
    let mut obj = -dot(&av, &xv) / 2.0;
    av.copy_from_slice(&xv);

    let nbv: Vec<f64> = (0..q)
        .map(|i| {
            let col = &c[i * n..(i + 1) * n];
            dot(col, col).sqrt()
        })
        .collect();

    let mut nact = 0usize;
    let mut iter_full = 1usize;
    let mut iter_partial = 0usize;
    // quadprog has no limit. Each step adds a violated constraint or drops one, so this bound is far
    // above anything a healthy problem needs.
    let limit = 50 * (n + q) + 1000;

    loop {
        if iter_full + iter_partial > limit {
            return Err(QpError::IterationLimit(limit));
        }
        for i in 0..q {
            let temp = dot(&xv, &c[i * n..(i + 1) * n]) - b[i];
            sv[i] = if temp.abs() < vsmall { 0.0 } else { temp };
        }
        for &act in &iact[..nact] {
            sv[act - 1] = 0.0;
        }
        let mut iadd = 0usize;
        let mut max_violation = 0.0f64;
        for i in 0..q {
            if sv[i] < -max_violation * nbv[i] {
                iadd = i + 1;
                max_violation = -sv[i] / nbv[i];
            } else if i < meq && sv[i] > max_violation * nbv[i] {
                iadd = i + 1;
                max_violation = sv[i] / nbv[i];
            }
        }
        if iadd == 0 {
            for i in 0..nact {
                lagr[iact[i] - 1] = uv[i];
            }
            return Ok(QpSolution {
                x: xv,
                obj,
                x_unconstrained: av,
                iterations: [iter_full, iter_partial],
                lagrangian: lagr,
                active: iact[..nact].to_vec(),
            });
        }
        let col_add = &c[(iadd - 1) * n..iadd * n];
        let mut slack = sv[iadd - 1];
        let reverse_step = slack > 0.0;
        let mut u = 0.0f64;

        loop {
            if iter_full + iter_partial > limit {
                return Err(QpError::IterationLimit(limit));
            }
            for i in 0..n {
                dv[i] = dot(&j[i * n..(i + 1) * n], col_add);
            }
            zv.iter_mut().for_each(|v| *v = 0.0);
            for col in nact..n {
                axpy(dv[col], &j[col * n..(col + 1) * n], &mut zv);
            }
            rv[..nact].copy_from_slice(&dv[..nact]);
            for i in (0..nact).rev() {
                rv[i] /= rr[(i + 1) * (i + 2) / 2 - 1];
                let ri = rv[i];
                let base = i * (i + 1) / 2;
                axpy(-ri, &rr[base..base + i], &mut rv[..i]);
            }

            let mut t1: Option<f64> = None;
            let mut idel = 0usize;
            for i in 0..nact {
                if iact[i] > meq
                    && ((!reverse_step && rv[i] > 0.0) || (reverse_step && rv[i] < 0.0))
                {
                    let temp = uv[i] / rv[i].abs();
                    if t1.is_none_or(|t| temp < t) {
                        t1 = Some(temp);
                        idel = i + 1;
                    }
                }
            }

            let t2inf = dot(&zv, &zv).abs() <= vsmall;
            let (mut t2, mut ztn) = (0.0, 0.0);
            if !t2inf {
                ztn = dot(&zv, col_add);
                t2 = slack.abs() / ztn;
            }
            if t1.is_none() && t2inf {
                return Err(QpError::Infeasible);
            }
            let full_step = !t2inf && t1.is_none_or(|t| t >= t2);
            let step_length = if full_step { t2 } else { t1.unwrap_or(0.0) };
            let step = if reverse_step {
                -step_length
            } else {
                step_length
            };

            if !t2inf {
                axpy(step, &zv, &mut xv);
                obj += step * ztn * (step / 2.0 + u);
            }
            axpy(-step, &rv[..nact], &mut uv[..nact]);
            u += step;

            if full_step {
                break;
            }

            qr_delete(n, nact, idel, &mut j, &mut rr);
            for i in idel..nact {
                uv[i - 1] = uv[i];
                iact[i - 1] = iact[i];
            }
            uv[nact - 1] = 0.0;
            iact[nact - 1] = 0;
            nact -= 1;

            if !t2inf {
                slack = dot(&xv, col_add) - b[iadd - 1];
            }
            iter_partial += 1;
        }

        nact += 1;
        uv[nact - 1] = u;
        iact[nact - 1] = iadd;
        qr_insert(n, nact, &mut dv, &mut j, &mut rr);
        iter_full += 1;
    }
}
