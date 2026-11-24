//! FITPACK's periodic parametric smoothing spline (`clocur`/`fpclos`) and `splev`, ported from the Fortran
//! that backs `scipy.interpolate.splprep(..., per=1)` / `splev`.
//!
//! Only what `tph.spline_approximation` reaches is ported: `iopt = 0` (no restart, no user knots), `s > 0`,
//! two dimensions. Indices stay 1-based and signed so the code can be read next to `fpclos.f`.

// The loops stay in the Fortran's form so they can be compared with it line by line.
#![allow(clippy::explicit_counter_loop, clippy::needless_range_loop)]

use std::ops::{Index, IndexMut};

/// Fortran column-major 2-D array with 1-based indices.
struct F2 {
    d: Vec<f64>,
    nrow: isize,
}

impl F2 {
    fn new(nrow: isize, ncol: isize) -> Self {
        Self {
            d: vec![0.0; (nrow * ncol) as usize],
            nrow,
        }
    }
}

impl Index<(isize, isize)> for F2 {
    type Output = f64;
    #[inline]
    fn index(&self, (i, j): (isize, isize)) -> &f64 {
        &self.d[((i - 1) + (j - 1) * self.nrow) as usize]
    }
}

impl IndexMut<(isize, isize)> for F2 {
    #[inline]
    fn index_mut(&mut self, (i, j): (isize, isize)) -> &mut f64 {
        &mut self.d[((i - 1) + (j - 1) * self.nrow) as usize]
    }
}

/// Fortran 1-based vector.
struct F1(Vec<f64>);

impl F1 {
    fn new(n: isize) -> Self {
        Self(vec![0.0; n as usize + 1])
    }
}

impl Index<isize> for F1 {
    type Output = f64;
    #[inline]
    fn index(&self, i: isize) -> &f64 {
        &self.0[i as usize]
    }
}

impl IndexMut<isize> for F1 {
    #[inline]
    fn index_mut(&mut self, i: isize) -> &mut f64 {
        &mut self.0[i as usize]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, thiserror::Error)]
pub enum FitpackError {
    /// FITPACK `ier = 10`: invalid input (for example repeated consecutive points).
    #[error("invalid input data for the spline fit (FITPACK ier=10)")]
    InvalidInput,
    #[error("s = 0 (interpolating spline) is not ported; reg_smooth_opts.s_reg must be positive")]
    InterpolationNotPorted,
}

/// B-spline curve in the plane, in the form `splprep` returns.
#[derive(Debug, Clone)]
pub struct Tck {
    /// Knots, 0-based, length `n`.
    pub t: Vec<f64>,
    pub cx: Vec<f64>,
    pub cy: Vec<f64>,
    pub k: usize,
    /// Weighted sum of squared residuals.
    pub fp: f64,
    /// FITPACK return code. 1, 2 and 3 only make scipy warn, so they do not stop the fit here either.
    pub ier: i32,
    /// Parameter value of each input point.
    pub u: Vec<f64>,
}

#[inline]
fn fpgivs(piv: f64, ww: &mut f64) -> (f64, f64) {
    let store = piv.abs();
    let dd = if store >= *ww {
        store * (1.0 + (*ww / piv).powi(2)).sqrt()
    } else {
        *ww * (1.0 + (piv / *ww).powi(2)).sqrt()
    };
    let cos = *ww / dd;
    let sin = piv / dd;
    *ww = dd;
    (cos, sin)
}

/// Returns the new `(a, b)`.
#[inline]
fn fprota(cos: f64, sin: f64, a: f64, b: f64) -> (f64, f64) {
    (cos * a - sin * b, cos * b + sin * a)
}

/// `h` receives the k+1 non-zero B-splines at `x`. `t` is 1-based, `h[0]` holds h(1).
#[inline]
fn fpbspl(t: &F1, k: isize, x: f64, l: isize, h: &mut [f64; 20]) {
    let mut hh = [0.0; 19];
    h[0] = 1.0;
    for j in 1..=k {
        for i in 1..=j {
            hh[(i - 1) as usize] = h[(i - 1) as usize];
        }
        h[0] = 0.0;
        for i in 1..=j {
            let li = l + i;
            let lj = li - j;
            if t[li] != t[lj] {
                let f = hh[(i - 1) as usize] / (t[li] - t[lj]);
                h[(i - 1) as usize] += f * (t[li] - x);
                h[i as usize] = f * (x - t[lj]);
            } else {
                h[i as usize] = 0.0;
            }
        }
    }
}

fn fpdisc(t: &F1, n: isize, k2: isize, b: &mut F2) {
    let mut h = [0.0; 13];
    let k1 = k2 - 1;
    let k = k1 - 1;
    let nk1 = n - k1;
    let nrint = nk1 - k;
    let an = nrint as f64;
    let fac = an / (t[nk1 + 1] - t[k1]);
    for l in k2..=nk1 {
        let lmk = l - k1;
        for j in 1..=k1 {
            let ik = j + k1;
            let lj = l + j;
            let lk = lj - k2;
            h[j as usize] = t[l] - t[lk];
            h[ik as usize] = t[l] - t[lj];
        }
        let mut lp = lmk;
        for j in 1..=k2 {
            let mut jk = j;
            let mut prod = h[j as usize];
            for _ in 1..=k {
                jk += 1;
                prod = prod * h[jk as usize] * fac;
            }
            let lk = lp + k1;
            b[(lmk, j)] = (t[lk] - t[lp]) / prod;
            lp += 1;
        }
    }
}

/// `z` and `c` are 1-based views starting at the `offset` of the caller. Fortran calls this with `z` and
/// `c` aliased in the second phase, which is safe because each `z(i)` is read before `c(i)` is written;
/// taking a copy of `z` here has the same effect.
fn fpbacp(a: &F2, b: &F2, z: &[f64], n: isize, k: isize, c: &mut [f64]) {
    let cat = |i: isize| (i - 1) as usize;
    let n2 = n - k;
    let mut l = n;
    for i in 1..=k {
        let mut store = z[cat(l)];
        let j = k + 2 - i;
        if i != 1 {
            let mut l0 = l;
            for l1 in j..=k {
                l0 += 1;
                store -= c[cat(l0)] * b[(l, l1)];
            }
        }
        c[cat(l)] = store / b[(l, j - 1)];
        l -= 1;
        if l == 0 {
            return;
        }
    }
    for i in 1..=n2 {
        let mut store = z[cat(i)];
        let mut l = n2;
        for j in 1..=k {
            l += 1;
            store -= c[cat(l)] * b[(i, j)];
        }
        c[cat(i)] = store;
    }
    let mut i = n2;
    c[cat(i)] /= a[(i, 1)];
    if i == 1 {
        return;
    }
    for j in 2..=n2 {
        i -= 1;
        let mut store = c[cat(i)];
        let i1 = if j <= k { j - 1 } else { k };
        let mut l = i;
        for l0 in 1..=i1 {
            l += 1;
            store -= c[cat(l)] * a[(i, l0 + 1)];
        }
        c[cat(i)] = store / a[(i, 1)];
    }
}

fn fprati(p1: &mut f64, f1: &mut f64, p2: f64, f2: f64, p3: &mut f64, f3: &mut f64) -> f64 {
    let p = if *p3 > 0.0 {
        let h1 = *f1 * (f2 - *f3);
        let h2 = f2 * (*f3 - *f1);
        let h3 = *f3 * (*f1 - f2);
        -(*p1 * p2 * h3 + p2 * *p3 * h1 + *p3 * *p1 * h2) / (*p1 * h1 + p2 * h2 + *p3 * h3)
    } else {
        (*p1 * (*f1 - *f3) * f2 - p2 * (f2 - *f3) * *f1) / ((*f1 - f2) * *f3)
    };
    if f2 < 0.0 {
        *p3 = p2;
        *f3 = f2;
    } else {
        *p1 = p2;
        *f1 = f2;
    }
    p
}

#[allow(clippy::too_many_arguments)]
fn fpknot(
    x: &F1,
    t: &mut F1,
    n: &mut isize,
    fpint: &mut F1,
    nrdata: &mut [isize],
    nrint: &mut isize,
    istart: isize,
) {
    let k = (*n - *nrint - 1) / 2;
    let mut fpmax = 0.0;
    let mut jbegin = istart;
    let mut found = false;
    let (mut number, mut maxpt, mut maxbeg) = (0, 0, 0);
    for j in 1..=*nrint {
        let jpoint = nrdata[j as usize];
        if !(fpmax >= fpint[j] || jpoint == 0) {
            found = true;
            fpmax = fpint[j];
            number = j;
            maxpt = jpoint;
            maxbeg = jbegin;
        }
        jbegin += jpoint + 1;
    }
    if found {
        let ihalf = maxpt / 2 + 1;
        let nrx = maxbeg + ihalf;
        let next = number + 1;
        if next <= *nrint {
            for j in next..=*nrint {
                let jj = next + *nrint - j;
                fpint[jj + 1] = fpint[jj];
                nrdata[(jj + 1) as usize] = nrdata[jj as usize];
                let jk = jj + k;
                t[jk + 1] = t[jk];
            }
        }
        nrdata[number as usize] = ihalf - 1;
        nrdata[next as usize] = maxpt - ihalf;
        let am = maxpt as f64;
        let an = nrdata[number as usize] as f64;
        fpint[number] = fpmax * an / am;
        let an = nrdata[next as usize] as f64;
        fpint[next] = fpmax * an / am;
        let jk = next + k;
        t[jk] = x[nrx];
    }
    *n += 1;
    *nrint += 1;
}

/// `splprep([x, y], k=k, s=s, per=1)` for a closed polyline: `pts[0]` must equal `pts[last]`.
pub fn splprep_periodic(pts: &[[f64; 2]], k: usize, s: f64) -> Result<Tck, FitpackError> {
    let m = pts.len() as isize;
    let kk = k as isize;
    let k1 = kk + 1;
    let k2 = k1 + 1;
    let nmin = 2 * k1;
    let nest = (m + 2 * kk).max(2 * kk + 3);
    if !(1..=5).contains(&k) || m < 2 || nest < nmin || m <= kk {
        return Err(FitpackError::InvalidInput);
    }
    if s < 0.0 {
        return Err(FitpackError::InvalidInput);
    }
    if s == 0.0 {
        return Err(FitpackError::InterpolationNotPorted);
    }
    if pts[0] != pts[pts.len() - 1] {
        return Err(FitpackError::InvalidInput);
    }
    let idim = 2isize;
    let ncc = nest * idim;
    // clocur: chord-length parameter values.
    let mut u = F1::new(m);
    u[1] = 0.0;
    for i in 2..=m {
        let (a, b) = (pts[(i - 2) as usize], pts[(i - 1) as usize]);
        let dist = (b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2);
        u[i] = u[i - 1] + dist.sqrt();
    }
    if u[m] <= 0.0 {
        return Err(FitpackError::InvalidInput);
    }
    let um = u[m];
    for i in 2..=m {
        u[i] /= um;
    }
    u[m] = 1.0;
    for i in 1..m {
        if u[i] >= u[i + 1] {
            return Err(FitpackError::InvalidInput);
        }
    }
    // Interleaved [x1, y1, x2, y2, ...], 1-based. All weights are one.
    let mut x = F1::new(m * idim);
    for (i, p) in pts.iter().enumerate() {
        x[2 * i as isize + 1] = p[0];
        x[2 * i as isize + 2] = p[1];
    }
    let w = 1.0f64;

    // fpclos. FITPACK's literals carry no kind suffix, so they are single precision when compiled as
    // written; the parity test against scipy is what pins these values down.
    let tol: f64 = FP_TOL;
    let (con1, con9, con4, half): (f64, f64, f64, f64) = (FP_CON1, FP_CON9, FP_CON4, 0.5);
    let m1 = m - 1;
    let per = u[m] - u[1];
    let acc = tol * s;
    let nmax = m + 2 * kk;

    let mut t = F1::new(nest);
    let mut c = F1::new(ncc);
    let mut z = F1::new(ncc);
    let mut fpint = F1::new(nest);
    let mut nrdata = vec![0isize; nest as usize + 2];
    let mut a1 = F2::new(nest, k1);
    let mut a2 = F2::new(nest, kk);
    let mut b = F2::new(nest, k2);
    let mut g1 = F2::new(nest, k2);
    let mut g2 = F2::new(nest, k1);
    let mut q = F2::new(m, k1);
    let mut h = [0.0f64; 20];
    let mut h1 = [0.0f64; 8];
    let mut h2 = [0.0f64; 7];
    let mut xi = [0.0f64; 11];

    let mut ier = 0i32;
    let mut fp = 0.0f64;

    // Label 35.
    let mut fp0 = 0.0f64;
    let mut d1 = 0.0f64;
    z[1] = 0.0;
    z[2] = 0.0;
    let mut jj = 0;
    for _it in 1..=m1 {
        let (cos, sin) = fpgivs(w, &mut d1);
        for j in 1..=idim {
            jj += 1;
            let mut fac = w * x[jj];
            let (fa, zj) = fprota(cos, sin, fac, z[j]);
            fac = fa;
            z[j] = zj;
            fp0 += fac * fac;
        }
    }
    z[1] /= d1;
    z[2] /= d1;
    let mut fpms = fp0 - s;

    let mut n: isize;
    if fpms < acc || nmax == nmin {
        // Label 640: the least-squares constant already meets s.
        ier = -2;
        for i in 1..=k1 {
            t[i] = u[1] - (k1 - i) as f64 * per;
            t[i + k1] = u[m] + (i - 1) as f64 * per;
        }
        n = nmin;
        let mut j1 = 0;
        for j in 1..=idim {
            let fac = z[j];
            let mut j2 = j1;
            for _ in 1..=k1 {
                j2 += 1;
                c[j2] = fac;
            }
            j1 += n;
        }
        fp = fp0;
        return Ok(finish(&t, &c, n, kk, fp, ier, &u, m));
    }
    let mut fpold = fp0;
    let mut nplus: isize = 1;
    n = nmin + 1;
    let mm = (m + 1) / 2;
    t[k2] = u[mm];
    nrdata[1] = mm - 2;
    nrdata[2] = m1 - mm;

    let (mut n7, mut n10);
    'restart: loop {
        n7 = 0;
        n10 = 0;
        // Label 50: `do 340 iter = 1, m`.
        for _iter in 1..=m {
            let mut nrint = n - nmin + 1;
            t[k1] = u[1];
            let nk1 = n - k1;
            let nk2 = nk1 + 1;
            t[nk2] = u[m];
            for j in 1..=kk {
                let (i1, i2, j1, j2) = (nk2 + j, nk2 - j, k1 + j, k1 - j);
                t[i1] = t[j1] + per;
                t[j2] = t[i2] - per;
            }
            for i in 1..=ncc {
                z[i] = 0.0;
            }
            for i in 1..=nk1 {
                for j in 1..=k1 {
                    a1[(i, j)] = 0.0;
                }
            }
            n7 = nk1 - kk;
            n10 = n7 - kk;
            let mut jper = false;
            fp = 0.0;
            let mut l = k1;
            let mut jj = 0;
            for it in 1..=m1 {
                let ui = u[it];
                let wi = w;
                for j in 1..=idim {
                    jj += 1;
                    xi[j as usize] = x[jj] * wi;
                }
                while ui >= t[l + 1] {
                    l += 1;
                }
                fpbspl(&t, kk, ui, l, &mut h);
                for i in 1..=k1 {
                    q[(it, i)] = h[(i - 1) as usize];
                    h[(i - 1) as usize] *= wi;
                }
                let l5 = l - k1;
                if l5 < n10 {
                    // Label 285: observation does not touch the periodic part.
                    let mut j = l5;
                    let mut i = 1;
                    while i <= k1 {
                        j += 1;
                        let piv = h[(i - 1) as usize];
                        if piv != 0.0 {
                            let (cos, sin) = fpgivs(piv, &mut a1[(j, 1)]);
                            let mut j1 = j;
                            for j2 in 1..=idim {
                                let (a, bb) = fprota(cos, sin, xi[j2 as usize], z[j1]);
                                xi[j2 as usize] = a;
                                z[j1] = bb;
                                j1 += n;
                            }
                            if i == k1 {
                                break;
                            }
                            let mut i2 = 1;
                            for i1 in (i + 1)..=k1 {
                                i2 += 1;
                                let (a, bb) = fprota(cos, sin, h[(i1 - 1) as usize], a1[(j, i2)]);
                                h[(i1 - 1) as usize] = a;
                                a1[(j, i2)] = bb;
                            }
                        }
                        i += 1;
                    }
                    for j2 in 1..=idim {
                        fp += xi[j2 as usize].powi(2);
                    }
                    continue;
                }
                if !jper {
                    for i in 1..=n7 {
                        for j in 1..=kk {
                            a2[(i, j)] = 0.0;
                        }
                    }
                    let mut jk = n10 + 1;
                    for i in 1..=kk {
                        let mut ik = jk;
                        for j in 1..=k1 {
                            if ik <= 0 {
                                break;
                            }
                            a2[(ik, i)] = a1[(ik, j)];
                            ik -= 1;
                        }
                        jk += 1;
                    }
                    jper = true;
                }
                // Label 160.
                for i in 1..=kk {
                    h1[i as usize] = 0.0;
                    h2[i as usize] = 0.0;
                }
                h1[k1 as usize] = 0.0;
                let mut j = l5 - n10;
                for i in 1..=k1 {
                    j += 1;
                    let mut l0 = j;
                    loop {
                        let l1 = l0 - kk;
                        if l1 <= 0 {
                            h2[l0 as usize] += h[(i - 1) as usize];
                            break;
                        }
                        if l1 <= n10 {
                            h1[l1 as usize] = h[(i - 1) as usize];
                            break;
                        }
                        l0 = l1 - n10;
                    }
                }
                if n10 > 0 {
                    for j in 1..=n10 {
                        let piv = h1[1];
                        if piv == 0.0 {
                            for i in 1..=kk {
                                h1[i as usize] = h1[(i + 1) as usize];
                            }
                            h1[k1 as usize] = 0.0;
                            continue;
                        }
                        let (cos, sin) = fpgivs(piv, &mut a1[(j, 1)]);
                        let mut j1 = j;
                        for j2 in 1..=idim {
                            let (a, bb) = fprota(cos, sin, xi[j2 as usize], z[j1]);
                            xi[j2 as usize] = a;
                            z[j1] = bb;
                            j1 += n;
                        }
                        for i in 1..=kk {
                            let (a, bb) = fprota(cos, sin, h2[i as usize], a2[(j, i)]);
                            h2[i as usize] = a;
                            a2[(j, i)] = bb;
                        }
                        if j == n10 {
                            break;
                        }
                        let i2 = (n10 - j).min(kk);
                        let mut i1 = 1;
                        for i in 1..=i2 {
                            i1 = i + 1;
                            let (a, bb) = fprota(cos, sin, h1[i1 as usize], a1[(j, i1)]);
                            h1[i1 as usize] = a;
                            a1[(j, i1)] = bb;
                            h1[i as usize] = h1[i1 as usize];
                        }
                        h1[i1 as usize] = 0.0;
                    }
                }
                // Label 250.
                for j in 1..=kk {
                    let ij = n10 + j;
                    if ij <= 0 {
                        continue;
                    }
                    let piv = h2[j as usize];
                    if piv == 0.0 {
                        continue;
                    }
                    let (cos, sin) = fpgivs(piv, &mut a2[(ij, j)]);
                    let mut j1 = ij;
                    for j2 in 1..=idim {
                        let (a, bb) = fprota(cos, sin, xi[j2 as usize], z[j1]);
                        xi[j2 as usize] = a;
                        z[j1] = bb;
                        j1 += n;
                    }
                    if j == kk {
                        break;
                    }
                    for i in (j + 1)..=kk {
                        let (a, bb) = fprota(cos, sin, h2[i as usize], a2[(ij, i)]);
                        h2[i as usize] = a;
                        a2[(ij, i)] = bb;
                    }
                }
                for j2 in 1..=idim {
                    fp += xi[j2 as usize].powi(2);
                }
            }
            fpint[n] = fp0;
            fpint[n - 1] = fpold;
            nrdata[n as usize] = nplus;
            let mut j1 = 1;
            for _ in 1..=idim {
                let start = j1 as usize;
                fpbacp(&a1, &a2, &z.0[start..], n7, kk, &mut c.0[start..]);
                j1 += n;
            }
            for i in 1..=kk {
                let mut j1 = i;
                for _ in 1..=idim {
                    let j2 = j1 + n7;
                    c[j2] = c[j1];
                    j1 += n;
                }
            }
            fpms = fp - s;
            if fpms.abs() < acc {
                return Ok(finish(&t, &c, n, kk, fp, ier, &u, m));
            }
            if fpms < 0.0 {
                break;
            }
            if n == nmax {
                ier = -1;
                return Ok(finish(&t, &c, n, kk, fp, ier, &u, m));
            }
            if n == nest {
                ier = 1;
                return Ok(finish(&t, &c, n, kk, fp, ier, &u, m));
            }
            let mut npl1 = nplus * 2;
            let rn = nplus as f64;
            if fpold - fp > acc {
                npl1 = (rn * fpms / (fpold - fp)) as isize;
            }
            nplus = (nplus * 2).min(npl1.max(nplus / 2).max(1));
            fpold = fp;
            let mut fpart = 0.0;
            let mut i = 1;
            let mut l = k1;
            let mut jj = 0;
            let mut new = false;
            for it in 1..=m1 {
                if u[it] >= t[l] {
                    new = true;
                    l += 1;
                }
                let mut term = 0.0;
                let mut l0 = l - k2;
                for _ in 1..=idim {
                    let mut fac = 0.0;
                    let mut j1 = l0;
                    for j in 1..=k1 {
                        j1 += 1;
                        fac += c[j1] * q[(it, j)];
                    }
                    jj += 1;
                    term += (w * (fac - x[jj])).powi(2);
                    l0 += n;
                }
                fpart += term;
                if new {
                    if l > k2 {
                        let store = term * half;
                        fpint[i] = fpart - store;
                        i += 1;
                        fpart = store;
                    } else {
                        fpint[nrint] = term;
                    }
                    new = false;
                }
            }
            fpint[nrint] += fpart;
            for _ in 1..=nplus {
                fpknot(&u, &mut t, &mut n, &mut fpint, &mut nrdata, &mut nrint, 1);
                if n == nmax {
                    // Label 5: fall back to the knots of the interpolating spline, then restart at 50.
                    if kk % 2 == 0 {
                        for i in 2..=m1 {
                            t[i + kk] = (u[i] + u[i - 1]) * half;
                        }
                    } else {
                        for i in 2..=m1 {
                            t[i + kk] = u[i];
                        }
                    }
                    continue 'restart;
                }
                if n == nest {
                    break;
                }
            }
        }
        break;
    }

    // Label 350: find the smoothing parameter p.
    fpdisc(&t, n, k2, &mut b);
    let mut p1 = 0.0f64;
    let mut f1 = fp0 - s;
    let mut p3 = -1.0f64;
    let mut f3 = fpms;
    let n11 = n10 - 1;
    let n8 = n7 - 1;
    let mut p = 0.0f64;
    let mut l = n7;
    let mut hit_zero = false;
    for i in 1..=kk {
        let j = kk + 1 - i;
        p += a2[(l, j)];
        l -= 1;
        if l == 0 {
            hit_zero = true;
            break;
        }
    }
    if !hit_zero {
        for i in 1..=n10 {
            p += a1[(i, 1)];
        }
    }
    let rn = n7 as f64;
    p = rn / p;
    let (mut ich1, mut ich3) = (false, false);
    let maxit = 20;
    for iter in 1..=maxit {
        let pinv = 1.0 / p;
        for i in 1..=ncc {
            c[i] = z[i];
        }
        for i in 1..=n7 {
            g1[(i, k1)] = a1[(i, k1)];
            g1[(i, k2)] = 0.0;
            g2[(i, 1)] = 0.0;
            for j in 1..=kk {
                g1[(i, j)] = a1[(i, j)];
                g2[(i, j + 1)] = a2[(i, j)];
            }
        }
        let mut l = n10;
        for j in 1..=k1 {
            if l <= 0 {
                break;
            }
            g2[(l, 1)] = a1[(l, j)];
            l -= 1;
        }
        for it in 1..=n8 {
            for j in 1..=idim {
                xi[j as usize] = 0.0;
            }
            for i in 1..=k1 {
                h1[i as usize] = 0.0;
                h2[i as usize] = 0.0;
            }
            h1[k2 as usize] = 0.0;
            let mut do_470 = true;
            let l;
            if it > n11 {
                // Label 420.
                l = 1;
                let mut i = it - n10;
                for j in 1..=k2 {
                    i += 1;
                    let mut l0 = i;
                    loop {
                        let l1 = l0 - k1;
                        if l1 <= 0 {
                            h2[l0 as usize] += b[(it, j)] * pinv;
                            break;
                        }
                        if l1 <= n11 {
                            h1[l1 as usize] = b[(it, j)] * pinv;
                            break;
                        }
                        l0 = l1 - n11;
                    }
                }
                if n11 <= 0 {
                    do_470 = false;
                }
            } else {
                l = it;
                let mut l0 = it;
                let mut split_at = None;
                for j in 1..=k2 {
                    if l0 == n10 {
                        split_at = Some(j);
                        break;
                    }
                    h1[j as usize] = b[(it, j)] * pinv;
                    l0 += 1;
                }
                if let Some(j) = split_at {
                    let mut l0 = 1;
                    for l1 in j..=k2 {
                        h2[l0 as usize] = b[(it, l1)] * pinv;
                        l0 += 1;
                    }
                }
            }
            if do_470 {
                let mut j = l;
                while j <= n11 {
                    let piv = h1[1];
                    let (cos, sin) = fpgivs(piv, &mut g1[(j, 1)]);
                    let mut j1 = j;
                    for j2 in 1..=idim {
                        let (a, bb) = fprota(cos, sin, xi[j2 as usize], c[j1]);
                        xi[j2 as usize] = a;
                        c[j1] = bb;
                        j1 += n;
                    }
                    for i in 1..=k1 {
                        let (a, bb) = fprota(cos, sin, h2[i as usize], g2[(j, i)]);
                        h2[i as usize] = a;
                        g2[(j, i)] = bb;
                    }
                    if j == n11 {
                        break;
                    }
                    let i2 = (n11 - j).min(k1);
                    let mut i1 = 1;
                    for i in 1..=i2 {
                        i1 = i + 1;
                        let (a, bb) = fprota(cos, sin, h1[i1 as usize], g1[(j, i1)]);
                        h1[i1 as usize] = a;
                        g1[(j, i1)] = bb;
                        h1[i as usize] = h1[i1 as usize];
                    }
                    h1[i1 as usize] = 0.0;
                    j += 1;
                }
            }
            // Label 510.
            for j in 1..=k1 {
                let ij = n11 + j;
                if ij <= 0 {
                    continue;
                }
                let piv = h2[j as usize];
                let (cos, sin) = fpgivs(piv, &mut g2[(ij, j)]);
                let mut j1 = ij;
                for j2 in 1..=idim {
                    let (a, bb) = fprota(cos, sin, xi[j2 as usize], c[j1]);
                    xi[j2 as usize] = a;
                    c[j1] = bb;
                    j1 += n;
                }
                if j == k1 {
                    break;
                }
                for i in (j + 1)..=k1 {
                    let (a, bb) = fprota(cos, sin, h2[i as usize], g2[(ij, i)]);
                    h2[i as usize] = a;
                    g2[(ij, i)] = bb;
                }
            }
        }
        let mut j1 = 1;
        for _ in 1..=idim {
            let start = j1 as usize;
            let rhs: Vec<f64> = c.0[start..start + n7 as usize].to_vec();
            fpbacp(&g1, &g2, &rhs, n7, k1, &mut c.0[start..]);
            j1 += n;
        }
        for i in 1..=kk {
            let mut j1 = i;
            for _ in 1..=idim {
                let j2 = j1 + n7;
                c[j2] = c[j1];
                j1 += n;
            }
        }
        fp = 0.0;
        let mut l = k1;
        let mut jj = 0;
        for it in 1..=m1 {
            if u[it] >= t[l] {
                l += 1;
            }
            let mut l0 = l - k2;
            let mut term = 0.0;
            for _ in 1..=idim {
                let mut fac = 0.0;
                let mut j1 = l0;
                for j in 1..=k1 {
                    j1 += 1;
                    fac += c[j1] * q[(it, j)];
                }
                jj += 1;
                term += (fac - x[jj]).powi(2);
                l0 += n;
            }
            fp += term * w * w;
        }
        fpms = fp - s;
        if fpms.abs() < acc {
            break;
        }
        if iter == maxit {
            ier = 3;
            break;
        }
        let p2 = p;
        let f2 = fpms;
        if !ich3 {
            if f2 - f3 <= acc {
                p3 = p2;
                f3 = f2;
                p *= con4;
                if p <= p1 {
                    p = p1 * con9 + p2 * con1;
                }
                continue;
            }
            if f2 < 0.0 {
                ich3 = true;
            }
        }
        if !ich1 {
            if f1 - f2 <= acc {
                p1 = p2;
                f1 = f2;
                p /= con4;
                if p3 < 0.0 {
                    continue;
                }
                if p >= p3 {
                    p = p2 * con1 + p3 * con9;
                }
                continue;
            }
            if f2 > 0.0 {
                ich1 = true;
            }
        }
        if f2 >= f1 || f2 <= f3 {
            ier = 2;
            break;
        }
        p = fprati(&mut p1, &mut f1, p2, f2, &mut p3, &mut f3);
    }
    Ok(finish(&t, &c, n, kk, fp, ier, &u, m))
}

const FP_TOL: f64 = 0.1e-02;
const FP_CON1: f64 = 0.1;
const FP_CON9: f64 = 0.9;
const FP_CON4: f64 = 0.4e-01;

#[allow(clippy::too_many_arguments)]
fn finish(t: &F1, c: &F1, n: isize, k: isize, fp: f64, ier: i32, u: &F1, m: isize) -> Tck {
    let nc = n - k - 1;
    Tck {
        t: (1..=n).map(|i| t[i]).collect(),
        cx: (1..=nc).map(|i| c[i]).collect(),
        cy: (1..=nc).map(|i| c[i + n]).collect(),
        k: k as usize,
        fp,
        ier,
        u: (1..=m).map(|i| u[i]).collect(),
    }
}

impl Tck {
    /// `splev(x, tck)` with `ext=0`: outside the base interval the end polynomial extrapolates.
    pub fn eval(&self, x: f64) -> [f64; 2] {
        let k = self.k;
        let n = self.t.len();
        let nk1 = n - k - 1; // Fortran nk1
                             // Largest 1-based l in [k+1, nk1] with t(l) <= x, or k+1 when x lies below t(k+1).
        let (mut lo, mut hi) = (k + 1, nk1);
        while lo < hi {
            let mid = (lo + hi).div_ceil(2);
            if x >= self.t[mid - 1] {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        let l = lo;
        let mut h = [0.0f64; 6];
        let mut hh = [0.0f64; 6];
        h[0] = 1.0;
        for j in 1..=k {
            hh[..j].copy_from_slice(&h[..j]);
            h[0] = 0.0;
            for i in 1..=j {
                let li = l + i;
                let lj = li - j;
                let (tl, tj) = (self.t[li - 1], self.t[lj - 1]);
                if tl != tj {
                    let f = hh[i - 1] / (tl - tj);
                    h[i - 1] += f * (tl - x);
                    h[i] = f * (x - tj);
                } else {
                    h[i] = 0.0;
                }
            }
        }
        let start = l - k - 1;
        let (mut sx, mut sy) = (0.0, 0.0);
        for j in 0..=k {
            sx += self.cx[start + j] * h[j];
            sy += self.cy[start + j] * h[j];
        }
        [sx, sy]
    }
}
