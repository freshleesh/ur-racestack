//! Bound-constrained L-BFGS-B, matching `scipy.optimize.fmin_l_bfgs_b` with default options.
//!
//! The control flow, generalized Cauchy point, line search (`dcsrch`/`dcstep`), BFGS updates and
//! the projection step of `subsm` follow scipy's `__lbfgsb.c` statement by statement, so the
//! sequence of evaluated points agrees with scipy up to rounding. The one structural difference
//! is the subspace solve: scipy maintains the `2col x 2col` matrix `K` (`formk`), while this code
//! solves the same system `B_FF d = r` with a dense Cholesky of the reduced Hessian. `n` is 4 for
//! every caller here, so the dense form is both shorter and cheap.

// Index loops mirror the C code so that the two can be compared line by line.
#![allow(clippy::needless_range_loop)]

/// `fmin_l_bfgs_b` defaults.
#[derive(Debug, Clone, Copy)]
pub struct Options {
    pub m: usize,
    pub factr: f64,
    pub pgtol: f64,
    pub maxiter: usize,
    pub maxfun: usize,
    pub maxls: usize,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            m: 10,
            factr: 1e7,
            pgtol: 1e-5,
            maxiter: 15000,
            maxfun: 15000,
            maxls: 20,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    ConvergedGradient,
    ConvergedF,
    Abnormal,
    IterationLimit,
    EvaluationLimit,
}

#[derive(Debug, Clone)]
pub struct Solution {
    pub x: Vec<f64>,
    pub f: f64,
    pub nit: usize,
    pub nfev: usize,
    pub status: Status,
}

const EPSMACH: f64 = 2.220446049250313e-016;

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn axpy(alpha: f64, x: &[f64], y: &mut [f64]) {
    for (yi, xi) in y.iter_mut().zip(x) {
        *yi += alpha * xi;
    }
}

/// Non-`NaN`-propagating like C `fmax`: returns the other argument when one is NaN.
fn fmax(a: f64, b: f64) -> f64 {
    a.max(b)
}

fn fmin(a: f64, b: f64) -> f64 {
    a.min(b)
}

/// `dcsrch` state that survives between calls. As in scipy it also survives between line
/// searches, which matters when the first call of a search reports an error (`stp > stpmax`).
#[derive(Default, Clone)]
struct Search {
    brackt: bool,
    stage: i32,
    ginit: f64,
    gtest: f64,
    gx: f64,
    gy: f64,
    finit: f64,
    fx: f64,
    fy: f64,
    stx: f64,
    sty: f64,
    stmin: f64,
    stmax: f64,
    width: f64,
    width1: f64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LsTask {
    Start,
    Fg,
    Convergence,
    Warning,
    Error,
}

#[allow(clippy::too_many_arguments)]
fn dcsrch(
    f: f64,
    g: f64,
    stp: &mut f64,
    ftol: f64,
    gtol: f64,
    xtol: f64,
    stpmin: f64,
    stpmax: f64,
    task: &mut LsTask,
    sv: &mut Search,
) {
    const XTRAPL: f64 = 1.1;
    const XTRAPU: f64 = 4.0;
    if *task == LsTask::Start {
        if *stp < stpmin || *stp > stpmax || g >= 0.0 || stpmax < stpmin {
            *task = LsTask::Error;
            return;
        }
        sv.brackt = false;
        sv.stage = 1;
        sv.finit = f;
        sv.ginit = g;
        sv.gtest = ftol * sv.ginit;
        sv.width = stpmax - stpmin;
        sv.width1 = sv.width / 0.5;
        sv.stx = 0.0;
        sv.fx = sv.finit;
        sv.gx = sv.ginit;
        sv.sty = 0.0;
        sv.fy = sv.finit;
        sv.gy = sv.ginit;
        sv.stmin = 0.0;
        sv.stmax = *stp + XTRAPU * *stp;
        *task = LsTask::Fg;
        return;
    }
    let ftest = sv.finit + *stp * sv.gtest;
    if sv.stage == 1 && f <= ftest && g >= 0.0 {
        sv.stage = 2;
    }
    if sv.brackt && (*stp <= sv.stmin || *stp >= sv.stmax) {
        *task = LsTask::Warning;
    }
    if sv.brackt && (sv.stmax - sv.stmin) <= xtol * sv.stmax {
        *task = LsTask::Warning;
    }
    if *stp == stpmax && f <= ftest && g <= sv.gtest {
        *task = LsTask::Warning;
    }
    if *stp == stpmin && (f > ftest || g >= sv.gtest) {
        *task = LsTask::Warning;
    }
    if f <= ftest && g.abs() <= gtol * (-sv.ginit) {
        *task = LsTask::Convergence;
    }
    if *task == LsTask::Warning || *task == LsTask::Convergence {
        return;
    }
    if sv.stage == 1 && f <= sv.fx && f > ftest {
        let fm = f - *stp * sv.gtest;
        let mut fxm = sv.fx - sv.stx * sv.gtest;
        let mut fym = sv.fy - sv.sty * sv.gtest;
        let gm = g - sv.gtest;
        let mut gxm = sv.gx - sv.gtest;
        let mut gym = sv.gy - sv.gtest;
        let (stmin, stmax) = (sv.stmin, sv.stmax);
        dcstep(
            &mut sv.stx,
            &mut fxm,
            &mut gxm,
            &mut sv.sty,
            &mut fym,
            &mut gym,
            stp,
            fm,
            gm,
            &mut sv.brackt,
            stmin,
            stmax,
        );
        sv.fx = fxm + sv.stx * sv.gtest;
        sv.fy = fym + sv.sty * sv.gtest;
        sv.gx = gxm + sv.gtest;
        sv.gy = gym + sv.gtest;
    } else {
        let (stmin, stmax) = (sv.stmin, sv.stmax);
        dcstep(
            &mut sv.stx,
            &mut sv.fx,
            &mut sv.gx,
            &mut sv.sty,
            &mut sv.fy,
            &mut sv.gy,
            stp,
            f,
            g,
            &mut sv.brackt,
            stmin,
            stmax,
        );
    }
    if sv.brackt {
        if (sv.sty - sv.stx).abs() >= 0.66 * sv.width1 {
            *stp = sv.stx + 0.5 * (sv.sty - sv.stx);
        }
        sv.width1 = sv.width;
        sv.width = (sv.sty - sv.stx).abs();
    }
    if sv.brackt {
        sv.stmin = fmin(sv.stx, sv.sty);
        sv.stmax = fmax(sv.stx, sv.sty);
    } else {
        sv.stmin = *stp + XTRAPL * (*stp - sv.stx);
        sv.stmax = *stp + XTRAPU * (*stp - sv.stx);
    }
    *stp = fmax(*stp, stpmin);
    *stp = fmin(*stp, stpmax);
    if sv.brackt && (*stp <= sv.stmin || *stp >= sv.stmax || sv.stmax - sv.stmin <= xtol * sv.stmax)
    {
        *stp = sv.stx;
    }
    *task = LsTask::Fg;
}

#[allow(clippy::too_many_arguments)]
fn dcstep(
    stx: &mut f64,
    fx: &mut f64,
    dx: &mut f64,
    sty: &mut f64,
    fy: &mut f64,
    dy: &mut f64,
    stp: &mut f64,
    fp: f64,
    dp: f64,
    brackt: &mut bool,
    stpmin: f64,
    stpmax: f64,
) {
    let sgnd = dp * (*dx / dx.abs());
    let stpf;
    if fp > *fx {
        let theta = 3.0 * (*fx - fp) / (*stp - *stx) + *dx + dp;
        let s = fmax(theta.abs(), fmax(dx.abs(), dp.abs()));
        let mut gamma = s * ((theta / s).powi(2) - (*dx / s) * (dp / s)).sqrt();
        if *stp < *stx {
            gamma = -gamma;
        }
        let p = (gamma - *dx) + theta;
        let q = ((gamma - *dx) + gamma) + dp;
        let r = p / q;
        let stpc = *stx + r * (*stp - *stx);
        let stpq = *stx + ((*dx / ((*fx - fp) / (*stp - *stx) + *dx)) / 2.0) * (*stp - *stx);
        stpf = if (stpc - *stx).abs() < (stpq - *stx).abs() {
            stpc
        } else {
            stpc + (stpq - stpc) / 2.0
        };
        *brackt = true;
    } else if sgnd < 0.0 {
        let theta = 3.0 * (*fx - fp) / (*stp - *stx) + *dx + dp;
        let s = fmax(theta.abs(), fmax(dx.abs(), dp.abs()));
        let mut gamma = s * ((theta / s).powi(2) - (*dx / s) * (dp / s)).sqrt();
        if *stp > *stx {
            gamma = -gamma;
        }
        let p = (gamma - dp) + theta;
        let q = ((gamma - dp) + gamma) + *dx;
        let r = p / q;
        let stpc = *stp + r * (*stx - *stp);
        let stpq = *stp + (dp / (dp - *dx)) * (*stx - *stp);
        stpf = if (stpc - *stp).abs() > (stpq - *stp).abs() {
            stpc
        } else {
            stpq
        };
        *brackt = true;
    } else if dp.abs() < dx.abs() {
        let theta = 3.0 * (*fx - fp) / (*stp - *stx) + *dx + dp;
        let s = fmax(theta.abs(), fmax(dx.abs(), dp.abs()));
        let mut gamma = s * fmax(0.0, (theta / s).powi(2) - (*dx / s) * (dp / s)).sqrt();
        if *stp > *stx {
            gamma = -gamma;
        }
        let p = (gamma - dp) + theta;
        let q = (gamma + (*dx - dp)) + gamma;
        let r = p / q;
        let stpc = if r < 0.0 && gamma != 0.0 {
            *stp + r * (*stx - *stp)
        } else if *stp > *stx {
            stpmax
        } else {
            stpmin
        };
        let stpq = *stp + (dp / (dp - *dx)) * (*stx - *stp);
        if *brackt {
            let cand = if (stpc - *stp).abs() < (stpq - *stp).abs() {
                stpc
            } else {
                stpq
            };
            stpf = if *stp > *stx {
                fmin(*stp + 0.66 * (*sty - *stp), cand)
            } else {
                fmax(*stp + 0.66 * (*sty - *stp), cand)
            };
        } else {
            let cand = if (stpc - *stp).abs() > (stpq - *stp).abs() {
                stpc
            } else {
                stpq
            };
            stpf = fmax(stpmin, fmin(stpmax, cand));
        }
    } else if *brackt {
        let theta = 3.0 * (fp - *fy) / (*sty - *stp) + *dy + dp;
        let s = fmax(theta.abs(), fmax(dy.abs(), dp.abs()));
        let mut gamma = s * ((theta / s).powi(2) - (*dy / s) * (dp / s)).sqrt();
        if *stp > *sty {
            gamma = -gamma;
        }
        let p = (gamma - dp) + theta;
        let q = ((gamma - dp) + gamma) + *dy;
        let r = p / q;
        stpf = *stp + r * (*sty - *stp);
    } else if *stp > *stx {
        stpf = stpmax;
    } else {
        stpf = stpmin;
    }
    if fp > *fx {
        *sty = *stp;
        *fy = fp;
        *dy = dp;
    } else {
        if sgnd < 0.0 {
            *sty = *stx;
            *fy = *fx;
            *dy = *dx;
        }
        *stx = *stp;
        *fx = fp;
        *dx = dp;
    }
    *stp = stpf;
}

/// Limited-memory matrices, indexed exactly as in the C code (circular `ws`/`wy`).
struct Memory {
    n: usize,
    m: usize,
    ws: Vec<f64>,
    wy: Vec<f64>,
    sy: Vec<f64>,
    ss: Vec<f64>,
    wt: Vec<f64>,
    col: usize,
    head: usize,
    itail: usize,
    iupdat: usize,
    theta: f64,
    updatd: bool,
}

impl Memory {
    fn new(n: usize, m: usize) -> Self {
        Self {
            n,
            m,
            ws: vec![0.0; n * m],
            wy: vec![0.0; n * m],
            sy: vec![0.0; m * m],
            ss: vec![0.0; m * m],
            wt: vec![0.0; m * m],
            col: 0,
            head: 0,
            itail: 0,
            iupdat: 0,
            theta: 1.0,
            updatd: false,
        }
    }

    fn reset(&mut self) {
        self.col = 0;
        self.head = 0;
        self.theta = 1.0;
        self.iupdat = 0;
        self.updatd = false;
    }

    fn matupd(&mut self, d: &[f64], r: &[f64], rr: f64, dr: f64, stp: f64, dtd: f64) {
        let (n, m) = (self.n, self.m);
        if self.iupdat <= m {
            self.col = self.iupdat;
            self.itail = (self.head + self.iupdat - 1) % m;
        } else {
            self.itail = (self.itail + 1) % m;
            self.head = (self.head + 1) % m;
        }
        self.ws[self.itail * n..(self.itail + 1) * n].copy_from_slice(d);
        self.wy[self.itail * n..(self.itail + 1) * n].copy_from_slice(r);
        self.theta = rr / dr;
        let col = self.col;
        if self.iupdat > m {
            for j in 1..col {
                for i in 0..j {
                    self.ss[i + m * (j - 1)] = self.ss[1 + i + m * j];
                }
                for i in 0..col - j {
                    self.sy[(j - 1) + i + m * (j - 1)] = self.sy[j + i + m * j];
                }
            }
        }
        let mut pointr = self.head;
        for j in 0..col - 1 {
            self.sy[col - 1 + m * j] = dot(d, &self.wy[pointr * n..(pointr + 1) * n]);
            self.ss[j + m * (col - 1)] = dot(&self.ws[pointr * n..(pointr + 1) * n], d);
            pointr = (pointr + 1) % m;
        }
        self.ss[(col - 1) + m * (col - 1)] = if stp == 1.0 { dtd } else { stp * stp * dtd };
        self.sy[(col - 1) + m * (col - 1)] = dr;
    }

    /// Forms `T = theta*SS + L*D^-1*L'` and factors it as `U'U` in `wt`. `false` if not positive definite.
    fn formt(&mut self) -> bool {
        let (m, col, theta) = (self.m, self.col, self.theta);
        for j in 0..col {
            self.wt[m * j] = theta * self.ss[m * j];
        }
        for i in 1..col {
            for j in i..col {
                let k1 = i.min(j);
                let mut ddum = 0.0;
                for k in 0..k1 {
                    ddum += (self.sy[i + m * k] * self.sy[j + m * k]) / self.sy[k + m * k];
                }
                self.wt[i + m * j] = ddum + theta * self.ss[i + m * j];
            }
        }
        for j in 0..col {
            for i in 0..=j {
                let mut s = self.wt[i + m * j];
                for k in 0..i {
                    s -= self.wt[k + m * i] * self.wt[k + m * j];
                }
                if i == j {
                    if s.is_nan() || s <= 0.0 {
                        return false;
                    }
                    self.wt[j + m * j] = s.sqrt();
                } else {
                    self.wt[i + m * j] = s / self.wt[i + m * i];
                }
            }
        }
        true
    }

    /// Product of the `2col x 2col` middle matrix with `v`. `false` on a singular factor.
    fn bmv(&self, v: &[f64], p: &mut [f64]) -> bool {
        let (m, col) = (self.m, self.col);
        if col == 0 {
            return true;
        }
        p[col] = v[col];
        for i in 1..col {
            let mut s = 0.0;
            for k in 0..i {
                s += self.sy[i + m * k] * v[k] / self.sy[k + m * k];
            }
            p[col + i] = v[col + i] + s;
        }
        // Solve U' x = b.
        for i in 0..col {
            if self.wt[i + m * i] == 0.0 {
                return false;
            }
            let mut s = p[col + i];
            for k in 0..i {
                s -= self.wt[k + m * i] * p[col + k];
            }
            p[col + i] = s / self.wt[i + m * i];
        }
        for i in 0..col {
            p[i] = v[i] / self.sy[i + m * i].sqrt();
        }
        // Solve U x = b.
        for i in (0..col).rev() {
            let mut s = p[col + i];
            for k in i + 1..col {
                s -= self.wt[i + m * k] * p[col + k];
            }
            p[col + i] = s / self.wt[i + m * i];
        }
        for i in 0..col {
            p[i] = -p[i] / self.sy[i + m * i].sqrt();
        }
        for i in 0..col {
            let mut s = 0.0;
            for k in i + 1..col {
                s += self.sy[k + m * i] * p[col + k] / self.sy[i + m * i];
            }
            p[i] += s;
        }
        true
    }

    /// `[Y(row k); theta*S(row k)]`, oldest correction first.
    fn w_row(&self, k: usize, out: &mut [f64]) {
        let mut pointr = self.head;
        for j in 0..self.col {
            out[j] = self.wy[k + self.n * pointr];
            out[self.col + j] = self.theta * self.ws[k + self.n * pointr];
            pointr = (pointr + 1) % self.m;
        }
    }
}

fn projgr(l: &[f64], u: &[f64], x: &[f64], g: &[f64]) -> f64 {
    let mut sbgnrm = 0.0;
    for i in 0..x.len() {
        let mut gi = g[i];
        if gi.is_nan() {
            return gi;
        }
        if gi < 0.0 {
            gi = fmax(x[i] - u[i], gi);
        } else {
            gi = fmin(x[i] - l[i], gi);
        }
        sbgnrm = fmax(sbgnrm, gi.abs());
    }
    sbgnrm
}

fn hpsolb(n: usize, t: &mut [f64], iorder: &mut [usize], iheap: usize) {
    if iheap == 0 {
        for k in 2..=n + 1 {
            let ddum = t[k - 1];
            let indxin = iorder[k - 1];
            let mut i = k;
            while i > 1 {
                let j = i / 2;
                if ddum < t[j - 1] {
                    t[i - 1] = t[j - 1];
                    iorder[i - 1] = iorder[j - 1];
                    i = j;
                } else {
                    break;
                }
            }
            t[i - 1] = ddum;
            iorder[i - 1] = indxin;
        }
    }
    if n > 0 {
        let mut i = 1;
        let out = t[0];
        let indxout = iorder[0];
        let ddum = t[n];
        let indxin = iorder[n];
        loop {
            let mut j = i + i;
            if j <= n {
                if t[j] < t[j - 1] {
                    j += 1;
                }
                if t[j - 1] < ddum {
                    t[i - 1] = t[j - 1];
                    iorder[i - 1] = iorder[j - 1];
                    i = j;
                } else {
                    break;
                }
            } else {
                break;
            }
        }
        t[i - 1] = ddum;
        iorder[i - 1] = indxin;
        t[n] = out;
        iorder[n] = indxout;
    }
}

struct CauchyWork {
    iorder: Vec<usize>,
    t: Vec<f64>,
    d: Vec<f64>,
    p: Vec<f64>,
    c: Vec<f64>,
    wbp: Vec<f64>,
    v: Vec<f64>,
}

/// Generalized Cauchy point. Returns `false` when `bmv` fails, which makes the caller reset.
#[allow(clippy::too_many_arguments)]
fn cauchy(
    x: &[f64],
    l: &[f64],
    u: &[f64],
    g: &[f64],
    iwhere: &mut [i32],
    xcp: &mut [f64],
    mem: &Memory,
    w: &mut CauchyWork,
    sbgnrm: f64,
) -> bool {
    let n = x.len();
    let (col, theta) = (mem.col, mem.theta);
    if sbgnrm <= 0.0 {
        xcp.copy_from_slice(x);
        return true;
    }
    let col2 = 2 * col;
    let mut bnded = true;
    let mut nfree = n;
    let mut nbreak: isize = -1;
    let mut ibkmin = 0usize;
    let mut bkmin = 0.0;
    let mut f1 = 0.0;
    w.p[..col2].fill(0.0);
    for i in 0..n {
        let neggi = -g[i];
        let mut tl = 0.0;
        let mut tu = 0.0;
        if iwhere[i] != 3 && iwhere[i] != -1 {
            tl = x[i] - l[i];
            tu = u[i] - x[i];
            let xlower = tl <= 0.0;
            let xupper = tu <= 0.0;
            iwhere[i] = 0;
            if xlower {
                if neggi <= 0.0 {
                    iwhere[i] = 1;
                }
            } else if xupper {
                if neggi >= 0.0 {
                    iwhere[i] = 2;
                }
            } else if neggi.abs() <= 0.0 {
                iwhere[i] = -3;
            }
        }
        let mut pointr = mem.head;
        if iwhere[i] != 0 && iwhere[i] != -1 {
            w.d[i] = 0.0;
        } else {
            w.d[i] = neggi;
            f1 -= neggi * neggi;
            for j in 0..col {
                w.p[j] += mem.wy[i + n * pointr] * neggi;
                w.p[col + j] += mem.ws[i + n * pointr] * neggi;
                pointr = (pointr + 1) % mem.m;
            }
            if neggi < 0.0 {
                nbreak += 1;
                let nb = nbreak as usize;
                w.iorder[nb] = i;
                w.t[nb] = tl / (-neggi);
                if nb == 0 || w.t[nb] < bkmin {
                    bkmin = w.t[nb];
                    ibkmin = nb;
                }
            } else if neggi > 0.0 {
                nbreak += 1;
                let nb = nbreak as usize;
                w.iorder[nb] = i;
                w.t[nb] = tu / neggi;
                if nb == 0 || w.t[nb] < bkmin {
                    bkmin = w.t[nb];
                    ibkmin = nb;
                }
            } else {
                nfree -= 1;
                w.iorder[nfree] = i;
                if neggi.abs() > 0.0 {
                    bnded = false;
                }
            }
        }
    }
    if theta != 1.0 {
        for pj in &mut w.p[col..col2] {
            *pj *= theta;
        }
    }
    xcp.copy_from_slice(x);
    if nbreak == -1 && nfree == n {
        return true;
    }
    w.c[..col2].fill(0.0);
    let mut f2 = -theta * f1;
    let f2_org = f2;
    if col > 0 {
        if !mem.bmv(&w.p, &mut w.v) {
            return false;
        }
        f2 -= dot(&w.v[..col2], &w.p[..col2]);
    }
    let mut dtm = -f1 / f2;
    let mut tsum = 0.0;
    if nbreak != -1 {
        let nb = nbreak as usize;
        let mut nleft = nbreak;
        let mut iter = 0usize;
        let mut tj = 0.0;
        loop {
            let tj0 = tj;
            let ibp;
            if iter == 0 {
                tj = bkmin;
                ibp = w.iorder[ibkmin];
            } else {
                if iter == 1 && ibkmin != nb {
                    w.t[ibkmin] = w.t[nb];
                    w.iorder[ibkmin] = w.iorder[nb];
                }
                let nl = nleft as usize;
                hpsolb(nl, &mut w.t, &mut w.iorder, iter - 1);
                tj = w.t[nl];
                ibp = w.iorder[nl];
            }
            let dt = tj - tj0;
            if dtm < dt {
                break;
            }
            tsum += dt;
            nleft -= 1;
            iter += 1;
            let dibp = w.d[ibp];
            w.d[ibp] = 0.0;
            let zibp;
            if dibp > 0.0 {
                zibp = u[ibp] - x[ibp];
                xcp[ibp] = u[ibp];
                iwhere[ibp] = 2;
            } else {
                zibp = l[ibp] - x[ibp];
                xcp[ibp] = l[ibp];
                iwhere[ibp] = 1;
            }
            let dibp2 = dibp * dibp;
            f1 = f1 + dt * f2 + dibp2 - theta * dibp * zibp;
            f2 -= theta * dibp2;
            if col > 0 {
                axpy(dt, &w.p[..col2], &mut w.c[..col2]);
                mem.w_row(ibp, &mut w.wbp);
                if !mem.bmv(&w.wbp, &mut w.v) {
                    return false;
                }
                let wmc = dot(&w.c[..col2], &w.v[..col2]);
                let wmp = dot(&w.p[..col2], &w.v[..col2]);
                let wmw = dot(&w.wbp[..col2], &w.v[..col2]);
                axpy(-dibp, &w.wbp[..col2], &mut w.p[..col2]);
                f1 += dibp * wmc;
                f2 = f2 + dibp * 2.0 * wmp - dibp2 * wmw;
            }
            f2 = fmax(EPSMACH * f2_org, f2);
            if nleft >= 0 {
                dtm = -f1 / f2;
            } else if bnded {
                dtm = 0.0;
                break;
            } else {
                dtm = -f1 / f2;
                break;
            }
        }
    }
    if dtm <= 0.0 {
        dtm = 0.0;
    }
    tsum += dtm;
    axpy(tsum, &w.d, xcp);
    if col > 0 {
        axpy(dtm, &w.p[..col2], &mut w.c[..col2]);
    }
    true
}

/// Solves `B_FF d = r` over the free variables with a dense Cholesky. `false` if `B_FF` is not
/// positive definite, which is treated like an `info != 0` from `formk`.
fn solve_reduced(
    mem: &Memory,
    free: &[usize],
    r: &mut [f64],
    a: &mut [f64],
    w_i: &mut [f64],
    mw_i: &mut [f64],
    w_j: &mut [f64],
) -> bool {
    let nf = free.len();
    let col2 = 2 * mem.col;
    for (i, &ki) in free.iter().enumerate() {
        mem.w_row(ki, w_i);
        if !mem.bmv(w_i, mw_i) {
            return false;
        }
        for (j, &kj) in free.iter().enumerate().take(i + 1) {
            mem.w_row(kj, w_j);
            let v = -dot(&w_j[..col2], &mw_i[..col2]);
            a[i + nf * j] = if i == j { mem.theta + v } else { v };
        }
    }
    for j in 0..nf {
        for i in j..nf {
            let mut s = a[i + nf * j];
            for k in 0..j {
                s -= a[i + nf * k] * a[j + nf * k];
            }
            if i == j {
                if s.is_nan() || s <= 0.0 {
                    return false;
                }
                a[j + nf * j] = s.sqrt();
            } else {
                a[i + nf * j] = s / a[j + nf * j];
            }
        }
    }
    for i in 0..nf {
        let mut s = r[i];
        for k in 0..i {
            s -= a[i + nf * k] * r[k];
        }
        r[i] = s / a[i + nf * i];
    }
    for i in (0..nf).rev() {
        let mut s = r[i];
        for k in i + 1..nf {
            s -= a[k + nf * i] * r[k];
        }
        r[i] = s / a[i + nf * i];
    }
    true
}

/// The projection and backtracking part of `subsm`. `x` holds the Cauchy point on entry and the
/// subspace minimizer on return; `d` is the solved direction over the free variables.
#[allow(clippy::too_many_arguments)]
fn project_step(
    free: &[usize],
    l: &[f64],
    u: &[f64],
    x: &mut [f64],
    d: &mut [f64],
    xp: &mut [f64],
    xx: &[f64],
    gg: &[f64],
) {
    let mut iword = false;
    xp.copy_from_slice(x);
    for (i, &k) in free.iter().enumerate() {
        let xk = fmax(l[k], x[k] + d[i]);
        x[k] = fmin(u[k], xk);
        if x[k] == l[k] || x[k] == u[k] {
            iword = true;
        }
    }
    if !iword {
        return;
    }
    let mut dd_p = 0.0;
    for i in 0..x.len() {
        dd_p += (x[i] - xx[i]) * gg[i];
    }
    if dd_p > 0.0 {
        x.copy_from_slice(xp);
    } else {
        return;
    }
    let mut alpha = 1.0;
    let mut temp1 = 1.0;
    let mut ibd = 0;
    for (i, &k) in free.iter().enumerate() {
        let dk = d[i];
        if dk < 0.0 {
            let temp2 = l[k] - x[k];
            if temp2 >= 0.0 {
                temp1 = 0.0;
            } else if dk * alpha < temp2 {
                temp1 = temp2 / dk;
            }
        } else if dk > 0.0 {
            let temp2 = u[k] - x[k];
            if temp2 <= 0.0 {
                temp1 = 0.0;
            } else if dk * alpha > temp2 {
                temp1 = temp2 / dk;
            }
        }
        if temp1 < alpha {
            alpha = temp1;
            ibd = i;
        }
    }
    if alpha < 1.0 {
        let dk = d[ibd];
        let k = free[ibd];
        if dk > 0.0 {
            x[k] = u[k];
            d[ibd] = 0.0;
        } else if dk < 0.0 {
            x[k] = l[k];
            d[ibd] = 0.0;
        }
    }
    for (i, &k) in free.iter().enumerate() {
        x[k] += alpha * d[i];
    }
}

/// Minimizes `fun` over the box `[lower, upper]`. All variables must have finite bounds with
/// `lower <= upper`; `fun` writes the gradient into its second argument and returns the value.
pub fn minimize<F>(mut fun: F, x0: &[f64], lower: &[f64], upper: &[f64], opt: Options) -> Solution
where
    F: FnMut(&[f64], &mut [f64]) -> f64,
{
    let n = x0.len();
    let m = opt.m;
    let (l, u) = (lower, upper);
    let tol = opt.factr * EPSMACH;
    let mut mem = Memory::new(n, m);
    let mut x: Vec<f64> = (0..n).map(|i| x0[i].max(l[i]).min(u[i])).collect();
    let mut iwhere: Vec<i32> = (0..n)
        .map(|i| if u[i] - l[i] <= 0.0 { 3 } else { 0 })
        .collect();
    let mut g = vec![0.0; n];
    let mut z = vec![0.0; n];
    let mut r = vec![0.0; n];
    let mut d = vec![0.0; n];
    let mut t = vec![0.0; n];
    let mut xp = vec![0.0; n];
    let mut free: Vec<usize> = Vec::with_capacity(n);
    let mut a = vec![0.0; n * n];
    let cap = 2 * m;
    let mut cw = CauchyWork {
        iorder: vec![0; n + 1],
        t: vec![0.0; n + 1],
        d: vec![0.0; n],
        p: vec![0.0; cap],
        c: vec![0.0; cap],
        wbp: vec![0.0; cap],
        v: vec![0.0; cap],
    };
    let mut w1 = vec![0.0; cap];
    let mut w2 = vec![0.0; cap];
    let mut w3 = vec![0.0; cap];
    let mut sv = Search::default();
    let mut f = fun(&x, &mut g);
    let mut nfev = 1usize;
    let mut iter = 0usize;
    let mut nit = 0usize;
    let mut sbgnrm = projgr(l, u, &x, &g);
    let finish = |x: Vec<f64>, f: f64, nit: usize, nfev: usize, status: Status| Solution {
        x,
        f,
        nit,
        nfev,
        status,
    };
    if sbgnrm <= opt.pgtol {
        return finish(x, f, nit, nfev, Status::ConvergedGradient);
    }
    'outer: loop {
        if !cauchy(&x, l, u, &g, &mut iwhere, &mut z, &mem, &mut cw, sbgnrm) {
            mem.reset();
            continue;
        }
        free.clear();
        free.extend((0..n).filter(|&i| iwhere[i] <= 0));
        if !free.is_empty() && mem.col != 0 {
            let col = mem.col;
            for (i, &k) in free.iter().enumerate() {
                r[i] = -mem.theta * (z[k] - x[k]) - g[k];
            }
            if !mem.bmv(&cw.c, &mut w1) {
                mem.reset();
                continue;
            }
            let mut pointr = mem.head;
            for j in 0..col {
                let a1 = w1[j];
                let a2 = mem.theta * w1[col + j];
                for (i, &k) in free.iter().enumerate() {
                    r[i] = r[i] + mem.wy[k + n * pointr] * a1 + mem.ws[k + n * pointr] * a2;
                }
                pointr = (pointr + 1) % m;
            }
            if !solve_reduced(&mem, &free, &mut r, &mut a, &mut w1, &mut w2, &mut w3) {
                mem.reset();
                continue;
            }
            project_step(&free, l, u, &mut z, &mut r, &mut xp, &x, &g);
        }
        for i in 0..n {
            d[i] = z[i] - x[i];
        }
        // lnsrlb, first call.
        let dnorm = dot(&d, &d).sqrt();
        let dtd = dnorm * dnorm;
        let mut stpmx = 1.0e10;
        if iter == 0 {
            stpmx = 1.0;
        } else {
            for i in 0..n {
                let a1 = d[i];
                if a1 < 0.0 {
                    let a2 = l[i] - x[i];
                    if a2 >= 0.0 {
                        stpmx = 0.0;
                    } else if a1 * stpmx < a2 {
                        stpmx = a2 / a1;
                    }
                } else if a1 > 0.0 {
                    let a2 = u[i] - x[i];
                    if a2 <= 0.0 {
                        stpmx = 0.0;
                    } else if a1 * stpmx > a2 {
                        stpmx = a2 / a1;
                    }
                }
            }
        }
        let mut stp = 1.0;
        t.copy_from_slice(&x);
        r.copy_from_slice(&g);
        let fold = f;
        let mut ifun = 0usize;
        let mut iback = 0usize;
        let mut task = LsTask::Start;
        let mut gdold = 0.0;
        let mut gd;
        let mut failed;
        loop {
            gd = dot(&g, &d);
            failed = false;
            if ifun == 0 {
                gdold = gd;
                if gd >= 0.0 {
                    failed = true;
                }
            }
            if failed {
                break;
            }
            dcsrch(
                f, gd, &mut stp, 1e-3, 0.9, 0.1, 0.0, stpmx, &mut task, &mut sv,
            );
            if task == LsTask::Convergence || task == LsTask::Warning {
                break;
            }
            ifun += 1;
            iback = ifun - 1;
            if stp == 1.0 {
                x.copy_from_slice(&z);
            } else {
                for i in 0..n {
                    x[i] = fmin(fmax(stp * d[i] + t[i], l[i]), u[i]);
                }
            }
            if iback >= opt.maxls {
                failed = true;
                break;
            }
            f = fun(&x, &mut g);
            nfev += 1;
        }
        if failed || iback >= opt.maxls {
            x.copy_from_slice(&t);
            g.copy_from_slice(&r);
            f = fold;
            if mem.col == 0 {
                return finish(x, f, nit, nfev, Status::Abnormal);
            }
            mem.reset();
            continue 'outer;
        }
        // NEW_X.
        iter += 1;
        sbgnrm = projgr(l, u, &x, &g);
        nit += 1;
        if nit >= opt.maxiter {
            return finish(x, f, nit, nfev, Status::IterationLimit);
        }
        if nfev > opt.maxfun {
            return finish(x, f, nit, nfev, Status::EvaluationLimit);
        }
        if sbgnrm <= opt.pgtol {
            return finish(x, f, nit, nfev, Status::ConvergedGradient);
        }
        let ddum = fmax(fmax(fold.abs(), f.abs()), 1.0);
        if (fold - f) <= tol * ddum {
            return finish(x, f, nit, nfev, Status::ConvergedF);
        }
        for i in 0..n {
            r[i] = g[i] - r[i];
        }
        let rr = dot(&r, &r);
        let (dr, ddum);
        if stp == 1.0 {
            dr = gd - gdold;
            ddum = -gdold;
        } else {
            dr = (gd - gdold) * stp;
            for di in d.iter_mut() {
                *di *= stp;
            }
            ddum = -gdold * stp;
        }
        if dr <= EPSMACH * ddum {
            mem.updatd = false;
            continue;
        }
        mem.updatd = true;
        mem.iupdat += 1;
        mem.matupd(&d, &r, rr, dr, stp, dtd);
        if !mem.formt() {
            mem.reset();
        }
    }
}
