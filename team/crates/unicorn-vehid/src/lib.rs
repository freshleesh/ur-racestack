//! Vehicle model from driving data (2026-12-08).
//!
//! What the ff controller and the speed profile need and how each is measured (the methods used by hand on the
//! 12-08 bags of map_1207_1629, now in one place):
//!
//! | value | measured as | samples used |
//! |---|---|---|
//! | body slip, left / right / offset | course (direction of motion of the localized pose) - heading, fitted as `beta0 - kL max(a_y,0) - kR min(a_y,0)` | v > 1.5 m/s, \|a_y\| < 4.5 |
//! | steering gain g(v), g_right | actual yaw rate / (v tan(delta(t - d)) / L), delta = ff's wheel-angle command | \|tan(delta)/L\| > 0.15, \|a_y\| < 3.5 |
//! | steering delay | delay + first-order lag that best map ff's delta to the yaw rate | v > 1.5 |
//! | achieved accelerations | true speed from the pose (not the wheel), its derivative; wheel / true speed | v > 1 |
//!
//! The estimators keep sums (least squares) or samples, so the same types can run online with a forgetting factor.

#[cfg(feature = "bag")]
pub mod bag;

#[derive(Default, Debug, Clone)]
pub struct Series {
    /// /car_state/odom: t, x, y, yaw, twist vx
    pub odom: Vec<[f64; 5]>,
    /// /imu/data: t, yaw rate about base z [rad/s]
    pub imu: Vec<[f64; 2]>,
    /// /vesc/odom: t, wheel speed [m/s]
    pub wheel: Vec<[f64; 2]>,
    /// /ff/debug: t, e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate
    pub ff: Vec<[f64; 11]>,
}


pub const L_WHEELBASE: f64 = 0.325;

// ------------------------------------------------------------------------------------------------ signal helpers

/// Linear interpolation of (t, v) samples sorted by t, held flat outside.
pub fn interp(t: &[f64], v: &[f64], tq: f64) -> f64 {
    if t.is_empty() {
        return f64::NAN;
    }
    if tq <= t[0] {
        return v[0];
    }
    if tq >= t[t.len() - 1] {
        return v[v.len() - 1];
    }
    let i = t.partition_point(|&x| x <= tq);
    let (t0, t1) = (t[i - 1], t[i]);
    let a = if t1 > t0 { (tq - t0) / (t1 - t0) } else { 0.0 };
    v[i - 1] + a * (v[i] - v[i - 1])
}

pub fn resample(t: &[f64], v: &[f64], grid: &[f64]) -> Vec<f64> {
    grid.iter().map(|&g| interp(t, v, g)).collect()
}

/// Centered moving average of `n` samples (odd), shorter at the ends.
pub fn boxcar(x: &[f64], n: usize) -> Vec<f64> {
    let h = n / 2;
    let mut c = vec![0.0; x.len() + 1];
    for (i, v) in x.iter().enumerate() {
        c[i + 1] = c[i] + v;
    }
    (0..x.len())
        .map(|i| {
            let a = i.saturating_sub(h);
            let b = (i + h + 1).min(x.len());
            (c[b] - c[a]) / (b - a) as f64
        })
        .collect()
}

/// Central differences with spacing dt (one-sided at the ends).
pub fn gradient(x: &[f64], dt: f64) -> Vec<f64> {
    let n = x.len();
    (0..n)
        .map(|i| {
            if n < 2 {
                0.0
            } else if i == 0 {
                (x[1] - x[0]) / dt
            } else if i == n - 1 {
                (x[n - 1] - x[n - 2]) / dt
            } else {
                (x[i + 1] - x[i - 1]) / (2.0 * dt)
            }
        })
        .collect()
}

pub fn unwrap(a: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(a.len());
    let mut off = 0.0;
    for (i, &x) in a.iter().enumerate() {
        if i > 0 {
            let d = x - a[i - 1];
            if d > std::f64::consts::PI {
                off -= 2.0 * std::f64::consts::PI;
            } else if d < -std::f64::consts::PI {
                off += 2.0 * std::f64::consts::PI;
            }
        }
        out.push(x + off);
    }
    out
}

pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

pub fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    }
}

pub fn percentile(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    let x = q / 100.0 * (v.len() - 1) as f64;
    let i = x.floor() as usize;
    let j = (i + 1).min(v.len() - 1);
    v[i] + (x - i as f64) * (v[j] - v[i])
}

// ------------------------------------------------------------------------------------------------ estimators

/// Least squares with a forgetting factor (1.0 = plain batch) over a fixed number of parameters.
#[derive(Clone, Debug)]
pub struct Lsq<const N: usize> {
    pub ata: [[f64; N]; N],
    pub atb: [f64; N],
    pub n: f64,
    pub lambda: f64,
}

impl<const N: usize> Lsq<N> {
    pub fn new(lambda: f64) -> Self {
        Self { ata: [[0.0; N]; N], atb: [0.0; N], n: 0.0, lambda }
    }
    pub fn push(&mut self, a: [f64; N], b: f64) {
        for i in 0..N {
            for j in 0..N {
                self.ata[i][j] = self.lambda * self.ata[i][j] + a[i] * a[j];
            }
            self.atb[i] = self.lambda * self.atb[i] + a[i] * b;
        }
        self.n = self.lambda * self.n + 1.0;
    }
    /// Gaussian elimination with partial pivoting; None when singular (a direction without data).
    pub fn solve(&self) -> Option<[f64; N]> {
        let mut m = self.ata;
        let mut r = self.atb;
        for c in 0..N {
            let p = (c..N).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs()))?;
            if m[p][c].abs() < 1e-9 {
                return None;
            }
            m.swap(c, p);
            r.swap(c, p);
            for k in c + 1..N {
                let f = m[k][c] / m[c][c];
                for j in c..N {
                    m[k][j] -= f * m[c][j];
                }
                r[k] -= f * r[c];
            }
        }
        let mut x = [0.0; N];
        for i in (0..N).rev() {
            let s: f64 = (i + 1..N).map(|j| m[i][j] * x[j]).sum();
            x[i] = (r[i] - s) / m[i][i];
        }
        Some(x)
    }
}

/// beta = beta0 - kL max(a_y, 0) - kR min(a_y, 0)
#[derive(Clone, Debug)]
pub struct SlipFit {
    pub lsq: Lsq<3>,
    pub n_left: f64,
    pub n_right: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Slip {
    pub beta0: f64,
    pub k_left: f64,
    pub k_right: f64,
}

impl SlipFit {
    pub fn new(lambda: f64) -> Self {
        Self { lsq: Lsq::new(lambda), n_left: 0.0, n_right: 0.0 }
    }
    pub fn push(&mut self, ay: f64, beta: f64) {
        self.lsq.push([1.0, ay.max(0.0), ay.min(0.0)], beta);
        let l = self.lsq.lambda;
        self.n_left = l * self.n_left + f64::from(u8::from(ay > 0.5));
        self.n_right = l * self.n_right + f64::from(u8::from(ay < -0.5));
    }
    pub fn solve(&self) -> Option<Slip> {
        self.lsq.solve().map(|c| Slip { beta0: c[0], k_left: -c[1], k_right: -c[2] })
    }
}

// ------------------------------------------------------------------------------------------------ offline analysis

#[derive(Debug, Default)]
pub struct Report {
    pub slip: Option<Slip>,
    pub slip_n: (f64, f64),
    /// beta median per a_y bin: (lo, hi, n, beta [rad])
    pub slip_bins: Vec<(f64, f64, usize, f64)>,
    /// steering gain per speed bin, left turns: (v_mid, n, median g)
    pub g_left: Vec<(f64, usize, f64)>,
    /// right / left gain at the speeds both have: (ratio, n right)
    pub g_right: Option<(f64, usize)>,
    /// (delay, lag, rms) of ff delta -> yaw rate
    pub delay: Option<(f64, f64, f64)>,
    /// true accel p99, decel p1 [m/s^2]; wheel / true speed while accelerating > 2, braking < -2
    pub accel: Option<(f64, f64, f64, f64)>,
    pub seconds: f64,
}

const DT: f64 = 0.01;

/// The time grid of the run: from 2 s after the first pose to 1 s before the last.
fn grid(s: &Series) -> Vec<f64> {
    if s.odom.len() < 10 {
        return vec![];
    }
    let (a, b) = (s.odom[0][0] + 2.0, s.odom[s.odom.len() - 1][0] - 1.0);
    let n = ((b - a) / DT).max(0.0) as usize;
    (0..n).map(|i| a + i as f64 * DT).collect()
}

/// Pose-based speed, course, heading and lateral acceleration on the 100 Hz grid.
pub struct Kin {
    pub t: Vec<f64>,
    pub v: Vec<f64>,
    pub beta: Vec<f64>,
    pub ay: Vec<f64>,
    pub ax: Vec<f64>,
    pub wheel: Vec<f64>,
}

pub fn kinematics(s: &Series) -> Kin {
    let t = grid(s);
    let ot: Vec<f64> = s.odom.iter().map(|o| o[0]).collect();
    let col = |k: usize| -> Vec<f64> { s.odom.iter().map(|o| o[k]).collect() };
    let x = boxcar(&resample(&ot, &col(1), &t), 9);
    let y = boxcar(&resample(&ot, &col(2), &t), 9);
    let yaw = resample(&ot, &unwrap(&col(3)), &t);
    let (vx, vy) = (gradient(&x, DT), gradient(&y, DT));
    let v: Vec<f64> = vx.iter().zip(&vy).map(|(a, b)| a.hypot(*b)).collect();
    let beta: Vec<f64> = (0..t.len()).map(|i| wrap(vy[i].atan2(vx[i]) - yaw[i])).collect();
    let it: Vec<f64> = s.imu.iter().map(|w| w[0]).collect();
    let iw: Vec<f64> = s.imu.iter().map(|w| w[1]).collect();
    let r = boxcar(&resample(&it, &iw, &t), 9);
    let ay: Vec<f64> = v.iter().zip(&r).map(|(a, b)| a * b).collect();
    let vs = boxcar(&v, 25);
    let ax = boxcar(&gradient(&vs, DT), 25);
    let wt: Vec<f64> = s.wheel.iter().map(|w| w[0]).collect();
    let wv: Vec<f64> = s.wheel.iter().map(|w| w[1]).collect();
    let wheel = boxcar(&resample(&wt, &wv, &t), 15);
    Kin { t, v: vs, beta, ay, ax, wheel }
}

/// ff delta -> yaw rate with a pure delay and a first-order lag; returns the rms of yaw rate - g * model.
fn delay_rms(t: &[f64], v: &[f64], delta: &[f64], r: &[f64], d: f64, lag: f64) -> f64 {
    let a = DT / (lag + DT);
    let mut m = 0.0;
    let (mut sxy, mut sxx, mut syy, mut n) = (0.0, 0.0, 0.0, 0.0);
    let mut model = Vec::with_capacity(t.len());
    for i in 0..t.len() {
        let dd = interp(t, delta, t[i] - d);
        let r0 = v[i] * dd.tan() / L_WHEELBASE;
        m = if i == 0 { r0 } else { m + a * (r0 - m) };
        model.push(m);
    }
    for i in 0..t.len() {
        if v[i] > 1.5 {
            sxy += model[i] * r[i];
            sxx += model[i] * model[i];
            syy += r[i] * r[i];
            n += 1.0;
        }
    }
    if n < 100.0 || sxx <= 0.0 {
        return f64::INFINITY;
    }
    let g = sxy / sxx;
    ((syy - 2.0 * g * sxy + g * g * sxx) / n).max(0.0).sqrt()
}

pub fn analyse(s: &Series) -> Report {
    let mut rep = Report::default();
    let k = kinematics(s);
    rep.seconds = k.t.len() as f64 * DT;
    // ---- body slip
    let mut fit = SlipFit::new(1.0);
    let bins = [(-4.0, -2.5), (-2.5, -1.0), (-1.0, -0.3), (-0.3, 0.3), (0.3, 1.0), (1.0, 2.5), (2.5, 4.0), (4.0, 5.5)];
    let mut bv: Vec<Vec<f64>> = vec![vec![]; bins.len()];
    for i in 0..k.t.len() {
        if k.v[i] > 1.5 && k.ay[i].abs() < 4.5 {
            fit.push(k.ay[i], k.beta[i]);
        }
        if k.v[i] > 1.5 {
            if let Some(j) = bins.iter().position(|&(lo, hi)| k.ay[i] >= lo && k.ay[i] < hi) {
                bv[j].push(k.beta[i]);
            }
        }
    }
    rep.slip = fit.solve();
    rep.slip_n = (fit.n_left, fit.n_right);
    rep.slip_bins = bins.iter().zip(bv.iter_mut()).map(|(&(lo, hi), v)| (lo, hi, v.len(), median(v))).collect();
    // ---- ff-based: steering gain and delay
    if s.ff.len() > 200 {
        let ft: Vec<f64> = s.ff.iter().map(|f| f[0]).collect();
        let (a, b) = (ft[0] + 1.0, ft[ft.len() - 1] - 1.0);
        let tt: Vec<f64> = (0..((b - a) / DT) as usize).map(|i| a + i as f64 * DT).collect();
        let col = |c: usize| resample(&ft, &s.ff.iter().map(|f| f[c]).collect::<Vec<_>>(), &tt);
        let (delta, v, r) = (col(5), col(9), boxcar(&col(10), 5));
        // delay grid
        let mut best = (f64::INFINITY, 0.0, 0.0);
        for di in 0..=25 {
            for li in 0..=15 {
                let (d, l) = (di as f64 * 0.01, li as f64 * 0.01);
                let e = delay_rms(&tt, &v, &delta, &r, d, l);
                if e < best.0 {
                    best = (e, d, l);
                }
            }
        }
        rep.delay = best.0.is_finite().then_some((best.1, best.2, best.0));
        // gain per speed, with the measured total delay
        let dtot = best.1 + best.2;
        let vb = [(1.0, 2.0), (2.0, 2.5), (2.5, 3.0), (3.0, 3.5), (3.5, 4.0), (4.0, 5.0), (5.0, 7.0)];
        let mut gl: Vec<Vec<f64>> = vec![vec![]; vb.len()];
        let mut gr: Vec<Vec<f64>> = vec![vec![]; vb.len()];
        for i in 0..tt.len() {
            let dd = interp(&tt, &delta, tt[i] - dtot);
            let kg = dd.tan() / L_WHEELBASE;
            if v[i] < 1.0 || kg.abs() < 0.15 || (v[i] * r[i]).abs() > 3.5 || (kg * r[i]) <= 0.0 {
                continue;
            }
            let g = r[i] / (v[i] * kg);
            if !(0.2..3.0).contains(&g) {
                continue;
            }
            if let Some(j) = vb.iter().position(|&(lo, hi)| v[i] >= lo && v[i] < hi) {
                if kg > 0.0 { gl[j].push(g) } else { gr[j].push(g) }
            }
        }
        let mut num = 0.0;
        let mut den = 0.0;
        let mut nr = 0usize;
        for (j, &(lo, hi)) in vb.iter().enumerate() {
            let nl = gl[j].len();
            let ml = median(&mut gl[j]);
            rep.g_left.push((0.5 * (lo + hi), nl, ml));
            if nl > 30 && gr[j].len() > 30 {
                let mr = median(&mut gr[j]);
                num += mr / ml * gr[j].len() as f64;
                den += gr[j].len() as f64;
                nr += gr[j].len();
            }
        }
        rep.g_right = (den > 0.0).then_some((num / den, nr));
    }
    // ---- accelerations (true speed from the pose)
    let mut acc: Vec<f64> = vec![];
    let (mut wa, mut wb) = (vec![], vec![]);
    for i in 0..k.t.len() {
        if k.v[i] > 1.0 {
            acc.push(k.ax[i]);
            if k.ax[i] > 2.0 {
                wa.push(k.wheel[i] / k.v[i]);
            }
            if k.ax[i] < -2.0 {
                wb.push(k.wheel[i] / k.v[i]);
            }
        }
    }
    if acc.len() > 100 {
        let p99 = percentile(&mut acc.clone(), 99.0);
        let p1 = percentile(&mut acc, 1.0);
        rep.accel = Some((p99, p1, median(&mut wa), median(&mut wb)));
    }
    rep
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lsq_recovers_a_line() {
        let mut f = SlipFit::new(1.0);
        for i in -40..=40 {
            let ay = i as f64 * 0.1;
            let beta = 0.002 - 0.02 * ay.max(0.0) - 0.01 * ay.min(0.0);
            f.push(ay, beta);
        }
        let s = f.solve().unwrap();
        assert!((s.beta0 - 0.002).abs() < 1e-9 && (s.k_left - 0.02).abs() < 1e-9 && (s.k_right - 0.01).abs() < 1e-9);
    }

    #[test]
    fn helpers() {
        assert_eq!(boxcar(&[1.0, 2.0, 3.0], 3), vec![1.5, 2.0, 2.5]);
        assert!((interp(&[0.0, 1.0], &[0.0, 10.0], 0.25) - 2.5).abs() < 1e-12);
        let u = unwrap(&[3.0, -3.0]);
        assert!(u[1] > 3.0);
    }
}
