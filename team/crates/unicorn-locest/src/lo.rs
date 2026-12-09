//! 2D lidar odometry (locest_ros/lo.py): scan-to-local-map point-to-line ICP with a wheel / gyro prior, in its own
//! odometry frame O. Ported: the configuration two-stage uses (soft thickness weighting, no `sided`, no `quad`,
//! no `cap`, minage 0).

use crate::knn::Knn;
use crate::{compose, solve3, wrap, Pose, M3};

/// Frames (t, pose, ..) oldest first: those of the last `l` metres driven (l > 0), else of the last `t` seconds.
pub fn keep_window<T: Clone>(frames: &[(f64, Pose, T)], t_now: f64, t: f64, l: Option<f64>) -> Vec<(f64, Pose, T)> {
    let Some(l) = l.filter(|&l| l > 0.0) else {
        return frames.iter().filter(|f| t_now - f.0 <= t).cloned().collect();
    };
    let n = frames.len();
    if n == 0 {
        return vec![];
    }
    let mut acc = 0.0;
    let mut k = n - 1;
    while k > 0 {
        let (a, b) = (frames[k - 1].1, frames[k].1);
        acc += (b[0] - a[0]).hypot(b[1] - a[1]);
        if acc > l && n - k >= 3 {
            break;
        }
        k -= 1;
    }
    frames[k..].to_vec()
}

/// np.linspace(0, n-1, min(m, n)).astype(int)
pub fn spread(n: usize, m: usize) -> Vec<usize> {
    let k = m.min(n);
    if k == 0 {
        return vec![];
    }
    if k == 1 {
        return vec![0];
    }
    let step = (n - 1) as f64 / (k - 1) as f64;
    (0..k).map(|i| if i == k - 1 { n - 1 } else { (i as f64 * step) as usize }).collect()
}

pub type Pts = std::sync::Arc<(Vec<f64>, Vec<f64>)>;

pub struct LidarOdom {
    pub t: f64,
    pub l: Option<f64>,
    pub vox: f64,
    pub npts: usize,
    pub iters: usize,
    pub cauchy: f64,
    pub knn: usize,
    pub sig_pt: f64,
    pub neff: f64,
    pub prior_scale: f64,
    pub prior_scale_yaw: f64,
    pub gate_end: f64,
    pub soft: bool,
    pub flat_tol: f64,
    /// (t, pose in O, base-frame points)
    pub frames: Vec<(f64, Pose, Pts)>,
    pub pose: Option<Pose>,
    m: Vec<(f64, f64)>,
    tree: Option<Knn>,
    nrm: Vec<(f64, f64)>,
    wq: Vec<f64>,
    flat: Vec<bool>,
}

impl LidarOdom {
    pub fn new(t: f64, neff: f64, prior_scale: f64, prior_scale_yaw: f64, soft: bool) -> Self {
        Self {
            t,
            l: None,
            vox: 0.04,
            npts: 400,
            iters: 10,
            cauchy: 0.03,
            knn: 6,
            sig_pt: 0.03,
            neff,
            prior_scale,
            prior_scale_yaw,
            gate_end: 0.05,
            soft,
            flat_tol: 0.01,
            frames: vec![],
            pose: None,
            m: vec![],
            tree: None,
            nrm: vec![],
            wq: vec![],
            flat: vec![],
        }
    }

    fn rebuild(&mut self, t_now: f64) {
        self.frames = keep_window(&self.frames, t_now, self.t, self.l);
        // newest first; one point per vox cell, the first (newest) wins; kept in that order
        let mut seen = std::collections::HashSet::new();
        let mut m = vec![];
        for (_, x, pts) in self.frames.iter().rev() {
            let (s, c) = x[2].sin_cos();
            for i in 0..pts.0.len() {
                let (px, py) = (pts.0[i], pts.1[i]);
                let (gx, gy) = (x[0] + c * px - s * py, x[1] + s * px + c * py);
                if seen.insert(((gx / self.vox).floor() as i64, (gy / self.vox).floor() as i64)) {
                    m.push((gx, gy));
                }
            }
        }
        let tree = Knn::new(m.clone(), 0.1);
        let k = self.knn.min(m.len());
        let (mut nrm, mut wq, mut flat) = (Vec::with_capacity(m.len()), Vec::with_capacity(m.len()), Vec::with_capacity(m.len()));
        for &(x, y) in &m {
            let nb = tree.knn(x, y, k);
            let kk = nb.len() as f64;
            let (mx, my) = nb.iter().fold((0.0, 0.0), |a, &(j, _)| (a.0 + m[j].0, a.1 + m[j].1));
            let (mx, my) = (mx / kk, my / kk);
            let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
            for &(j, _) in &nb {
                let (dx, dy) = (m[j].0 - mx, m[j].1 - my);
                sxx += dx * dx;
                syy += dy * dy;
                sxy += dx * dy;
            }
            (sxx, syy, sxy) = (sxx / kk, syy / kk, sxy / kk);
            let ang = 0.5 * (2.0 * sxy).atan2(sxx - syy);
            nrm.push((-ang.sin(), ang.cos()));
            let lam = 0.5 * (sxx + syy) - ((0.5 * (sxx - syy)).powi(2) + sxy * sxy).sqrt();
            if self.soft {
                wq.push(self.sig_pt * self.sig_pt / (self.sig_pt * self.sig_pt + lam.max(0.0)));
                flat.push(nb.len() >= 3);
            } else {
                wq.push(1.0);
                flat.push(lam < self.flat_tol * self.flat_tol);
            }
        }
        self.m = m;
        self.tree = Some(tree);
        self.nrm = nrm;
        self.wq = wq;
        self.flat = flat;
    }

    /// Adds a scan (base-frame points); `d_odo`: wheel / gyro motion since the previous scan (previous base frame),
    /// `w_odo` its information. Returns the pose in O.
    pub fn add(&mut self, t: f64, px: &[f64], py: &[f64], d_odo: &Pose, w_odo: &M3) -> Pose {
        let pts: Pts = std::sync::Arc::new((px.to_vec(), py.to_vec()));
        let Some(pose) = self.pose else {
            self.pose = Some([0.0; 3]);
            self.frames.push((t, [0.0; 3], pts));
            self.rebuild(t);
            return [0.0; 3];
        };
        let xp = compose(&pose, d_odo);
        let mut x = xp;
        let sel = spread(px.len(), self.npts);
        let (qx, qy): (Vec<f64>, Vec<f64>) = sel.iter().map(|&i| (px[i], py[i])).unzip();
        let tree = self.tree.as_ref().unwrap();
        // the odometry prior rotated into the world frame at the previous pose, scaled
        let (s0, c0) = pose[2].sin_cos();
        let rb = [[c0, -s0, 0.0], [s0, c0, 0.0], [0.0, 0.0, 1.0]];
        let sc = [self.prior_scale.sqrt(), self.prior_scale.sqrt(), self.prior_scale_yaw.sqrt()];
        let rwr = unicorn_mapper::math::mul(&unicorn_mapper::math::mul(&rb, w_odo), &unicorn_mapper::math::tr(&rb));
        let mut wp = [[0.0; 3]; 3];
        for a in 0..3 {
            for b in 0..3 {
                wp[a][b] = sc[a] * rwr[a][b] * sc[b];
            }
        }
        let n = qx.len();
        let mut d = vec![0.0; n];
        let mut jn = vec![(0usize, 0.0f64); n];
        for it in 0..self.iters {
            let gate = self.gate_end.max(0.20 * 0.7f64.powi(it as i32));
            let (s, c) = x[2].sin_cos();
            let mut nuse = 0usize;
            for i in 0..n {
                let (mx, my) = (x[0] + c * qx[i] - s * qy[i], x[1] + s * qx[i] + c * qy[i]);
                let (j, dist) = tree.nearest(mx, my);
                let (nx, ny) = self.nrm[j];
                let q = self.m[j];
                d[i] = nx * (mx - q.0) + ny * (my - q.1);
                jn[i] = (j, dist);
                if dist < gate && self.flat[j] {
                    nuse += 1;
                }
            }
            if nuse < 30 {
                break;
            }
            let mut h = [[0.0; 3]; 3];
            let mut g = [0.0; 3];
            let scale = self.neff / nuse as f64 / (self.sig_pt * self.sig_pt);
            for i in 0..n {
                let (j, dist) = jn[i];
                if !(dist < gate && self.flat[j]) {
                    continue;
                }
                let w = self.wq[j] / (1.0 + (d[i] / self.cauchy).powi(2)) * scale;
                let (nx, ny) = self.nrm[j];
                let jj = [nx, ny, nx * (-s * qx[i] - c * qy[i]) + ny * (c * qx[i] - s * qy[i])];
                for a in 0..3 {
                    g[a] += w * jj[a] * d[i];
                    for b in 0..3 {
                        h[a][b] += w * jj[a] * jj[b];
                    }
                }
            }
            let r = [x[0] - xp[0], x[1] - xp[1], wrap(x[2] - xp[2])];
            let wr = unicorn_mapper::math::mv(&wp, &r);
            let mut a = unicorn_mapper::math::add(&h, &wp);
            for k in 0..3 {
                a[k][k] += 1e-9;
            }
            let Some(st) = solve3(&a, &[g[0] + wr[0], g[1] + wr[1], g[2] + wr[2]]) else { break };
            x = [x[0] - st[0], x[1] - st[1], wrap(x[2] - st[2])];
            if gate <= self.gate_end && st[0].abs().max(st[1].abs()) < 1e-4 && st[2].abs() < 1e-4 {
                break;
            }
        }
        self.pose = Some(x);
        if self.l.is_some_and(|l| l > 0.0) {
            if let Some(last) = self.frames.last() {
                let xl = last.1;
                if (x[0] - xl[0]).hypot(x[1] - xl[1]) < 0.02 && wrap(x[2] - xl[2]).abs() < 1f64.to_radians() {
                    return x;
                }
            }
        }
        self.frames.push((t, x, pts));
        self.rebuild(t);
        x
    }
}
