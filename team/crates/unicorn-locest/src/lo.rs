//! ③ 2D lidar odometry (locest_ros/lo.py): each scan matched to the local map of the recent scans by point-to-line ICP,
//! with the motion since the previous scan as prior. Poses are in its own frame O (the first scan is the origin).
//! Ported: the configuration two-stage uses (soft thickness weighting, no `sided`, no `quad`, no `cap`, minage 0).

use crate::knn::Knn;
use crate::params::LoParams;
use crate::{compose, mul, mv, solve3, tr, wrap, Frame, Normal, Pose, M3};

/// Frames (t, pose, ..) oldest first: those of the last `l` metres driven (l > 0; at least 3), else of the last `t` s.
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

/// m indices spread evenly over 0..n (np.linspace(0, n-1, min(m, n)).astype(int)).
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

/// A scan's points in base_link (xs, ys), shared between the frames and the two-stage submap.
pub type Pts = std::sync::Arc<(Vec<f64>, Vec<f64>)>;

/// The local map: points (one per voxel, newest first), their search tree, and per point the line normal and weight.
#[derive(Default)]
struct LocalMap {
    m: Vec<(f64, f64)>,
    tree: Option<Knn>,
    nrm: Vec<(f64, f64)>,
    /// weight from flatness (soft) or 1
    wq: Vec<f64>,
    /// usable at all
    flat: Vec<bool>,
}

impl LocalMap {
    /// Built from the frames, newest first: one point per vox cell (the newest wins); the normal and flatness of each
    /// point from its knn nearest neighbours (PCA of their covariance).
    fn build(frames: &[(f64, Pose, Pts)], p: &LoParams) -> Self {
        let mut seen = std::collections::HashSet::new();
        let mut m = vec![];
        for (_, x, pts) in frames.iter().rev() {
            let fr = Frame::of(x);
            for i in 0..pts.0.len() {
                let (gx, gy) = fr.apply(pts.0[i], pts.1[i]);
                if seen.insert(((gx / p.vox).floor() as i64, (gy / p.vox).floor() as i64)) {
                    m.push((gx, gy));
                }
            }
        }
        let tree = Knn::new(m.clone(), 0.1);
        let k = p.knn.min(m.len());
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
            // the line through the neighbours: its normal, and the spread across it (smallest eigenvalue)
            let ang = 0.5 * (2.0 * sxy).atan2(sxx - syy);
            nrm.push((-ang.sin(), ang.cos()));
            let lam = 0.5 * (sxx + syy) - ((0.5 * (sxx - syy)).powi(2) + sxy * sxy).sqrt();
            if p.soft {
                wq.push(p.sig_pt * p.sig_pt / (p.sig_pt * p.sig_pt + lam.max(0.0)));
                flat.push(nb.len() >= 3);
            } else {
                wq.push(1.0);
                flat.push(lam < p.flat_tol * p.flat_tol);
            }
        }
        Self { m, tree: Some(tree), nrm, wq, flat }
    }
}

/// The last ICP's normal equations (diagnostics, read-only): data part H (as modelled: n_eff points of sig_pt), the
/// prior's information W (both in O, about the pose), and the number of scan points used.
#[derive(Debug, Clone, Copy, Default)]
pub struct IcpDiag {
    pub h: M3,
    pub prior: M3,
    pub used: usize,
}

#[derive(Default)]
pub struct LidarOdom {
    pub last: IcpDiag,
    /// (t, pose in O, base-frame points), oldest first
    pub frames: Vec<(f64, Pose, Pts)>,
    pub pose: Option<Pose>,
    map: LocalMap,
}

impl LidarOdom {
    pub fn new() -> Self {
        Self::default()
    }

    fn window(p: &LoParams) -> Option<f64> {
        (p.sub_l > 0.0).then_some(p.sub_l)
    }

    fn rebuild(&mut self, t_now: f64, p: &LoParams) {
        self.frames = keep_window(&self.frames, t_now, p.sub_t, Self::window(p));
        self.map = LocalMap::build(&self.frames, p);
    }

    /// Adds a scan (base-frame points); `d_odo`: the motion since the previous scan (in the previous base frame),
    /// `w_odo` its information. Returns the pose in O.
    pub fn add(&mut self, t: f64, px: &[f64], py: &[f64], d_odo: &Pose, w_odo: &M3, p: &LoParams) -> Pose {
        let pts: Pts = std::sync::Arc::new((px.to_vec(), py.to_vec()));
        let Some(pose) = self.pose else {
            self.pose = Some([0.0; 3]);
            self.frames.push((t, [0.0; 3], pts));
            self.rebuild(t, p);
            return [0.0; 3];
        };
        let xp = compose(&pose, d_odo);
        let (x, diag) = self.icp(&xp, &pose, px, py, w_odo, p);
        self.last = diag;
        self.pose = Some(x);
        if Self::window(p).is_some() {
            if let Some(last) = self.frames.last() {
                let xl = last.1;
                if (x[0] - xl[0]).hypot(x[1] - xl[1]) < p.min_move && wrap(x[2] - xl[2]).abs() < p.min_turn.to_radians() {
                    return x;
                }
            }
        }
        self.frames.push((t, x, pts));
        self.rebuild(t, p);
        x
    }

    /// ICP from the prediction xp (prev: the previous pose, for rotating the prior into O).
    fn icp(&self, xp: &Pose, prev: &Pose, px: &[f64], py: &[f64], w_odo: &M3, p: &LoParams) -> (Pose, IcpDiag) {
        let lm = &self.map;
        let tree = lm.tree.as_ref().unwrap();
        let sel = spread(px.len(), p.npts);
        let (qx, qy): (Vec<f64>, Vec<f64>) = sel.iter().map(|&i| (px[i], py[i])).unzip();
        // the prior's information rotated into O at the previous pose, scaled
        let (s0, c0) = prev[2].sin_cos();
        let rb = [[c0, -s0, 0.0], [s0, c0, 0.0], [0.0, 0.0, 1.0]];
        let sc = [p.prior_xy.sqrt(), p.prior_xy.sqrt(), p.prior_yaw.sqrt()];
        let rwr = mul(&mul(&rb, w_odo), &tr(&rb));
        let mut wp = [[0.0; 3]; 3];
        for a in 0..3 {
            for b in 0..3 {
                wp[a][b] = sc[a] * rwr[a][b] * sc[b];
            }
        }
        let n = qx.len();
        let mut d = vec![0.0; n];
        let mut jn = vec![(0usize, 0.0f64); n];
        let mut x = *xp;
        let mut diag = IcpDiag { prior: wp, ..Default::default() };
        for it in 0..p.iters {
            let gate = p.gate_end.max(p.gate0 * p.gate_shrink.powi(it as i32));
            let fr = Frame::of(&x);
            // nearest local-map point and the point-to-line distance of every scan point
            let mut nuse = 0usize;
            for i in 0..n {
                let (mx, my) = fr.apply(qx[i], qy[i]);
                let (j, dist) = tree.nearest(mx, my);
                let (nx, ny) = lm.nrm[j];
                let q = lm.m[j];
                d[i] = nx * (mx - q.0) + ny * (my - q.1);
                jn[i] = (j, dist);
                if dist < gate && lm.flat[j] {
                    nuse += 1;
                }
            }
            if nuse < 30 {
                break;
            }
            let mut ne = Normal::default();
            let scale = p.n_eff / nuse as f64 / (p.sig_pt * p.sig_pt);
            for i in 0..n {
                let (j, dist) = jn[i];
                if !(dist < gate && lm.flat[j]) {
                    continue;
                }
                let w = lm.wq[j] / (1.0 + (d[i] / p.cauchy).powi(2)) * scale;
                let (nx, ny) = lm.nrm[j];
                ne.add(w, &fr.jacobian(nx, ny, qx[i], qy[i]), d[i]);
            }
            // + the prior
            (diag.h, diag.used) = (ne.h, nuse);
            let r = [x[0] - xp[0], x[1] - xp[1], wrap(x[2] - xp[2])];
            let wr = mv(&wp, &r);
            let mut a = crate::add(&ne.h, &wp);
            for k in 0..3 {
                a[k][k] += 1e-9;
            }
            let Some(st) = solve3(&a, &[ne.g[0] + wr[0], ne.g[1] + wr[1], ne.g[2] + wr[2]]) else { break };
            x = [x[0] - st[0], x[1] - st[1], wrap(x[2] - st[2])];
            if gate <= p.gate_end && st[0].abs().max(st[1].abs()) < 1e-4 && st[2].abs() < 1e-4 {
                break;
            }
        }
        (x, diag)
    }
}
