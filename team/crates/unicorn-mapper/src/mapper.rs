//! The mapper: feed IMU, wheel speed and scans in time order; keyframes, scan matching and loop closures happen as the
//! data arrives (live), `finish` runs the last optimization, `render` places every scan (as locest.mapper `build` /
//! `render`).

use std::collections::{HashMap, VecDeque};

use crate::dr::{DeadReckoning, NoiseModel};
use crate::field::DistanceField;
use crate::graph::{Graph, Kind};
use crate::math::{brot, inv, mul, oplus, rel, scale, tr, wrap, Pose, M3};

#[derive(Debug, Clone)]
pub struct Params {
    pub kf_dist: f64,
    /// [deg]
    pub kf_yaw: f64,
    /// previous keyframes in the sequential submap
    pub submap_n: usize,
    /// keyframes on each side of a loop candidate
    pub loop_n: usize,
    /// candidate radius [m] and the least time between the two visits [s]
    pub loop_dist: f64,
    pub loop_dt: f64,
    pub loop_min_inl: f64,
    pub loop_w: f64,
    /// keyframes between loop searches
    pub loop_every: usize,
    /// scan information = n_eff / N / sig² · JᵀWJ (as in the localizer)
    pub n_eff: f64,
    pub sig_scan: f64,
    pub cauchy: f64,
    pub beam_step: usize,
    pub min_range: f64,
    pub max_range: f64,
    pub res: f64,
    pub min_hits: u32,
    pub noise: NoiseModel,
    pub use_loops: bool,
    /// still start used for the gyro bias [s]
    pub bias_init_s: f64,
    /// gyro bias given [rad/s] instead of the still start's
    pub bias: Option<f64>,
    /// prior on the residual gyro bias: ±1/bb_w rad/s
    pub bb_w: f64,
    /// laser in base_link (x, y, yaw)
    pub laser: Pose,
    /// beams blanked (laser frame, [deg] from..to): the car's own body
    pub mask_deg: Vec<(f64, f64)>,
    /// map frame: pose of the first keyframe
    pub anchor: Pose,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            kf_dist: 0.3,
            kf_yaw: 8.0,
            submap_n: 20,
            loop_n: 12,
            loop_dist: 2.0,
            loop_dt: 5.0,
            loop_min_inl: 0.85,
            loop_w: 1.0,
            loop_every: 10,
            n_eff: 80.0,
            sig_scan: 0.05,
            cauchy: 0.03,
            beam_step: 2,
            min_range: 0.15,
            max_range: 8.0,
            res: 0.025,
            min_hits: 3,
            noise: NoiseModel { sig_v0: 0.03, sig_vk: 0.02, sig_lat0: 0.05, sig_latk: 0.03, sig_w0: 0.03, sig_wk: 0.03 },
            use_loops: true,
            bias_init_s: 1.0,
            bias: None,
            bb_w: 2000.0,
            laser: [0.0; 3],
            mask_deg: vec![],
            anchor: [0.0; 3],
        }
    }
}

/// One LaserScan: stamp of the first beam, time between beams, angles, ranges.
#[derive(Debug, Clone)]
pub struct Scan {
    pub t0: f64,
    pub dt_beam: f64,
    pub angle_min: f64,
    pub angle_inc: f64,
    pub ranges: Vec<f32>,
}

impl Scan {
    pub fn t_last(&self) -> f64 {
        self.t0 + self.dt_beam * (self.ranges.len().saturating_sub(1)) as f64
    }
}

/// A scan kept for the map: its last-beam time and deskewed points in base_link at that time.
struct Placed {
    t: f64,
    pts: Vec<(f32, f32)>,
}

pub struct Keyframe {
    pub t: f64,
    /// dead-reckoned pose
    pub xd: Pose,
    pub pts: Vec<(f64, f64)>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Stats {
    pub keyframes: usize,
    pub loops: usize,
    pub scale: f64,
    pub bias: f64,
    pub cost: f64,
    pub optimizations: usize,
}

pub struct Mapper {
    pub p: Params,
    imu: VecDeque<(f64, f64)>,
    odom: Vec<(f64, f64)>,
    scans: VecDeque<Scan>,
    t_first: Option<f64>,
    dr: Option<DeadReckoning>,
    pub kf: Vec<Keyframe>,
    pub nodes: Vec<Pose>,
    pub graph: Graph,
    pub sc: f64,
    pub bb: f64,
    placed: Vec<Placed>,
    loops: usize,
    new_loops: usize,
    pub cost: f64,
    pub optimizations: usize,
    /// all IMU samples before the bias is known (to start the dead reckoning 0.2 s before the first scan)
    early: Vec<(f64, f64)>,
}

impl Mapper {
    pub fn new(p: Params) -> Self {
        Self {
            p,
            imu: VecDeque::new(),
            odom: Vec::new(),
            scans: VecDeque::new(),
            t_first: None,
            dr: None,
            kf: Vec::new(),
            nodes: Vec::new(),
            graph: Graph::default(),
            sc: 1.0,
            bb: 0.0,
            placed: Vec::new(),
            loops: 0,
            new_loops: 0,
            cost: 0.0,
            optimizations: 0,
            early: Vec::new(),
        }
    }

    pub fn push_imu(&mut self, t: f64, yaw_rate: f64) {
        if self.dr.is_none() {
            self.early.push((t, yaw_rate));
        } else {
            self.imu.push_back((t, yaw_rate));
        }
        self.step();
    }

    pub fn push_odom(&mut self, t: f64, v: f64) {
        if self.odom.last().is_none_or(|o| t > o.0) {
            self.odom.push((t, v));
        }
        self.step();
    }

    pub fn push_scan(&mut self, s: Scan) {
        if self.t_first.is_none() {
            self.t_first = Some(s.t0);
        }
        self.scans.push_back(s);
        self.step();
    }

    fn wheel(&self, t: f64) -> f64 {
        let o = &self.odom;
        let i = o.partition_point(|x| x.0 < t);
        if i == 0 {
            return o.first().map_or(0.0, |x| x.1);
        }
        if i >= o.len() {
            return o[o.len() - 1].1;
        }
        let (a, b) = (o[i - 1], o[i]);
        a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0).max(1e-12)
    }

    /// Advance as far as the data allows.
    fn step(&mut self) {
        let Some(t0) = self.t_first else { return };
        let t_odom = self.odom.last().map_or(f64::NEG_INFINITY, |o| o.0);
        if self.dr.is_none() {
            // gyro bias: median yaw rate over the still start (wheel speed ~0), once that second is in
            let t_end = t0 + self.p.bias_init_s;
            if t_odom < t_end || self.early.last().is_none_or(|x| x.0 < t_end) {
                return;
            }
            let still: Vec<(f64, f64)> = self.early.iter().filter(|x| x.0 >= t0 && x.0 < t_end).copied().collect();
            let moving = still.iter().any(|x| self.wheel(x.0).abs() >= 0.05);
            let mut w: Vec<f64> = still.iter().map(|x| x.1).collect();
            w.sort_by(f64::total_cmp);
            let median = if w.is_empty() {
                0.0
            } else if w.len() % 2 == 1 {
                w[w.len() / 2]
            } else {
                0.5 * (w[w.len() / 2 - 1] + w[w.len() / 2])
            };
            let bias = self.p.bias.unwrap_or(if moving || w.is_empty() { 0.0 } else { median });
            self.dr = Some(DeadReckoning::new(bias));
            let early = std::mem::take(&mut self.early);
            self.imu.extend(early.into_iter().filter(|x| x.0 >= t0 - 0.2));
        }
        // dead reckoning up to the latest wheel speed
        while let Some(&(t, w)) = self.imu.front() {
            if t > t_odom {
                break;
            }
            self.imu.pop_front();
            let v = self.wheel(t);
            self.dr.as_mut().unwrap().push(t, w, v);
        }
        // scans whose last beam the dead reckoning covers
        let t_dr = self.dr.as_ref().unwrap().t_end();
        while self.scans.front().is_some_and(|s| s.t_last() <= t_dr) {
            let s = self.scans.pop_front().unwrap();
            self.scan(&s);
        }
    }

    /// Deskewed beam endpoints in base_link at the last-beam time.
    fn points(&self, s: &Scan) -> (f64, Vec<(f64, f64)>) {
        let dr = self.dr.as_ref().unwrap();
        let p = &self.p;
        let n = s.ranges.len();
        let tr_ = s.t_last();
        let x0 = dr.pose(tr_);
        let (s0, c0) = x0[2].sin_cos();
        let (lx, ly, lyaw) = (p.laser[0], p.laser[1], p.laser[2]);
        let mut out = Vec::with_capacity(n / p.beam_step.max(1) + 1);
        for idx in (0..n).step_by(p.beam_step.max(1)) {
            let r = f64::from(s.ranges[idx]);
            if !(r.is_finite() && r > p.min_range && r < p.max_range) {
                continue;
            }
            let al = s.angle_min + s.angle_inc * idx as f64;
            if !p.mask_deg.is_empty() {
                let d = al.to_degrees();
                if p.mask_deg.iter().any(|&(lo, hi)| d >= lo && d <= hi) {
                    continue;
                }
            }
            let a = al + lyaw;
            let (px, py) = (lx + r * a.cos(), ly + r * a.sin());
            let b = dr.pose(s.t0 + s.dt_beam * idx as f64);
            let (dx, dy) = (b[0] - x0[0], b[1] - x0[1]);
            let (rx, ry, ra) = (c0 * dx + s0 * dy, -s0 * dx + c0 * dy, b[2] - x0[2]);
            let (sa, ca) = ra.sin_cos();
            out.push((rx + ca * px - sa * py, ry + sa * px + ca * py));
        }
        (tr_, out)
    }

    fn scan(&mut self, s: &Scan) {
        let t0 = self.t_first.unwrap();
        if s.t0 < t0 {
            return;
        }
        let (tr_, pts) = self.points(s);
        self.placed.push(Placed { t: tr_, pts: pts.iter().map(|&(x, y)| (x as f32, y as f32)).collect() });
        let xd = self.dr.as_ref().unwrap().pose(tr_);
        if let Some(last) = self.kf.last() {
            let z = rel(&last.xd, &xd);
            if z[0].hypot(z[1]) < self.p.kf_dist && z[2].to_degrees().abs() < self.p.kf_yaw {
                return;
            }
        }
        self.kf.push(Keyframe { t: tr_, xd, pts });
        self.add_keyframe();
    }

    fn submap(&self, ids: impl Iterator<Item = usize>) -> DistanceField {
        let res = self.p.res;
        let mut cells: HashMap<(i64, i64), ()> = HashMap::new();
        for i in ids {
            let x = &self.nodes[i];
            let (s, c) = x[2].sin_cos();
            for &(px, py) in &self.kf[i].pts {
                let (gx, gy) = (x[0] + c * px - s * py, x[1] + s * px + c * py);
                cells.insert(((gx / res).floor() as i64, (gy / res).floor() as i64), ());
            }
        }
        let c: Vec<(f64, f64)> = cells.keys().map(|&(a, b)| ((a as f64 + 0.5) * res, (b as f64 + 0.5) * res)).collect();
        DistanceField::from_cells(&c, res, 1.0)
    }

    /// Scan points (base frame) against a field from x0, with the prior information `pw` on the offset from x0.
    /// Returns (pose, Hessian of the scan term, inlier fraction).
    fn matched(&self, f: &DistanceField, pts: &[(f64, f64)], x0: &Pose, pw: &M3) -> (Pose, M3, f64) {
        let p = &self.p;
        let n = pts.len().max(1) as f64;
        let k = p.n_eff / n / (p.sig_scan * p.sig_scan);
        let mut x = *x0;
        let mut hs = [[0.0; 3]; 3];
        let mut inl = 0.0;
        for _ in 0..20 {
            let (s, c) = x[2].sin_cos();
            hs = [[0.0; 3]; 3];
            let mut gs = [0.0; 3];
            let (mut n_use, mut n_in) = (0usize, 0usize);
            for &(px, py) in pts {
                let (d, gx, gy) = f.query(x[0] + c * px - s * py, x[1] + s * px + c * py);
                if d >= 0.9 * f.max_dist {
                    continue;
                }
                n_use += 1;
                if d < 0.03 {
                    n_in += 1;
                }
                let w = k / (1.0 + (d / p.cauchy).powi(2));
                let j = [gx, gy, gx * (-s * px - c * py) + gy * (c * px - s * py)];
                for a in 0..3 {
                    gs[a] += w * j[a] * d;
                    for b in 0..3 {
                        hs[a][b] += w * j[a] * j[b];
                    }
                }
            }
            inl = if n_use > 0 { n_in as f64 / n_use as f64 } else { 0.0 };
            let dx = [x[0] - x0[0], x[1] - x0[1], wrap(x[2] - x0[2])];
            let a = crate::math::add(&hs, pw);
            let pdx = crate::math::mv(pw, &dx);
            let rhs = [gs[0] + pdx[0], gs[1] + pdx[1], gs[2] + pdx[2]];
            let Some(ai) = inv(&a) else { break };
            let st = crate::math::mv(&ai, &rhs);
            x = [x[0] - st[0], x[1] - st[1], wrap(x[2] - st[2])];
            if st.iter().map(|v| v.abs()).fold(0.0, f64::max) < 1e-5 {
                break;
            }
        }
        (x, hs, inl)
    }

    fn add_keyframe(&mut self) {
        let k = self.kf.len() - 1;
        if k == 0 {
            self.nodes.push(oplus(&self.p.anchor, &[0.0; 3]));
            return;
        }
        let dr = self.dr.as_ref().unwrap();
        let (ta, tb) = (self.kf[k - 1].t, self.kf[k].t);
        let z = rel(&self.kf[k - 1].xd, &self.kf[k].xd);
        let q = dr.cov(ta, tb, &self.p.noise);
        let qi = inv(&q).unwrap_or([[1e6, 0.0, 0.0], [0.0, 1e6, 0.0], [0.0, 0.0, 1e8]]);
        self.graph.add(k - 1, k, z, &qi, Kind::Odo, tb - ta);
        let xp = oplus(&self.nodes[k - 1], &[z[0] * self.sc, z[1] * self.sc, z[2] - self.bb * (tb - ta)]);
        let f = self.submap(k.saturating_sub(self.p.submap_n)..k);
        let bq = brot(self.nodes[k - 1][2]);
        let pinv = scale(&mul(&mul(&tr(&bq), &qi), &bq), 1e-3); // weak prior: a scan-only measurement
        let pts = std::mem::take(&mut self.kf[k].pts);
        let (x, hs, _) = self.matched(&f, &pts, &xp, &pinv);
        self.kf[k].pts = pts;
        let bi = brot(self.nodes[k - 1][2]);
        let z_scan = rel(&self.nodes[k - 1], &x);
        self.graph.add(k - 1, k, z_scan, &mul(&mul(&bi, &hs), &tr(&bi)), Kind::Scan, 0.0);
        self.nodes.push(x);
        if self.p.use_loops && k % self.p.loop_every == 0 {
            for kk in (k + 1).saturating_sub(self.p.loop_every).max(1)..=k {
                self.search_loops(kk);
            }
            if self.new_loops > 0 {
                self.optimize(50);
                self.new_loops = 0;
            }
        }
    }

    fn search_loops(&mut self, kk: usize) {
        let p = self.p.clone();
        let (tk, xk) = (self.kf[kk].t, self.nodes[kk]);
        let cand: Vec<usize> =
            (0..kk).filter(|&j| tk - self.kf[j].t > p.loop_dt && (self.nodes[j][0] - xk[0]).hypot(self.nodes[j][1] - xk[1]) < p.loop_dist).collect();
        if cand.is_empty() {
            return;
        }
        // one candidate per earlier visit (runs of keyframe indices)
        let mut runs: Vec<Vec<usize>> = vec![vec![cand[0]]];
        for w in cand.windows(2) {
            if w[1] - w[0] > 3 {
                runs.push(vec![]);
            }
            runs.last_mut().unwrap().push(w[1]);
        }
        for run in runs {
            let d = |q: usize| (self.nodes[q][0] - xk[0]).hypot(self.nodes[q][1] - xk[1]);
            let j = *run.iter().min_by(|&&a, &&b| d(a).total_cmp(&d(b))).unwrap();
            let (lo, hi) = (j.saturating_sub(p.loop_n), (j + p.loop_n + 1).min(kk - 1));
            if lo >= hi {
                continue;
            }
            let fj = self.submap(lo..hi);
            let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            let mut best: Option<(Pose, M3, f64)> = None;
            for off in [-0.4, -0.2, 0.0, 0.2, 0.4] {
                let xs = oplus(&xk, &[off, 0.0, 0.0]);
                let m = self.matched(&fj, &self.kf[kk].pts, &xs, &eye);
                if best.as_ref().is_none_or(|b| m.2 > b.2) {
                    best = Some(m);
                }
            }
            let (xm, hm, im) = best.unwrap();
            if im >= p.loop_min_inl {
                let bj = brot(self.nodes[j][2]);
                let info = scale(&mul(&mul(&bj, &hm), &tr(&bj)), p.loop_w);
                self.graph.add(j, kk, rel(&self.nodes[j], &xm), &info, Kind::Loop, 0.0);
                self.loops += 1;
                self.new_loops += 1;
            }
        }
    }

    fn optimize(&mut self, iters: usize) {
        let (mut sc, mut bb) = (self.sc, self.bb);
        self.cost = self.graph.optimize(&mut self.nodes, &mut sc, &mut bb, self.p.bb_w, iters);
        (self.sc, self.bb) = (sc, bb);
        self.optimizations += 1;
    }

    /// Process what is still buffered and optimize once more (end of a bag / end of mapping).
    pub fn finish(&mut self) {
        let t_dr = self.dr.as_ref().map_or(f64::NEG_INFINITY, DeadReckoning::t_end);
        while let Some(s) = self.scans.pop_front() {
            if s.t_last() <= t_dr {
                self.scan(&s);
            }
        }
        if self.nodes.len() > 1 {
            self.optimize(50);
        }
    }

    pub fn stats(&self) -> Stats {
        Stats {
            keyframes: self.kf.len(),
            loops: self.loops,
            scale: self.sc,
            bias: self.dr.as_ref().map_or(0.0, |d| d.bias) + self.bb,
            cost: self.cost,
            optimizations: self.optimizations,
        }
    }

    /// The latest pose: the dead reckoning's newest sample moved by the last keyframe's correction (None before the
    /// first keyframe). (time, pose)
    pub fn pose_now(&self) -> Option<(f64, Pose)> {
        let dr = self.dr.as_ref()?;
        let (kf, xn) = (self.kf.last()?, self.nodes.last()?);
        let th = xn[2] - kf.xd[2];
        let (s, c) = th.sin_cos();
        let cx = [xn[0] - (c * kf.xd[0] - s * kf.xd[1]), xn[1] - (s * kf.xd[0] + c * kf.xd[1])];
        let t = dr.t_end();
        let xd = dr.pose(t);
        Some((t, [cx[0] + c * xd[0] - s * xd[1], cx[1] + s * xd[0] + c * xd[1], wrap(xd[2] + th)]))
    }

    /// Scans waiting for the dead reckoning (a growing number means the data is not keeping up).
    pub fn backlog(&self) -> usize {
        self.scans.len()
    }

    /// Corrected pose at time t (the dead reckoning moved by the interpolated keyframe correction).
    fn corrections(&self) -> (Vec<f64>, Vec<Pose>) {
        let mut tk = Vec::with_capacity(self.kf.len());
        let mut c: Vec<Pose> = Vec::with_capacity(self.kf.len());
        for (kf, xn) in self.kf.iter().zip(&self.nodes) {
            let th = xn[2] - kf.xd[2];
            let (s, co) = th.sin_cos();
            let mut thw = wrap(th);
            if let Some(prev) = c.last() {
                thw = prev[2] + wrap(thw - prev[2]); // unwrap
            }
            c.push([xn[0] - (co * kf.xd[0] - s * kf.xd[1]), xn[1] - (s * kf.xd[0] + co * kf.xd[1]), thw]);
            tk.push(kf.t);
        }
        (tk, c)
    }

    /// The trajectory of every placed scan: (t, x, y, yaw).
    pub fn trajectory(&self) -> Vec<(f64, Pose)> {
        let (tk, c) = self.corrections();
        self.placed.iter().filter_map(|pl| self.pose_at(&tk, &c, pl.t).map(|x| (pl.t, x))).collect()
    }

    fn pose_at(&self, tk: &[f64], c: &[Pose], t: f64) -> Option<Pose> {
        if tk.is_empty() || t < tk[0] || t > *tk.last().unwrap() {
            return None;
        }
        let i = tk.partition_point(|&x| x < t).clamp(1, tk.len().max(2) - 1);
        let (cx, cy, ct) = if tk.len() == 1 {
            (c[0][0], c[0][1], c[0][2])
        } else {
            let f = ((t - tk[i - 1]) / (tk[i] - tk[i - 1]).max(1e-12)).clamp(0.0, 1.0);
            let l = |a: usize| c[i - 1][a] + f * (c[i][a] - c[i - 1][a]);
            (l(0), l(1), l(2))
        };
        let xd = self.dr.as_ref()?.pose(t);
        let (s, co) = ct.sin_cos();
        Some([cx + co * xd[0] - s * xd[1], cy + s * xd[0] + co * xd[1], xd[2] + ct])
    }

    /// Scan points placed with the corrected trajectory, every `step`-th scan: [x, y, laser x, laser y] in the map
    /// (what tools/loc_data/curvemap/refine.py reads as `mpts`).
    pub fn placed_points(&self, step: usize) -> Vec<[f64; 4]> {
        let (tk, c) = self.corrections();
        let (lx, ly) = (self.p.laser[0], self.p.laser[1]);
        let mut out = Vec::new();
        for pl in self.placed.iter().step_by(step.max(1)) {
            let Some(x) = self.pose_at(&tk, &c, pl.t) else { continue };
            let (s, co) = x[2].sin_cos();
            let (ox, oy) = (x[0] + co * lx - s * ly, x[1] + s * lx + co * ly);
            for &(px, py) in &pl.pts {
                let (px, py) = (f64::from(px), f64::from(py));
                out.push([x[0] + co * px - s * py, x[1] + s * px + co * py, ox, oy]);
            }
        }
        out
    }

    /// Occupied cells (centres): every scan placed with the corrected trajectory, cells hit >= min_hits times.
    pub fn render(&self) -> Vec<(f64, f64)> {
        let (tk, c) = self.corrections();
        let res = self.p.res;
        let mut cnt: HashMap<(i64, i64), u32> = HashMap::new();
        for pl in &self.placed {
            let Some(x) = self.pose_at(&tk, &c, pl.t) else { continue };
            let (s, co) = x[2].sin_cos();
            for &(px, py) in &pl.pts {
                let (px, py) = (f64::from(px), f64::from(py));
                let (gx, gy) = (x[0] + co * px - s * py, x[1] + s * px + co * py);
                *cnt.entry(((gx / res).floor() as i64, (gy / res).floor() as i64)).or_insert(0) += 1;
            }
        }
        let mut out: Vec<(f64, f64)> =
            cnt.into_iter().filter(|(_, n)| *n >= self.p.min_hits).map(|((a, b), _)| ((a as f64 + 0.5) * res, (b as f64 + 0.5) * res)).collect();
        out.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        out
    }
}
