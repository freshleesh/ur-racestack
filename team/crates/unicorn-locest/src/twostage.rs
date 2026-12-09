//! Two-stage localization (locest_ros/twostage.py, est.two): the lidar odometry gives the pose X_O in its own frame;
//! one transform T = map <- O, a random walk (two_q_xy, two_q_yaw per sqrt(s)), is measured at every scan by matching
//! the lidar odometry's local map (one point per two_vox cell) to the curve map as one rigid piece, with the match's
//! covariance plus the map's own error. Output pose = T ⊕ X_O. Ported: two_from_lo, two_odo 0 (wheel) / 1 (the LO's
//! own speed), no scale, no refine, no piece weights.

use crate::estimator::{Estimator, Params};
use crate::lo::{spread, LidarOdom};
use crate::{compose, inverse, solve3, wrap, Pose, M3};
use unicorn_mapper::math::{add, inv, mul};

pub struct TwoStage {
    pub lo: LidarOdom,
    lo_last: Option<f64>,
    vhist: Vec<(f64, Pose)>,
    pub t_map: Option<Pose>,
    pub pt: M3,
    n: usize,
    t_upd: f64,
    x0_map: Pose,
    last_scan_t: Option<f64>,
    /// the local map of the last map match (O frame), for /locest/submap
    pub last_p: Vec<(f64, f64)>,
    /// per map match: fraction of submap points within 3 cm of the curves
    pub fit: f64,
}

fn interp(ts: &[f64], vs: &[f64], t: f64) -> f64 {
    let n = ts.len();
    if n == 0 {
        return 0.0;
    }
    if t <= ts[0] {
        return vs[0];
    }
    if t >= ts[n - 1] {
        return vs[n - 1];
    }
    let i = ts.partition_point(|&x| x <= t);
    let (a, b) = (i - 1, i);
    vs[a] + (vs[b] - vs[a]) * (t - ts[a]) / (ts[b] - ts[a])
}

impl TwoStage {
    pub fn new(x0_map: Pose, p: &Params) -> Self {
        let lo = LidarOdom::new(if p.two_from_lo { p.two_sub_t } else { 3.0 }, 40.0, p.two_lo_ps, p.two_lo_yaw_prior, p.two_lo_soft);
        Self { lo, lo_last: None, vhist: vec![], t_map: None, pt: [[0.0; 3]; 3], n: 0, t_upd: 0.0, x0_map, last_scan_t: None, last_p: vec![], fit: f64::NAN }
    }

    pub fn last_t(&self) -> Option<f64> {
        self.last_scan_t
    }

    /// The lidar odometry's own speed over its last 0.1 s.
    pub fn lo_speed(&self) -> f64 {
        if self.vhist.len() < 2 {
            return 0.0;
        }
        let ((t0, x0), (t1, x1)) = (self.vhist[0], self.vhist[self.vhist.len() - 1]);
        if t1 - t0 < 1e-3 {
            return 0.0;
        }
        let (s, c) = x0[2].sin_cos();
        (c * (x1[0] - x0[0]) + s * (x1[1] - x0[1])) / (t1 - t0)
    }

    /// Motion ta -> tb from the estimator's raw yaw rate (+ wheel or the LO speed), and its covariance.
    fn odo(&self, e: &Estimator, ta: f64, tb: f64) -> (Pose, M3) {
        let p = &e.p;
        let (rt, rw, rv): (Vec<f64>, Vec<f64>, Vec<f64>) = {
            let mut a = (vec![], vec![], vec![]);
            for &(t, w, v) in &e.raw {
                a.0.push(t);
                a.1.push(w);
                a.2.push(v);
            }
            a
        };
        let mut ts = vec![ta];
        ts.extend(rt.iter().copied().filter(|&t| t > ta && t < tb));
        ts.push(tb);
        let ws: Vec<f64> = ts.iter().map(|&t| interp(&rt, &rw, t) - e.b).collect();
        let mut vs: Vec<f64> = ts.iter().map(|&t| interp(&rt, &rv, t)).collect();
        let mode = p.two_odo;
        if mode == 1 {
            let v = self.lo_speed();
            vs.iter_mut().for_each(|x| *x = v);
        }
        let mut d = [0.0f64; 3];
        let mut cm = [[0.0; 3]; 3];
        for k in 0..ts.len() - 1 {
            let dt = ts[k + 1] - ts[k];
            if dt <= 0.0 {
                continue;
            }
            let (v, w) = (vs[k], ws[k]);
            let am = d[2] + 0.5 * w * dt;
            let (s, c) = am.sin_cos();
            let f = [[1.0, 0.0, -v * s * dt], [0.0, 1.0, v * c * dt], [0.0, 0.0, 1.0]];
            let g = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
            let sv = if mode == 1 || mode == 2 { p.two_pred_sig } else { p.sig_v0 + p.sig_vk * v.abs() };
            let sd = [sv * sv, (p.sig_lat0 + p.sig_latk * v.abs()).powi(2), (0.012 + 0.005 * w.abs()).powi(2)];
            d = [d[0] + v * c * dt, d[1] + v * s * dt, d[2] + w * dt];
            let mut gsg = [[0.0; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    gsg[i][j] = (0..3).map(|q| g[i][q] * sd[q] * g[j][q]).sum::<f64>() * dt;
                }
            }
            cm = add(&mul(&mul(&f, &cm), &unicorn_mapper::math::tr(&f)), &gsg);
        }
        for i in 0..3 {
            cm[i][i] += 1e-10;
        }
        (d, cm)
    }

    /// One scan (base-frame points at t): (pose in the map, its covariance).
    pub fn scan(&mut self, e: &Estimator, t: f64, px: &[f64], py: &[f64]) -> (Pose, M3) {
        let p = &e.p;
        let (d, c) = match self.lo_last {
            None => ([0.0; 3], [[1e-6, 0.0, 0.0], [0.0, 1e-6, 0.0], [0.0, 0.0, 1e-6]]),
            Some(tl) => self.odo(e, tl, t),
        };
        if p.two_from_lo {
            self.lo.t = p.two_sub_t;
            self.lo.l = (p.two_sub_l > 0.0).then_some(p.two_sub_l);
        }
        let w_odo = inv(&c).unwrap_or([[1e6, 0.0, 0.0], [0.0, 1e6, 0.0], [0.0, 0.0, 1e6]]);
        let xo = self.lo.add(t, px, py, &d, &w_odo);
        self.lo_last = Some(t);
        self.last_scan_t = Some(t);
        self.vhist.push((t, xo));
        self.vhist.retain(|h| t - h.0 <= 0.1);
        if self.t_map.is_none() {
            self.t_map = Some(compose(&self.x0_map, &inverse(&xo)));
            self.pt = [[p.p0_pos * p.p0_pos, 0.0, 0.0], [0.0, p.p0_pos * p.p0_pos, 0.0], [0.0, 0.0, p.p0_yaw.to_radians().powi(2)]];
            self.t_upd = t;
        }
        self.n += 1;
        if self.n % p.two_every.max(1) == 0 {
            self.update_t(e, t);
        }
        (compose(&self.t_map.unwrap(), &xo), self.pt)
    }

    /// The LO local map: newest frames first, up to 150 points each, one point per two_vox cell (newest wins);
    /// with the laser position each point was seen from.
    fn submap(&self, e: &Estimator) -> (Vec<(f64, f64)>, Vec<(f64, f64)>) {
        let (lx, ly) = (e.laser[0], e.laser[1]);
        let vox = e.p.two_vox;
        let mut seen = std::collections::HashSet::new();
        let (mut pp, mut oo) = (vec![], vec![]);
        for (_, x, pts) in self.lo.frames.iter().rev() {
            let (s, c) = x[2].sin_cos();
            let o = (x[0] + c * lx - s * ly, x[1] + s * lx + c * ly);
            for i in spread(pts.0.len(), 150) {
                let (qx, qy) = (pts.0[i], pts.1[i]);
                let g = (x[0] + c * qx - s * qy, x[1] + s * qx + c * qy);
                if seen.insert(((g.0 / vox).floor() as i64, (g.1 / vox).floor() as i64)) {
                    pp.push(g);
                    oo.push(o);
                }
            }
        }
        (pp, oo)
    }

    fn update_t(&mut self, e: &Estimator, t: f64) {
        let p = &e.p;
        let dt = (t - self.t_upd).max(1e-3);
        self.t_upd = t;
        let q = [p.two_q_xy * p.two_q_xy * dt, p.two_q_xy * p.two_q_xy * dt, p.two_q_yaw.to_radians().powi(2) * dt];
        for i in 0..3 {
            self.pt[i][i] += q[i];
        }
        let (pp, oo) = self.submap(e);
        let n = pp.len();
        self.last_p = pp.clone();
        if n == 0 {
            return;
        }
        let k = p.n_eff / n as f64 / (p.sig_scan * p.sig_scan);
        let mut tm = self.t_map.unwrap();
        let mut hs = [[0.0; 3]; 3];
        let mut nuse = 0usize;
        for it in 0..p.gn_iters.max(1) {
            let gate = p.gate_end.max(p.gate0 * p.gate_shrink.powi(it as i32));
            let (s, c) = tm[2].sin_cos();
            hs = [[0.0; 3]; 3];
            let mut gs = [0.0; 3];
            nuse = 0;
            for i in 0..n {
                let ((px, py), (sx, sy)) = (pp[i], oo[i]);
                let (mx, my) = (tm[0] + c * px - s * py, tm[1] + s * px + c * py);
                let (ox, oy) = (tm[0] + c * sx - s * sy, tm[1] + s * sx + c * sy);
                let (d, nx, ny) = e.f.query(mx, my);
                let (ux, uy) = (ox - mx, oy - my);
                let cs = (nx * ux + ny * uy) / ux.hypot(uy).max(1e-6);
                if !(d.abs() < gate && cs > p.cos_min) {
                    continue;
                }
                nuse += 1;
                let mut w = 1.0 / (1.0 + (d / p.cauchy).powi(2)) * ((cs - p.cos_min) / (p.cos_full - p.cos_min)).clamp(0.0, 1.0);
                if p.range_weight != 0.0 {
                    w *= ((px - sx).hypot(py - sy) / 2.0).powf(p.range_weight);
                }
                let j = [nx, ny, nx * (-s * px - c * py) + ny * (c * px - s * py)];
                for a in 0..3 {
                    gs[a] += w * k * j[a] * d;
                    for b in 0..3 {
                        hs[a][b] += w * k * j[a] * j[b];
                    }
                }
            }
            let mut a = hs;
            for q in 0..3 {
                a[q][q] += 1e-6;
            }
            let Some(st) = solve3(&a, &gs) else { break };
            let st = [(-st[0]).clamp(-0.1, 0.1), (-st[1]).clamp(-0.1, 0.1), (-st[2]).clamp(-0.05, 0.05)];
            tm = [tm[0] + st[0], tm[1] + st[1], wrap(tm[2] + st[2])];
        }
        if nuse < 30 {
            return;
        }
        let n_corr = (p.two_map_tau / dt).max(1.0);
        let mut hs9 = hs;
        for q in 0..3 {
            hs9[q][q] += 1e-9;
        }
        let Some(rs) = inv(&hs9) else { return };
        let mut rm = rs;
        rm[0][0] += p.two_map_xy * p.two_map_xy * n_corr;
        rm[1][1] += p.two_map_xy * p.two_map_xy * n_corr;
        rm[2][2] += p.two_map_yaw.to_radians().powi(2) * n_corr;
        // fit of the match (diagnostics): submap points within 3 cm
        let (s, c) = tm[2].sin_cos();
        let good = pp.iter().filter(|&&(px, py)| e.f.query(tm[0] + c * px - s * py, tm[1] + s * px + c * py).0.abs() < 0.03).count();
        self.fit = good as f64 / n as f64;
        let cur = self.t_map.unwrap();
        let r = [tm[0] - cur[0], tm[1] - cur[1], wrap(tm[2] - cur[2])];
        let Some(si) = inv(&add(&self.pt, &rm)) else { return };
        let kg = mul(&self.pt, &si);
        let dx = unicorn_mapper::math::mv(&kg, &r);
        self.t_map = Some([cur[0] + dx[0], cur[1] + dx[1], wrap(cur[2] + dx[2])]);
        let mut ikh = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                ikh[i][j] = if i == j { 1.0 } else { 0.0 } - kg[i][j];
            }
        }
        self.pt = mul(&ikh, &self.pt);
    }
}
