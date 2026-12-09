//! The estimator (locest_ros/estimator.py + curve_est.py): prediction at IMU rate, deskew, scan update.

use crate::field::CurveField;
use crate::twostage::TwoStage;
use crate::{compose, inverse, solve3, wrap, Pose, M3};
use unicorn_mapper::math::{add, inv, mul, mv, tr};

/// All estimator parameters, with the Python names (`est.<name>` on the node).
#[derive(Debug, Clone)]
pub struct Params {
    pub sig_v0: f64,
    pub sig_vk: f64,
    pub sig_lat0: f64,
    pub sig_latk: f64,
    pub sig_w0: f64,
    pub sig_wk: f64,
    pub sig_scan: f64,
    pub n_eff: f64,
    pub huber: f64,
    pub cauchy: f64,
    pub max_range: f64,
    pub min_range: f64,
    pub beam_step: usize,
    pub gn_iters: usize,
    pub min_inlier: f64,
    pub deskew: bool,
    pub use_scan: bool,
    pub bias_init_s: f64,
    pub scan_dt: f64,
    pub gyro_bias: f64,
    pub init_reg: bool,
    pub p0_pos: f64,
    pub p0_yaw: f64,
    pub wheel_cur: bool,
    pub wheel_c0: f64,
    pub wheel_cp: f64,
    pub wheel_cn: f64,
    // curve matching
    pub gate0: f64,
    pub gate_end: f64,
    pub gate_shrink: f64,
    pub cos_min: f64,
    pub cos_full: f64,
    pub range_weight: f64,
    pub fg: bool,
    // two-stage
    pub two: bool,
    pub two_every: usize,
    pub two_sub_t: f64,
    pub two_sub_l: f64,
    pub two_vox: f64,
    pub two_q_xy: f64,
    pub two_q_yaw: f64,
    pub two_map_xy: f64,
    pub two_map_yaw: f64,
    pub two_map_tau: f64,
    pub two_lo_yaw_prior: f64,
    pub two_lo_ps: f64,
    pub two_lo_soft: bool,
    pub two_scale: bool,
    pub two_refine: bool,
    pub two_odo: i64,
    pub two_pred_sig: f64,
    pub two_from_lo: bool,
    pub two_piece: bool,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            sig_v0: 0.03,
            sig_vk: 0.02,
            sig_lat0: 0.05,
            sig_latk: 0.03,
            sig_w0: 0.03,
            sig_wk: 0.03,
            sig_scan: 0.05,
            n_eff: 80.0,
            huber: 0.10,
            cauchy: 0.03,
            max_range: 12.0,
            min_range: 0.15,
            beam_step: 4,
            gn_iters: 8,
            min_inlier: 0.35,
            deskew: true,
            use_scan: true,
            bias_init_s: 1.0,
            scan_dt: 0.0,
            gyro_bias: -1.0,
            init_reg: false,
            p0_pos: 0.05,
            p0_yaw: 1.0,
            wheel_cur: true,
            wheel_c0: -0.038,
            wheel_cp: 0.0032,
            wheel_cn: 0.0034,
            gate0: 0.30,
            gate_end: 0.10,
            gate_shrink: 0.6,
            cos_min: -0.10,
            cos_full: 0.30,
            range_weight: 1.0,
            fg: false,
            two: true,
            two_every: 1,
            two_sub_t: 5.0,
            two_sub_l: 7.0,
            two_vox: 0.05,
            two_q_xy: 0.02,
            two_q_yaw: 0.5,
            two_map_xy: 0.01,
            two_map_yaw: 0.2,
            two_map_tau: 0.0,
            two_lo_yaw_prior: 1.0,
            two_lo_ps: 0.1,
            two_lo_soft: true,
            two_scale: false,
            two_refine: false,
            two_odo: 1,
            two_pred_sig: 0.5,
            two_from_lo: true,
            two_piece: false,
        }
    }
}

/// A parameter value from the node / command line.
#[derive(Debug, Clone, Copy)]
pub enum Val {
    F(f64),
    B(bool),
}

impl Params {
    /// Sets `est.<name>` (Python name; two_sub_T / two_sub_L accepted). Err for unknown names and for options the
    /// Rust port does not have (they would silently do nothing).
    pub fn set(&mut self, name: &str, v: Val) -> Result<(), String> {
        let f = || -> Result<f64, String> {
            Ok(match v {
                Val::F(x) => x,
                Val::B(b) => f64::from(u8::from(b)),
            })
        };
        let b = || -> Result<bool, String> {
            Ok(match v {
                Val::B(b) => b,
                Val::F(x) => x != 0.0,
            })
        };
        let unsupported = |on: bool| if on { Err(format!("{name}: not in the Rust port (Python-only option)")) } else { Ok(()) };
        match name {
            "sig_v0" => self.sig_v0 = f()?,
            "sig_vk" => self.sig_vk = f()?,
            "sig_lat0" => self.sig_lat0 = f()?,
            "sig_latk" => self.sig_latk = f()?,
            "sig_w0" => self.sig_w0 = f()?,
            "sig_wk" => self.sig_wk = f()?,
            "sig_scan" => self.sig_scan = f()?,
            "n_eff" => self.n_eff = f()?,
            "huber" => self.huber = f()?,
            "cauchy" => self.cauchy = f()?,
            "max_range" => self.max_range = f()?,
            "min_range" => self.min_range = f()?,
            "beam_step" => self.beam_step = (f()? as usize).max(1),
            "gn_iters" => self.gn_iters = f()? as usize,
            "min_inlier" => self.min_inlier = f()?,
            "deskew" => self.deskew = b()?,
            "use_scan" => self.use_scan = b()?,
            "bias_init_s" => self.bias_init_s = f()?,
            "scan_dt" => self.scan_dt = f()?,
            "gyro_bias" => self.gyro_bias = f()?,
            "init_reg" => unsupported(b()?)?,
            "p0_pos" => self.p0_pos = f()?,
            "p0_yaw" => self.p0_yaw = f()?,
            "wheel_cur" => self.wheel_cur = b()?,
            "wheel_c0" => self.wheel_c0 = f()?,
            "wheel_cp" => self.wheel_cp = f()?,
            "wheel_cn" => self.wheel_cn = f()?,
            "gate0" => self.gate0 = f()?,
            "gate_end" => self.gate_end = f()?,
            "gate_shrink" => self.gate_shrink = f()?,
            "cos_min" => self.cos_min = f()?,
            "cos_full" => self.cos_full = f()?,
            "range_weight" => self.range_weight = f()?,
            "fg" => unsupported(b()?)?,
            "two" => self.two = b()?,
            "two_every" => self.two_every = (f()? as usize).max(1),
            "two_sub_T" | "two_sub_t" => self.two_sub_t = f()?,
            "two_sub_L" | "two_sub_l" => self.two_sub_l = f()?,
            "two_vox" => self.two_vox = f()?,
            "two_q_xy" => self.two_q_xy = f()?,
            "two_q_yaw" => self.two_q_yaw = f()?,
            "two_map_xy" => self.two_map_xy = f()?,
            "two_map_yaw" => self.two_map_yaw = f()?,
            "two_map_tau" => self.two_map_tau = f()?,
            "two_lo_yaw_prior" => self.two_lo_yaw_prior = f()?,
            "two_lo_ps" => self.two_lo_ps = f()?,
            "two_lo_soft" => self.two_lo_soft = b()?,
            "two_scale" => unsupported(b()?)?,
            "two_refine" => unsupported(b()?)?,
            "two_odo" => {
                let m = f()? as i64;
                if m == 2 || m == 3 {
                    return Err(format!("{name} {m}: modes 2 / 3 are not in the Rust port (0 wheel, 1 lidar odometry)"));
                }
                self.two_odo = m;
            }
            "two_pred_sig" => self.two_pred_sig = f()?,
            "two_from_lo" => {
                if !b()? {
                    return Err(format!("{name} false: the separate submap is not in the Rust port"));
                }
            }
            "two_piece" => unsupported(b()?)?,
            // parameters of Python-only options, accepted and ignored at their defaults
            "two_scale_p0" | "two_q_scale" | "two_ref_kf" | "two_ref_iters" | "two_ref_sig_xy" | "two_ref_sig_yaw" | "two_ref_loop_gap" | "two_piece_size" | "fg_T"
            | "fg_neff" | "fg_iters" | "fg_npts" | "fg_vox" | "fg_lo_xy" | "fg_lo_yaw" | "fg_sw0" | "fg_swk" => {}
            _ => return Err(format!("unknown estimator parameter {name}")),
        }
        Ok(())
    }
}

/// A scan as the estimator takes it: stamp of the first beam, time between beams, angles, ranges.
#[derive(Debug, Clone)]
pub struct Scan {
    pub t0: f64,
    pub dt_beam: f64,
    pub angle_min: f64,
    pub angle_inc: f64,
    pub ranges: Vec<f32>,
}

impl Scan {
    pub fn t_ref(&self, scan_dt: f64) -> f64 {
        self.t0 + scan_dt + self.dt_beam * (self.ranges.len().saturating_sub(1)) as f64
    }
}

/// Per scan: t_ref, inlier fraction, |correction|, sqrt(diag P) before, used fraction.
#[derive(Debug, Clone, Copy)]
pub struct Log {
    pub t: f64,
    pub inlier: f64,
    pub corr: f64,
    pub dyaw: f64,
    pub sig: [f64; 3],
    pub used: f64,
}

pub struct Estimator {
    pub f: std::sync::Arc<CurveField>,
    pub p: Params,
    pub laser: Pose,
    pub x: Pose,
    pub pm: M3,
    pub t: Option<f64>,
    /// gyro bias [rad/s]
    pub b: f64,
    /// (t, pose) after each prediction
    pub hist: Vec<(f64, Pose)>,
    /// (t, raw yaw rate, wheel speed) of each prediction (the two-stage odometry integrates it)
    pub raw: Vec<(f64, f64, f64)>,
    pub scans: usize,
    pub rejected: usize,
    pub log: Vec<Log>,
    pub twost: Option<TwoStage>,
}

impl Estimator {
    pub fn new(f: std::sync::Arc<CurveField>, laser: Pose, x0: Pose, p: Params) -> Self {
        let pm = [[p.p0_pos * p.p0_pos, 0.0, 0.0], [0.0, p.p0_pos * p.p0_pos, 0.0], [0.0, 0.0, p.p0_yaw.to_radians().powi(2)]];
        Self { f, p, laser, x: x0, pm, t: None, b: 0.0, hist: vec![], raw: vec![], scans: 0, rejected: 0, log: vec![], twost: None }
    }

    /// One prediction: yaw rate about base z (raw, the bias is removed here), wheel speed, motor current (optional).
    pub fn predict(&mut self, t: f64, w_raw: f64, v: f64, i_motor: Option<f64>) {
        let Some(t_prev) = self.t else {
            self.t = Some(t);
            self.hist.push((t, self.x));
            return;
        };
        let dt = t - t_prev;
        if dt <= 0.0 {
            return;
        }
        let dt = dt.min(0.1);
        let p = &self.p;
        let v = match i_motor {
            Some(i) if p.wheel_cur => v / (1.0 + p.wheel_c0 + p.wheel_cp * i.max(0.0) + p.wheel_cn * i.min(0.0)),
            _ => v,
        };
        self.raw.push((t, w_raw, v));
        if self.raw.len() > 3000 {
            self.raw.drain(..1000);
        }
        let w = w_raw - self.b;
        let [x, y, a] = self.x;
        let am = a + 0.5 * w * dt;
        let (s, c) = am.sin_cos();
        self.x = [x + v * c * dt, y + v * s * dt, wrap(a + w * dt)];
        let f = [[1.0, 0.0, -v * s * dt], [0.0, 1.0, v * c * dt], [0.0, 0.0, 1.0]];
        let g = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
        let sd = [(p.sig_v0 + p.sig_vk * v.abs()).powi(2), (p.sig_lat0 + p.sig_latk * v.abs()).powi(2), (p.sig_w0 + p.sig_wk * w.abs()).powi(2)];
        let mut gsg = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                gsg[i][j] = (0..3).map(|k| g[i][k] * sd[k] * g[j][k]).sum::<f64>() * dt;
            }
        }
        self.pm = add(&mul(&mul(&f, &self.pm), &tr(&f)), &gsg);
        self.t = Some(t);
        self.hist.push((t, self.x));
        if self.hist.len() > 400 {
            self.hist.drain(..100);
        }
    }

    pub fn pose_at(&self, t: f64) -> Pose {
        let h = &self.hist;
        if t <= h[0].0 {
            return h[0].1;
        }
        let n = h.len();
        if t >= h[n - 1].0 {
            return h[n - 1].1;
        }
        let j = h.partition_point(|e| e.0 < t);
        let (a, b) = (h[j - 1], h[j]);
        let f = (t - a.0) / (b.0 - a.0);
        [a.1[0] + f * (b.1[0] - a.1[0]), a.1[1] + f * (b.1[1] - a.1[1]), wrap(a.1[2] + f * wrap(b.1[2] - a.1[2]))]
    }

    /// Deskewed beam endpoints in base_link at the last-beam time t_ref (every beam_step-th beam in range).
    pub fn scan_points(&self, s: &Scan) -> (f64, Vec<f64>, Vec<f64>) {
        let p = &self.p;
        let t0 = s.t0 + p.scan_dt;
        let n = s.ranges.len();
        let (lx, ly, lyaw) = (self.laser[0], self.laser[1], self.laser[2]);
        let mut idx = vec![];
        let (mut px, mut py) = (vec![], vec![]);
        for i in (0..n).step_by(p.beam_step.max(1)) {
            let r = f64::from(s.ranges[i]);
            if !(r.is_finite() && r > p.min_range && r < p.max_range) {
                continue;
            }
            let a = s.angle_min + s.angle_inc * i as f64 + lyaw;
            px.push(lx + r * a.cos());
            py.push(ly + r * a.sin());
            idx.push(i);
        }
        let t_ref = t0 + s.dt_beam * (n.saturating_sub(1)) as f64;
        if p.deskew && s.dt_beam > 0.0 && !idx.is_empty() {
            let xr_inv = inverse(&self.pose_at(t_ref));
            let (tb0, tb1) = (t0 + s.dt_beam * idx[0] as f64, t0 + s.dt_beam * idx[idx.len() - 1] as f64);
            // relative poses at 6 knots, interpolated per beam
            let knots: Vec<f64> = (0..6).map(|k| tb0 + (tb1 - tb0) * k as f64 / 5.0).collect();
            let rel: Vec<Pose> = knots
                .iter()
                .map(|&k| {
                    let r = compose(&xr_inv, &self.pose_at(k));
                    r
                })
                .collect();
            for (j, &i) in idx.iter().enumerate() {
                let tb = t0 + s.dt_beam * i as f64;
                // np.interp over the knots (the angle is interpolated as is, like the Python)
                let q = knots.partition_point(|&k| k < tb).clamp(1, 5);
                let f = if knots[q] > knots[q - 1] { ((tb - knots[q - 1]) / (knots[q] - knots[q - 1])).clamp(0.0, 1.0) } else { 0.0 };
                let l = |a: usize| rel[q - 1][a] + f * (rel[q][a] - rel[q - 1][a]);
                let (rx, ry, ra) = (l(0), l(1), l(2));
                let (sr, cr) = ra.sin_cos();
                let (x, y) = (px[j], py[j]);
                px[j] = rx + cr * x - sr * y;
                py[j] = ry + sr * x + cr * y;
            }
        }
        (t_ref, px, py)
    }

    /// Moves the state and the history after t_ref - 0.05 by the correction xn ⊖ x0 found at t_ref.
    pub fn apply_correction(&mut self, x0: &Pose, xn: &Pose, t_ref: f64) {
        let corr = compose(xn, &inverse(x0));
        self.x = compose(&corr, &self.x);
        for h in self.hist.iter_mut() {
            if h.0 >= t_ref - 0.05 {
                h.1 = compose(&corr, &h.1);
            }
        }
    }

    pub fn update(&mut self, s: &Scan) -> bool {
        if !self.p.use_scan || self.hist.is_empty() {
            return false;
        }
        if self.p.two {
            return self.update_two(s);
        }
        self.twost = None;
        self.update_simple(s)
    }

    fn update_two(&mut self, s: &Scan) -> bool {
        let (t_ref, px, py) = self.scan_points(s);
        if px.len() < 30 {
            return false;
        }
        let xf = self.pose_at(t_ref);
        let restart = self.twost.as_ref().is_none_or(|ts| ts.last_t().is_some_and(|tl| t_ref - tl > 0.5));
        if restart {
            self.twost = Some(TwoStage::new(xf, &self.p));
        }
        let mut ts = self.twost.take().unwrap();
        let (x, pt) = ts.scan(self, t_ref, &px, &py);
        self.twost = Some(ts);
        self.apply_correction(&xf, &x, t_ref);
        self.pm = pt;
        self.scans += 1;
        self.log.push(Log { t: t_ref, inlier: 1.0, corr: 0.0, dyaw: 0.0, sig: [pt[0][0].sqrt(), pt[1][1].sqrt(), pt[2][2].sqrt()], used: 1.0 });
        self.trim_log();
        true
    }

    fn trim_log(&mut self) {
        if self.log.len() > 200 {
            self.log.drain(..150);
        }
    }

    fn update_simple(&mut self, s: &Scan) -> bool {
        let p = self.p.clone();
        let (t_ref, px, py) = self.scan_points(s);
        let n = px.len();
        if n < 30 {
            return false;
        }
        let x0 = self.pose_at(t_ref);
        let Some(pinv) = inv(&self.pm) else { return false };
        let mut x = x0;
        let k = p.n_eff / n as f64 / (p.sig_scan * p.sig_scan);
        let (lx, ly) = (self.laser[0], self.laser[1]);
        let mut hs = [[0.0; 3]; 3];
        let (mut inl, mut used) = (0.0, 0.0);
        for it in 0..p.gn_iters.max(1) {
            let gate = p.gate_end.max(p.gate0 * p.gate_shrink.powi(it as i32));
            let (sn, c) = x[2].sin_cos();
            let (ox, oy) = (x[0] + c * lx - sn * ly, x[1] + sn * lx + c * ly);
            hs = [[0.0; 3]; 3];
            let mut gs = [0.0; 3];
            let (mut n_in, mut n_use) = (0usize, 0usize);
            for i in 0..n {
                let (mx, my) = (x[0] + c * px[i] - sn * py[i], x[1] + sn * px[i] + c * py[i]);
                let (d, nx, ny) = self.f.query(mx, my);
                let (ux, uy) = (ox - mx, oy - my);
                let un = ux.hypot(uy).max(1e-6);
                let cs = (nx * ux + ny * uy) / un;
                if d.abs() < 0.10 && cs > p.cos_min {
                    n_in += 1;
                }
                if !(d.abs() < gate && cs > p.cos_min) {
                    continue;
                }
                n_use += 1;
                let mut w = 1.0 / (1.0 + (d / p.cauchy).powi(2)) * ((cs - p.cos_min) / (p.cos_full - p.cos_min)).clamp(0.0, 1.0);
                if p.range_weight != 0.0 {
                    w *= ((px[i] - lx).hypot(py[i] - ly) / 2.0).powf(p.range_weight);
                }
                let j = [nx, ny, nx * (-sn * px[i] - c * py[i]) + ny * (c * px[i] - sn * py[i])];
                for a in 0..3 {
                    gs[a] += w * k * j[a] * d;
                    for bb in 0..3 {
                        hs[a][bb] += w * k * j[a] * j[bb];
                    }
                }
            }
            inl = n_in as f64 / n as f64;
            used = n_use as f64 / n as f64;
            let dx = [x[0] - x0[0], x[1] - x0[1], wrap(x[2] - x0[2])];
            let pdx = mv(&pinv, &dx);
            let Some(st) = solve3(&add(&hs, &pinv), &[gs[0] + pdx[0], gs[1] + pdx[1], gs[2] + pdx[2]]) else { break };
            x = [x[0] - st[0], x[1] - st[1], wrap(x[2] - st[2])];
            if gate <= p.gate_end && st[0].abs().max(st[1].abs()) < 1e-4 && st[2].abs() < 1e-4 {
                break;
            }
        }
        self.scans += 1;
        let sig = [self.pm[0][0].sqrt(), self.pm[1][1].sqrt(), self.pm[2][2].sqrt()];
        self.log.push(Log { t: t_ref, inlier: inl, corr: (x[0] - x0[0]).hypot(x[1] - x0[1]), dyaw: wrap(x[2] - x0[2]), sig, used });
        self.trim_log();
        if inl < p.min_inlier {
            self.rejected += 1;
            return false;
        }
        let Some(pref) = inv(&add(&hs, &pinv)) else { return false };
        self.apply_correction(&x0, &x, t_ref);
        self.pm = pref;
        true
    }
}
