//! ③-⑤ per scan (locest_ros/twostage.py): the motion since the previous scan from the gyro and a speed (the lidar
//! odometry's own or the wheel's), the lidar odometry with it as prior -> X_O, the local map matched to the curves,
//! T updated -> pose in the map T ⊕ X_O. Ported: two_from_lo, two_odo 0 / 1, no scale, no refine, no piece weights.

use crate::curve_match::{self, Submap};
use crate::field::CurveField;
use crate::lo::LidarOdom;
use crate::map_filter::MapFilter;
use crate::params::Params;
use crate::{compose, diag, interp_by, inv, inverse, predict, Pose, M3};

pub struct TwoStage {
    pub lo: LidarOdom,
    /// time of the last scan
    last_t: Option<f64>,
    /// (t, X_O) of the last 0.1 s, for the lidar odometry's speed
    vhist: Vec<(f64, Pose)>,
    /// the pose in the map at the first scan (T is set from it)
    x0_map: Pose,
    pub map: Option<MapFilter>,
    n: usize,
    /// the local map of the last curve match (O frame), for /locest/submap
    pub last_p: Vec<(f64, f64)>,
    /// per curve match: fraction of submap points within 3 cm of the curves
    pub fit: f64,
    /// the last curve match and T before its update (diagnostics)
    pub last_match: Option<(curve_match::Match, Pose)>,
    /// X_O of the last scan
    pub xo: Pose,
}

/// What `TwoStage::scan` needs from the estimator.
pub struct Inputs<'a> {
    pub p: &'a Params,
    pub f: &'a CurveField,
    pub laser: &'a Pose,
    /// (t, raw yaw rate, speed) of every prediction
    pub raw: &'a [(f64, f64, f64)],
    /// gyro bias
    pub b: f64,
}

impl TwoStage {
    pub fn new(x0_map: Pose) -> Self {
        Self { lo: LidarOdom::new(), last_t: None, vhist: vec![], x0_map, map: None, n: 0, last_p: vec![], fit: f64::NAN, last_match: None, xo: [0.0; 3] }
    }

    pub fn last_t(&self) -> Option<f64> {
        self.last_t
    }

    /// T = map <- O (None before the first scan).
    pub fn t_map(&self) -> Option<Pose> {
        self.map.as_ref().map(|m| m.t)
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

    /// Motion ta -> tb (in the frame at ta) and its covariance: the recorded yaw rates (bias removed) integrated with
    /// the recorded speeds (two_odo 0) or the lidar odometry's speed (two_odo 1), at every recorded sample between.
    fn odo(&self, inp: &Inputs, ta: f64, tb: f64) -> (Pose, M3) {
        let (p, raw) = (inp.p, inp.raw);
        let n = raw.len();
        let at = |t: f64, k: fn(&(f64, f64, f64)) -> f64| interp_by(n, |i| raw[i].0, |i| k(&raw[i]), t);
        let mut ts = vec![ta];
        ts.extend(raw.iter().map(|r| r.0).filter(|&t| t > ta && t < tb));
        ts.push(tb);
        let ws: Vec<f64> = ts.iter().map(|&t| at(t, |r| r.1) - inp.b).collect();
        let vs: Vec<f64> = if p.odo.mode == 1 { vec![self.lo_speed(); ts.len()] } else { ts.iter().map(|&t| at(t, |r| r.2)).collect() };
        let pr = &p.predict;
        let mut d = [0.0f64; 3];
        let mut cm = [[0.0; 3]; 3];
        for k in 0..ts.len() - 1 {
            let dt = ts[k + 1] - ts[k];
            if dt <= 0.0 {
                continue;
            }
            let (v, w) = (vs[k], ws[k]);
            let sv = if p.odo.mode == 1 { p.odo.pred_sig } else { pr.sig_v0 + pr.sig_vk * v.abs() };
            let sd = [sv * sv, (pr.sig_lat0 + pr.sig_latk * v.abs()).powi(2), (p.odo.sig_w0 + p.odo.sig_wk * w.abs()).powi(2)];
            let dd = predict::step(d[2], v, w, dt, sd, &mut cm);
            d = [d[0] + dd[0], d[1] + dd[1], d[2] + dd[2]];
        }
        for i in 0..3 {
            cm[i][i] += 1e-10;
        }
        (d, cm)
    }

    /// One scan (deskewed base-frame points at t): (pose in the map, its covariance P_T).
    pub fn scan(&mut self, inp: &Inputs, t: f64, px: &[f64], py: &[f64]) -> (Pose, M3) {
        let p = inp.p;
        // ③ the lidar odometry, with the motion since the previous scan as prior
        let (d, c) = match self.last_t {
            None => ([0.0; 3], diag([1e-6; 3])),
            Some(tl) => self.odo(inp, tl, t),
        };
        let w_odo = inv(&c).unwrap_or(diag([1e6; 3]));
        let xo = self.lo.add(t, px, py, &d, &w_odo, &p.lo);
        self.last_t = Some(t);
        self.xo = xo;
        self.vhist.push((t, xo));
        self.vhist.retain(|h| t - h.0 <= 0.1);
        // T from the start pose at the first scan
        let map = self.map.get_or_insert_with(|| {
            let p0 = &p.predict;
            MapFilter::new(compose(&self.x0_map, &inverse(&xo)), diag([p0.p0_pos * p0.p0_pos, p0.p0_pos * p0.p0_pos, p0.p0_yaw.to_radians().powi(2)]), t)
        });
        self.n += 1;
        if self.n % p.map.every.max(1) == 0 {
            // ⑤ random walk, ④ match, ⑤ update
            let dt = map.predict(t, &p.map);
            let sub = Submap::from_frames(&self.lo.frames, inp.laser, &p.curve);
            self.last_p = sub.pts.clone();
            if !sub.pts.is_empty() {
                let m = curve_match::solve(&sub, inp.f, &map.t, &p.curve);
                let t_before = map.t;
                if m.used >= p.curve.min_used {
                    self.fit = curve_match::fit(&sub, inp.f, &m.t);
                    map.update(&m, dt, &p.map);
                }
                self.last_match = Some((m, t_before));
            }
        }
        let map = self.map.as_ref().unwrap();
        (compose(&map.t, &xo), map.pt)
    }
}
