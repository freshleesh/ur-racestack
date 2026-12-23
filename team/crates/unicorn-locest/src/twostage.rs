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
    /// scans in a row with a poor map fit, recoveries done
    low: usize,
    pub relocs: usize,
}

/// What `TwoStage::scan` needs from the estimator.
pub struct Inputs<'a> {
    pub p: &'a Params,
    pub f: &'a CurveField,
    pub laser: &'a Pose,
    /// the inputs of every prediction
    pub raw: &'a [crate::estimator::Raw],
    /// gyro bias
    pub b: f64,
}

impl TwoStage {
    pub fn new(x0_map: Pose) -> Self {
        Self { lo: LidarOdom::new(), last_t: None, vhist: vec![], x0_map, map: None, n: 0, last_p: vec![], fit: f64::NAN, last_match: None, xo: [0.0; 3], low: 0, relocs: 0 }
    }

    pub fn last_t(&self) -> Option<f64> {
        self.last_t
    }

    /// T = map <- O (None before the first scan).
    pub fn t_map(&self) -> Option<Pose> {
        self.map.as_ref().map(|m| m.t)
    }

    /// Test hook: T moved by `corr` (map frame).
    pub fn kick(&mut self, corr: &Pose) {
        if let Some(m) = self.map.as_mut() {
            m.t = compose(corr, &m.t);
        }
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

    /// Motion ta -> tb (in the frame at ta) and its covariance: the recorded yaw rates (bias removed) integrated with a
    /// speed, at every recorded sample between. Speed by two_odo: 0 the recorded (wheel) speed, 1 the lidar odometry's
    /// own speed (constant), 2 that speed plus the integrated forward acceleration since the middle of its 0.1 s window,
    /// 3 the recorded speed hint.
    fn odo(&self, inp: &Inputs, ta: f64, tb: f64) -> (Pose, M3) {
        let (p, raw) = (inp.p, inp.raw);
        let n = raw.len();
        let at = |t: f64, k: fn(&crate::estimator::Raw) -> f64| interp_by(n, |i| raw[i].t, |i| k(&raw[i]), t);
        let mut ts = vec![ta];
        ts.extend(raw.iter().map(|r| r.t).filter(|&t| t > ta && t < tb));
        ts.push(tb);
        let ws: Vec<f64> = ts.iter().map(|&t| at(t, |r| r.w) - inp.b).collect();
        let vs: Vec<f64> = match p.odo.mode {
            1 => {
                let lo = self.lo_speed();
                let od = &p.odo;
                ts.iter()
                    .map(|&t| {
                        let wh = at(t, |r| r.wheel);
                        if od.launch_frac > 0.0 && wh.is_finite() && wh < od.launch_vmax { lo.max(od.launch_frac * wh) } else { lo }
                    })
                    .collect()
            }
            2 => {
                // v_lo refers to the middle of its window; integrate a from there over the recorded samples
                let t_mid = self.vhist.first().map_or(ta, |h| 0.5 * (h.0 + self.vhist[self.vhist.len() - 1].0));
                let acc = |t: f64| {
                    let a = at(t, |r| r.a);
                    if a.is_finite() { a } else { 0.0 }
                };
                let mut knots = vec![t_mid];
                knots.extend(raw.iter().map(|r| r.t).filter(|&t| t > t_mid && t < ta));
                knots.extend(ts.iter().copied());
                let mut v = self.lo_speed();
                let mut out = Vec::with_capacity(ts.len());
                for k in 0..knots.len() {
                    if k > 0 {
                        let dt = knots[k] - knots[k - 1];
                        if dt > 0.0 {
                            v += 0.5 * (acc(knots[k - 1]) + acc(knots[k])) * dt;
                        }
                    }
                    if knots[k] >= ta {
                        out.push(v);
                    }
                }
                out.truncate(ts.len());
                out
            }
            3 => {
                // the hint only on straights (|mean yaw rate| <= hint_wmax), else the lidar odometry's own speed
                let w_mean = ws.iter().sum::<f64>() / ws.len() as f64;
                let lo = self.lo_speed();
                ts.iter().map(|&t| at(t, |r| r.h)).map(|h| if h.is_finite() && w_mean.abs() <= p.odo.hint_wmax { h } else { lo }).collect()
            }
            _ => ts.iter().map(|&t| at(t, |r| r.v)).collect(),
        };
        let pr = &p.predict;
        let mut d = [0.0f64; 3];
        let mut cm = [[0.0; 3]; 3];
        for k in 0..ts.len() - 1 {
            let dt = ts[k + 1] - ts[k];
            if dt <= 0.0 {
                continue;
            }
            let (v, w) = (vs[k], ws[k]);
            let sv = if p.odo.mode != 0 { p.odo.pred_sig } else { pr.sig_v0 + pr.sig_vk * v.abs() };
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
        let win = p.odo.speed_window;
        self.vhist.retain(|h| t - h.0 <= win);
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
                let fit_now = if m.used >= p.curve.min_used { curve_match::fit(&sub, inp.f, &m.t) } else { 0.0 };
                if m.used >= p.curve.min_used {
                    self.fit = fit_now;
                    map.update(&m, dt, &p.map);
                }
                self.last_match = Some((m, t_before));
                // recovery
                let mp = &p.map;
                if mp.reloc_fit > 0.0 {
                    self.low = if fit_now < mp.reloc_fit { self.low + 1 } else { 0 };
                    if self.low >= mp.reloc_scans {
                        self.low = 0;
                        let car = compose(&map.t, &xo);
                        let cur = curve_match::fit(&sub, inp.f, &map.t);
                        let mut best = (cur, map.t);
                        let ny = (mp.reloc_yaw / mp.reloc_yaw_step).round() as i32;
                        let nx = (mp.reloc_xy / mp.reloc_xy_step).round() as i32;
                        for iy in -ny..=ny {
                            let dyaw = (f64::from(iy) * mp.reloc_yaw_step).to_radians();
                            // rotate T about the car: T' = (car + dxy, rotated) composed with the car's pose in O
                            for ix in -nx..=nx {
                                for jx in -nx..=nx {
                                    let target = [car[0] + f64::from(ix) * mp.reloc_xy_step, car[1] + f64::from(jx) * mp.reloc_xy_step, car[2] + dyaw];
                                    let cand = compose(&target, &inverse(&xo));
                                    let fc = curve_match::fit(&sub, inp.f, &cand);
                                    if fc > best.0 {
                                        best = (fc, cand);
                                    }
                                }
                            }
                        }
                        if best.0 >= 0.5 && best.0 >= cur + mp.reloc_gain {
                            let m2 = curve_match::solve(&sub, inp.f, &best.1, &p.curve);
                            let p0 = &p.predict;
                            map.t = if m2.used >= p.curve.min_used { m2.t } else { best.1 };
                            map.pt = diag([p0.p0_pos * p0.p0_pos, p0.p0_pos * p0.p0_pos, p0.p0_yaw.to_radians().powi(2)]);
                            self.relocs += 1;
                            self.fit = curve_match::fit(&sub, inp.f, &map.t);
                        }
                    }
                }
            }
        }
        let map = self.map.as_ref().unwrap();
        (compose(&map.t, &xo), map.pt)
    }
}
