//! Opponent prediction: constant velocity along the raceline's Frenet frame.
//!
//! Each detection `(x, y, vs, size, is_static)` from the detector slot (default `abd_kf`,
//! the stack's own perception) is projected onto the planner's raceline. It is predicted
//! as `s(t) = s0 + vs·t` at constant `d`, i.e. it keeps its lane and its speed. This is the
//! simplest model that the survey's prediction section recommends as a baseline (also
//! used by Stahl et al., "Multilayer graph-based trajectory planning for race vehicles in
//! dynamic scenarios", ITSC 2019, for objects without a better model).
//!
//! The safety filter instead assumes the worst admissible case for a car ahead: it may
//! brake at the same deceleration as the ego. This is the responsibility-sensitive-safety
//! assumption (Shalev-Shwartz, Shammah, Shashua, "On a formal model of safe and scalable
//! self-driving cars", arXiv 1708.06374, 2017).

use crate::line::Line;
use unicorn_core::msgs::Obstacle;
use unicorn_zoo::RefLine;

#[derive(Debug, Clone, PartialEq)]
pub struct Agent {
    pub s: f64,
    pub d: f64,
    /// Along-track speed, ≥ 0.
    pub vs: f64,
    /// Pessimistic along-track speed for following (`vs − 2σ`, ≥ 0), from the tracker's
    /// covariance: used by the RSS limit and the filter's worst case.
    pub vs_low: f64,
    /// Half extents along and across the track [m].
    pub half_l: f64,
    pub half_w: f64,
    pub is_static: bool,
    pub x: f64,
    pub y: f64,
    /// Predicted path as `(s, d)` on the planner's line, every [`PATH_STEP`] metres of
    /// travel along the track's reference line (`s` unwrapped from `self.s`). Empty: keep
    /// constant `d` on the planner's line.
    pub path: Vec<(f64, f64)>,
    /// Predicted arrival time at each `path` sample [s] (empty: constant speed `vs`).
    pub times: Vec<f64>,
    /// 1σ of the tracked lateral velocity [m/s]: the prediction's lateral uncertainty grows
    /// as `2·sd_vd·t` (the covariance of the constant-lateral-velocity model).
    pub sd_vd: f64,
}

/// Spacing of [`Agent::path`] samples [m of travel].
pub const PATH_STEP: f64 = 0.25;

impl Agent {
    /// Position after travelling `dist` metres.
    pub fn at_dist(&self, dist: f64) -> (f64, f64) {
        if self.path.len() < 2 {
            return (self.s + dist, self.d);
        }
        let f = dist / PATH_STEP;
        let i = (f.floor() as usize).min(self.path.len() - 2);
        let t = f - i as f64;
        let (a, b) = (self.path[i], self.path[i + 1]);
        (
            a.0 + (b.0 - a.0) * t,
            if t <= 1.0 { a.1 + (b.1 - a.1) * t } else { b.1 },
        )
    }

    /// Position at time `t`: along the predicted speed profile when there is one.
    pub fn at_time(&self, t: f64) -> (f64, f64) {
        let n = self.times.len();
        if n < 2 || n != self.path.len() {
            return self.at_dist(self.vs * t);
        }
        if t >= self.times[n - 1] {
            let v_end = PATH_STEP / (self.times[n - 1] - self.times[n - 2]).max(1e-6);
            let (s, d) = self.path[n - 1];
            return (s + v_end * (t - self.times[n - 1]), d);
        }
        let k = self.times.partition_point(|&x| x <= t).max(1) - 1;
        let f = (t - self.times[k]) / (self.times[k + 1] - self.times[k]).max(1e-9);
        let (a, b) = (self.path[k], self.path[k + 1]);
        (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)
    }

    pub fn s_at(&self, t: f64) -> f64 {
        self.at_time(t).0
    }

    /// Lateral half width at time `t`, including the propagated 2σ uncertainty.
    pub fn half_w_at(&self, t: f64) -> f64 {
        self.half_w + (2.0 * self.sd_vd * t).min(0.5)
    }

    pub fn d_at(&self, t: f64) -> f64 {
        self.at_time(t).1
    }

    /// Predicted along-track speed at time `t`.
    pub fn v_at(&self, t: f64) -> f64 {
        let n = self.times.len();
        if n < 2 || n != self.path.len() {
            return self.vs;
        }
        let k = (self.times.partition_point(|&x| x <= t).max(1) - 1).min(n - 2);
        PATH_STEP / (self.times[k + 1] - self.times[k]).max(1e-6)
    }

    fn dist_braking(&self, t: f64, a_brake: f64) -> f64 {
        let v = self.vs_low;
        let t_stop = v / a_brake.max(1e-6);
        let t = t.min(t_stop);
        v * t - 0.5 * a_brake * t * t
    }

    /// Worst-case (braking at `a_brake`) along-track position after `t`.
    pub fn s_braking(&self, t: f64, a_brake: f64) -> f64 {
        self.at_dist(self.dist_braking(t, a_brake)).0
    }

    /// Worst-case `(s, d)` after `t`.
    pub fn at_braking(&self, t: f64, a_brake: f64) -> (f64, f64) {
        self.at_dist(self.dist_braking(t, a_brake))
    }
}

/// Converts detections to predicted agents on `line`. Moving objects follow the reference
/// line at their observed offset, at the observed fraction of its speed profile. Dynamic objects get the car's
/// footprint, static ones a square of the detected `size`. With `refline` (the track's
/// published reference line), a moving object is predicted to follow it at its observed
/// lateral offset and speed for up to `reach` metres; otherwise it keeps constant `d` on
/// the planner's line.
pub fn agents_from(
    dets: &[Obstacle],
    line: &Line,
    refline: Option<&RefLine>,
    car_half_l: f64,
    car_half_w: f64,
    reach: f64,
) -> Vec<Agent> {
    dets.iter()
        .filter(|o| o.x_m.is_finite() && o.y_m.is_finite())
        .map(|o| {
            let (s, d, i0) = line.project(o.x_m, o.y_m, None, 0);
            let half = (o.size / 2.0).max(0.05);
            let (half_l, half_w, vs) = if o.is_static {
                (half, half, 0.0)
            } else {
                // Plus two standard deviations of the tracker's position estimate. (The
                // heading term is added below, from the predicted path.)
                let sd = |v: f64| {
                    if v.is_finite() && v > 0.0 {
                        v.sqrt()
                    } else {
                        0.0
                    }
                };
                let hl = car_half_l.max(half) + (2.0 * sd(o.s_var)).min(0.5);
                let hw = car_half_w.max(half) + (2.0 * sd(o.d_var)).min(0.3);
                (hl, hw, o.vs.max(0.0))
            };
            let vs_low = if o.is_static {
                0.0
            } else {
                let s2 = if o.vs_var.is_finite() && o.vs_var > 0.0 {
                    2.0 * o.vs_var.sqrt()
                } else {
                    0.0
                };
                (vs - s2).max(0.0)
            };
            let mut path = Vec::new();
            let mut times = Vec::new();
            if let (Some(rl), false) = (refline, o.is_static) {
                let (sr, dr) = rl.conv.get_frenet(o.x_m, o.y_m);
                // Speed: the observed fraction of the reference speed profile, kept along
                // the line (it brakes for corners and accelerates out of them like a car
                // driving that line at a fixed pace).
                let vx_ref = |s: f64| {
                    let s = s.rem_euclid(rl.length);
                    let i = rl
                        .wpnts
                        .partition_point(|w| w.s_m <= s)
                        .clamp(1, rl.wpnts.len() - 1)
                        - 1;
                    rl.wpnts[i].vx_mps.max(0.5)
                };
                let ratio = (vs / vx_ref(sr)).clamp(0.0, 1.5);
                let v_floor = vs.clamp(1e-3, 0.3);
                let mut t_acc = 0.0;
                let mut v_prev = vs.max(v_floor);
                let n = (reach / PATH_STEP).ceil() as usize + 1;
                let mut hint = Some(i0);
                let mut s_unw = s;
                let mut s_prev = s;
                // Lateral: a statistically significant lateral velocity (beyond 2σ of the
                // tracker's estimate) is kept, clamped to the track; otherwise constant
                // offset. A defender moving to cover a line is then predicted to finish
                // the move.
                let sd_vd = if o.vd_var.is_finite() && o.vd_var > 0.0 {
                    o.vd_var.sqrt()
                } else {
                    0.0
                };
                let vd = if o.vd.is_finite() && o.vd.abs() > 2.0 * sd_vd {
                    o.vd
                } else {
                    0.0
                };
                let width_at = |s: f64| {
                    let s = s.rem_euclid(rl.length);
                    let i = rl
                        .wpnts
                        .partition_point(|w| w.s_m <= s)
                        .clamp(1, rl.wpnts.len() - 1)
                        - 1;
                    (rl.wpnts[i].d_right, rl.wpnts[i].d_left)
                };
                for k in 0..n {
                    let sk = (sr + k as f64 * PATH_STEP).rem_euclid(rl.length);
                    let v_k = (ratio * vx_ref(sk)).max(v_floor);
                    if k > 0 {
                        t_acc += PATH_STEP / (0.5 * (v_prev + v_k));
                    }
                    v_prev = v_k;
                    times.push(t_acc);
                    let (wr, wl) = width_at(sk);
                    let lo = -(wr - car_half_w).max(0.0);
                    let hi = (wl - car_half_w).max(0.0);
                    let dk = if lo < hi {
                        (dr + vd * t_acc).clamp(lo.min(dr), hi.max(dr))
                    } else {
                        dr
                    };
                    let (x, y) = rl.conv.get_cartesian(sk, dk);
                    let (ps, pd, j) = line.project(x, y, hint, 20);
                    hint = Some(j);
                    if k > 0 {
                        s_unw += line.ds_between(s_prev, ps);
                    }
                    s_prev = ps;
                    path.push((s_unw, pd));
                }
            }
            // Heading relative to the planner's line from the predicted path's slope: a
            // car crossing our line is wider in d than its half width.
            let half_w = if path.len() > 4 {
                let (a, b) = (path[0], path[4]);
                let slope = ((b.1 - a.1) / (b.0 - a.0).max(1e-3)).atan();
                half_w + half_l * slope.sin().abs().min(0.7)
            } else {
                half_w
            };
            Agent {
                s,
                d,
                vs: if vs.is_finite() { vs } else { 0.0 },
                vs_low: if vs_low.is_finite() { vs_low } else { 0.0 },
                half_l,
                half_w,
                is_static: o.is_static,
                x: o.x_m,
                y: o.y_m,
                path,
                times,
                sd_vd: if !o.is_static && o.vd_var.is_finite() && o.vd_var > 0.0 {
                    o.vd_var.sqrt()
                } else {
                    0.0
                },
            }
        })
        .collect()
}

/// A check of each moving track's speed against its own measured motion. Under pose noise
/// (5 cm / 1° white) the tracker (abd_kf) reports the speed of a car ahead badly wrong, and
/// following it caused rear-end contacts in every probe run (10/10 on map_test).
/// The along-track speed is measured here from the track's positions at new scans only
/// (the scan stamp is the measurement time), over at least `SPEED_WINDOW`, and the
/// track's speed is capped by it: assuming the car ahead is slower is the safe side for
/// following and for RSS.
#[derive(Debug, Clone, Default)]
pub struct SpeedCheck {
    hist: std::collections::HashMap<i32, std::collections::VecDeque<(f64, f64)>>,
    last_stamp: Option<f64>,
}

/// Time span the measured speed is taken over [s] (two scans at 10 Hz).
pub const SPEED_WINDOW: f64 = 0.2;

impl SpeedCheck {
    pub fn apply(
        &mut self,
        dets: &[Obstacle],
        scan_stamp: f64,
        refline: &RefLine,
    ) -> Vec<Obstacle> {
        let new_scan = self.last_stamp != Some(scan_stamp);
        self.last_stamp = Some(scan_stamp);
        let len = refline.length;
        let mut out = dets.to_vec();
        // A track's history survives short dropouts (detector flicker).
        self.hist.retain(|_, h| {
            h.back()
                .is_some_and(|&(t, _)| scan_stamp - t <= 0.5 && t <= scan_stamp)
        });
        for o in out.iter_mut().filter(|o| !o.is_static) {
            let (s, _) = refline.conv.get_frenet(o.x_m, o.y_m);
            let h = self.hist.entry(o.id).or_default();
            if new_scan {
                // Unwrap s across the start line relative to the last sample.
                let s = match h.back() {
                    Some(&(_, sp)) => {
                        sp + (s - sp.rem_euclid(len) + len / 2.0).rem_euclid(len) - len / 2.0
                    }
                    None => s,
                };
                h.push_back((scan_stamp, s));
                while h.len() > 2 && scan_stamp - h[1].0 >= SPEED_WINDOW {
                    h.pop_front();
                }
            }
            if let (Some(&(t0, s0)), Some(&(t1, s1))) = (h.front(), h.back()) {
                if t1 - t0 >= SPEED_WINDOW - 1e-9 {
                    let v_meas = ((s1 - s0) / (t1 - t0)).max(0.0);
                    if v_meas < o.vs {
                        o.vs = v_meas;
                    }
                }
            }
        }
        out
    }
}
