//! The online planner: a Frenet lattice that compares candidate manoeuvres by one
//! physical quantity, the progress along the raceline after the horizon.
//!
//! The candidate set follows M. Werling, J. Ziegler, S. Kammel, S. Thrun, "Optimal
//! trajectory generation for dynamic street scenarios in a Frenét frame" (ICRA 2010).
//! Lateral quintics run from the current `(d, d′, 0)` to a target offset `d_T`. Each
//! candidate then holds `d_T` and returns to the raceline with a second quintic. The
//! hold-and-return shape is close to the graph-based racing planner of T. Stahl,
//! A. Wischnewski, J. Betz, M. Lienkamp, "Multilayer graph-based trajectory planning for
//! race vehicles in dynamic scenarios" (ITSC 2019).
//!
//! Differences from both: there are no cost weights.
//! - **Feasibility is hard.** A candidate must keep inside the corridor. Its speed along
//!   the path comes from a time rollout that respects:
//!   - the friction circle on the path's own curvature;
//!   - the motor limit;
//!   - braking feasibility up to the raceline's speed at the path end;
//!   - a responsibility-sensitive gap to every predicted object in its lane. A car ahead
//!     in the lane may brake at `a_brake`, so the ego keeps
//!     `v² ≤ v_obj² + 2·a_brake·gap`.
//!
//!   A candidate whose footprint overlaps a predicted object (plus the margin) is
//!   infeasible.
//! - **The objective is progress along the raceline at the horizon.** Following,
//!   overtaking left or right, and avoiding a box are all just candidates. Whichever gets
//!   furthest in the horizon wins, so "overtake or trail" is a continuous comparison, not
//!   a state.
//! - **Hysteresis is physical.** The previous plan (re-anchored) is always a candidate.
//!   A new plan replaces it only if it gains more progress than the car covers in one
//!   control period. Smaller differences are below the resolution at which the car can
//!   act on them.

use crate::line::Line;
use crate::physics::{Derived, Physical};
use crate::world::World;

/// Lateral profile of a candidate.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Shape {
    /// Quintic to `d_t` over `l_t`, hold for `l_h`, quintic back to 0 over `l_r`.
    Manoeuvre {
        d0: f64,
        dp0: f64,
        dpp0: f64,
        d_t: f64,
        l_t: f64,
        l_h: f64,
        l_r: f64,
    },
    /// The previous plan's lateral profile, with the current offset error faded out over
    /// `l_blend`.
    Previous { err: f64, l_blend: f64 },
    /// Local swerve past a static object: settle on the line over `l_0`, then a
    /// manoeuvre to `d_t` (transition `l_t`, hold `l_h` over the object, return `l_r`).
    /// Every length is derived from the object's extent, the vehicle and the margin
    /// (`Lattice::plan_inner`), none is tuned. On a narrow track the gap past an object
    /// can follow a stretch where only the line fits: a manoeuvre that starts now cannot
    /// pass both.
    Swerve {
        d0: f64,
        dp0: f64,
        dpp0: f64,
        l_0: f64,
        d_t: f64,
        l_t: f64,
        l_h: f64,
        l_r: f64,
    },
}

fn smooth(x: f64) -> (f64, f64, f64) {
    // 10x³ − 15x⁴ + 6x⁵ and its first two derivatives.
    let x = x.clamp(0.0, 1.0);
    (
        x * x * x * (10.0 - 15.0 * x + 6.0 * x * x),
        30.0 * x * x * (1.0 - x) * (1.0 - x),
        60.0 * x * (1.0 - x) * (1.0 - 2.0 * x),
    )
}

fn bend(x: f64) -> (f64, f64, f64) {
    // g(x) = x²/2 − 1.5x³ + 1.5x⁴ − 0.5x⁵: g″(0)=1, g(0)=g′(0)=0, zero value and
    // derivatives at 1 (initial lateral curvature, so replans continue the motion).
    if x >= 1.0 {
        return (0.0, 0.0, 0.0);
    }
    let x = x.max(0.0);
    (
        0.5 * x * x - 1.5 * x.powi(3) + 1.5 * x.powi(4) - 0.5 * x.powi(5),
        x - 4.5 * x * x + 6.0 * x.powi(3) - 2.5 * x.powi(4),
        1.0 - 9.0 * x + 18.0 * x * x - 10.0 * x.powi(3),
    )
}

fn slope(x: f64) -> (f64, f64, f64) {
    // h(x) = x − 6x³ + 8x⁴ − 3x⁵: h(0)=0, h′(0)=1, h″(0)=0, and zero value and
    // derivatives at 1.
    if x >= 1.0 {
        return (0.0, 0.0, 0.0);
    }
    let x = x.max(0.0);
    (
        x - 6.0 * x.powi(3) + 8.0 * x.powi(4) - 3.0 * x.powi(5),
        1.0 - 18.0 * x * x + 32.0 * x.powi(3) - 15.0 * x.powi(4),
        -36.0 * x + 96.0 * x * x - 60.0 * x.powi(3),
    )
}

/// One planned sample.
#[derive(Debug, Clone, Copy, Default)]
pub struct Sample {
    pub t: f64,
    /// Path curvature [1/m] (spatial samples only).
    pub k: f64,
    pub s: f64,
    pub d: f64,
    pub v: f64,
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Plan {
    /// Time rollout, every `dt_p`.
    pub roll: Vec<Sample>,
    /// The speed limit at each rollout sample (the line's profile and the RSS limits):
    /// what the plan would allow there, whatever speed it starts from.
    pub v_lim: Vec<f64>,
    /// The path, every `line.ds` along `s`, with the rollout's speed (the braking limit
    /// past the rollout's end).
    pub path: Vec<Sample>,
    pub progress: f64,
    pub feasible: bool,
    /// Short description, e.g. `RACE`, `FOLLOW`, `PASS L 0.6`.
    pub label: String,
    /// Target offset of the manoeuvre [m].
    pub d_target: f64,
    /// Moving objects ahead now that the plan ends ahead of.
    pub gained: u32,
    /// The chosen path is blocked by a static obstacle (it stops before it).
    pub blocked: bool,
    /// Planned with the margin relaxed past static obstacles (crawl).
    pub crawl: bool,
}

pub struct Lattice {
    /// Previous plan's lateral profile `(s, d)` along absolute `s`.
    prev: Vec<(f64, f64)>,
    /// Rollout samples per horizon (numerical resolution, not tuned).
    pub steps: usize,
    pub candidates_evaluated: usize,
    /// Rejections of the last plan: (corridor, object overlap).
    pub rejected: (usize, usize),
    prev_label: String,
    /// Relaxed re-plan in progress: (static clearance, corridor widening, speed cap).
    relaxed: Option<(f64, f64, f64)>,
    /// Committed pass abort: the `(s, d)` of the car being dropped behind, while active.
    abort: Option<(f64, f64)>,
    /// Planning the abort: only the slot-in-behind candidate for this car, with the RSS
    /// limit applied regardless of lane.
    abort_target: Option<(f64, f64)>,
    /// How long the safety filter has been overriding the plan [s], and the identified
    /// actuation delay [s] (set by the policy before each plan).
    pub override_s: f64,
    pub delay_s: f64,
    /// Physical clearance tolerance of the filter (scanner noise + half a map cell) [m].
    pub tol: f64,
}

impl Default for Lattice {
    fn default() -> Self {
        Self {
            prev: Vec::new(),
            steps: 40,
            candidates_evaluated: 0,
            rejected: (0, 0),
            prev_label: String::new(),
            relaxed: None,
            abort: None,
            abort_target: None,
            override_s: 0.0,
            delay_s: 0.0,
            tol: 0.045,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Eval {
    /// 0 feasible, 1 corridor, 2 object overlap.
    why: u8,
    /// Largest corridor violation beyond the allowed one [m].
    viol_max: f64,
    gained: u32,
    blocked: bool,
    progress: f64,
    feasible: bool,
    t_violation: f64,
}

impl Lattice {
    /// The raceline itself as the plan (no obstacle handling), with a time rollout of the
    /// speed profile from `v0` for the speed command.
    pub fn line_plan(line: &Line, p: &Physical, dv: &Derived, s0: f64, v0: f64) -> Plan {
        let mut plan = Plan {
            feasible: true,
            label: "LINE".into(),
            ..Default::default()
        };
        let s_max = (line.v_top().max(v0) * dv.horizon + 2.0 * p.wheelbase).min(line.length / 2.0);
        let n = (s_max / line.ds).ceil() as usize + 1;
        for k in 0..n {
            let s = line.wrap_s(s0 + k as f64 * line.ds);
            let [x, y] = line.xy(s, 0.0);
            plan.path.push(Sample {
                t: 0.0,
                k: line.kappa_at(s),
                s,
                d: 0.0,
                v: line.v_at(s),
                x,
                y,
            });
        }
        let dt = dv.horizon / 40.0;
        let (mut s, mut v) = (s0, v0);
        for k in 0..=40 {
            let [x, y] = line.xy(s, 0.0);
            plan.roll.push(Sample {
                t: k as f64 * dt,
                k: 0.0,
                s: line.wrap_s(s),
                d: 0.0,
                v,
                x,
                y,
            });
            let lat = v * v * line.kappa_at(s).abs();
            let a_acc = p
                .a_drive(v)
                .min((dv.a_tot.powi(2) - lat * lat).max(0.0).sqrt());
            let v_next = (v + a_acc * dt)
                .min(line.v_at(s + v * dt))
                .max(v - p.brake_limit(v, dv.a_brake, dv.stab_frac) * dt)
                .max(0.0);
            s += 0.5 * (v + v_next) * dt;
            v = v_next;
        }
        plan
    }

    pub fn reset(&mut self) {
        self.prev.clear();
        self.prev_label.clear();
    }

    fn prev_d(&self, s: f64, line: &Line) -> Option<f64> {
        if self.prev.len() < 2 {
            return None;
        }
        let s0 = self.prev[0].0;
        let rel = line.ds_between(s0, s);
        let span = line.ds_between(s0, self.prev[self.prev.len() - 1].0);
        if rel < 0.0 {
            return None;
        }
        if rel >= span {
            return Some(self.prev[self.prev.len() - 1].1);
        }
        let f = rel / line.ds;
        let i = (f.floor() as usize).min(self.prev.len() - 2);
        let t = f - i as f64;
        Some(self.prev[i].1 + (self.prev[i + 1].1 - self.prev[i].1) * t)
    }

    /// Lateral `(d, d′, d″)` of `shape` at `Δs` from the start.
    fn lateral(&self, shape: &Shape, ds_rel: f64, s0: f64, line: &Line) -> (f64, f64, f64) {
        match *shape {
            Shape::Manoeuvre {
                d0,
                dp0,
                dpp0,
                d_t,
                l_t,
                l_h,
                l_r,
            } => {
                if ds_rel < l_t {
                    let x = ds_rel / l_t;
                    let (a, ap, app) = smooth(x);
                    let (h, hp, hpp) = slope(x);
                    let (g, gp, gpp) = bend(x);
                    let l2 = l_t * l_t;
                    (
                        d0 + (d_t - d0) * a + dp0 * l_t * h + dpp0 * l2 * g,
                        (d_t - d0) * ap / l_t + dp0 * hp + dpp0 * l_t * gp,
                        (d_t - d0) * app / l2 + dp0 * hpp / l_t + dpp0 * gpp,
                    )
                } else if ds_rel < l_t + l_h {
                    (d_t, 0.0, 0.0)
                } else {
                    let x = (ds_rel - l_t - l_h) / l_r;
                    let (a, ap, app) = smooth(x);
                    (d_t * (1.0 - a), -d_t * ap / l_r, -d_t * app / (l_r * l_r))
                }
            }
            Shape::Swerve {
                d0,
                dp0,
                dpp0,
                l_0,
                d_t,
                l_t,
                l_h,
                l_r,
            } => {
                if ds_rel < l_0 {
                    self.lateral(
                        &Shape::Manoeuvre {
                            d0,
                            dp0,
                            dpp0,
                            d_t: 0.0,
                            l_t: l_0,
                            l_h: f64::INFINITY,
                            l_r: 1.0,
                        },
                        ds_rel,
                        s0,
                        line,
                    )
                } else {
                    self.lateral(
                        &Shape::Manoeuvre {
                            d0: 0.0,
                            dp0: 0.0,
                            dpp0: 0.0,
                            d_t,
                            l_t,
                            l_h,
                            l_r,
                        },
                        ds_rel - l_0,
                        s0,
                        line,
                    )
                }
            }
            Shape::Previous { err, l_blend } => {
                let s = s0 + ds_rel;
                let h = line.ds;
                let f = |s: f64| self.prev_d(s, line).unwrap_or(0.0);
                let (a, ap, app) = smooth(ds_rel / l_blend);
                let base = f(s);
                let bp = (f(s + h) - f(s - h)) / (2.0 * h);
                let bpp = (f(s + h) - 2.0 * base + f(s - h)) / (h * h);
                (
                    base + err * (1.0 - a),
                    bp - err * ap / l_blend,
                    bpp - err * app / (l_blend * l_blend),
                )
            }
        }
    }

    /// Plans from the ego's `(s, d, heading error, v)`.
    #[allow(clippy::too_many_arguments)]
    /// Plans; if the best plan is blocked by a static obstacle, plans again with the margin
    /// past static points relaxed to the physical tolerance, at the crawl speed from which
    /// the car stops within the clearance given up: `√(2·a_brake·(margin − tol))`.
    #[allow(clippy::too_many_arguments)]
    pub fn plan(
        &mut self,
        line: &Line,
        p: &Physical,
        dv: &Derived,
        margin: f64,
        s0: f64,
        d0: f64,
        e_psi: f64,
        v0: f64,
        yaw_rate: f64,
        world: &World,
    ) -> Plan {
        self.relaxed = None;
        // A committed abort stays with its car (the nearest agent to where it was) until
        // the ego is behind it by the longitudinal clearance, or the car is lost.
        // Cars the ego cannot simply out-brake: alongside, or ahead within its stopping
        // distance plus the longitudinal clearance.
        let alongside = |a: &crate::predict::Agent| {
            let gap = line.ds_between(s0, a.s);
            gap > -(dv.rear + a.half_l)
                && gap < dv.front + a.half_l + v0 * v0 / (2.0 * dv.a_brake.max(1e-3))
        };
        if let Some((sa, da)) = self.abort {
            let m = world
                .agents
                .iter()
                .filter(|a| {
                    line.ds_between(sa, a.s).abs() < p.veh.length && (a.d - da).abs() < p.veh.length
                })
                .min_by(|x, y| {
                    line.ds_between(sa, x.s)
                        .abs()
                        .total_cmp(&line.ds_between(sa, y.s).abs())
                });
            self.abort = match m {
                Some(a) if line.ds_between(s0, a.s) < dv.front + a.half_l => Some((a.s, a.d)),
                _ => None,
            };
        }
        let first = self.plan_inner(line, p, dv, margin, s0, d0, e_psi, v0, yaw_rate, world);
        if std::env::var_os("NEXT_ABORT").is_some() {
            // The plan is not executable: infeasible, or overridden by the safety filter
            // for longer than the actuation delay (the filter keeps braking a pass the
            // planner still calls feasible).
            let not_executable = !first.feasible || self.override_s > self.delay_s;
            if self.abort.is_none() && not_executable {
                self.abort = world
                    .agents
                    .iter()
                    .filter(|a| !a.is_static && alongside(a))
                    .min_by(|x, y| {
                        line.ds_between(s0, x.s)
                            .abs()
                            .total_cmp(&line.ds_between(s0, y.s).abs())
                    })
                    .map(|a| (a.s, a.d));
            }
            if let Some(t) = self.abort {
                self.abort_target = Some(t);
                let mut ab =
                    self.plan_inner(line, p, dv, margin, s0, d0, e_psi, v0, yaw_rate, world);
                self.abort_target = None;
                ab.label = "FOLLOW ABORT".into();
                return ab;
            }
        } else {
            self.abort = None;
        }
        // Every candidate with the full margin stops before a static obstacle: try the
        // relaxed (crawl) set while there is still room to swerve.
        if !first.blocked || margin <= self.tol {
            return first;
        }
        let (prev, label) = (self.prev.clone(), self.prev_label.clone());
        let give = margin - self.tol;
        self.relaxed = Some((self.tol, give, (2.0 * dv.a_brake * give).sqrt()));
        let mut second = self.plan_inner(line, p, dv, margin, s0, d0, e_psi, v0, yaw_rate, world);
        self.relaxed = None;
        if second.feasible && !second.blocked {
            second.crawl = true;
            second
        } else {
            self.prev = prev;
            self.prev_label = label;
            first
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn plan_inner(
        &mut self,
        line: &Line,
        p: &Physical,
        dv: &Derived,
        margin: f64,
        s0: f64,
        d0: f64,
        e_psi: f64,
        v0: f64,
        yaw_rate: f64,
        world: &World,
    ) -> Plan {
        let agents = &world.agents[..];
        let k0 = line.kappa_at(s0);
        let dp0 = (e_psi.tan() * (1.0 - k0 * d0)).clamp(-1.0, 1.0);
        // Measured lateral curvature: the car's path curvature minus the line's.
        // Lateral curvature only from the previous plan (a measured one, yaw rate over
        // speed, is noise at low speed).
        let _ = yaw_rate;
        let dpp0 = 0.0;
        // Plans start from the measured state; the previous plan stays a candidate.
        // Transitions are sized for the current speed; the rollout's curvature limit keeps
        // the car at a speed the chosen transition allows.
        let v_ref = v0.max(1.0);
        // Shortest lateral transition for a lateral move `dd` at speed `v`: the quintic's
        // peak d″ is 5.77·dd/L², and it must fit the friction budget (v²·d″ ≤ a_tot).
        // With an initial slope d′₀ the slope term adds a peak d″ of about 4·|d′₀|/L:
        // solve v²·(5.77·|dd|/L² + 4·|d′₀|/L) ≤ a_tot for L.
        let slope0 = dp0.abs();
        let l_min = |dd: f64, v: f64| -> f64 {
            let (a, b, c) = (dv.a_tot, 4.0 * slope0 * v * v, 5.7735 * dd.abs() * v * v);
            ((b + (b * b + 4.0 * a * c).sqrt()) / (2.0 * a)).max(2.0 * p.wheelbase)
        };
        let s_max = (line.v_top().max(v0) * dv.horizon + 2.0 * p.wheelbase).min(line.length / 2.0);

        let mut shapes: Vec<(Shape, f64, String)> = Vec::new();
        let (lo0, hi0) = line.bounds_at(s0);
        let step = p.veh.width / 2.0;
        let mut targets: Vec<f64> = vec![0.0, d0.clamp(lo0, hi0)];
        // Target grid across the corridor ahead (the widest bounds over the next stretch;
        // the per-sample corridor check rejects targets that do not fit everywhere).
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let look = (v_ref * dv.horizon).max(3.0);
        let mut x = 0.0;
        while x <= look {
            let (l, h) = line.bounds_at(s0 + x);
            if l <= h {
                lo = lo.min(l);
                hi = hi.max(h);
            }
            x += line.ds * 4.0;
        }
        if lo > hi {
            (lo, hi) = (lo0.min(hi0), hi0.max(lo0));
        }
        let mut d = lo;
        while d <= hi + 1e-9 {
            targets.push(d);
            d += step;
        }
        targets.push(hi);
        // Transition ends sit on along-track layers one car length apart, so that
        // successive replans share their end points and the manoeuvre progresses.
        let layer = p.veh.length;
        let anchor = |l: f64| ((s0 + l) / layer).ceil() * layer - s0;
        for &d_t in &targets {
            let lt0 = l_min(d_t - d0, v_ref);
            let lr = l_min(d_t, v_ref);
            for lt in [anchor(lt0), anchor(2.0 * lt0)] {
                for lh in [0.0, s_max / 4.0, s_max / 2.0] {
                    if (d_t.abs() < 1e-6 || lt + lh + lr > 0.95 * s_max) && lh > 0.0 {
                        continue;
                    }
                    let label = if d_t.abs() < step / 2.0 {
                        "RACE".to_string()
                    } else {
                        format!("{} {:.2}", if d_t > 0.0 { "L" } else { "R" }, d_t)
                    };
                    shapes.push((
                        Shape::Manoeuvre {
                            d0,
                            dp0,
                            dpp0,
                            d_t,
                            l_t: lt,
                            l_h: lh,
                            l_r: lr,
                        },
                        d_t,
                        label,
                    ));
                }
            }
        }
        // Local swerves past the first static cluster ahead (points within a car length of
        // each other along the track), to either side of it, starting as late as the
        // shortest feasible transition allows.
        let m_st = self.relaxed.map_or(margin, |r| r.0);
        let mut cl: Option<(f64, f64, f64, f64)> = None; // (s_first, s_last, d_min, d_max) rel.
        let mut pts: Vec<(f64, f64)> = world
            .statics_near(s0, s0 + s_max, line)
            .map(|&(ps, pd)| (line.ds_between(s0, ps), pd))
            .filter(|&(r, _)| r > 0.0 && r < s_max)
            .collect();
        pts.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (r, d) in pts {
            match cl.as_mut() {
                None => cl = Some((r, r, d, d)),
                Some(c) if r - c.1 <= p.veh.length => {
                    c.1 = r;
                    c.2 = c.2.min(d);
                    c.3 = c.3.max(d);
                }
                Some(_) => break,
            }
        }
        if let Some((sf, sl, dmin, dmax)) = cl {
            let lat = dv.half_w + m_st;
            for d_t in [dmin - lat, dmax + lat] {
                let lt = l_min(d_t, v_ref);
                let lr = l_min(d_t, v_ref);
                let l_h = (sl - sf) + dv.front + dv.rear + 2.0 * m_st;
                let l_0 = sf - dv.front - m_st - lt;
                if l_0 < l_min(d0, v_ref).min(lt) {
                    continue; // too late for a deferred swerve; the manoeuvres cover it
                }
                shapes.push((
                    Shape::Swerve {
                        d0,
                        dp0,
                        dpp0,
                        l_0,
                        d_t,
                        l_t: lt,
                        l_h,
                        l_r: lr,
                    },
                    d_t,
                    format!("{} {:.2}", if d_t > 0.0 { "L" } else { "R" }, d_t),
                ));
            }
        }
        // Committed abort: only the slot-in-behind manoeuvre to the car's offset.
        if let Some((_, da)) = self.abort_target {
            shapes.clear();
            shapes.push((
                Shape::Manoeuvre {
                    d0,
                    dp0,
                    dpp0,
                    d_t: da,
                    l_t: l_min(da - d0, v_ref),
                    l_h: f64::INFINITY,
                    l_r: 1.0,
                },
                da,
                "FOLLOW ABORT".into(),
            ));
        }
        let prev_idx = if let Some(pd) = self
            .prev_d(s0, line)
            .filter(|_| self.abort_target.is_none())
        {
            shapes.push((
                Shape::Previous {
                    err: d0 - pd,
                    l_blend: l_min(d0 - pd, v_ref),
                },
                pd,
                "KEEP".into(),
            ));
            Some(shapes.len() - 1)
        } else {
            None
        };

        let mut best: Option<(usize, Eval)> = None;
        let mut prev_eval: Option<Eval> = None;
        let mut scratch = Plan::default();
        let mut best_plan = Plan::default();
        let cands: Vec<(usize, f64)> = (0..shapes.len()).map(|ci| (ci, 1.0)).collect();
        let prev_cand = prev_idx.and_then(|pi| cands.iter().position(|c| c.0 == pi));
        self.candidates_evaluated = cands.len();
        self.rejected = (0, 0);
        for (cj, &(ci, _)) in cands.iter().enumerate() {
            let shape = &shapes[ci].0;
            let ci = cj;
            let e = self.evaluate(
                shape,
                line,
                p,
                dv,
                margin,
                s0,
                d0,
                v0,
                s_max,
                world,
                &mut scratch,
            );
            let better = match &best {
                None => true,
                Some((_, b)) => match (e.feasible, b.feasible) {
                    (true, false) => true,
                    (false, true) => false,
                    // Positions first, then arrival time ("time to position").
                    (true, true) => {
                        e.gained > b.gained || (e.gained == b.gained && e.progress > b.progress)
                    }
                    // Neither feasible: the smallest corridor violation first (walls are
                    // certain, object overlaps are predicted), then the latest object
                    // overlap, then the score.
                    (false, false) => {
                        if (e.viol_max - b.viol_max).abs() > 1e-3 {
                            e.viol_max < b.viol_max
                        } else if e.t_violation != b.t_violation {
                            e.t_violation > b.t_violation
                        } else {
                            e.progress > b.progress
                        }
                    }
                },
            };
            match e.why {
                1 => self.rejected.0 += 1,
                2 => self.rejected.1 += 1,
                _ => {}
            }
            if Some(ci) == prev_cand {
                prev_eval = Some(e);
            }
            if better {
                best = Some((ci, e));
                std::mem::swap(&mut best_plan, &mut scratch);
            }
        }
        // Physical hysteresis: keep the previous plan unless the best arrives more than one
        // control period earlier.
        if let (Some(pi), Some(pe), Some((bi, be))) = (prev_cand, prev_eval, best) {
            if bi != pi
                && pe.feasible
                && be.feasible
                && be.gained <= pe.gained
                && be.progress < pe.progress + p.dt
            {
                let _ = self.evaluate(
                    &shapes[cands[pi].0].0,
                    line,
                    p,
                    dv,
                    margin,
                    s0,
                    d0,
                    v0,
                    s_max,
                    world,
                    &mut scratch,
                );
                std::mem::swap(&mut best_plan, &mut scratch);
                best = Some((pi, pe));
            }
        }
        let (bj, be) = best.expect("at least one candidate");
        let bi = cands[bj].0;
        let follow = agents.iter().any(|a| {
            let rel = line.ds_between(s0, a.s);
            rel > 0.0 && rel < s_max
        }) && best_plan
            .roll
            .last()
            .is_some_and(|l| l.v < 0.95 * line.v_at(l.s));
        // A kept plan keeps the label of the manoeuvre it was chosen as.
        let mut label = if Some(bi) == prev_idx && !self.prev_label.is_empty() {
            self.prev_label.clone()
        } else {
            shapes[bi].2.clone()
        };
        if (label == "RACE" || label == "FOLLOW") && follow {
            label = "FOLLOW".into();
        } else if label == "FOLLOW" {
            label = "RACE".into();
        }
        if Some(bi) != prev_idx {
            self.prev_label = shapes[bi].2.clone();
        }
        best_plan.label = label;
        best_plan.feasible = be.feasible;
        best_plan.progress = be.progress;
        best_plan.d_target = shapes[bi].1;
        best_plan.gained = be.gained;
        best_plan.blocked = be.blocked;
        // Remember the chosen lateral profile. When the previous plan is kept, its stored
        // profile stays as it was: storing the blended path would absorb the car's
        // tracking error into the plan, and the tracker would never correct the drift.
        if Some(bi) != prev_idx {
            self.prev = best_plan.path.iter().map(|q| (q.s, q.d)).collect();
        }
        best_plan
    }

    #[allow(clippy::too_many_arguments)]
    fn evaluate(
        &self,
        shape: &Shape,
        line: &Line,
        p: &Physical,
        dv: &Derived,
        margin: f64,
        s0: f64,
        d0: f64,
        v0: f64,
        s_max: f64,
        world: &World,
        out: &mut Plan,
    ) -> Eval {
        let agents = &world.agents[..];
        let h = line.ds;
        let n = (s_max / h).ceil() as usize + 1;
        out.path.clear();
        out.roll.clear();
        out.v_lim.clear();
        // Spatial pass: d, curvature, corridor, and the speed cap.
        let mut ds_dl = Vec::with_capacity(n); // ds per metre of path
        let mut vcap = Vec::with_capacity(n);
        let mut kap = Vec::with_capacity(n);
        let mut feasible = true;
        let mut viol0 = 0.0;
        let mut back_in = 0.0;
        let l_back =
            |dd: f64| (v0.max(1.0) * (5.7735 * dd / dv.a_tot).sqrt()).max(2.0 * p.wheelbase) * 2.0;
        let mut block: Option<usize> = None;
        let mut why = 0u8;
        let mut viol_max = 0.0f64;
        for k in 0..n {
            let rel = k as f64 * h;
            let s = s0 + rel;
            let (d, dp, dpp) = self.lateral(shape, rel, s0, line);
            let kr = line.kappa_at(s);
            let q = (1.0 - kr * d).max(0.05);
            let th = (dp / q).atan();
            let c = th.cos();
            let kp = ((dpp + kr * dp * th.tan()) * c * c / q + kr) * c / q;
            let dl = (q * q + dp * dp).sqrt();
            ds_dl.push(1.0 / dl);
            kap.push(kp);
            let vl = if kp.abs() > 1e-9 {
                (dv.a_tot / kp.abs()).sqrt()
            } else {
                f64::INFINITY
            };
            vcap.push(
                vl.min(p.veh.v_max.min(p.v_cap))
                    .min(self.relaxed.map_or(f64::INFINITY, |r| r.2)),
            );
            let (lo, hi) = line.bounds_at(s);
            let widen = self.relaxed.map_or(0.0, |r| r.1);
            let (lo, hi) = (lo - widen, hi + widen);
            let ext = dv.front * th.sin().abs();
            let viol = (lo + ext - d).max(d - hi + ext).max(0.0);
            let viol_d = (lo - d).max(d - hi).max(0.0);
            // A car starting outside the corridor must be back inside within the
            // shortest feasible lateral transition for that distance. Until then only its
            // reference point is checked (turning back in raises the heading term).
            if k == 0 {
                viol0 = viol_d;
                back_in = if viol > 1e-3 {
                    l_back(viol.max(viol_d))
                } else {
                    0.0
                };
            } else if rel <= back_in {
                if viol_d > viol0 + 1e-3 {
                    feasible = false;
                    why = why.max(1);
                    viol_max = viol_max.max(viol_d - viol0);
                }
            } else if viol > 1e-3 {
                feasible = false;
                why = why.max(1);
                viol_max = viol_max.max(viol);
            }
            if block.is_none() {
                let m_st = self.relaxed.map_or(margin, |r| r.0);
                let lat = dv.half_w + m_st;
                let hit = world
                    .statics_near(s - dv.rear - m_st, s + dv.front + m_st, line)
                    .any(|&(ps, pd)| {
                        let r = line.ds_between(s, ps);
                        r > -dv.rear - m_st && r < dv.front + m_st && (pd - d).abs() < lat
                    });
                if hit {
                    block = Some(k);
                }
            }
            out.path.push(Sample {
                t: 0.0,
                k: 0.0,
                s: line.wrap_s(s),
                d,
                v: 0.0,
                x: 0.0,
                y: 0.0,
            });
        }
        // A static point on the path: the car must be stopped one sample before it.
        if let Some(b) = block {
            for v in vcap.iter_mut().skip(b.saturating_sub(1)) {
                *v = 0.0;
            }
            if b <= 1 {
                feasible = false;
            }
        }
        // Backward braking pass from the raceline's speed at the end.
        let last = n - 1;
        vcap[last] = vcap[last].min(line.v_at(s0 + last as f64 * h));
        for k in (0..last).rev() {
            let dl = h / ds_dl[k];
            let lat = vcap[k + 1].powi(2) * kap[k + 1].abs();
            let fric = (dv.a_brake.powi(2) - lat * lat).max(0.0).sqrt();
            let mut lim = (vcap[k + 1].powi(2) + 2.0 * fric * dl).sqrt();
            for _ in 0..2 {
                let a = p.brake_limit(lim, fric, dv.stab_frac);
                lim = (vcap[k + 1].powi(2) + 2.0 * a * dl).sqrt();
            }
            vcap[k] = vcap[k].min(lim);
        }
        // Time rollout.
        // Rolled out to the path end (all candidates end on the raceline at the same s),
        // at most three horizons.
        let steps = 3 * self.steps;
        let dt = dv.horizon / self.steps as f64;
        let s_end = (n - 1) as f64 * h;
        let (mut rel, mut v, mut t) = (0.0f64, v0.max(0.0), 0.0);
        let mut t_violation = f64::INFINITY;
        let at = |rel: f64, arr: &[f64]| -> f64 {
            let f = (rel / h).clamp(0.0, (n - 1) as f64);
            let i = (f.floor() as usize).min(n - 2);
            arr[i] + (arr[i + 1] - arr[i]) * (f - i as f64)
        };
        let d_at = |rel: f64, path: &[Sample]| -> f64 {
            let f = (rel / h).clamp(0.0, (n - 1) as f64);
            let i = (f.floor() as usize).min(n - 2);
            path[i].d + (path[i + 1].d - path[i].d) * (f - i as f64)
        };
        let half_w = dv.half_w;
        // Objects not in the ego's lane now: a candidate that enters their lane ahead of
        // them is a cut-in.
        let cut_in_lane: Vec<bool> = agents
            .iter()
            .map(|a| (d0 - a.d).abs() >= half_w + a.half_w + margin)
            .collect();
        for step_i in 0..=steps {
            let s = s0 + rel;
            let d = d_at(rel, &out.path);
            out.roll.push(Sample {
                t,
                k: 0.0,
                s: line.wrap_s(s),
                d,
                v,
                x: 0.0,
                y: 0.0,
            });
            // Footprint overlap and the responsibility-sensitive speed limit.
            let mut v_safe = f64::INFINITY;
            for (ai, a) in agents.iter().enumerate() {
                let sa = a.s_at(t);
                let da = a.d_at(t);
                let gap_s = line.ds_between(s, sa);
                let lat_need = half_w + a.half_w_at(t) + margin;
                // The growing lateral band (round 8) applies where the cars overlap along the
                // track; the in-lane tests (RSS limit, cut-in) use the object's own width
                // (round 9).
                let lane_need = half_w + a.half_w + margin;
                let long_need = if gap_s >= 0.0 { dv.front } else { dv.rear } + a.half_l;
                // Cut-in (RSS): moving into the lane of an object behind must leave it its
                // stopping distance at its predicted speed (car lengths plus the margin).
                if gap_s < 0.0 && cut_in_lane[ai] && (d - da).abs() < lane_need {
                    let va = a.v_at(t);
                    let a_o = p.brake_limit(va, p.veh.a_max, 1.0).max(0.5);
                    let need =
                        dv.rear + a.half_l + margin + ((va * va - v * v).max(0.0)) / (2.0 * a_o);
                    if -gap_s < need {
                        if t_violation.is_infinite() {
                            t_violation = t;
                        }
                        feasible = false;
                        why = 2;
                    }
                }
                if gap_s.abs() < long_need && (d - da).abs() < lat_need {
                    if t_violation.is_infinite() {
                        t_violation = t;
                    }
                    feasible = false;
                    why = 2;
                }
                let rss_all = self.abort_target.is_some();
                if (gap_s > 0.0 || (rss_all && gap_s > -long_need)) && gap_s < s_max {
                    let d_there = d_at(gap_s.min(rel + s_max), &out.path);
                    let d_here = d;
                    if rss_all
                        || (d_there - da).abs() < lane_need
                        || (d_here - da).abs() < lane_need
                    {
                        // Responsibility-sensitive gap: the ego, braking at its stable
                        // limit, must stop behind where the object stops braking at its
                        // own limit.
                        let gap = gap_s - long_need - margin - v * p.dt;
                        let vs = a.vs_low;
                        let a_e = p.brake_limit(v.max(vs), dv.a_brake, dv.stab_frac).max(0.5);
                        let a_o = p.brake_limit(vs, p.veh.a_max, 1.0).max(0.5);
                        // A negative gap (inside the margin) is kept: the ego must then
                        // drop back, not merely match the object's speed.
                        let room = gap + vs * vs / (2.0 * a_o);
                        let lim = (2.0 * a_e * room.max(0.0)).sqrt();
                        v_safe = v_safe.min(lim);
                    }
                }
            }
            if step_i == steps || rel >= s_end - 1e-9 {
                break;
            }
            let kp = at(rel, &kap);
            let lat = v * v * kp.abs();
            let a_acc = p
                .a_drive(v)
                .min((dv.a_tot.powi(2) - lat * lat).max(0.0).sqrt());
            out.v_lim.push(at(rel, &vcap).min(v_safe));
            let v_target = (v + a_acc * dt).min(at(rel, &vcap)).min(v_safe);
            let v_next = v_target
                .max(v - p.brake_limit(v, dv.a_brake, dv.stab_frac) * dt)
                .max(0.0);
            let dl = 0.5 * (v + v_next) * dt;
            rel = (rel + dl * at(rel, &ds_dl)).min((n - 1) as f64 * h);
            v = v_next;
            t += dt;
        }
        // Score: minus the time to reach the common end point (extrapolated at the last
        // speed if the rollout stopped short).
        let progress = rel;
        let t_end = if rel >= s_end - 1e-9 {
            t
        } else {
            t + (s_end - rel) / v.max(0.1)
        };
        // Speeds and coordinates along the path.
        let mut j = 0;
        for k in 0..n {
            let r = k as f64 * h;
            while j + 1 < out.roll.len() && line.ds_between(s0, out.roll[j + 1].s) <= r {
                j += 1;
            }
            let v_k = if r <= progress {
                out.roll[j].v
            } else {
                vcap[k]
            };
            let q = &mut out.path[k];
            q.v = v_k.min(vcap[k]);
            q.k = kap[k];
            let xy = line.xy(q.s, q.d);
            q.x = xy[0];
            q.y = xy[1];
        }
        for q in out.roll.iter_mut() {
            let xy = line.xy(q.s, q.d);
            q.x = xy[0];
            q.y = xy[1];
        }
        let _ = d0;
        let _ = progress;
        // Positions gained: moving objects ahead now (within the path) that the ego is
        // ahead of, footprint clear, when it reaches the end point.
        let gained = agents
            .iter()
            .filter(|a| a.vs > 0.3)
            .filter(|a| {
                let now = line.ds_between(s0, a.s);
                now > 0.0
                    && now < s_end
                    && line.ds_between(a.s_at(t_end), s0 + s_end) > dv.rear + a.half_l
            })
            .count() as u32;
        Eval {
            gained,
            blocked: block.is_some(),
            why,
            viol_max,
            progress: -t_end,
            feasible,
            t_violation,
        }
    }
}
