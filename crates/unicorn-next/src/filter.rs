//! Planner-agnostic predictive safety filter.
//!
//! The idea is that of K. P. Wabersich, M. N. Zeilinger, "A predictive safety filter for
//! learning-based control of constrained nonlinear dynamical systems" (Automatica 129,
//! 2021): a proposed command is applied only if the system can still be kept safe
//! afterwards, otherwise the closest safe command is applied. Safety is certified with an
//! explicit backup policy, as in the backup-controller formulation of T. Gurriet,
//! M. Mote, A. D. Ames, E. Feron, "An online approach to active set invariance"
//! (CDC 2018).
//!
//! Each tick:
//! 1. **Forward simulation.** The car's own single-track model (the vehicle model with
//!    the nominal parameters, the platform's steering delay and speed loop) is rolled out
//!    from the measured state. The proposed command is held for one control period, then
//!    a backup takes over: full braking with either (a) path keeping, which is pure
//!    pursuit on the reference line at the current lateral offset, or (b) the proposed
//!    steering held.
//! 2. **Collision check.** The command is safe if, for either backup, the car's footprint
//!    (5 discs) stays clear of all three of:
//!    - the prior map's walls;
//!    - scan points that are not walls (boxes, undetected cars);
//!    - every detected moving object, assumed to brake as hard as the ego can. This is the
//!      responsibility-sensitive worst case for a car ahead (Shalev-Shwartz et al. 2017).
//! 3. **Minimal override.** If the command is unsafe, candidates are searched in order of
//!    their distance from it: steering moves in steps of one control period's slew
//!    `sv_max·dt`, then speed levels down to full braking. The first safe one is applied.
//!    If none is safe, the one that collides latest is applied.
//!
//! There are no tuning knobs. The footprint, the slew, the delay and the speed-loop gain
//! are physical. The clearance tolerance is twice the range noise of the scanner (the
//! sim's 0.01 m), plus half a map cell for the distance map.

use crate::actuation::LagId;
use crate::line::Line;
use crate::physics::{Derived, Physical};
use crate::predict::Agent;
use crate::world::World;
use std::sync::Arc;
use unicorn_core::msgs::{AckermannCmd, Odom};
use unicorn_sim::dynamics::integrate;
use unicorn_sim::map::distance_transform;
use unicorn_sim::{GridMap, Integrator};

/// Range noise of the scanner [m] (sensor specification; the sim's default).
pub const RANGE_NOISE: f64 = 0.01;

const DISCS: usize = 7;

#[derive(Debug, Clone, Default)]
pub struct Verdict {
    /// The proposed command was replaced.
    pub intervened: bool,
    /// Size of the change in acceleration, as a fraction of μg (lateral + longitudinal).
    pub amount: f64,
    /// No safe command was found (best effort applied).
    pub unsafe_all: bool,
    /// Backup trajectory `[x, y]` of the applied command (for telemetry).
    pub backup: Vec<[f64; 2]>,
    pub rollouts: usize,
}

#[derive(Debug, Clone, Default, serde::Serialize)]
pub struct FilterStats {
    pub ticks: usize,
    pub interventions: usize,
    pub unsafe_all: usize,
    pub amount_sum: f64,
}

struct LocalGrid {
    x0: f64,
    y0: f64,
    res: f64,
    w: usize,
    h: usize,
    dt: Vec<f64>,
}

impl LocalGrid {
    fn dist(&self, x: f64, y: f64) -> f64 {
        let cx = ((x - self.x0) / self.res).floor();
        let cy = ((y - self.y0) / self.res).floor();
        if cx < 0.0 || cy < 0.0 || cx >= self.w as f64 || cy >= self.h as f64 {
            // Outside the grid: at least the distance to the grid's box (border is ≥ 0.5 m
            // from every point).
            return 0.5;
        }
        self.dt[cy as usize * self.w + cx as usize]
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Backup {
    Track,
    Hold,
}

pub struct SafetyFilter {
    p: Physical,
    dv: Derived,
    map: Option<Arc<GridMap>>,
    line: Option<Line>,
    prev_steer: f64,
    grid: Option<LocalGrid>,
    agents: Vec<Agent>,
    tol: f64,
    disc_r: f64,
    disc_off: [f64; DISCS],
    pub stats: FilterStats,
    hint: Option<usize>,
    last_backup: Option<Backup>,
    blocked_ticks: usize,
    /// Applied commands `[steer, speed]`, most recent last (for the delay model).
    hist: std::collections::VecDeque<[f64; 2]>,
    /// Identified actuation delay in control periods (≥ 1; 1 = the platform's own).
    delay_periods: usize,
    /// Forgetting sums of squared yaw-rate prediction errors for delays 1..=MAX_DELAY.
    delay_err: [f64; MAX_DELAY],
    delay_n: usize,
    x_prev: Option<[f64; 7]>,
    delay_id: bool,
    inst_best: std::collections::VecDeque<usize>,
    /// Central 80 % range of the per-tick best delays over the last second.
    d_range: (usize, usize),
    /// Recent poses `[x, y, yaw]` (one per 5 cm travelled, last `TRAJ_SPAN`): the area
    /// the car's own body swept is known free of static objects.
    traj: std::collections::VecDeque<(f64, [f64; 3])>,
    /// Operational switch: reverse commands (stuck and deadlock escapes) allowed.
    pub reverse_escape: bool,
    /// Which actuation model the online identification fits (default: pure delay).
    delay_model: DelayModel,
    /// Dead time + lag identification (`DelayModel::Lag` only).
    lag_id: Option<LagId>,
}

/// Actuation model of the online delay identification (`next` option `delay_model`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DelayModel {
    /// Pure delay of the nominal model's one-step yaw-rate prediction (`identify_delay`;
    /// the behaviour since round 4).
    #[default]
    Pure,
    /// Dead time plus first-order lag, with gain and offset, on the kinematic yaw rate
    /// ([`crate::actuation`]); the driver uses the dead time.
    Lag,
}

/// How far back the own-path memory reaches [s].
const TRAJ_SPAN: f64 = 5.0;
/// Longest reverse checked for known-free space [m] (the escape's per-event cap).
pub const REVERSE_MAX: f64 = 0.5;

/// Largest actuation delay considered by the online identification [control periods].
const MAX_DELAY: usize = 4;
/// Delay assumed until the identification has 1 s of data: two control periods (40 ms
/// at 50 Hz), the conservative default for live platforms.
const SAFE_DELAY_PERIODS: usize = 2;

impl SafetyFilter {
    pub fn new(p: Physical, dv: Derived, map: Option<Arc<GridMap>>, line: Option<Line>) -> Self {
        // Discs of radius ≈ half width covering [-rear, front] along the car.
        let w = p.veh.width;
        let span = (dv.front + dv.rear - w).max(0.0);
        let spacing = span / (DISCS - 1) as f64;
        let first = -dv.rear + w / 2.0;
        let mut off = [0.0; DISCS];
        for (k, o) in off.iter_mut().enumerate() {
            *o = first + k as f64 * spacing;
        }
        let res = map.as_ref().map_or(0.05, |m| m.resolution);
        Self {
            p,
            dv,
            map,
            line,
            prev_steer: 0.0,
            grid: None,
            agents: Vec::new(),
            tol: 2.0 * RANGE_NOISE + 0.5 * res,
            disc_r: (spacing / 2.0).hypot(w / 2.0),
            disc_off: off,
            stats: FilterStats::default(),
            hint: None,
            last_backup: None,
            blocked_ticks: 0,
            hist: std::collections::VecDeque::new(),
            delay_periods: SAFE_DELAY_PERIODS,
            delay_err: [0.0; MAX_DELAY],
            delay_n: 0,
            x_prev: None,
            delay_id: true,
            inst_best: std::collections::VecDeque::new(),
            d_range: (0, 0),
            traj: std::collections::VecDeque::new(),
            reverse_escape: true,
            delay_model: DelayModel::Pure,
            lag_id: None,
        }
    }

    pub fn reset(&mut self) {
        self.prev_steer = 0.0;
        self.stats = FilterStats::default();
        self.hint = None;
        self.last_backup = None;
        self.blocked_ticks = 0;
        self.hist.clear();
        self.delay_periods = if self.delay_id { SAFE_DELAY_PERIODS } else { 1 };
        self.delay_err = [0.0; MAX_DELAY];
        self.delay_n = 0;
        self.x_prev = None;
        self.inst_best.clear();
        self.d_range = (0, 0);
        self.traj.clear();
        if let Some(l) = self.lag_id.as_mut() {
            l.reset();
        }
    }

    /// Whether a straight reverse of `REVERSE_MAX` from `x0` stays in known-free space.
    /// The scanner does not see behind the car, so the reverse is allowed only if
    /// - every footprint disc along it lies in known-free space: the area the car's own body
    ///   swept in the last `TRAJ_SPAN` (no static object can be there), or cells a beam of
    ///   the last `world::REAR_SPAN` passed through (`World::free_near`), and
    /// - no tracked car is behind within its braking distance plus the reverse and a car
    ///   length (a car behind that the scanner lost cannot be ruled out otherwise).
    ///
    /// Walls (the prior map) and remembered static points of the blind sector
    /// (`world::REAR_SPAN`) are checked by the rollout itself.
    fn reverse_known_free(
        &self,
        x0: &[f64; 7],
        free_near: &std::collections::HashSet<(i64, i64)>,
    ) -> bool {
        if !self.reverse_escape {
            return false;
        }
        let (sy, cy) = x0[4].sin_cos();
        let hw = self.dv.half_w;
        // A point is known free if the car's own body covered it (within half its width of
        // a past centre-line point), or a recent beam passed through its cell.
        let known = |x: f64, y: f64| {
            free_near.contains(&crate::world::cell(x, y))
                || self.traj.iter().any(|(_, p)| {
                    let (ps, pc) = p[2].sin_cos();
                    self.disc_off
                        .iter()
                        .any(|&q| (p[0] + q * pc - x).hypot(p[1] + q * ps - y) <= hw)
                })
        };
        let mut d = 0.0;
        while d <= REVERSE_MAX + 1e-9 {
            for &o in &self.disc_off {
                let (x, y) = (x0[0] + (o - d) * cy, x0[1] + (o - d) * sy);
                // The body's centre line and both side edges (the discs over-cover the
                // body sideways, and the scanner never sees the car's own rear flanks).
                let (nx, ny) = (-sy * hw, cy * hw);
                let pts = [(x, y), (x + nx, y + ny), (x - nx, y - ny)];
                if !pts.iter().all(|&(px, py)| known(px, py)) {
                    return false;
                }
            }
            d += 0.05;
        }
        if let Some(line) = &self.line {
            let (s_e, _, _) = line.project(x0[0], x0[1], self.hint, 40);
            let car = self.dv.front + self.dv.rear;
            for a in &self.agents {
                let behind = line.ds_between(a.s, s_e);
                let r = a.vs * a.vs / (2.0 * self.dv.a_brake) + REVERSE_MAX + car;
                if behind > 0.0 && behind < r {
                    return false;
                }
            }
        }
        true
    }

    /// Distance grid of the world's static points.
    fn build_grid(&mut self, world: &World) {
        self.grid = if world.pts.is_empty() {
            None
        } else {
            let res = 0.05;
            let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
            for q in &world.pts {
                x0 = x0.min(q[0]);
                y0 = y0.min(q[1]);
                x1 = x1.max(q[0]);
                y1 = y1.max(q[1]);
            }
            let (x0, y0) = (x0 - 0.5, y0 - 0.5);
            let w = (((x1 + 0.5 - x0) / res).ceil() as usize).max(1);
            let h = (((y1 + 0.5 - y0) / res).ceil() as usize).max(1);
            let mut free = vec![true; w * h];
            for q in &world.pts {
                let cx = ((q[0] - x0) / res) as usize;
                let cy = ((q[1] - y0) / res) as usize;
                if cx < w && cy < h {
                    free[cy * w + cx] = false;
                }
            }
            let dt = distance_transform(&free, w, h, res);
            Some(LocalGrid {
                x0,
                y0,
                res,
                w,
                h,
                dt,
            })
        };
        self.agents.clone_from(&world.agents);
    }

    fn clearance(&self, st: &[f64; 7], t: f64) -> f64 {
        let (s, c) = st[4].sin_cos();
        let mut worst = f64::INFINITY;
        for &o in &self.disc_off {
            let (x, y) = (st[0] + o * c, st[1] + o * s);
            if let Some(m) = &self.map {
                worst = worst.min(m.distance_at(x, y));
            }
            if let Some(g) = &self.grid {
                worst = worst.min(g.dist(x, y));
            }
            if let Some(line) = &self.line {
                for a in &self.agents {
                    let (sa, da) = a.at_braking(
                        t,
                        self.p.brake_limit(a.vs_low, self.p.veh.a_max, 1.0).max(0.5),
                    );
                    let [ax, ay] = line.xy(sa, da);
                    let psi = line.psi_at(sa);
                    let (ps, pc) = psi.sin_cos();
                    let (dx, dy) = (x - ax, y - ay);
                    let (u, w) = (dx * pc + dy * ps, -dx * ps + dy * pc);
                    let ex = (u.abs() - a.half_l).max(0.0);
                    let ey = (w.abs() - a.half_w).max(0.0);
                    worst = worst.min(ex.hypot(ey));
                }
            }
        }
        worst - self.disc_r
    }

    /// Path keeping on the reference line at offset `d_hold` ([`crate::track::control`]).
    fn track_steer(&mut self, st: &[f64; 7], d_hold: f64) -> f64 {
        let Some(line) = &self.line else {
            return st[2];
        };
        let (s, d, _) = line.project(st[0], st[1], self.hint, 40);
        let tau = self.p.lookahead_time(st[3]);
        let k_ff = line.kappa_at(s + st[3] * tau);
        let e_psi = unicorn_core::math::wrap_angle(st[4] - line.psi_at(s));
        crate::track::control(&self.p, k_ff, d - d_hold, e_psi, st[3], tau)
    }

    /// Rolls out `cmd` for one control period, then `backup`. Returns the time of the
    /// first collision (∞ if none) and the trajectory.
    /// Time of the first collision of `rollout` over the identified delay range: a command
    /// is certified only if it is safe at both ends of the range (robust to jitter).
    fn robust_rollout(&mut self, x0: &[f64; 7], cmd: [f64; 2], backup: Backup, d_hold: f64) -> f64 {
        let (lo, hi) = self.delay_range();
        let a = self.rollout(x0, cmd, backup, d_hold, None, lo);
        if hi == lo || a.is_finite() {
            return a;
        }
        a.min(self.rollout(x0, cmd, backup, d_hold, None, hi))
    }

    /// The delay range [periods] used for certification.
    fn delay_range(&self) -> (usize, usize) {
        if self.delay_id && self.d_range.1 >= self.d_range.0 && self.d_range.0 >= 1 {
            (
                self.d_range.0.min(self.delay_periods),
                self.d_range.1.max(self.delay_periods),
            )
        } else {
            (self.delay_periods, self.delay_periods)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn rollout(
        &mut self,
        x0: &[f64; 7],
        cmd: [f64; 2],
        backup: Backup,
        d_hold: f64,
        traj: Option<&mut Vec<[f64; 2]>>,
        delay_periods: usize,
    ) -> f64 {
        let h = 0.01_f64.min(self.p.dt);
        let t_end = 2.0 * x0[3].max(0.0) / self.p.veh.a_max + self.p.dt + 0.3;
        let mut st = *x0;
        let mut t = 0.0;
        let mut out = traj;
        let veh = self.p.veh;
        let phys = self.p;
        let frac = self.dv.stab_frac;
        let brake_speed = |st: &[f64; 7]| backup_speed(&phys, frac, st);
        let c0 = self.clearance(x0, 0.0);
        // Command queues under the actuation delay of D control periods (identified
        // online, see `identify_delay`): the steering applied in period k is the command
        // issued D periods earlier; speed commands are delayed by D − 1 periods (the
        // platform's own two-step steering buffer is the first period).
        let d = delay_periods.max(1);
        let n_hist = self.hist.len();
        let mut q_steer: Vec<f64> = (0..d)
            .map(|k| {
                let i = n_hist as isize - d as isize + k as isize;
                if i >= 0 {
                    self.hist[i as usize][0]
                } else {
                    self.prev_steer
                }
            })
            .collect();
        let mut q_speed: Vec<f64> = (0..d - 1)
            .map(|k| {
                let i = n_hist as isize - (d - 1) as isize + k as isize;
                if i >= 0 {
                    self.hist[i as usize][1]
                } else {
                    x0[3]
                }
            })
            .collect();
        q_steer.push(cmd[0]);
        q_speed.push(cmd[1]);
        let mut period = 0usize;
        let mut next_ctrl = self.p.dt;
        while t < t_end {
            if t >= next_ctrl - 1e-9 {
                // A new control period: the backup issues its next command.
                period += 1;
                next_ctrl += self.p.dt;
                let st_cmd = match backup {
                    Backup::Track => self.track_steer(&st, d_hold),
                    Backup::Hold => cmd[0],
                };
                q_steer.push(st_cmd);
                q_speed.push(brake_speed(&st));
            }
            let steer_applied = q_steer[period.min(q_steer.len() - 1)];
            let speed = q_speed[period.min(q_speed.len() - 1)];
            let (acc, sv) = phys.platform(speed, steer_applied, st[3], st[2]);
            st = integrate(&st, [sv, acc], h, &veh, Integrator::Rk4);
            t += h;
            if let Some(o) = out.as_deref_mut() {
                o.push([st[0], st[1]]);
            }
            // Starting inside the tolerance (already too close), only motions that
            // reduce the clearance further count as collisions.
            let c = self.clearance(&st, t);
            if c < self.tol.min(c0 - 1e-3) {
                return t;
            }
            if st[3].abs() < 0.05 && t > self.p.dt + self.p.steer_delay {
                break;
            }
        }
        f64::INFINITY
    }

    /// Sideslip for the rollouts' initial state, from the odometry's velocity. Its
    /// accuracy is an input-contract item (docs/next/REAL_CAR.md §1.2): a steady-state or
    /// dynamic sideslip model, a physical bound and a clamp were tried in round 12 and each
    /// failed the wall gate under some odometry condition.
    fn sideslip(&self, odom: &Odom, v: f64) -> f64 {
        if v <= 0.1 {
            0.0
        } else {
            odom.vy.atan2(odom.vx)
        }
    }

    /// Filters `cmd` against `world` (static scan points and predicted moving objects).
    pub fn filter(
        &mut self,
        odom: &Odom,
        steer: f64,
        world: &World,
        cmd: AckermannCmd,
    ) -> (AckermannCmd, Verdict) {
        self.build_grid(world);
        let v = odom.vx.hypot(odom.vy);
        let beta = self.sideslip(odom, v);

        let x0 = [odom.x, odom.y, steer, v, odom.yaw, odom.yaw_rate, beta];
        self.identify_delay(&x0);
        if self
            .traj
            .back()
            .is_none_or(|(_, p)| (p[0] - x0[0]).hypot(p[1] - x0[1]) >= 0.05)
        {
            self.traj.push_back((odom.stamp, [x0[0], x0[1], x0[4]]));
        }
        while self
            .traj
            .front()
            .is_some_and(|(t, _)| odom.stamp - t > TRAJ_SPAN)
        {
            self.traj.pop_front();
        }
        let d_hold = match &self.line {
            Some(line) => {
                let (s, d, i) = line.project(odom.x, odom.y, self.hint, 40);
                self.hint = Some(i);
                let (lo, hi) = line.bounds_at(s);
                if lo <= hi {
                    d.clamp(lo, hi)
                } else {
                    0.5 * (lo + hi)
                }
            }
            None => 0.0,
        };
        self.stats.ticks += 1;
        let mut verdict = Verdict::default();
        let nominal = [cmd.steering_angle, cmd.speed];
        let mut best: Option<([f64; 2], f64, Backup)> = None;
        let mut chosen: Option<([f64; 2], f64, Backup)> = None;
        // Candidates in order of how much they change the car's acceleration, as a
        // fraction of the friction limit μg: lateral steps of a quarter of μg (through
        // the steering for that curvature change), longitudinal steps of a quarter of
        // a_max (through the speed loop's gain).
        let mu_g = self.p.veh.mu * crate::physics::G;
        let k_nom = {
            let d = cmd.steering_angle;
            d.tan() / self.p.wheelbase
        };
        let v_eff = v.max(1.0);
        let rev_ok = (cmd.speed < 0.0 || v < 0.1) && self.reverse_known_free(&x0, &world.free_near);
        let mut cands: Vec<([f64; 2], f64)> = Vec::new();
        for c_long in [0.0, 0.25, 0.5, 1.0] {
            let sp = if c_long == 0.0 {
                cmd.speed
            } else if c_long >= 1.0 {
                0.0
            } else {
                cmd.speed
                    .min(v - c_long * self.p.veh.a_max / self.p.kp_brake)
            };
            for c_lat in [0.0, 0.25, -0.25, 0.5, -0.5, 1.0, -1.0] {
                let st = if c_lat == 0.0 {
                    cmd.steering_angle
                } else {
                    self.p
                        .steer_for(k_nom + c_lat * mu_g / (v_eff * v_eff), v_eff)
                };
                // Order: every braking level before any lateral change (lexicographic in
                // |c_lat|, then c_long). Braking also lowers the impact energy if the
                // prediction is wrong (e.g. an object's hidden side), while a swerve
                // certified on what the scanner sees now may not stay certified.
                // A commanded reverse (a stuck escape) is certified as it is, if the space
                // behind is known free (`reverse_known_free`); the braking levels stop.
                let sp = if c_long == 0.0 && cmd.speed < 0.0 && rev_ok {
                    cmd.speed
                } else {
                    sp.max(0.0)
                };
                cands.push(([st, sp], 10.0 * f64::abs(c_lat) + c_long));
            }
        }
        cands.sort_by(|a, b| a.1.total_cmp(&b.1));
        for (c, cost) in cands {
            for b in [Backup::Track, Backup::Hold] {
                verdict.rollouts += 1;
                let th = self.robust_rollout(&x0, c, b, d_hold);
                if th.is_infinite() {
                    chosen = Some((c, cost, b));
                    break;
                }
                if best.is_none_or(|(_, t, _)| th > t) {
                    best = Some((c, th, b));
                }
            }
            if chosen.is_some() || verdict.rollouts >= 56 {
                break;
            }
        }
        // Recursive feasibility: the continuation of the backup that certified the last
        // tick's command is always a candidate (path keeping or steering hold, both with
        // backup braking). If it was safe then, it is normally still safe now.
        let brake_now = backup_speed(&self.p, self.dv.stab_frac, &x0);
        let track_now = self.track_steer(&x0, d_hold);
        let mut conts = [
            ([track_now, brake_now], Backup::Track),
            ([self.prev_steer, brake_now], Backup::Hold),
        ];
        if self.last_backup == Some(Backup::Hold) {
            conts.swap(0, 1);
        }
        if chosen.is_none() {
            for (c, b) in conts {
                verdict.rollouts += 1;
                if self.robust_rollout(&x0, c, b, d_hold).is_infinite() {
                    chosen = Some((c, 5.0, b));
                    break;
                }
            }
        }
        // Deadlock escape: stopped, and every forward command blocked for over a second
        // (e.g. nose against a wall after an off-line moment). A slow straight reverse is
        // certified the same way, only into known-free space (`reverse_known_free`).
        let blocked = chosen.is_none_or(|(c, _, _)| c[1] <= 0.0) && cmd.speed > 0.0;
        if v < 0.1 && blocked {
            self.blocked_ticks += 1;
        } else if !blocked {
            self.blocked_ticks = 0;
        }
        if self.blocked_ticks as f64 * self.p.dt > 1.0 && rev_ok {
            // A straight reverse: a steered one swings the nose into what it is backing
            // away from.
            let c = [0.0, -0.5];
            verdict.rollouts += 1;
            if self
                .robust_rollout(&x0, c, Backup::Hold, d_hold)
                .is_infinite()
            {
                chosen = Some((c, 8.0, Backup::Hold));
            }
        }
        let (u, amount, backup) = match chosen {
            Some((c, cost, b)) => (c, cost, b),
            None => {
                // No safe command: full braking with path keeping. A collision is
                // predicted anyway, so the yaw-stability limit no longer applies.
                verdict.unsafe_all = true;
                self.stats.unsafe_all += 1;
                let _ = best;
                ([track_now, 0.0], 9.0, Backup::Track)
            }
        };
        self.last_backup = Some(backup);
        verdict.intervened = u != nominal;
        verdict.amount = if verdict.intervened { amount } else { 0.0 };
        if verdict.intervened {
            // Report the size as lateral + longitudinal fraction (the sort key above
            // weighs lateral changes only to order them).
            verdict.amount = (amount % 10.0) + (amount / 10.0).floor() * 0.25;
            self.stats.interventions += 1;
            self.stats.amount_sum += verdict.amount;
            let mut traj = Vec::new();
            let hi = self.delay_range().1;
            self.rollout(&x0, u, backup, d_hold, Some(&mut traj), hi);
            verdict.backup = traj;
        }
        self.prev_steer = u[0];
        self.hist.push_back(u);
        while self.hist.len() > MAX_DELAY + 2 {
            self.hist.pop_front();
        }
        let mut out = cmd;
        out.steering_angle = u[0];
        out.speed = u[1];
        (out, verdict)
    }

    pub fn physical(&self) -> &Physical {
        &self.p
    }

    pub fn line(&self) -> Option<&Line> {
        self.line.as_ref()
    }
}

/// The backup's speed command: brake inside the friction circle, i.e. what the lateral
/// acceleration (v·r) leaves of μg, at most a_max and at most the yaw-stable limit.
/// Braking harder in a corner unloads the rear axle and spins the car (load transfer
/// `a·h` in the vehicle model).
fn backup_speed(p: &Physical, frac: f64, st: &[f64; 7]) -> f64 {
    let mu_g = p.veh.mu * crate::physics::G;
    let lat = (st[3] * st[5]).abs();
    let fric = (mu_g * mu_g - lat * lat).max(0.0).sqrt().min(p.veh.a_max);
    if st[3] < 0.0 {
        // Reversing (deadlock escape): brake towards rest.
        return (st[3] + p.veh.a_max / p.kp_acc).min(0.0);
    }
    let a_b = p.brake_limit(st[3].abs(), fric, frac);
    (st[3] - a_b / p.kp_brake).max(0.0)
}

impl SafetyFilter {
    /// Online identification of the actuation delay (system identification with the
    /// filter's own vehicle model): from the previous measured state, predict one control
    /// period ahead under each candidate delay D (the steering applied over the period is
    /// the command issued D periods earlier) and compare the predicted yaw rate with the
    /// measured one. Squared errors are summed with ~1 s exponential forgetting; the
    /// delay with the smallest sum is used once 1 s of data at speed is in. Live
    /// platforms can be slower than the sim's own one-period buffer.
    fn identify_delay(&mut self, x: &[f64; 7]) {
        if !self.delay_id {
            return;
        }
        if self.delay_model == DelayModel::Lag {
            self.identify_lag(x);
            return;
        }
        let n = self.hist.len();
        if let Some(xp) = self.x_prev {
            if xp[3] > 1.0 && n > MAX_DELAY {
                let lam = (-self.p.dt / 1.0).exp();
                let h = 0.01_f64.min(self.p.dt);
                let mut inst = [f64::INFINITY; MAX_DELAY];
                for d in 1..=MAX_DELAY {
                    let steer = self.hist[n - 1 - d][0];
                    let speed = self.hist[n - d][1];
                    let mut st = xp;
                    let mut t = 0.0;
                    while t < self.p.dt - 1e-9 {
                        let (acc, sv) = self.p.platform(speed, steer, st[3], st[2]);
                        st = integrate(&st, [sv, acc], h, &self.p.veh, Integrator::Rk4);
                        t += h;
                    }
                    let e = st[5] - x[5];
                    self.delay_err[d - 1] = lam * self.delay_err[d - 1] + e * e;
                    inst[d - 1] = e * e;
                }
                // The per-tick best delay, kept over the last second: its central 80 %
                // range is what the certification must be robust to (live delays jitter).
                let best_now = (0..MAX_DELAY)
                    .min_by(|&a, &b| inst[a].total_cmp(&inst[b]))
                    .unwrap_or(0)
                    + 1;
                self.inst_best.push_back(best_now);
                let win = (1.0 / self.p.dt).round() as usize;
                while self.inst_best.len() > win {
                    self.inst_best.pop_front();
                }
                self.delay_n += 1;
                if self.delay_n as f64 * self.p.dt >= 1.0 {
                    let best = (0..MAX_DELAY)
                        .min_by(|&a, &b| self.delay_err[a].total_cmp(&self.delay_err[b]))
                        .unwrap_or(0);
                    self.delay_periods = best + 1;
                    let mut w: Vec<usize> = self.inst_best.iter().copied().collect();
                    w.sort_unstable();
                    let q = |f: f64| w[((w.len() - 1) as f64 * f).round() as usize];
                    self.d_range = (q(0.1), q(0.9));
                }
            }
        }
        self.x_prev = Some(*x);
    }

    /// Switch the online delay identification on (default) or off. Off keeps the
    /// platform's own one-period delay (the behaviour before round 4).
    pub fn set_delay_id(&mut self, on: bool) {
        self.delay_id = on;
        self.delay_periods = if on { SAFE_DELAY_PERIODS } else { 1 };
    }

    /// `DelayModel::Lag`: dead time + lag identification ([`crate::actuation::LagId`]). The
    /// driver's delay is the dead time, at least the platform's own one period; the
    /// certification range is the per-tick best dead time's central 80 % (as the pure fit).
    fn identify_lag(&mut self, x: &[f64; 7]) {
        let n = self.hist.len();
        let hist = &self.hist;
        let Some(l) = self.lag_id.as_mut() else {
            return;
        };
        l.update(|i| hist[n - 1 - i][0], n, x[3], x[5]);
        if let Some(d) = l.dead_time() {
            self.delay_periods = d.max(1);
            if let Some((lo, hi)) = l.range() {
                self.d_range = (lo.max(1), hi.max(1));
            }
        }
    }

    /// Choose the actuation model of the online identification (default `Pure`).
    pub fn set_delay_model(&mut self, m: DelayModel) {
        self.delay_model = m;
        self.lag_id = (m == DelayModel::Lag)
            .then(|| LagId::new(self.p.dt, self.p.wheelbase, MAX_DELAY));
    }

    /// `DelayModel::Lag`: identified dead time [s] (before the platform minimum), lag [s]
    /// and yaw gain; `None` otherwise or before the first estimate.
    pub fn actuation(&self) -> Option<(f64, f64, f64)> {
        let l = self.lag_id.as_ref()?;
        Some((
            l.dead_time()? as f64 * self.p.dt,
            l.lag()? as f64 * self.p.dt,
            l.gain(),
        ))
    }

    /// The identified actuation delay [s].
    pub fn delay(&self) -> f64 {
        self.delay_periods as f64 * self.p.dt
    }

    /// How far ahead the world model must reach for this filter [m].
    pub fn reach(&self, v: f64) -> f64 {
        v * (v / self.p.veh.a_max + 0.5) + 2.0
    }
}
