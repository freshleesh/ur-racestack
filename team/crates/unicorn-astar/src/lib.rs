//! A* local planner on the raceline's Frenet frame (UNICORN Racing, nuc14, 2026-12-04).
//!
//! The search runs on a grid ahead of the car: `u` along the raceline (0 = the car, step `ds`) and `d` across it (step
//! `dd`, positive to the left). Every step moves one cell forward in `u` and at most `max_lateral_slope * ds` sideways.
//! The cost is not the distance to a goal: it is the lateral offset from the raceline (plus smoothness, distance to
//! obstacles and to the previous plan), so with nothing in the way the best path is the raceline itself (`d = 0`).
//! Lidar points inside the track are inflated as a teardrop in the Frenet frame: symmetric across the raceline, a round
//! head at the point and tails along `s` that narrow to nothing (`tail_in` towards the car, `tail_out` past the point,
//! both growing with speed), so the path leaves and rejoins the raceline gradually, like a raceline around the
//! obstacle (2026-12-04, the user's idea). Only a hard core of the car's half width + `obstacle_margin` (0.08 m since 2026-12-08) is
//! blocked; around it a Gaussian soft cost keeps the path ~13 cm (body) away where there is room and lets it squeeze
//! through a gap that is only a little wider than the car (the user's idea too). Wall points are inflated as circles
//! with a weaker soft cost, and the raceline's track width bounds the band. The goal is any cell of the last column.
//! When no path gets through, the plan follows the best partial path and brakes to stop before the block.
//!
//! The A* path only decides the side of each obstacle (it is a staircase on the grid). The sent path is the smoothest
//! `d(s)` in the corridor of free cells around it (a small QP: offset, curvature weighted up with speed, jerk, closeness
//! to the last plan), with the car at the start and the raceline's position, heading and curvature at the end, so it
//! leaves early and gently and meets the raceline tangentially (2026-12-04). The look-ahead is 12 m (at most 45 % of
//! the lap).

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use unicorn_core::frenet::FrenetConverter;
use unicorn_core::wpnt::Wpnt;

#[derive(Debug, Clone)]
pub struct Params {
    /// Grid step along the raceline [m].
    pub ds: f64,
    /// Grid step across the raceline [m].
    pub dd: f64,
    /// Look-ahead: `clamp(speed * horizon_time, horizon_min, horizon_max)` [m].
    pub horizon_min: f64,
    pub horizon_max: f64,
    pub horizon_time: f64,
    /// Half of the car's width [m]. Obstacles block a hard core of `half_width + obstacle_margin` (the car cannot be
    /// there); around it a soft Gaussian cost (`w_soft`, `soft_sigma`) keeps the path away where there is room and
    /// lets it squeeze through where there is not (2026-12-04, the user's idea: the 0.08 m hard margin left the car
    /// 6-13 cm from a box, and a gap narrower than the margin blocked).
    /// 0.02 -> 0.08 (2026-12-08, bag_1796723451): plans passed boxes at 4-13 cm and the body came 3-8 cm closer
    /// still (the path is base_link's, the rear axle; the front bumper 0.42 m ahead cuts inside a bend by about
    /// 0.42^2 * kappa / 2, ~9 cm at 1 1/m, plus tracking error): two passes touched. `margin_steps` still lets a
    /// narrow gap through at half and then no margin.
    pub half_width: f64,
    pub obstacle_margin: f64,
    /// Teardrop tails of the inflation along `s` [m]: towards the car (approach) and past the point (exit).
    /// 0 and 0 = a circle.
    pub tail_in: f64,
    pub tail_out: f64,
    /// The tails grow with speed: at least `speed * tail_time_in` / `speed * tail_time_out` [s] (2026-12-04,
    /// bag_1796386713: 0.3 m tails at 4 m/s left the line and came back within 1 m, the feed-forward swung from full
    /// right to full left lock).
    pub tail_time_in: f64,
    pub tail_time_out: f64,
    /// Kept between the car's side and the track boundary [m].
    pub wall_margin: f64,
    /// The raceline's track width (`d_left`, `d_right`) widened by this much [m] for the band the path may use. The
    /// walls the lidar sees are inflated like obstacles, so the track width is only an outer limit; at its exact value
    /// it closed real openings (bag_1796388413: d_left 0.39 m where the wall is at 0.7 m, an obstacle on the line
    /// left a 0.6 m gap, the plan was blocked from 4 m out and the car nearly stopped). 1.0 m since 2026-12-05: at s 18.5
    /// d_right is 0.27 m with the wall 0.5-1 m out; the car at -0.40 was outside the band, lost its heading at the
    /// start and was pulled back at the largest slope (bag_1796389426). The lidar's walls are the real limit.
    pub bound_extra: f64,
    /// Lidar points closer than this to the raceline's track boundary are walls [m]: inflated like obstacles (the car's
    /// half width + margin) but as a circle without teardrop tails (a wall is a line; tails would close openings), and
    /// their proximity cost is `w_near_wall` times the obstacles' (so the path does not leave the raceline at every
    /// apex that runs close to a wall). Until 2026-12-04 walls were ignored and only the raceline's track width kept
    /// the path off them; a wall moved into the track then blocked nothing.
    pub wall_ignore: f64,
    pub w_near_wall: f64,
    /// An inflated cell is blocked only when at least this many points cover it (drops single noisy returns).
    pub min_points: usize,
    /// Largest lateral change per metre along the raceline (|dd/ds|).
    pub max_lateral_slope: f64,
    /// Cost per metre of lateral offset per metre travelled.
    pub w_offset: f64,
    /// Cost per metre of lateral offset at the end of the horizon (pulls the path back onto the raceline).
    pub w_terminal: f64,
    /// Cost of lateral motion: `w_lateral * (delta d)^2 / ds`.
    pub w_lateral: f64,
    /// Soft cost outside the hard core: `w_soft * exp(-x^2 / (2 soft_sigma^2))` per metre travelled, `x` the distance
    /// [m] beyond the core (the teardrop grown by `x`), out to 3 sigma. With the offset pull `w_offset` it sets how far
    /// from an obstacle the path runs when it has room.
    pub w_soft: f64,
    pub soft_sigma: f64,
    /// Cost per metre of offset from the previous plan per metre travelled (keeps the side once chosen).
    pub w_prev: f64,
    /// The path may start anywhere in the car's column at this cost per metre from the car (2026-12-04): a car a few cm
    /// off the raceline then gets the raceline, not a sharp bend back to it that a curvature feed-forward follows to
    /// full lock; the controller closes the small offset with its own feedback. Near an obstacle starting at the car
    /// stays cheaper.
    pub w_start: f64,
    /// The A* path only picks the side of each obstacle (a staircase on the grid); the sent path is the smoothest
    /// `d(s)` in the corridor around it (2026-12-04, replaces a moving average): it minimises, per metre,
    /// `w_offset_qp * d^2 + w_curv * f(v) * d''^2 + w_jerk * d'''^2 + w_prev_qp * (d - last plan)^2` with
    /// `f(v) = max(1, (v / curv_speed_ref)^2)` (faster = gentler), the car's cell fixed at the start and, where the
    /// corridor allows, `d = d' = d'' = 0` at the end (it meets the raceline tangentially). The corridor of a column is
    /// the free run of cells around the A* path, narrowed to the cells whose soft cost is below `near_tight` when that
    /// leaves any (so the soft clearance is kept where there is room).
    pub w_offset_qp: f64,
    pub w_curv: f64,
    pub w_jerk: f64,
    pub w_prev_qp: f64,
    pub curv_speed_ref: f64,
    pub near_tight: f64,
    /// Coming back from beside the raceline, do not cross it unless the A* path does (an obstacle).
    pub no_cross: bool,
    /// Smoothness on the path's real curvature change instead of d'' (experimental).
    pub real_curvature: bool,
    /// Minimum curvature instead of following the raceline (2026-12-05, the user's idea): the path minimises its real
    /// curvature squared in the corridor (`w_kappa`), with only a weak pull to the raceline (`w_offset_mc`) and the
    /// raceline at the horizon end. The raceline itself is a minimum-curvature line (global_traj_wpnts_iqp), so on a
    /// free track the result is the raceline; off it on a straight the path stays straight and rejoins where the next
    /// corner makes that the gentlest line.
    pub min_curvature: bool,
    pub w_kappa: f64,
    pub w_offset_mc: f64,
    /// With min_curvature: the real curvature is held to the raceline's at the same s ((k - kr)^2) instead of to 0. On a
    /// straight (kr = 0) any straight line is free, so the path stays off the line; in a corner it is drawn to the
    /// raceline's bend; on a free track the raceline costs nothing (min_curvature alone cut corners by 16-18 cm with the
    /// wide band).
    pub kappa_ref: bool,
    /// Length of the start funnel around the car's heading: at least this [m] (0 = none), or 0.4 s of driving.
    pub heading_cone: f64,
    /// Curvature of the sent path from points this many cells apart (not neighbours), and its limit [1/m].
    pub kappa_span: usize,
    pub kappa_max: f64,
    /// Speed limits of the local path: lateral acceleration and braking [m/s^2].
    pub a_lat_max: f64,
    pub a_brake: f64,
    /// Stop this far before a blocked column [m].
    pub stop_margin: f64,
    /// Lidar points behind the car that still count [m] (the car's own length).
    pub behind: f64,
    /// The car's footprint ahead of base_link [m]: lidar points inside it (`-behind .. front`, within the half width
    /// of the car's own d) are the car itself or noise, never obstacles.
    pub front: f64,
    /// When no path gets through, search again with `obstacle_margin` and `wall_margin` scaled by these factors in
    /// turn (the car's half width is never reduced). The first factor should be 1. With the soft cost the margins
    /// are small, so the last resort is only the hard core = the car's half width.
    pub margin_steps: Vec<f64>,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            ds: 0.10,
            dd: 0.04,
            horizon_min: 12.0,
            horizon_max: 12.0,
            horizon_time: 1.0,
            half_width: 0.15,
            obstacle_margin: 0.08,
            tail_in: 0.6,
            tail_out: 0.3,
            tail_time_in: 0.4,
            tail_time_out: 0.3,
            wall_margin: 0.05,
            bound_extra: 0.25,
            wall_ignore: 0.12,
            w_near_wall: 0.3,
            min_points: 2,
            max_lateral_slope: 0.6,
            w_offset: 3.0,
            w_terminal: 2.0,
            w_lateral: 5.0,
            w_soft: 4.0,
            soft_sigma: 0.08,
            w_prev: 0.3,
            w_start: 2.0,
            w_offset_qp: 1.0,
            w_curv: 1.0,
            w_jerk: 0.05,
            w_prev_qp: 0.5,
            curv_speed_ref: 2.0,
            near_tight: 0.6,
            no_cross: false,
            real_curvature: false,
            min_curvature: false,
            w_kappa: 1.0,
            w_offset_mc: 0.02,
            kappa_ref: true,
            heading_cone: 1.0,
            a_lat_max: 4.0,
            a_brake: 3.0,
            stop_margin: 0.3,
            behind: 0.3,
            kappa_span: 3,
            kappa_max: 3.0,
            front: 0.45,
            margin_steps: vec![1.0, 0.5, 0.0],
        }
    }
}

/// The raceline with its track width and speed, and Frenet conversion on it.
pub struct Track {
    conv: FrenetConverter,
    s: Vec<f64>,
    wp: Vec<Wpnt>,
    length: f64,
}

impl Track {
    pub fn new(wpnts: &[Wpnt]) -> Result<Self, String> {
        if wpnts.len() < 3 {
            return Err(format!("raceline with {} points", wpnts.len()));
        }
        let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let psi: Vec<f64> = wpnts.iter().map(|w| w.psi_rad).collect();
        let conv = FrenetConverter::new(&x, &y, Some(&psi)).map_err(|e| format!("{e:?}"))?;
        let mut s = vec![0.0];
        for i in 1..wpnts.len() {
            s.push(s[i - 1] + (x[i] - x[i - 1]).hypot(y[i] - y[i - 1]));
        }
        Ok(Self { length: conv.length(), conv, s, wp: wpnts.to_vec() })
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    pub fn wrap(&self, s: f64) -> f64 {
        s.rem_euclid(self.length)
    }

    /// `s - from`, wrapped into `[-length/2, length/2)`.
    pub fn ahead(&self, s: f64, from: f64) -> f64 {
        (s - from + 0.5 * self.length).rem_euclid(self.length) - 0.5 * self.length
    }

    /// `(d_left, d_right, vx)` of the raceline at `s`, interpolated.
    pub fn at(&self, s: f64) -> (f64, f64, f64) {
        let s = self.wrap(s);
        let i = match self.s.binary_search_by(|v| v.partial_cmp(&s).unwrap_or(Ordering::Less)) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        }
        .min(self.wp.len() - 2);
        let f = ((s - self.s[i]) / (self.s[i + 1] - self.s[i]).max(1e-9)).clamp(0.0, 1.0);
        let (a, b) = (&self.wp[i], &self.wp[i + 1]);
        (
            a.d_left + f * (b.d_left - a.d_left),
            a.d_right + f * (b.d_right - a.d_right),
            a.vx_mps + f * (b.vx_mps - a.vx_mps),
        )
    }

    /// Curvature of the raceline at `s`, interpolated.
    pub fn kappa(&self, s: f64) -> f64 {
        let s = self.wrap(s);
        let i = match self.s.binary_search_by(|v| v.partial_cmp(&s).unwrap_or(Ordering::Less)) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        }
        .min(self.wp.len() - 2);
        let f = ((s - self.s[i]) / (self.s[i + 1] - self.s[i]).max(1e-9)).clamp(0.0, 1.0);
        self.wp[i].kappa_radpm + f * (self.wp[i + 1].kappa_radpm - self.wp[i].kappa_radpm)
    }

    pub fn frenet(&self, x: f64, y: f64) -> (f64, f64) {
        self.conv.get_frenet(x, y)
    }

    pub fn frenet_seeded(&self, x: f64, y: f64, seed_s: f64) -> (f64, f64) {
        self.conv.get_frenet_seeded(x, y, self.wrap(seed_s))
    }

    /// Heading of the raceline at `s` [rad, x = 0, counter-clockwise].
    pub fn heading(&self, s: f64) -> f64 {
        let (a, b) = (self.cartesian(s - 0.05, 0.0), self.cartesian(s + 0.05, 0.0));
        (b.1 - a.1).atan2(b.0 - a.0)
    }

    pub fn cartesian(&self, s: f64, d: f64) -> (f64, f64) {
        self.conv.get_cartesian(self.wrap(s), d)
    }
}

/// Lidar points remembered in the map frame (cells of `cell` m) for `keep` s after they were last seen, so an obstacle
/// beside or behind the car, out of the lidar's view, still shapes the path (2026-12-04, the user's idea; independent of
/// the localization block). A cell counts once it was seen in `min_hits` scans (single noisy returns do not stay).
/// Each cell keeps its Frenet `(s, d)` from when it was seen (`clear` when the raceline changes).
#[derive(Debug, Default)]
pub struct PointMemory {
    pub cell: f64,
    pub keep: f64,
    pub min_hits: u32,
    cells: std::collections::HashMap<(i64, i64), (f64, u32, f64, f64)>, // last seen, scans seen in, s, d
}

impl PointMemory {
    pub fn new(cell: f64, keep: f64, min_hits: u32) -> Self {
        Self { cell: cell.max(0.01), keep, min_hits, cells: Default::default() }
    }
    pub fn clear(&mut self) {
        self.cells.clear();
    }
    /// A point of the scan at time `t`, map `(x, y)`, Frenet `(s, d)`.
    pub fn add(&mut self, t: f64, x: f64, y: f64, s: f64, d: f64) {
        let k = ((x / self.cell).floor() as i64, (y / self.cell).floor() as i64);
        let e = self.cells.entry(k).or_insert((f64::NEG_INFINITY, 0, s, d));
        if t > e.0 {
            e.1 += 1;
        }
        *e = (t, e.1, s, d);
    }
    /// Forgets the cells a beam of this scan went through: the scan saw past them (a moved obstacle, a person that
    /// left). `laser` = (x, y, yaw) in the map; beams `angle_min + k * inc` with `ranges` (non-finite or above `rmax` =
    /// no return: free up to `rmax`). A cell is forgotten only when the beam and its neighbours all reach `margin` past
    /// it, so cells at grazing angles and behind other obstacles stay.
    pub fn clear_seen(&mut self, laser: (f64, f64, f64), angle_min: f64, inc: f64, ranges: &[f32], rmax: f64, margin: f64) {
        if ranges.is_empty() || inc <= 0.0 {
            return;
        }
        let n = ranges.len() as i64;
        let reach = |k: i64| -> f64 {
            let r = f64::from(ranges[k as usize]);
            if r.is_finite() && r > 0.0 && r <= rmax { r } else if r.is_nan() || r == 0.0 { 0.0 } else { rmax }
        };
        let c = self.cell;
        self.cells.retain(|&(ix, iy), _| {
            let (x, y) = ((ix as f64 + 0.5) * c, (iy as f64 + 0.5) * c);
            let (dx, dy) = (x - laser.0, y - laser.1);
            let r = dx.hypot(dy);
            if r < 0.1 || r + margin > rmax {
                return true;
            }
            let a = (dy.atan2(dx) - laser.2 - angle_min).rem_euclid(std::f64::consts::TAU);
            let k = (a / inc).round() as i64;
            if k < 1 || k >= n - 1 {
                return true; // outside the field of view
            }
            !(k - 1..=k + 1).all(|j| reach(j) > r + margin)
        });
    }

    /// Remembered cells not seen in the scan at `t` (those are in it already), after dropping the expired ones.
    pub fn remembered(&mut self, t: f64) -> Vec<(f64, f64)> {
        let keep = self.keep;
        self.cells.retain(|_, e| t - e.0 <= keep);
        self.cells.values().filter(|e| e.0 < t && e.1 >= self.min_hits).map(|e| (e.2, e.3)).collect()
    }
    pub fn len(&self) -> usize {
        self.cells.len()
    }
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }
}

#[derive(Debug, Clone, Default)]
pub struct Plan {
    /// Per column: the A* path's d and the corridor `(lo, hi)` the smoothing used (debugging).
    pub corridor: Vec<(f64, f64, f64)>,
    /// The local path from the car on, as racestack waypoints (`s_m` along the raceline, `d_m` its offset).
    pub wpnts: Vec<Wpnt>,
    /// Distance ahead of the car [m] of the first column no path gets through, if any.
    pub blocked_at: Option<f64>,
    /// Largest |d| of the path [m].
    pub max_offset: f64,
    /// Cells blocked by obstacles, and A* nodes expanded over all tries (for monitoring).
    pub blocked_cells: usize,
    pub expanded: usize,
    /// The margin factor of `margin_steps` the plan was found with (1 = full margins).
    pub margin_scale: f64,
    /// The cost grid of the try that made the plan, when `Planner::export_grid` is set (for display).
    pub grid: Option<CostGrid>,
}

/// The search grid as seen by A*, in the raceline's Frenet frame.
#[derive(Debug, Clone, Default)]
pub struct CostGrid {
    /// Blocked cells `(s, d)` (inflated lidar points).
    pub blocked: Vec<(f64, f64)>,
    /// Free cells with an obstacle-proximity cost of at least half the maximum `(s, d, cost 0..1)`.
    pub near: Vec<(f64, f64, f64)>,
    /// Allowed band of the car's centre per column `(s, d_min, d_max)`.
    pub bounds: Vec<(f64, f64, f64)>,
}

#[derive(Copy, Clone, PartialEq)]
struct Open {
    f: f64,
    g: f64,
    i: usize,
    j: usize,
}

impl Eq for Open {}

impl Ord for Open {
    fn cmp(&self, o: &Self) -> Ordering {
        // BinaryHeap is a max-heap: the smallest f first, ties to the deeper column
        o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal).then(self.i.cmp(&o.i))
    }
}

impl PartialOrd for Open {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

pub struct Planner {
    pub params: Params,
    /// Fill `Plan::grid` (costs a few hundred small allocations per plan).
    pub export_grid: bool,
    /// The last plan as `(s, d)`, for `w_prev`.
    prev: Vec<(f64, f64)>,
}

impl Planner {
    pub fn new(params: Params) -> Self {
        Self { params, export_grid: false, prev: Vec::new() }
    }

    /// Plans from the car at `(car_s, car_d)` with speed `v`; `points` are lidar points as `(s, d)`.
    pub fn plan(&mut self, track: &Track, car_s: f64, car_d: f64, v: f64, points: &[(f64, f64)]) -> Plan {
        self.plan_from(track, car_s, car_d, None, v, points)
    }

    /// As `plan`, with the car's heading [rad, map frame]: the path then starts in the car's direction.
    pub fn plan_from(&mut self, track: &Track, car_s: f64, car_d: f64, heading: Option<f64>, v: f64, points: &[(f64, f64)]) -> Plan {
        self.plan_split(track, car_s, car_d, heading, v, points, None)
    }

    /// As `plan_from`, with the points already told apart by the obstacle map (2026-12-05): `points[..n]` are
    /// obstacles (teardrops), `points[n..]` walls (circles, weak soft cost). With `None` a point is a wall when it lies
    /// within `wall_ignore` of the raceline's track width (raw lidar).
    #[allow(clippy::too_many_arguments)]
    pub fn plan_split(&mut self, track: &Track, car_s: f64, car_d: f64, heading: Option<f64>, v: f64, points: &[(f64, f64)], n_obstacles: Option<usize>) -> Plan {
        let steps = if self.params.margin_steps.is_empty() { vec![1.0] } else { self.params.margin_steps.clone() };
        let mut expanded = 0;
        let mut last = None;
        for &k in &steps {
            let mut p = self.params.clone();
            p.obstacle_margin *= k;
            p.wall_margin *= k;
            let (mut plan, prev) = self.plan_once(&p, track, car_s, car_d, heading, v, points, n_obstacles);
            expanded += plan.expanded;
            plan.expanded = expanded;
            plan.margin_scale = k;
            let through = plan.blocked_at.is_none();
            last = Some((plan, prev));
            if through {
                break;
            }
        }
        let (plan, prev) = last.expect("at least one step");
        self.prev = prev;
        plan
    }

    /// One search with the margins of `p`; returns the plan and its `(s, d)` for `w_prev`.
    #[allow(clippy::too_many_arguments)]
    fn plan_once(&self, p: &Params, track: &Track, car_s: f64, car_d: f64, heading: Option<f64>, v: f64, points: &[(f64, f64)], n_obstacles: Option<usize>) -> (Plan, Vec<(f64, f64)>) {
        let mut p = p.clone();
        let va = v.abs();
        p.tail_in = p.tail_in.max(va * p.tail_time_in);
        p.tail_out = p.tail_out.max(va * p.tail_time_out);
        // at most 45 % of the lap: Frenet `ahead` splits the lap in half (the 25.8 m track here: 11.6 m)
        let horizon = (v.abs() * p.horizon_time).clamp(p.horizon_min, p.horizon_max).min(0.45 * track.length());
        let ns = (horizon / p.ds).ceil() as usize + 1; // columns 0 ..= ns-1, column 0 = the car
        // lateral bounds of the car's centre in each column, and the grid rows covering all of them
        // a car outside the bounds (off the line, or a narrow raceline track width) may come back in at the largest
        // lateral slope instead of being blocked at once
        let slope = p.max_lateral_slope;
        let bounds: Vec<(f64, f64)> = (0..ns)
            .map(|i| {
                let (dl, dr, _) = track.at(car_s + i as f64 * p.ds);
                let (dl, dr) = (dl + p.bound_extra, dr + p.bound_extra);
                let (lo, hi) = (-(dr - p.half_width - p.wall_margin), dl - p.half_width - p.wall_margin);
                let back = slope * i as f64 * p.ds;
                // the raceline itself is always allowed: it was optimised with its own safety width, so the
                // half width + wall margin must not push the path off it at an apex (2026-12-04, rec_1202_2102)
                (lo.min(0.0).min(car_d + back), hi.max(0.0).max(car_d - back))
            })
            .collect();
        // rows at whole multiples of dd, so d = 0 (the raceline) is a row: a free path is the raceline itself, not
        // a line up to dd/2 beside it that moves with the bounds from one plan to the next (2026-12-04)
        let d_lo = (bounds.iter().map(|b| b.0).fold(f64::INFINITY, f64::min).min(car_d) / p.dd).floor() * p.dd;
        let d_hi = (bounds.iter().map(|b| b.1).fold(f64::NEG_INFINITY, f64::max).max(car_d) / p.dd).ceil() * p.dd;
        let nd = ((d_hi - d_lo) / p.dd).floor() as usize + 1;
        let d_of = |j: usize| d_lo + j as f64 * p.dd;
        let idx = |i: usize, j: usize| i * nd + j;

        // obstacle coverage: points inside the track (not the walls), inflated as a teardrop (see the module doc)
        let r = p.half_width + p.obstacle_margin;
        let band = 3.0 * p.soft_sigma;
        let reach_back = r.max(p.tail_in) + band;
        let reach_fwd = r.max(p.tail_out) + band;
        let mut count = vec![0u16; ns * nd];
        let mut near = vec![0.0f64; ns * nd];
        for (pi, &(s, d)) in points.iter().enumerate() {
            let u = track.ahead(s, car_s);
            // behind the car as far as a passed obstacle's exit tail still reaches ahead of it: dropping it at
            // `behind` cut the tail and the path jumped back to the line (2026-12-04, the user's finding)
            if u < -p.behind.max(p.tail_out + band) || u > horizon + reach_back {
                continue;
            }
            if u < p.front && (d - car_d).abs() < p.half_width {
                continue; // inside the car's own footprint
            }
            let (dl, dr, _) = track.at(s);
            let wall = match n_obstacles {
                Some(n) => pi >= n,
                None => d >= dl - p.wall_ignore || d <= -(dr - p.wall_ignore),
            };
            let (tail_in, tail_out, near_w) = if wall { (0.0, 0.0, p.w_near_wall) } else { (p.tail_in, p.tail_out, 1.0) };
            let i0 = ((u - reach_back) / p.ds).floor().max(0.0) as usize;
            let i1 = (((u + reach_fwd) / p.ds).ceil().max(0.0) as usize).min(ns - 1);
            let j0 = ((d - r - band - d_lo) / p.dd).floor().max(0.0) as usize;
            let j1 = (((d + r + band - d_lo) / p.dd).ceil().max(0.0) as usize).min(nd - 1);
            for i in i0..=i1 {
                let h = drop_half_width(i as f64 * p.ds - u, r, tail_in, tail_out, band);
                if h.1 <= 0.0 {
                    continue;
                }
                for j in j0..=j1 {
                    let ad = (d_of(j) - d).abs();
                    if ad <= h.0 {
                        count[idx(i, j)] = count[idx(i, j)].saturating_add(1);
                    } else if ad < h.1 {
                        // distance beyond the core, measured through the band (also along the tails' tips)
                        let x = band * (ad - h.0) / (h.1 - h.0).max(1e-9);
                        let pen = near_w * (-x * x / (2.0 * p.soft_sigma * p.soft_sigma)).exp();
                        if pen > near[idx(i, j)] {
                            near[idx(i, j)] = pen;
                        }
                    }
                }
            }
        }
        let min_pts = p.min_points.max(1) as u16;
        let free = |i: usize, j: usize| {
            let d = d_of(j);
            d >= bounds[i].0 - 1e-9 && d <= bounds[i].1 + 1e-9 && (i == 0 || count[idx(i, j)] < min_pts)
        };
        let blocked_cells = count.iter().filter(|&&c| c >= min_pts).count();
        let grid = self.export_grid.then(|| {
            let mut g = CostGrid::default();
            for i in 0..ns {
                let s = car_s + i as f64 * p.ds;
                g.bounds.push((track.wrap(s), bounds[i].0, bounds[i].1));
                for j in 0..nd {
                    if count[idx(i, j)] >= min_pts {
                        g.blocked.push((track.wrap(s), d_of(j)));
                    } else if near[idx(i, j)] >= 0.5 {
                        g.near.push((track.wrap(s), d_of(j), near[idx(i, j)]));
                    }
                }
            }
            g
        });

        // previous plan, as d along this grid's columns (None where it does not reach)
        let prev_d: Vec<Option<f64>> = (0..ns)
            .map(|i| {
                let s = car_s + i as f64 * p.ds;
                interp_prev(&self.prev, track, s)
            })
            .collect();

        // A*: columns are layers, the goal is any cell of the last column
        let kmax = ((p.max_lateral_slope * p.ds / p.dd).floor() as usize).max(1);
        let j_start = (((car_d - d_lo) / p.dd).round().max(0.0) as usize).min(nd - 1);
        let mut g = vec![f64::INFINITY; ns * nd];
        let mut from = vec![usize::MAX; ns * nd];
        let mut heap = BinaryHeap::new();
        for j in 0..nd {
            if !free(0, j) && j != j_start {
                continue;
            }
            let g0 = p.w_start * (d_of(j) - car_d).abs();
            g[idx(0, j)] = g0;
            heap.push(Open { f: g0 + (ns - 1) as f64 * p.ds, g: g0, i: 0, j });
        }
        let mut expanded = 0;
        let mut goal = None;
        let mut deepest = (0usize, j_start);
        while let Some(Open { g: gc, i, j, .. }) = heap.pop() {
            if gc > g[idx(i, j)] {
                continue;
            }
            expanded += 1;
            if i > deepest.0 || (i == deepest.0 && gc < g[idx(deepest.0, deepest.1)]) {
                deepest = (i, j);
            }
            if i == ns - 1 {
                goal = Some((i, j));
                break;
            }
            let ni = i + 1;
            let lo = j.saturating_sub(kmax);
            let hi = (j + kmax).min(nd - 1);
            for nj in lo..=hi {
                if !free(ni, nj) {
                    continue;
                }
                let (d0, d1) = (d_of(j), d_of(nj));
                let step = p.ds.hypot(d1 - d0)
                    + p.w_offset * d1.abs() * p.ds
                    + p.w_lateral * (d1 - d0).powi(2) / p.ds
                    + p.w_soft * near[idx(ni, nj)] * p.ds
                    + prev_d[ni].map_or(0.0, |pd| p.w_prev * (d1 - pd).abs() * p.ds)
                    + if ni == ns - 1 { p.w_terminal * d1.abs() } else { 0.0 };
                let ng = gc + step;
                if ng < g[idx(ni, nj)] {
                    g[idx(ni, nj)] = ng;
                    from[idx(ni, nj)] = idx(i, j);
                    heap.push(Open { f: ng + (ns - 1 - ni) as f64 * p.ds, g: ng, i: ni, j: nj });
                }
            }
        }
        let (end, blocked_at) = match goal {
            Some(e) => (e, None),
            None => (deepest, Some((deepest.0 + 1) as f64 * p.ds)),
        };
        let mut cells = vec![end];
        let mut k = idx(end.0, end.1);
        while from[k] != usize::MAX {
            k = from[k];
            cells.push((k / nd, k % nd));
        }
        cells.reverse();

        // corridor around the A* path (the side it chose), then the smoothest d(s) in it
        let raw: Vec<f64> = cells.iter().map(|&(_, j)| d_of(j)).collect();
        let n = cells.len();
        let mut lo = vec![0.0; n];
        let mut hi = vec![0.0; n];
        // the whole free run around the A* cell per column (outside the hard core), for the heading cone below
        let mut free_lo = vec![0.0; n];
        let mut free_hi = vec![0.0; n];
        for (k, &(i, j)) in cells.iter().enumerate() {
            let open = |jj: usize| free(i, jj) || (i == 0 && jj == j);
            let (mut a, mut b) = (j, j);
            while a > 0 && open(a - 1) {
                a -= 1;
            }
            while b + 1 < nd && open(b + 1) {
                b += 1;
            }
            (free_lo[k], free_hi[k]) = (d_of(a), d_of(b));
            // narrowed to the comfortable cells (soft cost below near_tight): the run nearest the A* cell
            let calm = |jj: usize| near[idx(i, jj)] < p.near_tight;
            // the run nearest the A* cell, and always holding it: the A* path is feasible and continuous, so a corridor
            // that holds it is too. Preferring the last plan's run (4fcf89e) could pick a run on the other side for a
            // single column and force the path through it: spikes, "spaghetti" in the closed-loop sim (2026-12-06).
            let jt = j;
            let mut pick: Option<(usize, usize, usize)> = None; // (distance to j, first, last)
            let mut jj = a;
            while jj <= b {
                if calm(jj) {
                    let st = jj;
                    while jj < b && calm(jj + 1) {
                        jj += 1;
                    }
                    let dist = if jt < st { st - jt } else if jt > jj { jt - jj } else { 0 };
                    if pick.map_or(true, |(bd, _, _)| dist < bd) {
                        pick = Some((dist, st, jj));
                    }
                }
                jj += 1;
            }
            // within 0.5 m of the car the whole free run (the start funnel brings the path out from where the car is;
            // the 0.4 s of driving used before left 2 m at 5 m/s without the soft clearance, and the car clipped a box
            // in the closed-loop sim, 2026-12-06). A comfortable run more than 0.12 m from the A* cell (on the other side
            // of something) is stretched to hold it, so the corridor stays continuous; a nearer one is kept as it is.
            if (k as f64) * p.ds >= 0.5 {
                if let Some((dist, ca, cb)) = pick {
                    (a, b) = if dist as f64 * p.dd > 0.12 { (ca.min(j), cb.max(j)) } else { (ca, cb) };
                }
            }
            lo[k] = d_of(a);
            hi[k] = d_of(b);
        }
        // a funnel from the car into the corridor at the largest lateral slope: a car standing inside the inflation (beside a
        // wall, just past an obstacle) had a corridor starting 0.8 m away in the next column, and the forced jump changed
        // shape with every flicker of its edge, 8 cm at 1 m ahead (astarbug, 2026-12-05)
        // ... and around the line straight ahead of the car (its heading), for the first metre or so: a car outside the
        // band (the raceline file's width narrower than the walls) was pulled in at the largest slope, 32 deg off its
        // heading (bag_1796389426, 2026-12-05)
        let slope_h = heading.map_or(0.0, |h| {
            let rel = (h - track.heading(car_s) + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
            if rel.abs() < 0.6 { rel.tan() * (1.0 - track.kappa(car_s) * car_d) } else { 0.0 }
        });
        let cone_len = if p.heading_cone > 0.0 { (0.4 * v.abs()).max(p.heading_cone) } else { 0.0 };
        for k in 1..n {
            let u = k as f64 * p.ds;
            if u > cone_len {
                break;
            }
            let dc = car_d + u * slope_h;
            let w = 0.3 * u;
            // never past the free run: the cone ran over a car stopped 1 m ahead and the path passed 6 cm from it
            // (closed-loop sim, opponent stop-and-go, 2026-12-06)
            if dc - w < lo[k] && dc <= hi[k] + w {
                lo[k] = lo[k].min((dc - w).max(free_lo[k]));
            }
            if dc + w > hi[k] && dc >= lo[k] - w {
                hi[k] = hi[k].max((dc + w).min(free_hi[k]));
            }
        }
        for k in 1..n {
            let reach = p.max_lateral_slope * k as f64 * p.ds;
            if car_d + reach < lo[k] {
                lo[k] = car_d + reach;
            } else if car_d - reach > hi[k] {
                hi[k] = car_d - reach;
            } else {
                continue;
            }
        }
        // coming back to the raceline from one side, the path stays on that side until the A* path (an obstacle) takes it
        // across: it meets the line tangentially instead of swinging past it (astarbug, 2026-12-05: the user's "go round
        // wide and meet the line"; the smoothing alone overshot 0.34 m to the inside)
        if p.no_cross && car_d.abs() > p.dd {
            let side = car_d.signum();
            for k in 1..n {
                if raw[k] * side < -0.1 {
                    break; // the A* path goes well over to the other side: an obstacle on this side
                }
                if side < 0.0 && lo[k] <= 0.0 {
                    hi[k] = hi[k].min(0.0);
                } else if side > 0.0 && hi[k] >= 0.0 {
                    lo[k] = lo[k].max(0.0);
                }
            }
        }
        // the path starts at the car, in its direction: the A* may start anywhere in the car's column (w_start), but a
        // path that starts on the raceline while the car is still beside it (just past an obstacle) gave ff a 0.4 m
        // step and full lock for 1.5 s (bag_1796389426, 2026-12-04)
        (lo[0], hi[0]) = (car_d, car_d);
        if let (Some(h), true) = (heading, n > 2) {
            let rel = (h - track.heading(car_s) + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
            if rel.abs() < 0.6 {
                let d1 = car_d + p.ds * rel.tan() * (1.0 - track.kappa(car_s) * car_d);
                if d1 >= lo[1] - p.dd && d1 <= hi[1] + p.dd {
                    (lo[1], hi[1]) = (d1, d1);
                }
            }
        }
        let tail = 3.min(n.saturating_sub(1));
        if blocked_at.is_none() && (n - tail..n).all(|k| lo[k] <= 0.0 && hi[k] >= 0.0) {
            for k in n - tail..n {
                (lo[k], hi[k]) = (0.0, 0.0);
            }
        }
        let prev_k: Vec<Option<f64>> = cells.iter().map(|&(i, _)| prev_d[i]).collect();
        let f_v = (v.abs() / p.curv_speed_ref.max(0.1)).powi(2).max(1.0);
        let kr_k: Vec<f64> = cells.iter().map(|&(i, _)| track.kappa(car_s + i as f64 * p.ds)).collect();
        let d = if p.min_curvature {
            let w_kap = if p.kappa_ref { -p.w_kappa } else { p.w_kappa }; // negative: about the raceline's curvature
            smooth_in_corridor(&raw, &lo, &hi, &prev_k, p.ds, [p.w_offset_mc, 0.0, p.w_jerk, p.w_prev_qp, w_kap], &kr_k, true)
        } else {
            smooth_in_corridor(&raw, &lo, &hi, &prev_k, p.ds, [p.w_offset_qp, p.w_curv * f_v, p.w_jerk, p.w_prev_qp, 0.0], &kr_k, p.real_curvature)
        };
        let s: Vec<f64> = cells.iter().map(|&(i, _)| car_s + i as f64 * p.ds).collect();
        let xy: Vec<(f64, f64)> = s.iter().zip(&d).map(|(&s, &d)| track.cartesian(s, d)).collect();
        let n = xy.len();
        let mut wpnts = Vec::with_capacity(n);
        // curvature of the offset line from the raceline's own curvature and d(s): k = (k_r + d'') / (1 - k_r d)
        // (small heading offsets). On the raceline it is the raceline's curvature, the same on every plan; the
        // curvature of three sampled points jumped with where the samples fell on the raceline's segments and made
        // ff's feed-forward jump at every plan (bag_1796385318, 2026-12-04)
        let h = p.kappa_span.max(1);
        let dd2 = |k: usize| {
            let (a, c) = (k.saturating_sub(h), (k + h).min(n - 1));
            if c > k && k > a {
                let (ha, hc) = ((k - a) as f64 * p.ds, (c - k) as f64 * p.ds);
                2.0 * (ha * d[c] - (ha + hc) * d[k] + hc * d[a]) / (ha * hc * (ha + hc))
            } else {
                0.0
            }
        };
        for k in 0..n {
            let (a, b) = (xy[k.saturating_sub(1)], xy[(k + 1).min(n - 1)]);
            let psi = (b.1 - a.1).atan2(b.0 - a.0);
            let kr = track.kappa(s[k]);
            let kappa = ((kr + dd2(if k < h { h.min(n - 1) } else { k })) / (1.0 - kr * d[k]).max(0.2))
                .clamp(-p.kappa_max, p.kappa_max);
            let (dl, dr, vx) = track.at(s[k]);
            let mut v = vx;
            // lateral acceleration limit, never below the raceline's own at this point (on the line: its speed)
            if kappa.abs() > 1e-6 {
                v = v.min((p.a_lat_max.max(vx * vx * kr.abs()) / kappa.abs()).sqrt());
            }
            if let Some(b) = blocked_at {
                let room = (b - (s[k] - car_s) - p.stop_margin).max(0.0);
                v = v.min((2.0 * p.a_brake * room).sqrt());
            }
            wpnts.push(Wpnt {
                id: k as i32,
                s_m: track.wrap(s[k]),
                d_m: d[k],
                x_m: xy[k].0,
                y_m: xy[k].1,
                d_left: dl - d[k],
                d_right: dr + d[k],
                psi_rad: psi,
                kappa_radpm: kappa,
                vx_mps: v,
                ax_mps2: 0.0,
            });
        }
        // brake in time for the points the plan made slower than the raceline (an avoidance bend's a_lat cap, a block):
        // the controller reads the speed only a little ahead and could not slow down within the bend. Only those
        // points start a braking ramp; the raceline's own speed profile (which may brake harder than a_brake) is
        // left as it is, so a free path keeps exactly the raceline's speed.
        let mut lim = f64::INFINITY;
        for k in (0..n).rev() {
            let w = &mut wpnts[k];
            w.vx_mps = w.vx_mps.min(lim);
            let (_, _, vr) = track.at(s[k]);
            let from_here = if w.vx_mps < vr - 1e-6 { w.vx_mps } else { f64::INFINITY };
            let step = if k > 0 { (s[k] - s[k - 1]).abs() } else { 0.0 };
            lim = (lim.min(from_here).powi(2) + 2.0 * p.a_brake * step).sqrt();
        }
        let prev = s.iter().zip(&d).map(|(&s, &d)| (track.wrap(s), d)).collect();
        (
            Plan {
                corridor: raw.iter().zip(lo.iter().zip(&hi)).map(|(&r, (&l, &h))| (r, l, h)).collect(),
                max_offset: d.iter().fold(0.0, |m: f64, v| m.max(v.abs())),
                wpnts,
                blocked_at,
                blocked_cells,
                expanded,
                margin_scale: 1.0,
                grid,
            },
            prev,
        )
    }
}

/// Half widths `(blocked, blocked + near band)` of the inflation at `du` along the raceline from the point: the larger
/// of the round head (radius `r`) and the tails (width `r` at the point, 0 at `tail_in` before / `tail_out` after).
fn drop_half_width(du: f64, r: f64, tail_in: f64, tail_out: f64, band: f64) -> (f64, f64) {
    let shape = |rr: f64, ext: f64| {
        let head = if du.abs() < rr { (rr * rr - du * du).sqrt() } else { 0.0 };
        let (len, x) = if du < 0.0 { (tail_in, -du) } else { (tail_out, du) };
        let tail = if len > 0.0 && x < len + ext { rr * (1.0 - x / (len + ext)).max(0.0) } else { 0.0 };
        head.max(tail)
    };
    let blocked = shape(r, 0.0);
    // the near band follows the same drop, one band wider all round
    let outer = shape(r + band, band);
    (blocked, outer.max(blocked))
}

fn interp_prev(prev: &[(f64, f64)], track: &Track, s: f64) -> Option<f64> {
    if prev.len() < 2 {
        return None;
    }
    let u: Vec<f64> = prev.iter().map(|&(ps, _)| track.ahead(ps, prev[0].0)).collect();
    let q = track.ahead(s, prev[0].0);
    if q < 0.0 || q > *u.last()? {
        return None;
    }
    let k = u.partition_point(|&x| x <= q).clamp(1, u.len() - 1);
    let f = (q - u[k - 1]) / (u[k] - u[k - 1]).max(1e-9);
    Some(prev[k - 1].1 + f * (prev[k].1 - prev[k - 1].1))
}

/// The smoothest `d` within `lo ..= hi` (see `Params::w_offset_qp`), weights `[offset, curvature change, jerk,
/// previous]`, `kr` the raceline's curvature per column. Smoothness is measured on the path's real curvature
/// `k = (kr + d'') / (1 - kr d)` (2026-12-05, the user's ask): the change of `k` along the path minus the raceline's own
/// change. On the raceline that is 0; a straight line or a wide arc through a corner is nearly free, so the path can
/// stay wide and meet the raceline tangentially (with d'' it had to bend like the raceline: astarbug cut inside).
/// `k` is linearised about the last solution (3 rounds, from the raceline); each round is a box-constrained QP.
fn smooth_in_corridor(raw: &[f64], lo: &[f64], hi: &[f64], prev: &[Option<f64>], ds: f64, w: [f64; 5], kr: &[f64], real: bool) -> Vec<f64> {
    let n = raw.len();
    let clamp = |x: &[f64]| -> Vec<f64> { x.iter().zip(lo.iter().zip(hi)).map(|(&v, (&l, &u))| v.clamp(l, u)).collect() };
    if n < 6 {
        return clamp(raw);
    }
    let [w0, wk, w3, wp, wkap] = w;
    let (s2, s3) = (1.0 / (ds * ds), 1.0 / (ds * ds * ds));
    let mut x = clamp(raw);
    let mut bar = vec![0.0; n]; // linearisation point: the raceline first
    for _round in 0..if real { 3 } else { 1 } {
        // J = 1/2 x'Hx + g'x = sum over ds of: w0 d^2 + wk e^2 + w3 (third difference)^2 + wp (d - prev)^2
        let mut h = vec![0.0; n * n];
        let mut g = vec![0.0; n];
        let mut add = |coef: &[(usize, f64)], c0: f64, wt: f64| {
            for &(a, ca) in coef {
                g[a] += 2.0 * wt * c0 * ca;
                for &(b, cb) in coef {
                    h[a * n + b] += 2.0 * wt * ca * cb;
                }
            }
        };
        for i in 0..n {
            add(&[(i, 1.0)], 0.0, w0 * ds);
            if let Some(pd) = prev[i] {
                add(&[(i, 1.0)], -pd, wp * ds);
            }
        }
        for i in 1..n - 2 {
            add(&[(i - 1, -s3), (i, 3.0 * s3), (i + 1, -3.0 * s3), (i + 2, s3)], 0.0, w3 * ds);
        }
        if !real {
            // the curvature relative to the raceline: d'' (the 2026-12-04 form)
            for i in 1..n - 1 {
                add(&[(i - 1, s2), (i, -2.0 * s2), (i + 1, s2)], 0.0, wk * ds);
            }
            x = solve_box_qp(&h, &g, lo, hi, &x);
            break;
        }
        // real curvature of column k, affine in d: k_k = A (d[k-1] - 2 d[k] + d[k+1]) + B d[k] + C
        let lin: Vec<(f64, f64, f64)> = (0..n)
            .map(|k| {
                if k == 0 || k == n - 1 {
                    return (0.0, 0.0, kr[k]);
                }
                let dd = (bar[k - 1] - 2.0 * bar[k] + bar[k + 1]) * s2;
                let den = (1.0 - kr[k] * bar[k]).max(0.2);
                let a = 1.0 / den;
                let b = kr[k] * (kr[k] + dd) * a * a;
                let kb = (kr[k] + dd) * a;
                (a * s2, b, kb - a * dd - b * bar[k])
            })
            .collect();
        // minimum curvature: the real curvature itself, squared
        // (wkap < 0: about the raceline's curvature, (k - kr)^2)
        if wkap != 0.0 {
            for k in 1..n - 1 {
                let (a, b, c) = lin[k];
                let target = if wkap < 0.0 { kr[k] } else { 0.0 };
                add(&[(k - 1, a), (k, -2.0 * a + b), (k + 1, a)], c - target, wkap.abs() * ds);
            }
        }
        for k in 1..n - 2 {
            // e = (k[k+1] - k[k]) / ds - (kr[k+1] - kr[k]) / ds
            let (a0, b0, c0) = lin[k];
            let (a1, b1, c1) = lin[k + 1];
            let coef = [
                (k - 1, -a0 / ds),
                (k, (2.0 * a0 - b0 + a1) / ds),
                (k + 1, (-a0 - 2.0 * a1 + b1) / ds),
                (k + 2, a1 / ds),
            ];
            add(&coef, (c1 - c0 - (kr[k + 1] - kr[k])) / ds, wk * ds);
        }
        x = solve_box_qp(&h, &g, lo, hi, &x);
        bar.clone_from(&x);
    }
    x
}

/// Minimises `1/2 x'Hx + g'x` (H banded, half bandwidth `BW`) within `lo ..= hi` by an active set (a variable is pinned
/// at a bound while the gradient pushes it out and released when it pulls it in), each step a banded Cholesky solve.
fn solve_box_qp(h: &[f64], g: &[f64], lo: &[f64], hi: &[f64], x0: &[f64]) -> Vec<f64> {
    let n = x0.len();
    let clamp = |x: &[f64]| -> Vec<f64> { x.iter().zip(lo.iter().zip(hi)).map(|(&v, (&l, &u))| v.clamp(l, u)).collect() };
    let pinned = |i: usize| hi[i] - lo[i] < 1e-9;
    // 0 free, -1 at lo, +1 at hi
    let mut state: Vec<i8> = (0..n).map(|i| if pinned(i) { -1 } else { 0 }).collect();
    let mut x = clamp(x0);
    for _ in 0..4 * n {
        for i in 0..n {
            match state[i] {
                -1 => x[i] = lo[i],
                1 => x[i] = hi[i],
                _ => {}
            }
        }
        let free: Vec<usize> = (0..n).filter(|&i| state[i] == 0).collect();
        if !free.is_empty() {
            let m = free.len();
            let mut a = vec![0.0; m * m];
            let mut b = vec![0.0; m];
            for (r, &i) in free.iter().enumerate() {
                b[r] = -g[i];
                for j in i.saturating_sub(BW)..(i + BW + 1).min(n) {
                    if state[j] != 0 {
                        b[r] -= h[i * n + j] * x[j];
                    }
                }
                for c in r.saturating_sub(BW)..(r + BW + 1).min(m) {
                    a[r * m + c] = h[i * n + free[c]];
                }
            }
            if !cholesky_solve(&mut a, &mut b, m) {
                break;
            }
            for (r, &i) in free.iter().enumerate() {
                x[i] = b[r];
            }
        }
        // a free variable out of its box: pin the worst one
        let out = (0..n)
            .filter(|&i| state[i] == 0)
            .map(|i| (i, (lo[i] - x[i]).max(x[i] - hi[i])))
            .filter(|&(_, v)| v > 1e-9)
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(Ordering::Equal));
        if let Some((i, _)) = out {
            state[i] = if x[i] < lo[i] { -1 } else { 1 };
            continue;
        }
        // a pinned variable the gradient pulls inside: release the strongest
        let pull = (0..n)
            .filter(|&i| state[i] != 0 && !pinned(i))
            .map(|i| {
                let gi = g[i] + (i.saturating_sub(BW)..(i + BW + 1).min(n)).map(|j| h[i * n + j] * x[j]).sum::<f64>();
                (i, if state[i] < 0 { -gi } else { gi })
            })
            .filter(|&(_, v)| v > 1e-9)
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(Ordering::Equal));
        match pull {
            Some((i, _)) => state[i] = 0,
            None => break,
        }
    }
    clamp(&x)
}

/// Half bandwidth of the smoothing Hessian (the jerk term couples four neighbours); a submatrix of it keeps it.
const BW: usize = 3;

/// Solves `A x = b` in place for a symmetric positive definite banded `A` (half bandwidth `BW`, m x m, row major);
/// false if it is not positive definite. O(m BW^2) (the dense version took ~10 ms per plan with many active bounds).
fn cholesky_solve(a: &mut [f64], b: &mut [f64], m: usize) -> bool {
    for j in 0..m {
        let mut d = a[j * m + j];
        for k in j.saturating_sub(BW)..j {
            d -= a[j * m + k] * a[j * m + k];
        }
        if d <= 1e-14 {
            return false;
        }
        let d = d.sqrt();
        a[j * m + j] = d;
        for i in j + 1..(j + BW + 1).min(m) {
            let mut v = a[i * m + j];
            for k in i.saturating_sub(BW)..j {
                v -= a[i * m + k] * a[j * m + k];
            }
            a[i * m + j] = v / d;
        }
    }
    for i in 0..m {
        let mut v = b[i];
        for k in i.saturating_sub(BW)..i {
            v -= a[i * m + k] * b[k];
        }
        b[i] = v / a[i * m + i];
    }
    for i in (0..m).rev() {
        let mut v = b[i];
        for k in i + 1..(i + BW + 1).min(m) {
            v -= a[k * m + i] * b[k];
        }
        b[i] = v / a[i * m + i];
    }
    true
}

/// Signed curvature through three points (positive = left turn); tests check the path's curvature against it.
#[cfg(test)]
fn curvature(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    let (abx, aby, bcx, bcy) = (b.0 - a.0, b.1 - a.1, c.0 - b.0, c.1 - b.1);
    let cross = abx * bcy - aby * bcx;
    let (la, lb, lc) = (abx.hypot(aby), bcx.hypot(bcy), (c.0 - a.0).hypot(c.1 - a.1));
    let den = la * lb * lc;
    if den < 1e-12 {
        0.0
    } else {
        2.0 * cross / den
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A circle of radius 6 m (37.7 m long), 1.0 m of track on each side, 3 m/s.
    fn circle() -> Track {
        let n = 200;
        let r = 6.0;
        let w: Vec<Wpnt> = (0..=n)
            .map(|k| {
                let a = k as f64 / n as f64 * std::f64::consts::TAU;
                Wpnt {
                    id: k as i32,
                    x_m: r * a.cos(),
                    y_m: r * a.sin(),
                    psi_rad: a + std::f64::consts::FRAC_PI_2,
                    kappa_radpm: 1.0 / r,
                    d_left: 1.0,
                    d_right: 1.0,
                    vx_mps: 3.0,
                    ..Default::default()
                }
            })
            .collect();
        Track::new(&w).unwrap()
    }

    /// A small round obstacle (a ring of points) at `(s, d)`.
    fn obstacle(s: f64, d: f64) -> Vec<(f64, f64)> {
        (0..12).map(|k| {
            let a = k as f64 / 12.0 * std::f64::consts::TAU;
            (s + 0.08 * a.cos(), d + 0.08 * a.sin())
        }).collect()
    }

    #[test]
    fn free_track_is_the_raceline() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 2.0, 0.0, 3.0, &[]);
        assert!(plan.blocked_at.is_none());
        assert!(plan.max_offset < 1e-9, "{}", plan.max_offset);
        assert!(plan.wpnts.len() > 25);
        assert!((plan.wpnts.last().unwrap().s_m - 2.0 - (plan.wpnts.len() - 1) as f64 * 0.1).abs() < 1e-6);
    }

    #[test]
    fn a_free_path_is_the_raceline_wherever_the_car_is() {
        // the plan must not change with where the car is between grid rows or raceline points: rows at d = 0 and
        // (the path starts at the car, a centimetre off, and is back on the line within a few metres)
        // the raceline's own curvature (bag_1796385318: ff's e and feed-forward jumped at every plan)
        let t = circle();
        let mut pl = Planner::new(Params::default());
        for k in 0..20 {
            let car_s = 2.0 + 0.0137 * k as f64;
            let plan = pl.plan(&t, car_s, 0.013 * (k % 3) as f64 - 0.013, 3.0, &[]);
            let tail = &plan.wpnts[plan.wpnts.len() / 2..];
            assert!(tail.iter().all(|w| w.d_m.abs() < 3e-3), "plan {k}: d {:?}", tail.iter().map(|w| w.d_m).collect::<Vec<_>>());
            assert!(tail.iter().all(|w| (w.kappa_radpm - 1.0 / 6.0).abs() < 0.01), "plan {k}");
        }
    }

    #[test]
    fn avoidance_curvature_matches_the_geometry() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 2.0, 0.0, 3.0, &obstacle(4.0, 0.0));
        assert!(plan.max_offset > 0.1);
        let w = &plan.wpnts;
        for k in 3..w.len() - 3 {
            let g = curvature((w[k - 3].x_m, w[k - 3].y_m), (w[k].x_m, w[k].y_m), (w[k + 3].x_m, w[k + 3].y_m));
            assert!((w[k].kappa_radpm - g).abs() < 0.25, "point {k}: path {} geometry {g}", w[k].kappa_radpm);
        }
    }

    #[test]
    fn steps_around_an_obstacle_on_the_raceline_and_comes_back() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(1.5, 0.0));
        assert!(plan.blocked_at.is_none());
        let p = &pl.params;
        let need = p.half_width + p.obstacle_margin + 0.08 - p.dd;
        let at_obs = plan.wpnts.iter().min_by(|a, b| (a.s_m - 1.5).abs().partial_cmp(&(b.s_m - 1.5).abs()).unwrap()).unwrap();
        assert!(at_obs.d_m.abs() >= need, "passes at d = {:.3}, needs {need:.3}", at_obs.d_m);
        assert!(plan.wpnts.last().unwrap().d_m.abs() < 0.05, "back on the line: {:.3}", plan.wpnts.last().unwrap().d_m);
    }

    #[test]
    fn takes_the_side_that_leaves_the_line_least() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        // obstacle a bit left of the line: going right is the smaller detour
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(1.5, 0.12));
        let at_obs = plan.wpnts.iter().min_by(|a, b| (a.s_m - 1.5).abs().partial_cmp(&(b.s_m - 1.5).abs()).unwrap()).unwrap();
        assert!(at_obs.d_m < 0.0, "went left: d = {:.3}", at_obs.d_m);
    }

    #[test]
    fn walls_where_the_map_has_them_leave_the_raceline_alone() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let walls: Vec<(f64, f64)> = (0..40).flat_map(|k| [(k as f64 * 0.1, 1.0), (k as f64 * 0.1, -1.0)]).collect();
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &walls);
        assert!(plan.blocked_at.is_none());
        assert!(plan.max_offset < 1e-9, "left the raceline by {:.2}", plan.max_offset);
    }

    #[test]
    fn a_wall_too_close_to_the_raceline_pushes_the_path_off() {
        // the map says 1 m to the left wall, the lidar sees it 0.25 m left of the raceline (moved in)
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let wall: Vec<(f64, f64)> = (0..60).map(|k| (k as f64 * 0.1, 0.25)).collect();
        let plan = pl.plan(&t, 0.0, -0.1, 3.0, &wall);
        assert!(plan.blocked_at.is_none());
        let r = pl.params.half_width + pl.params.obstacle_margin;
        assert!(plan.wpnts.iter().skip(5).all(|w| w.d_m <= 0.25 - r + 1e-6), "path within {r} of the wall");
    }

    #[test]
    fn a_closed_track_stops_before_the_block() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        // across the whole band (track width + bound_extra), as the lidar sees an obstacle meeting the walls
        let wall: Vec<(f64, f64)> = (0..=100).map(|k| (2.0, -2.1 + k as f64 * 4.2 / 100.0)).collect();
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &wall);
        let b = plan.blocked_at.expect("must be blocked");
        // the teardrop's approach tail (at least 3 m/s * tail_time_in) blocks before the line itself
        let tail = pl.params.tail_in.max(3.0 * pl.params.tail_time_in);
        assert!(b < 2.0 && b > 2.0 - tail - 0.1, "blocked at {b}");
        let v_end = plan.wpnts.last().unwrap().vx_mps;
        assert!(v_end < 0.5, "still {v_end} m/s at the block");
    }

    #[test]
    fn works_across_the_start_line() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let l = t.length();
        let plan = pl.plan(&t, l - 0.5, 0.0, 3.0, &obstacle(0.8, 0.0));
        assert!(plan.blocked_at.is_none());
        assert!(plan.max_offset > 0.2, "did not avoid the obstacle past the start line");
        assert!(plan.wpnts.iter().all(|w| w.s_m >= 0.0 && w.s_m < l));
    }

    #[test]
    fn single_noisy_returns_are_ignored() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &[(1.5, 0.0)]);
        assert_eq!(plan.blocked_cells, 0);
        assert!(plan.max_offset < 1e-9);
    }

    #[test]
    fn avoids_early_and_gently_and_rejoins_tangentially() {
        // the user's goal (2026-12-04): see it from far, leave and come back gently, meet the raceline tangentially
        let t = circle();
        for v in [2.0, 4.0] {
            let pts = obstacle(8.0, 0.0);
            let mut pl = Planner::new(Params::default());
            let plan = pl.plan(&t, 2.0, 0.0, v, &pts);
            let w = &plan.wpnts;
            assert!(plan.blocked_at.is_none() && plan.max_offset > 0.3);
            let leave = w.iter().find(|p| p.d_m.abs() > 0.02).unwrap().s_m - 8.0;
            let back = w.iter().rev().find(|p| p.d_m.abs() > 0.02).unwrap().s_m - 8.0;
            assert!(leave < -0.6 * v && back > 0.6 * v, "v {v}: leaves {leave:.2} m before, back {back:.2} m after");
            let extra = w.iter().map(|p| (p.kappa_radpm - 1.0 / 6.0).abs()).fold(0.0, f64::max);
            assert!(extra * v * v < 3.0, "v {v}: extra lateral acceleration {:.2}", extra * v * v);
            let end = &w[w.len() - 4..];
            assert!(end.iter().all(|p| p.d_m.abs() < 1e-3 && (p.kappa_radpm - 1.0 / 6.0).abs() < 0.04), "v {v}: not back on the line: {:?}", end.iter().map(|p| (p.d_m, p.kappa_radpm)).collect::<Vec<_>>());
        }
    }

    #[test]
    fn faster_avoids_more_gently_and_brakes_before_the_bend() {
        // bag_1796386713: at 4 m/s the path left the line and came back within 1 m, ff swung full right to full left
        let t = circle();
        let worst = |v: f64| {
            let mut pl = Planner::new(Params::default());
            let plan = pl.plan(&t, 2.0, 0.0, v, &obstacle(4.5, 0.0));
            assert!(plan.blocked_at.is_none() && plan.max_offset > 0.2, "v {v}: blocked {:?} offset {}", plan.blocked_at, plan.max_offset);
            let k = plan.wpnts.iter().map(|w| (w.kappa_radpm - 1.0 / 6.0).abs()).fold(0.0, f64::max);
            // the speed may only drop as fast as a_brake allows
            for w in plan.wpnts.windows(2) {
                assert!(w[0].vx_mps * w[0].vx_mps - w[1].vx_mps * w[1].vx_mps <= 2.0 * 3.0 * 0.1 + 1e-6);
            }
            k
        };
        let (slow, fast) = (worst(1.5), worst(4.0));
        // 0.75 / 3.0 until 2026-12-08; the 0.08 m margin needs a wider swerve (0.20 vs 0.26 1/m, 3.2 m/s^2 extra)
        assert!(fast < 0.8 * slow && fast * 16.0 < 3.5, "extra curvature {fast:.2} at 4 m/s vs {slow:.2} at 1.5 m/s");
    }

    #[test]
    fn a_free_path_keeps_the_raceline_speed_where_it_brakes_hard() {
        let mut t = circle();
        for (k, w) in t.wp.iter_mut().enumerate() {
            w.vx_mps = if k < 30 { 6.0 } else { 2.0 }; // a 6 -> 2 m/s step: far more than a_brake
        }
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 0.5, 0.0, 6.0, &[]);
        for w in &plan.wpnts {
            assert!((w.vx_mps - t.at(w.s_m).2).abs() < 1e-9, "s {:.2}: {} vs raceline {}", w.s_m, w.vx_mps, t.at(w.s_m).2);
        }
    }

    #[test]
    fn with_room_the_soft_cost_keeps_a_body_gap() {
        // bag_1796387629: a hard margin of 0.08 m left the car 6-13 cm from a box; the soft cost aims at ~13 cm
        let t = circle();
        for od in [0.0, -0.08] {
            let pts = obstacle(4.5, od);
            let mut pl = Planner::new(Params::default());
            let plan = pl.plan(&t, 2.0, 0.0, 2.5, &pts);
            let gap = plan.wpnts.iter().map(|w| pts.iter().map(|&(s, d)| (w.s_m - s).hypot(w.d_m - d)).fold(9.0, f64::min)).fold(9.0, f64::min);
            let body = gap - pl.params.half_width;
            assert!(body > 0.10 && body < 0.18, "obstacle at d {od}: body gap {body:.3}");
        }
    }

    #[test]
    fn a_car_beside_the_line_gets_a_path_from_where_it_is() {
        // bag_1796389426: just past an obstacle, 0.4 m beside the line, the path started on the raceline: a 0.4 m step
        // for ff, full lock for 1.5 s. It must start at the car, in its direction, and come back gently.
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let heading = t.heading(2.0); // parallel to the line
        let plan = pl.plan_from(&t, 2.0, -0.4, Some(heading), 4.0, &[]);
        let w = &plan.wpnts;
        assert!((w[0].d_m + 0.4).abs() < 1e-6 && (w[1].d_m + 0.4).abs() < 0.01, "start {} {}", w[0].d_m, w[1].d_m);
        let at = |u: f64| w.iter().find(|p| p.s_m - 2.0 >= u - 1e-6).unwrap().d_m;
        assert!(at(1.0) < -0.3, "back too fast: d {:.3} 1 m on", at(1.0));
        assert!(w.last().unwrap().d_m.abs() < 1e-3);
        let extra = w.iter().map(|p| (p.kappa_radpm - 1.0 / 6.0).abs()).fold(0.0, f64::max);
        assert!(extra * 16.0 < 3.0, "lateral acceleration {:.2}", extra * 16.0);
    }

    #[test]
    fn memory_keeps_seen_points_then_forgets() {
        let mut m = PointMemory::new(0.05, 1.5, 2);
        m.add(0.0, 1.0, 1.0, 3.0, 0.1);
        m.add(0.0, 1.01, 1.01, 3.0, 0.1); // same scan, same cell: one hit
        assert!(m.remembered(0.1).is_empty(), "one scan is not enough");
        m.add(0.1, 1.0, 1.0, 3.0, 0.1);
        assert_eq!(m.remembered(0.1).len(), 0, "seen in this scan: not repeated");
        assert_eq!(m.remembered(1.0), vec![(3.0, 0.1)]);
        assert!(m.remembered(1.7).is_empty() && m.is_empty());
    }

    #[test]
    fn memory_forgets_what_a_beam_sees_through_and_keeps_what_is_hidden() {
        let mut m = PointMemory::new(0.05, 30.0, 1);
        m.add(0.0, 2.025, 0.025, 2.0, 0.0); // a cell 2 m ahead of a laser at the origin facing +x
        let beams = |r: f32| vec![r; 181]; // -90..+90 deg, 1 deg
        let inc = 1f64.to_radians();
        m.clear_seen((0.0, 0.0, 0.0), -90f64.to_radians(), inc, &beams(1.5), 8.0, 0.15);
        assert_eq!(m.len(), 1, "hidden behind something at 1.5 m: kept");
        m.clear_seen((0.0, 0.0, 0.0), -90f64.to_radians(), inc, &beams(2.05), 8.0, 0.15);
        assert_eq!(m.len(), 1, "the beam ends at the cell: kept");
        m.clear_seen((0.0, 0.0, 0.0), -90f64.to_radians(), inc, &beams(4.0), 8.0, 0.15);
        assert!(m.is_empty(), "seen through: forgotten");
    }

    #[test]
    fn a_passed_obstacle_still_shapes_the_way_back() {
        // the obstacle 0.4 m behind the car: its exit tail still reaches ahead, the path must not jump onto the line
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 4.4, -0.35, 4.0, &obstacle(4.0, 0.0));
        let d_near = plan.wpnts[3].d_m;
        assert!(d_near < -0.25, "path at 0.3 m: d {d_near:.3}");
    }

    #[test]
    fn drop_shape() {
        let (r, band) = (0.23, 0.15);
        assert!((drop_half_width(0.0, r, 0.6, 0.3, band).0 - r).abs() < 1e-12);
        assert!((drop_half_width(-0.3, r, 0.6, 0.3, band).0 - 0.5 * r).abs() < 1e-12, "half way down the front tail");
        assert_eq!(drop_half_width(-0.61, r, 0.6, 0.3, band).0, 0.0);
        assert_eq!(drop_half_width(0.31, r, 0.6, 0.3, band).0, 0.0);
        assert!(drop_half_width(0.1, r, 0.0, 0.0, band).0 > 0.2, "circle head");
    }

    #[test]
    fn narrow_gap_passes_through_its_middle() {
        // the soft cost squeezes: a gap wider than the car (hard core) but narrower than car + the soft band is
        // driven through its middle at full margins; one narrower than the car blocks
        let t = circle();
        let wall = |half_gap: f64| {
            let mut pts = Vec::new();
            for k in 0..14 {
                let d = half_gap + 0.08 + 0.15 * k as f64;
                pts.extend(obstacle(2.0, d));
                pts.extend(obstacle(2.0, -d));
            }
            pts
        };
        // 0.28: wider than the car's hard core at full margin (0.15 + 0.08); 0.22: only at half margin
        for (half_gap, scale) in [(0.28, 1.0), (0.22, 0.5)] {
            let mut pl = Planner::new(Params { tail_in: 0.0, tail_out: 0.0, tail_time_in: 0.0, tail_time_out: 0.0, ..Params::default() });
            let plan = pl.plan(&t, 0.0, 0.0, 3.0, &wall(half_gap));
            assert!(plan.blocked_at.is_none() && plan.margin_scale == scale, "{half_gap}: {:?} {}", plan.blocked_at, plan.margin_scale);
            let at_gap = plan.wpnts.iter().find(|w| (w.s_m - 2.0).abs() < 0.051).unwrap();
            assert!(at_gap.d_m.abs() < 0.03, "{half_gap}: through the middle: d {}", at_gap.d_m);
        }
        let mut pl = Planner::new(Params { tail_in: 0.0, tail_out: 0.0, tail_time_in: 0.0, tail_time_out: 0.0, ..Params::default() });
        assert!(pl.plan(&t, 0.0, 0.0, 3.0, &wall(0.12)).blocked_at.is_some(), "a gap narrower than the car must block");
    }

    #[test]
    fn a_car_outside_the_bounds_comes_back_in() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        // bounds are +-0.8 m; the car is at 0.95 m
        let plan = pl.plan(&t, 0.0, 0.95, 3.0, &[]);
        assert!(plan.blocked_at.is_none());
        assert!(plan.wpnts.last().unwrap().d_m.abs() < 0.3, "ends at {:.2}", plan.wpnts.last().unwrap().d_m);
    }

    #[test]
    fn points_on_the_car_are_ignored() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(0.1, 0.05));
        assert_eq!(plan.blocked_cells, 0);
        assert!(plan.blocked_at.is_none());
    }

    #[test]
    fn a_raceline_close_to_the_wall_is_kept() {
        // track width only 0.15 m on the right: the raceline is closer to the wall than half width + margin
        let n = 200;
        let w: Vec<Wpnt> = (0..=n).map(|k| {
            let a = k as f64 / n as f64 * std::f64::consts::TAU;
            Wpnt { id: k as i32, x_m: 6.0 * a.cos(), y_m: 6.0 * a.sin(), psi_rad: a + std::f64::consts::FRAC_PI_2,
                   d_left: 1.0, d_right: 0.15, vx_mps: 3.0, ..Default::default() }
        }).collect();
        let t = Track::new(&w).unwrap();
        let plan = Planner::new(Params::default()).plan(&t, 0.0, 0.0, 3.0, &[]);
        assert!(plan.blocked_at.is_none());
        assert!(plan.max_offset < 1e-9, "pushed off the raceline by {:.2}", plan.max_offset);
    }

    #[test]
    fn avoidance_path_curvature_is_drivable() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let plan = pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(1.5, 0.0));
        let kmax = plan.wpnts.iter().map(|w| w.kappa_radpm.abs()).fold(0.0, f64::max);
        // the circle itself is 1/6 1/m; a 0.3 m sidestep over ~1 m needs about 1.5 1/m, not grid spikes of 4+
        assert!(kmax < 2.0, "curvature up to {kmax:.2} 1/m");
    }

    #[test]
    fn exports_the_grid_on_request() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        assert!(pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(1.5, 0.0)).grid.is_none());
        pl.export_grid = true;
        let g = pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(1.5, 0.0)).grid.unwrap();
        assert!(!g.blocked.is_empty() && !g.near.is_empty() && g.bounds.len() > 25);
    }

    #[test]
    fn keeps_the_side_it_chose() {
        let t = circle();
        let mut pl = Planner::new(Params::default());
        let first = pl.plan(&t, 0.0, 0.0, 3.0, &obstacle(2.0, 0.0));
        let side = first.wpnts.iter().map(|w| w.d_m).fold(0.0, |a: f64, d| if d.abs() > a.abs() { d } else { a }).signum();
        for k in 1..10 {
            let plan = pl.plan(&t, 0.1 * k as f64, 0.0, 3.0, &obstacle(2.0, 0.0));
            let s2 = plan.wpnts.iter().map(|w| w.d_m).fold(0.0, |a: f64, d| if d.abs() > a.abs() { d } else { a }).signum();
            assert_eq!(s2, side, "switched sides at step {k}");
        }
    }
}
