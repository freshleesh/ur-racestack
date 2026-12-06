//! Obstacle map in simulation: racestack's lidar simulator (unicorn-sim) on our track map, a GL-5-like scan (1501
//! beams over 270 deg, 40 Hz, 1 cm range noise), the car driving the raceline (with offsets around obstacles), and
//! obstacles that are static, removed, placed, moved, driving, stopping and crossing. Scores every scenario.
//!     cargo run --release -p unicorn-obsmap --example sim_scenarios -- <map yaml> <global_waypoints.json> [frames.jsonl]

use rand::{Rng, SeedableRng};
use rand_distr::{Distribution, Normal};
use std::f64::consts::PI;
use std::io::Write;
use unicorn_obsmap::{ObstacleMap, Params, Scan, WallField};
use unicorn_astar::{Params as PlanParams, Planner, Track};
use unicorn_core::wpnt::Wpnt;
use unicorn_sim::{GridMap, ScanSimulator};

/// Separating-axis test of two convex quadrilaterals.
fn overlap(a: &[(f64, f64); 4], b: &[(f64, f64); 4]) -> bool {
    for poly in [a, b] {
        for i in 0..4 {
            let (p, q) = (poly[i], poly[(i + 1) % 4]);
            let (nx, ny) = (q.1 - p.1, p.0 - q.0);
            let proj = |v: &[(f64, f64); 4]| v.iter().map(|c| c.0 * nx + c.1 * ny).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)));
            let (a0, a1) = proj(a);
            let (b0, b1) = proj(b);
            if a1 < b0 || b1 < a0 {
                return false;
            }
        }
    }
    true
}

fn seg_dist(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0.0, 1.0);
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

/// Gap between two quadrilaterals (0 when they overlap).
fn gap(a: &[(f64, f64); 4], b: &[(f64, f64); 4]) -> f64 {
    if overlap(a, b) {
        return 0.0;
    }
    let mut g = f64::INFINITY;
    for (u, v) in [(a, b), (b, a)] {
        for &pt in u.iter() {
            for i in 0..4 {
                g = g.min(seg_dist(pt, v[i], v[(i + 1) % 4]));
            }
        }
    }
    g
}

/// The car's body: 0.5 x 0.3 m, its centre 0.15 m ahead of base_link.
fn body(c: [f64; 3]) -> [(f64, f64); 4] {
    let (cx, cy) = (c[0] + 0.15 * c[2].cos(), c[1] + 0.15 * c[2].sin());
    let (co, si) = (c[2].cos(), c[2].sin());
    [(0.25, 0.15), (-0.25, 0.15), (-0.25, -0.15), (0.25, -0.15)].map(|(u, v)| (cx + co * u - si * v, cy + si * u + co * v))
}

const LASER_X: f64 = 0.27;
const BEAMS: usize = 1501;
const DT: f64 = 0.025;

/// The raceline: x, y, s and heading by arc length.
struct Line {
    x: Vec<f64>,
    y: Vec<f64>,
    s: Vec<f64>,
    len: f64,
}

impl Line {
    fn load(path: &str) -> Self {
        let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let w = v["global_traj_wpnts_iqp"]["wpnts"].as_array().unwrap();
        let x: Vec<f64> = w.iter().map(|p| p["x_m"].as_f64().unwrap()).collect();
        let y: Vec<f64> = w.iter().map(|p| p["y_m"].as_f64().unwrap()).collect();
        let mut s = vec![0.0];
        for i in 1..x.len() {
            s.push(s[i - 1] + (x[i] - x[i - 1]).hypot(y[i] - y[i - 1]));
        }
        let len = s[x.len() - 1] + (x[0] - x[x.len() - 1]).hypot(y[0] - y[x.len() - 1]);
        Self { x, y, s, len }
    }

    /// Point at `s` and `d` (left positive) from the raceline.
    fn at(&self, s: f64, d: f64) -> (f64, f64) {
        let s = s.rem_euclid(self.len);
        let n = self.x.len();
        let i = self.s.partition_point(|&v| v <= s).saturating_sub(1).min(n - 1);
        let j = (i + 1) % n;
        let seg = if j == 0 { self.len - self.s[i] } else { self.s[j] - self.s[i] };
        let f = ((s - self.s[i]) / seg.max(1e-9)).clamp(0.0, 1.0);
        let (x, y) = (self.x[i] + f * (self.x[j] - self.x[i]), self.y[i] + f * (self.y[j] - self.y[i]));
        let psi = (self.y[j] - self.y[i]).atan2(self.x[j] - self.x[i]);
        (x - psi.sin() * d, y + psi.cos() * d)
    }

    /// Pose [x, y, yaw] at `s` on the offset path `d(s)`.
    fn pose(&self, s: f64, d: &dyn Fn(f64) -> f64) -> [f64; 3] {
        let (a, b) = (self.at(s - 0.05, d(s - 0.05)), self.at(s + 0.05, d(s + 0.05)));
        let (x, y) = self.at(s, d(s));
        [x, y, (b.1 - a.1).atan2(b.0 - a.0)]
    }
}

/// A rectangle obstacle; `pose(t)` is None while it is absent.
struct Obstacle {
    name: &'static str,
    half: (f64, f64),
    pose: Box<dyn Fn(f64) -> Option<[f64; 3]>>,
    /// True while it moves (ground truth for dynamic).
    moving: Box<dyn Fn(f64) -> bool>,
    /// Ever moves in the scenario (a never-moving obstacle must never be dynamic).
    ever_moves: bool,
}

impl Obstacle {
    fn corners(&self, p: [f64; 3]) -> [(f64, f64); 4] {
        let (c, s) = (p[2].cos(), p[2].sin());
        let (l, w) = self.half;
        [(l, w), (-l, w), (-l, -w), (l, -w)].map(|(u, v)| (p[0] + c * u - s * v, p[1] + s * u + c * v))
    }

    /// Inside the rectangle grown by `m`.
    fn contains(&self, p: [f64; 3], q: (f64, f64), m: f64) -> bool {
        let (dx, dy) = (q.0 - p[0], q.1 - p[1]);
        let (u, v) = (dx * p[2].cos() + dy * p[2].sin(), -dx * p[2].sin() + dy * p[2].cos());
        u.abs() <= self.half.0 + m && v.abs() <= self.half.1 + m
    }
}

/// Distance along a ray from `o` in direction `a` to segment p-q (infinity if none).
fn ray_seg(o: (f64, f64), a: f64, p: (f64, f64), q: (f64, f64)) -> f64 {
    let (dx, dy) = (a.cos(), a.sin());
    let (ex, ey) = (q.0 - p.0, q.1 - p.1);
    let den = dx * ey - dy * ex;
    if den.abs() < 1e-12 {
        return f64::INFINITY;
    }
    let (wx, wy) = (p.0 - o.0, p.1 - o.1);
    let t = (wx * ey - wy * ex) / den;
    let u = (wx * dy - wy * dx) / den;
    if t > 0.0 && (0.0..=1.0).contains(&u) { t } else { f64::INFINITY }
}

struct Scenario {
    name: &'static str,
    speed: f64,
    /// The car's s at t (else s0 + speed * t).
    ego_s: Option<Box<dyn Fn(f64) -> f64>>,
    s0: f64,
    seconds: f64,
    ego_d: Box<dyn Fn(f64) -> f64>,
    obstacles: Vec<Obstacle>,
    pos_sigma: f64,
    yaw_sigma_deg: f64,
    /// (obstacle index, time) of removals and placements to time
    removed: Vec<(usize, f64)>,
    placed: Vec<(usize, f64)>,
}

fn bump(s0: f64, d: f64, len: f64) -> impl Fn(f64) -> f64 {
    move |s: f64| {
        let u = (s - s0 + 0.5 * len).rem_euclid(len) - 0.5 * len;
        if u.abs() < 2.0 { d * 0.5 * (1.0 + (PI * u / 2.0).cos()) } else { 0.0 }
    }
}

fn fixed(line: &Line, s: f64, d: f64, yaw_off: f64) -> [f64; 3] {
    let p = line.pose(s, &|_| d);
    [p[0], p[1], p[2] + yaw_off]
}

fn scenarios(line: &Line) -> Vec<Scenario> {
    let len = line.len;
    let st = |name: &'static str, half: (f64, f64), p: [f64; 3]| Obstacle { name, half, pose: Box::new(move |_| Some(p)), moving: Box::new(|_| false), ever_moves: false };
    let box4 = fixed(line, 4.2, -0.05, 0.0);
    let box18 = fixed(line, 17.9, 0.0, 0.0);
    let board22 = fixed(line, 22.2, -0.25, 1.0);
    let static_set = || vec![st("box s4.2", (0.1, 0.1), box4), st("box s17.9", (0.08, 0.08), box18), st("board s22.2", (0.3, 0.02), board22)];
    let avoid = move |s: f64| bump(4.2, 0.4, len)(s) + bump(17.9, -0.4, len)(s) + bump(22.2, 0.45, len)(s);
    let mut v = Vec::new();
    v.push(Scenario { ego_s: None, name: "static: 3 obstacles, 2 laps", speed: 4.0, s0: 0.0, seconds: 13.0, ego_d: Box::new(avoid), obstacles: static_set(), pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![], placed: vec![] });
    v.push(Scenario { ego_s: None, name: "static, noisy pose (4 cm, 0.5 deg)", speed: 4.0, s0: 0.0, seconds: 13.0, ego_d: Box::new(avoid), obstacles: static_set(), pos_sigma: 0.04, yaw_sigma_deg: 0.5, removed: vec![], placed: vec![] });
    // removals: the box on the straight, in view 6 m ahead; the box at s 4.2, out of view (removed while the car is
    // at s ~20), seen again next lap
    {
        // a box at s 21 at the end of the straight, seen from 7 m, removed 1 s later while the car is 5 m away
        let box21 = fixed(line, 21.0, 0.0, 0.0);
        let b21 = Obstacle { name: "box s21 removed in view", half: (0.1, 0.1), pose: Box::new(move |t| (t < 1.0).then_some(box21)), moving: Box::new(|_| false), ever_moves: false };
        v.push(Scenario { ego_s: None, name: "removed in view", speed: 1.0, s0: 13.5, seconds: 3.0, ego_d: Box::new(|_| 0.0), obstacles: vec![b21], pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![(0, 1.0)], placed: vec![] });
        // the box at s 4.2 passed, removed out of view at 3 s, the car comes round again
        let mut o = static_set();
        o[0].pose = Box::new(move |t| (t < 3.0).then_some(box4));
        v.push(Scenario { ego_s: None, name: "removed out of view, next lap", speed: 4.0, s0: 0.0, seconds: 8.0, ego_d: Box::new(move |s| bump(4.2, 0.4, len)(s) + bump(17.9, -0.4, len)(s) + bump(22.2, 0.45, len)(s)), obstacles: o, pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![(0, 3.0)], placed: vec![] });
    }
    // placed: a box appears on the straight 6 m ahead
    {
        let b = Obstacle { name: "box placed s17.9", half: (0.1, 0.1), pose: Box::new(move |t| (t >= 1.0).then_some(box18)), moving: Box::new(|_| false), ever_moves: false };
        v.push(Scenario { ego_s: None, name: "placed 6 m ahead", speed: 4.0, s0: 8.0, seconds: 4.0, ego_d: Box::new(move |s| bump(17.9, -0.4, len)(s)), obstacles: vec![b], pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![], placed: vec![(0, 1.0)] });
    }
    // moved: a box shifted 0.4 m across while in view
    {
        let (a, b) = (fixed(line, 17.9, -0.15, 0.0), fixed(line, 17.9, 0.25, 0.0));
        let o = Obstacle {
            name: "box moved at 1 s",
            half: (0.1, 0.1),
            pose: Box::new(move |t| Some(if t < 1.0 { a } else if t < 1.4 { let f = (t - 1.0) / 0.4; [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2]] } else { b })),
            moving: Box::new(|t| (1.0..1.4).contains(&t)),
            ever_moves: true,
        };
        v.push(Scenario { ego_s: None, name: "moved 0.4 m sideways in view", speed: 2.0, s0: 11.0, seconds: 3.0, ego_d: Box::new(|_| 0.0), obstacles: vec![o], pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![], placed: vec![] });
    }
    // an opponent on the raceline at 2.5 m/s, the car at 4 m/s overtakes on the left; static obstacles too
    {
        let line_ptr: &'static Line = Box::leak(Box::new(Line { x: line.x.clone(), y: line.y.clone(), s: line.s.clone(), len }));
        let opp = Obstacle {
            name: "opponent 2.5 m/s",
            half: (0.25, 0.14),
            pose: Box::new(move |t| Some(line_ptr.pose(3.5 + 2.5 * t, &|_| 0.0))),
            moving: Box::new(|_| true),
            ever_moves: true,
        };
        let mut o = static_set();
        o.push(opp);
        v.push(Scenario { ego_s: None, name: "opponent overtaken + 3 static", speed: 4.0, s0: 0.0, seconds: 6.0, ego_d: Box::new(move |s| 0.35 + 0.0 * s), obstacles: o, pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![], placed: vec![] });
        // stop and go ahead of the car, which follows at 1.5 m/s beside the line
        let sg = |t: f64| if t < 1.5 { 2.0 * t } else if t < 4.0 { 3.0 } else { 3.0 + 2.0 * (t - 4.0) };
        let opp2 = Obstacle {
            name: "opponent stop 1.5-4 s",
            half: (0.25, 0.14),
            pose: Box::new(move |t| Some(line_ptr.pose(9.0 + sg(t), &|_| 0.0))),
            moving: Box::new(|t| !(1.6..4.0).contains(&t)),
            ever_moves: true,
        };
        v.push(Scenario { ego_s: Some(Box::new(move |t| 9.0 + sg(t) - 1.6)), name: "opponent stop-and-go, followed 1.6 m behind", speed: 2.0, s0: 7.0, seconds: 7.0, ego_d: Box::new(|_| 0.1), obstacles: vec![opp2], pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![], placed: vec![] });
        // something crossing the straight at 0.8 m/s while the car approaches
        let c = fixed(line, 18.5, 0.0, 0.0);
        let psi = c[2];
        let cross = Obstacle {
            name: "crossing 0.8 m/s",
            half: (0.15, 0.15),
            pose: Box::new(move |t| {
                let d = -0.9 + 0.8 * (t - 0.5).clamp(0.0, 2.25);
                Some([c[0] - psi.sin() * d, c[1] + psi.cos() * d, psi])
            }),
            moving: Box::new(|t| (0.5..2.75).contains(&t)),
            ever_moves: true,
        };
        v.push(Scenario { ego_s: None, name: "crossing the straight", speed: 2.0, s0: 12.0, seconds: 3.0, ego_d: Box::new(|_| 0.0), obstacles: vec![cross], pos_sigma: 0.02, yaw_sigma_deg: 0.2, removed: vec![], placed: vec![] });
    }
    v
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let map = GridMap::load(&a[1], None).unwrap();
    let line = Line::load(&a[2]);
    let mut out = a.get(3).map(|p| std::fs::File::create(p).unwrap());
    let fov = 270f64.to_radians();
    let scanner = ScanSimulator::with_params(BEAMS, fov, 1e-4, 2000, 25.0);
    let inc = fov / (BEAMS - 1) as f64;
    let data: Vec<i8> = map.free.iter().map(|&f| if f { 0 } else { 100 }).collect();
    let mut walls = WallField::new(map.width, map.height, map.resolution, map.origin_x, map.origin_y, &data);
    walls.set_track(&line.x.iter().zip(&line.y).map(|(&x, &y)| (x, y)).collect::<Vec<_>>());

    // CLOSED=1: the A* planner (on the obstacle map) drives the car; else the car follows its scripted line
    let closed = std::env::var("CLOSED").is_ok();
    let wj: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&a[2]).unwrap()).unwrap();
    let wpnts: Vec<Wpnt> = serde_json::from_value(wj["global_traj_wpnts_iqp"]["wpnts"].clone()).unwrap();
    let track = Track::new(&wpnts).unwrap();
    let only = std::env::var("ONLY").ok();
    for sc in scenarios(&line) {
        if only.as_ref().is_some_and(|o| !sc.name.starts_with(o.as_str())) {
            continue;
        }
        let mut ego = line.pose(sc.s0, &*sc.ego_d);
        let mut ego_v = sc.speed;
        let mut planner = Planner::new(PlanParams::default());
        let mut path: Vec<(f64, f64)> = Vec::new();
        let (mut hits_obs, mut hits_wall, mut blocked, mut was_hit) = (0u32, 0u32, 0u32, false);
        let mut min_gap = f64::INFINITY;
        let mut plan_ms: Vec<f64> = Vec::new();
        let mut travelled = 0.0;
        // truth (static / moving now / stopped but moves) x label (static / dynamic / not in the map)
        let mut conf = [[0u32; 3]; 3];
        let mut rng = rand_chacha_seed();
        let rn = Normal::new(0.0, 0.01).unwrap();
        let pn = Normal::new(0.0, sc.pos_sigma).unwrap();
        let yn = Normal::new(0.0, sc.yaw_sigma_deg.to_radians()).unwrap();
        let mut prm = Params::default();
    if let Ok(g) = std::env::var("MOVED_HITS") {
        prm.moved_min_hits = g.parse().unwrap();
    }
    if let Ok(g) = std::env::var("GRAZE_DEG") {
        prm.graze = g.parse::<f64>().unwrap().to_radians();
    }
    let mut m = ObstacleMap::new(prm);
        let n_obs = sc.obstacles.len();
        let mut seen_frames = vec![0u32; n_obs];
        let (mut rec_ok, mut rec_n, mut hid_ok, mut hid_n) = (0u32, 0u32, 0u32, 0u32);
        let mut false_dyn = 0u32;
        let (mut dyn_ok, mut dyn_n) = (0u32, 0u32);
        let mut ghost_frames = 0u32;
        let mut ghost_max = 0usize;
        let mut events: Vec<String> = Vec::new();
        let mut removed_open: Vec<(usize, f64, [f64; 3])> = Vec::new();
        let mut placed_open: Vec<(usize, f64, Option<f64>)> = sc.placed.iter().map(|&(i, t)| (i, t, None)).collect();
        let mut last_pose: Vec<Option<[f64; 3]>> = vec![None; n_obs];
        let frames = (sc.seconds / DT) as usize;
        let mut ms = Vec::new();
        for k in 0..frames {
            let t = k as f64 * DT;
            let car = if closed {
                ego
            } else {
                let s_car = sc.ego_s.as_ref().map_or(sc.s0 + sc.speed * t, |f| f(t));
                line.pose(s_car, &*sc.ego_d)
            };
            let laser = [car[0] + LASER_X * car[2].cos(), car[1] + LASER_X * car[2].sin(), car[2]];
            let mut ranges = vec![0.0; BEAMS];
            scanner.scan_into(&map, laser, &mut ranges);
            let poses: Vec<Option<[f64; 3]>> = sc.obstacles.iter().map(|o| (o.pose)(t)).collect();
            let mut hit_by = vec![usize::MAX; BEAMS];
            for (oi, (o, p)) in sc.obstacles.iter().zip(&poses).enumerate() {
                let Some(p) = *p else { continue };
                let c = o.corners(p);
                for (b, r) in ranges.iter_mut().enumerate() {
                    let ang = laser[2] - fov / 2.0 + b as f64 * inc;
                    for e in 0..4 {
                        let d = ray_seg((laser[0], laser[1]), ang, c[e], c[(e + 1) % 4]);
                        if d < *r {
                            *r = d;
                            hit_by[b] = oi;
                        }
                    }
                }
            }
            let visible: Vec<bool> = (0..n_obs).map(|oi| hit_by.iter().filter(|&&h| h == oi).count() >= 2).collect();
            for oi in 0..n_obs {
                if visible[oi] {
                    seen_frames[oi] += 1;
                }
            }
            let noisy: Vec<f32> = ranges.iter().map(|&r| (r + rn.sample(&mut rng)) as f32).collect();
            // the pose the obstacle map gets has the localization error
            let est = [laser[0] + pn.sample(&mut rng), laser[1] + pn.sample(&mut rng), laser[2] + yn.sample(&mut rng)];
            let scan = Scan { t, laser: (est[0], est[1], est[2]), angle_min: -fov / 2.0, angle_inc: inc, ranges: &noisy, range_min: 0.05, range_max: 12.0, speed: sc.speed, scan_time: DT };
            let t0 = std::time::Instant::now();
            let wall_pts = m.update(&scan, Some(&walls));
            ms.push(t0.elapsed().as_secs_f64() * 1e3);
            let (stat, dynp) = (m.static_points(), m.dynamic_points());
            // ground truth vs the map's label, for every obstacle in view (after 3 scans in view: the confirmation)
            for (oi, o) in sc.obstacles.iter().enumerate() {
                let Some(p) = poses[oi] else { continue };
                if !visible[oi] || seen_frames[oi] < 3 {
                    continue;
                }
                let truth = if !o.ever_moves { 0 } else if (o.moving)(t) { 1 } else { 2 };
                let (ns, nd) = (stat.iter().filter(|&&q| o.contains(p, q, 0.08)).count(), dynp.iter().filter(|&&q| o.contains(p, q, 0.08)).count());
                let label = if ns + nd == 0 { 2 } else if nd > ns { 1 } else { 0 };
                conf[truth][label] += 1;
            }
            if closed {
                // the planner sees the estimated pose, the car moves for real
                let ce = [est[0] - LASER_X * est[2].cos(), est[1] - LASER_X * est[2].sin(), est[2]];
                let (cs, cd) = track.frenet(ce[0], ce[1]);
                let mut pts: Vec<(f64, f64)> = stat.iter().chain(&dynp).map(|&(x, y)| track.frenet(x, y)).collect();
                let n_obst = pts.len();
                pts.extend(wall_pts.iter().map(|&(x, y)| track.frenet(x, y)));
                let tp = std::time::Instant::now();
                let plan = planner.plan_split(&track, cs, cd, Some(ce[2]), ego_v, &pts, Some(n_obst));
                plan_ms.push(tp.elapsed().as_secs_f64() * 1e3 + ms[ms.len() - 1]);
                blocked += u32::from(plan.blocked_at.is_some());
                if let Ok(dbg) = std::env::var("CORRIDOR_AT") {
                    let (dn, dt) = dbg.split_once('@').unwrap();
                    if sc.name.starts_with(dn) && (t - dt.parse::<f64>().unwrap()).abs() < DT / 2.0 {
                        for (i, (c, w)) in plan.corridor.iter().zip(&plan.wpnts).enumerate().take(30) {
                            eprintln!("col {i:2} s {:.2} A* {:+.2} lo {:+.2} hi {:+.2} -> d {:+.3}", w.s_m, c.0, c.1, c.2, w.d_m);
                        }
                    }
                }
                path = plan.wpnts.iter().map(|w| (w.x_m, w.y_m)).collect();
                // speed: the plan's 0.5 m ahead, 3 m/s^2 up, 6 m/s^2 down
                let wv = plan.wpnts.get(5.min(plan.wpnts.len().saturating_sub(1))).map_or(0.0, |w| w.vx_mps);
                ego_v += (wv - ego_v).clamp(-6.0 * DT, 3.0 * DT);
                ego_v = ego_v.max(0.0);
                // drive it like the controller does: pure pursuit on the path (lookahead max(0.6, 0.35 v) m from the
                // estimated pose), bicycle kinematics (wheelbase 0.33 m, steering within 0.38 rad)
                let look = (0.35 * ego_v).max(0.6);
                let tgt = path.iter().find(|q| (q.0 - ce[0]).hypot(q.1 - ce[1]) >= look).or(path.last()).copied().unwrap_or((ce[0], ce[1]));
                let alpha = (tgt.1 - ce[1]).atan2(tgt.0 - ce[0]) - ce[2];
                let ld = (tgt.0 - ce[0]).hypot(tgt.1 - ce[1]).max(0.1);
                let steer = (2.0 * 0.33 * alpha.sin() / ld).atan().clamp(-0.38, 0.38);
                let yaw = ego[2] + ego_v / 0.33 * steer.tan() * DT;
                let next = [ego[0] + ego_v * DT * yaw.cos(), ego[1] + ego_v * DT * yaw.sin(), yaw];
                travelled += (next[0] - ego[0]).hypot(next[1] - ego[1]);
                ego = next;
                // collisions: obstacles (true shapes) and walls
                let b = body(car);
                let mut hit = false;
                for (o, p) in sc.obstacles.iter().zip(&poses) {
                    if let Some(p) = *p {
                        let g = gap(&b, &o.corners(p));
                        min_gap = min_gap.min(g);
                        hit |= g == 0.0;
                    }
                }
                let wall = b.iter().any(|&(x, y)| map.distance_at(x, y) < 0.02);
                hits_wall += u32::from(wall);
                if hit && !was_hit {
                    hits_obs += 1;
                }
                was_hit = hit;
            }
            if let Ok(dbg) = std::env::var("DEBUG_AT") {
                let (dn, dt) = dbg.split_once('@').unwrap();
                if sc.name.starts_with(dn) && (t - dt.parse::<f64>().unwrap()).abs() < DT / 2.0 {
                    let p = Params::default();
                    for &(x, y) in stat.iter().take(400) {
                        let (dx, dy) = (x - est[0], y - est[1]);
                        let r = dx.hypot(dy);
                        let a = (dy.atan2(dx) - est[2] + fov / 2.0).rem_euclid(2.0 * PI);
                        let pos = p.pos_sigma + 0.5 * sc.speed * DT;
                        let half = ((0.5 * 2f64.sqrt() * p.cell + pos) / r).atan() + p.yaw_sigma;
                        let (k0, k1) = (((a - half) / inc).floor() as i64, ((a + half) / inc).ceil() as i64);
                        let margin = 0.5 * 2f64.sqrt() * p.cell + p.range_sigma + pos;
                        let reach: Vec<f64> = (k0.max(0)..=k1.min(BEAMS as i64 - 1)).map(|j| f64::from(noisy[j as usize])).collect();
                        let minr = reach.iter().cloned().fold(f64::INFINITY, f64::min);
                        eprintln!("cell ({x:.2},{y:.2}) r {r:.2} beams {}..{} ({}) min reach {minr:.2} need > {:.2} -> {}", k0, k1, reach.len(), r + margin, if minr > r + margin { "through" } else { "blocked" });
                    }
                }
            }
            // scores
            for (oi, o) in sc.obstacles.iter().enumerate() {
                let Some(p) = poses[oi] else { continue };
                let inside_s = stat.iter().filter(|&&q| o.contains(p, q, 0.08)).count();
                let inside_d = dynp.iter().filter(|&&q| o.contains(p, q, 0.08)).count();
                let moving = (o.moving)(t);
                if !o.ever_moves && seen_frames[oi] >= 4 {
                    rec_n += 1;
                    rec_ok += u32::from(inside_s + inside_d > 0);
                    if !visible[oi] {
                        hid_n += 1;
                        hid_ok += u32::from(inside_s + inside_d > 0);
                    }
                    false_dyn += u32::from(inside_d > 0);
                }
                if moving && visible[oi] && seen_frames[oi] >= 4 {
                    dyn_n += 1;
                    dyn_ok += u32::from(inside_d > inside_s);
                }
            }
            // ghosts: static points where no obstacle is (within 8 m of the car)
            let ghosts = stat
                .iter()
                .filter(|&&q| (q.0 - car[0]).hypot(q.1 - car[1]) < 8.0)
                .filter(|&&q| !sc.obstacles.iter().zip(&poses).any(|(o, p)| p.is_some_and(|p| o.contains(p, q, 0.12))))
                .count();
            if ghosts > 0 {
                ghost_frames += 1;
                ghost_max = ghost_max.max(ghosts);
            }
            // removals: time and distance until the old footprint is empty
            for &(oi, tr) in &sc.removed {
                if (t - tr).abs() < DT / 2.0 {
                    if let Some(p) = last_pose[oi] {
                        removed_open.push((oi, tr, p));
                    }
                }
            }
            removed_open.retain(|&(oi, tr, p)| {
                let left = stat.iter().chain(&dynp).filter(|&&q| sc.obstacles[oi].contains(p, q, 0.08)).count();
                if left == 0 {
                    events.push(format!("{} gone {:.2} s after removal, car {:.1} m away", sc.obstacles[oi].name, t - tr, (p[0] - car[0]).hypot(p[1] - car[1])));
                    false
                } else {
                    true
                }
            });
            for e in placed_open.iter_mut() {
                let (oi, tp, ref mut first_vis) = *e;
                if t >= tp && first_vis.is_none() && visible[oi] {
                    *first_vis = Some(t);
                }
            }
            placed_open.retain(|&(oi, tp, first_vis)| {
                let Some(p) = poses[oi] else { return true };
                let inn = stat.iter().chain(&dynp).filter(|&&q| sc.obstacles[oi].contains(p, q, 0.08)).count();
                if inn > 0 && t >= tp {
                    events.push(format!("{} in the map {:.3} s after it was first visible ({:.1} m away)", sc.obstacles[oi].name, t - first_vis.unwrap_or(tp), (p[0] - car[0]).hypot(p[1] - car[1])));
                    false
                } else {
                    true
                }
            });
            for (oi, p) in poses.iter().enumerate() {
                if p.is_some() {
                    last_pose[oi] = *p;
                }
            }
            if let Some(f) = out.as_mut() {
                let j = |v: &[(f64, f64)]| v.iter().map(|q| format!("[{:.3},{:.3}]", q.0, q.1)).collect::<Vec<_>>().join(",");
                let obs: Vec<String> = sc.obstacles.iter().zip(&poses).filter_map(|(o, p)| p.map(|p| format!("{{\"c\":[{}],\"moving\":{}}}", o.corners(p).iter().map(|c| format!("[{:.3},{:.3}]", c.0, c.1)).collect::<Vec<_>>().join(","), (o.moving)(t)))).collect();
                let scan_pts: Vec<(f64, f64)> = ranges.iter().enumerate().step_by(4).filter(|(_, r)| **r < 12.0).map(|(b, r)| { let an = laser[2] - fov / 2.0 + b as f64 * inc; (laser[0] + r * an.cos(), laser[1] + r * an.sin()) }).collect();
                writeln!(f, "{{\"sc\":\"{}\",\"closed\":{closed},\"t\":{t:.3},\"car\":[{:.3},{:.3},{:.4}],\"v\":{:.2},\"static\":[{}],\"dynamic\":[{}],\"walls\":[{}],\"scan\":[{}],\"path\":[{}],\"obs\":[{}]}}", sc.name, car[0], car[1], car[2], ego_v, j(&stat), j(&dynp), j(&wall_pts), j(&scan_pts), j(&path), obs.join(",")).unwrap();
            }
        }
        for (oi, tr, _) in &removed_open {
            events.push(format!("{} still in the map {:.1} s after removal (end)", sc.obstacles[*oi].name, sc.seconds - tr));
        }
        for (oi, _, _) in &placed_open {
            events.push(format!("{} never in the map", sc.obstacles[*oi].name));
        }
        ms.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let pct = |a: u32, b: u32| if b == 0 { "-".to_string() } else { format!("{:.0}%", 100.0 * f64::from(a) / f64::from(b)) };
        println!("== {}", sc.name);
        println!(
            "   static kept {} (while hidden {}) | static flagged dynamic {} frames | moving seen as dynamic {} | ghost frames {} (max {} pts) | update ms p50 {:.2} max {:.2}",
            pct(rec_ok, rec_n),
            pct(hid_ok, hid_n),
            false_dyn,
            pct(dyn_ok, dyn_n),
            ghost_frames,
            ghost_max,
            ms[ms.len() / 2],
            ms[ms.len() - 1]
        );
        let row = |r: [u32; 3]| {
            let n = r.iter().sum::<u32>();
            if n == 0 { "-".to_string() } else { format!("static {:.0}% / dynamic {:.0}% / missing {:.0}% ({} frames)", 100.0 * f64::from(r[0]) / f64::from(n), 100.0 * f64::from(r[1]) / f64::from(n), 100.0 * f64::from(r[2]) / f64::from(n), n) }
        };
        println!("   truth static  -> {}", row(conf[0]));
        println!("   truth moving  -> {}", row(conf[1]));
        println!("   truth stopped -> {}", row(conf[2]));
        if closed {
            plan_ms.sort_by(|a, b| a.partial_cmp(b).unwrap());
            println!(
                "   closed loop: obstacle hits {} | wall frames {} | min gap to an obstacle {:.2} m | blocked plans {} | {:.1} m at {:.1} m/s mean | map + plan ms p50 {:.2} max {:.2}",
                hits_obs, hits_wall, min_gap, blocked, travelled, travelled / sc.seconds, plan_ms[plan_ms.len() / 2], plan_ms[plan_ms.len() - 1]
            );
        }
        for e in events {
            println!("   {e}");
        }
    }
}

fn rand_chacha_seed() -> rand::rngs::StdRng {
    let mut r = rand::rngs::StdRng::seed_from_u64(7);
    let _: f64 = r.gen();
    r
}
