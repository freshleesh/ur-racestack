//! Persistent obstacle map from the lidar (UNICORN Racing, 2026-12-05, the user's design).
//!
//! The detection owns the scan: every scan point that is not a wall of the map goes into a grid of `cell` m in the map
//! frame. The grid is only an index: each cell keeps the real point (the last one that hit it), so the output has the
//! lidar's precision, not the cell's.
//!
//! - **Seen**: a cell counts as occupied once it was hit in `confirm_frames` scans (one rule against noise), counting
//!   the scans that hit it or a cell within `confirm_radius` in the last `confirm_window` scans (2026-12-08: at 4.5
//!   m/s a box 7-8 m ahead was hit in most scans, but the hits wandered between neighbouring 5 cm cells and none got 3
//!   until 2.3 m). A cell that never gets there is dropped after `pending_frames` scans without a hit.
//! - **Kept**: an occupied cell stays, seen or not (behind the car, out of the field of view, hidden by another
//!   obstacle), until the lidar sees *through* it: every beam of a cone around it reaches past it, in
//!   `clear_frames` scans. The cone is as wide as the cell plus the pose error (`pos_sigma`, `yaw_sigma`), so a beam
//!   that only grazes the obstacle's edge does not clear it; beyond `clear_range` (12 m) nothing is cleared.
//! - **Static until it moves**: a new obstacle is static at once. When the lidar sees through a static cell, the
//!   thing there moved: every occupied cell connected to it becomes dynamic, and so do new cells next to a dynamic
//!   one (`dyn_join`). Dynamic cells are not kept: they go `dyn_keep` s after their last hit.
//! - **Walls** are the map's occupied cells: a point within `wall_margin` of one is a wall, never an obstacle
//!   ([`WallField`], from the map grid, independent of the localization module). Points outside the track (the free
//!   space connected to the raceline) are ignored: the room beyond the walls, seen through gaps, flickered between
//!   static and dynamic (bag_1796387629 replay).
//!
//! Open question (2026-12-05): where a dynamic obstacle will be (tracking, prediction). The map only says where it is.

use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone)]
pub struct Params {
    /// Grid cell [m] (an index only: cells keep their real points).
    pub cell: f64,
    /// Scans a cell must be hit in to count as occupied: distinct scans that hit it or a cell within `confirm_radius`
    /// [m] (0 = the cell alone, as until 2026-12-08), within the last `confirm_window` scans (at most 64).
    pub confirm_frames: u32,
    pub confirm_radius: f64,
    pub confirm_window: u32,
    /// Scans a cell must be seen through in to be removed.
    pub clear_frames: u32,
    /// An unconfirmed cell without a hit for this many scans is dropped (noise).
    pub pending_frames: u64,
    /// A dynamic cell is dropped this long [s] after its last hit (dynamic obstacles are not kept).
    pub dyn_keep: f64,
    /// A new cell this close [m] to a dynamic cell is dynamic too.
    pub dyn_join: f64,
    /// Cells closer than this [m] belong to one obstacle (clusters, and how far "moved" spreads).
    pub cluster_gap: f64,
    /// A static obstacle counts as moved when at least this many of its cells, and this fraction of them, are seen
    /// through in one scan.
    pub moved_min_cells: usize,
    pub moved_fraction: f64,
    /// ... within this time [s], and only from cells within `moved_range` [m] of the laser: farther away a clear
    /// removes the cell but is not taken as a move (pose noise at 8 m flagged a static board dynamic, bag_1796386713).
    pub moved_window: f64,
    pub moved_range: f64,
    /// Cells hit in at least this many scans count as evidence when seen through (a moving face rarely reaches the
    /// confirmation's 3 scans in one cell).
    pub moved_min_hits: u32,
    /// Pose errors of the scan in the map: position [m], heading [rad]; range noise [m].
    pub pos_sigma: f64,
    pub yaw_sigma: f64,
    pub range_sigma: f64,
    /// Cells farther than this [m] from the laser are never cleared. 12 m since 2026-12-05 (was 6): the A* plans 12 m
    /// ahead, and a removed obstacle stayed in the plan until the car was within 6 m (the user's finding). The cone
    /// stays tight that far: 0.3 deg of heading error is 5 cm at 10 m and is part of the cone; the beams are 3 cm apart.
    pub clear_range: f64,
    /// A point closer than this [m] to an occupied cell of the map is a wall. 0.25 m is right only with walls that
    /// match the track (2026-12-08: the 12-07 grid was off by up to 0.3 m and hid a box on the line until 1.0 m).
    pub wall_margin: f64,
    /// Beams running along an obstacle's surface within this angle [rad] do not clear it (0 = off, the default: in
    /// simulation it kept a removed box in view and the side of a passing car, and did nothing on the bags).
    pub graze: f64,
    /// The lidar's reliable range [m] (0 = off, as until 2026-12-22): a beam with no return counts as having reached
    /// this far, so an obstacle closer than it is cleared when nothing comes back from it. With the GL-5 a removed
    /// box often stayed: the wall behind it was too far or too dark to answer, and no return was no evidence (the
    /// user's idea, 2026-12-22). A dark obstacle that the lidar stops answering is cleared too: that is the trade.
    pub free_range: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            cell: 0.05,
            confirm_frames: 3,
            confirm_radius: 0.10,
            confirm_window: 16,
            clear_frames: 3,
            pending_frames: 10,
            dyn_keep: 0.2,
            dyn_join: 0.15,
            cluster_gap: 0.10,
            moved_min_cells: 3,
            moved_fraction: 0.25,
            moved_window: 0.3,
            moved_range: 6.0,
            moved_min_hits: 2,
            pos_sigma: 0.03,
            yaw_sigma: 0.3f64.to_radians(),
            range_sigma: 0.02,
            clear_range: 12.0,
            wall_margin: 0.25,
            graze: 0.0, // off: it kept a removed box and a passing car's side (sim 2026-12-05)
            free_range: 0.0,
        }
    }
}

#[derive(Debug, Clone)]
struct Cell {
    x: f64,
    y: f64,
    hits: u32,
    /// scans that hit it, bit 0 = `last_frame`, bit k = k scans before
    mask: u64,
    last_frame: u64,
    last_t: f64,
    miss: u32,
    miss_frame: u64,
    dynamic: bool,
}

/// One obstacle: connected occupied cells.
#[derive(Debug, Clone)]
pub struct Cluster {
    pub points: Vec<(f64, f64)>,
    pub cx: f64,
    pub cy: f64,
    /// Largest distance of a point from the centre [m].
    pub radius: f64,
    pub is_static: bool,
    /// At least one of its cells was hit in the last scan.
    pub is_visible: bool,
}

/// A laser scan in the map frame: the laser's pose, its beams.
pub struct Scan<'a> {
    pub t: f64,
    pub laser: (f64, f64, f64),
    pub angle_min: f64,
    pub angle_inc: f64,
    pub ranges: &'a [f32],
    pub range_min: f64,
    pub range_max: f64,
    /// The car's speed [m/s]: the scan smears by speed x scan time, which widens the clearing cone.
    pub speed: f64,
    /// Time one scan takes [s].
    pub scan_time: f64,
}

pub struct ObstacleMap {
    pub p: Params,
    cells: HashMap<(i64, i64), Cell>,
    frame: u64,
    t: f64,
    /// Static cells seen through lately: (time, cell).
    recent: Vec<(f64, (i64, i64))>,
    /// Cells hit in the current scan (for the neighbourhood confirmation).
    hit_now: Vec<(i64, i64)>,
}

impl ObstacleMap {
    pub fn new(p: Params) -> Self {
        Self { p, cells: HashMap::new(), frame: 0, t: 0.0, recent: Vec::new(), hit_now: Vec::new() }
    }

    pub fn clear(&mut self) {
        self.cells.clear();
    }

    fn key(&self, x: f64, y: f64) -> (i64, i64) {
        ((x / self.p.cell).floor() as i64, (y / self.p.cell).floor() as i64)
    }

    fn confirmed(&self, c: &Cell) -> bool {
        c.hits >= self.p.confirm_frames
    }

    /// One scan: forget what it sees through, remember what it hits (walls aside), drop noise and old dynamic cells.
    /// Returns the wall points of this scan (map frame).
    pub fn update(&mut self, scan: &Scan, walls: Option<&WallField>) -> Vec<(f64, f64)> {
        self.frame += 1;
        self.t = scan.t;
        self.clear_seen(scan);
        let (lx, ly, la) = scan.laser;
        let mut wall_pts = Vec::new();
        for (k, &r) in scan.ranges.iter().enumerate() {
            let r = f64::from(r);
            if !(r.is_finite() && r > scan.range_min && r < scan.range_max) {
                continue;
            }
            let a = la + scan.angle_min + k as f64 * scan.angle_inc;
            let (x, y) = (lx + r * a.cos(), ly + r * a.sin());
            if walls.is_some_and(|w| w.dist(x, y) <= self.p.wall_margin) {
                wall_pts.push((x, y));
            } else if walls.is_some_and(|w| !w.in_track(x, y)) {
                continue; // beyond the walls
            } else {
                self.add(x, y);
            }
        }
        self.confirm_hit_now();
        let (frame, t, p) = (self.frame, self.t, self.p.clone());
        self.cells.retain(|_, c| {
            if c.hits < p.confirm_frames {
                frame - c.last_frame <= p.pending_frames
            } else if c.dynamic {
                t - c.last_t <= p.dyn_keep
            } else {
                true
            }
        });
        wall_pts
    }

    fn add(&mut self, x: f64, y: f64) {
        let k = self.key(x, y);
        let (frame, t) = (self.frame, self.t);
        if let Some(c) = self.cells.get_mut(&k) {
            if c.last_frame != frame {
                c.hits = c.hits.saturating_add(1);
                let age = frame - c.last_frame;
                c.mask = if age >= 64 { 1 } else { (c.mask << age) | 1 };
                self.hit_now.push(k);
            }
            (c.x, c.y, c.last_frame, c.last_t, c.miss) = (x, y, frame, t, 0);
            return;
        }
        self.hit_now.push(k);
        // next to anything dynamic (confirmed or not: a moving face is rarely hit in 3 scans in one cell, and requiring
        // confirmed neighbours broke the chain, so a driving car turned static again, sim 2026-12-05)
        let dynamic = self.near(k, self.p.dyn_join).any(|c| c.dynamic);
        self.cells.insert(k, Cell { x, y, hits: 1, mask: 1, last_frame: frame, last_t: t, miss: 0, miss_frame: 0, dynamic });
    }

    /// The cells hit in this scan that are not confirmed yet: confirmed when the scans that hit their neighbourhood
    /// (`confirm_radius`, last `confirm_window` scans) are at least `confirm_frames`.
    fn confirm_hit_now(&mut self) {
        let hit = std::mem::take(&mut self.hit_now);
        if self.p.confirm_radius <= 0.0 {
            return;
        }
        let (frame, need, win) = (self.frame, self.p.confirm_frames, self.p.confirm_window.min(64));
        let keep = if win >= 64 { u64::MAX } else { (1u64 << win) - 1 };
        let promote: Vec<(i64, i64)> = hit
            .into_iter()
            .filter(|k| self.cells.get(k).is_some_and(|c| c.hits < need))
            .filter(|k| {
                let m = self.near(*k, self.p.confirm_radius).fold(0u64, |m, n| {
                    let age = frame - n.last_frame;
                    if age >= 64 { m } else { m | (n.mask << age) }
                });
                (m & keep).count_ones() >= need
            })
            .collect();
        for k in promote {
            if let Some(c) = self.cells.get_mut(&k) {
                c.hits = need;
            }
        }
    }

    fn near(&self, k: (i64, i64), r: f64) -> impl Iterator<Item = &Cell> {
        let n = (r / self.p.cell).ceil() as i64;
        (-n..=n).flat_map(move |i| (-n..=n).map(move |j| (k.0 + i, k.1 + j))).filter_map(|kk| self.cells.get(&kk))
    }

    /// Cells every beam of their cone reached past count one more miss; `clear_frames` misses remove them. A removed
    /// static cell means the thing there moved: its connected occupied cells become dynamic.
    fn clear_seen(&mut self, s: &Scan) {
        let n = s.ranges.len() as i64;
        if n < 3 || s.angle_inc <= 0.0 {
            return;
        }
        let p = &self.p;
        let half_diag = 0.5 * std::f64::consts::SQRT_2 * p.cell;
        let reach = |k: i64| -> f64 {
            let r = f64::from(s.ranges[k as usize]);
            if !r.is_finite() || r <= s.range_min {
                // no return: no evidence, or (free_range) it reached at least the reliable range
                p.free_range.max(0.0)
            } else {
                r.min(s.range_max)
            }
        };
        let (lx, ly, la) = s.laser;
        // the local surface of each confirmed cell (principal direction of its confirmed neighbours): a beam that runs
        // along it within `graze` is no evidence (a slanted board seen from far, its beams hit it further on)
        let nb = (p.cluster_gap / p.cell).ceil() as i64;
        let surface: HashMap<(i64, i64), (f64, f64)> = self
            .cells
            .iter()
            .filter(|(_, c)| c.hits >= p.confirm_frames)
            .filter_map(|(k, c)| {
                let pts: Vec<(f64, f64)> = (-nb..=nb)
                    .flat_map(|i| (-nb..=nb).map(move |j| (k.0 + i, k.1 + j)))
                    .filter_map(|kk| self.cells.get(&kk))
                    .filter(|n| n.hits >= p.confirm_frames)
                    .map(|n| (n.x - c.x, n.y - c.y))
                    .collect();
                if pts.len() < 3 {
                    return None;
                }
                let (sxx, syy, sxy) = pts.iter().fold((0.0, 0.0, 0.0), |(a, b, cxy), &(x, y)| (a + x * x, b + y * y, cxy + x * y));
                let ang = 0.5 * (2.0 * sxy).atan2(sxx - syy);
                Some((*k, (ang.cos(), ang.sin())))
            })
            .collect();
        let graze_sin = p.graze.sin();
        let mut gone = Vec::new();
        for (k, c) in self.cells.iter_mut() {
            let (dx, dy) = (c.x - lx, c.y - ly);
            let r = dx.hypot(dy);
            if r < 0.1 || r > p.clear_range {
                continue;
            }
            if let Some(&(ux, uy)) = surface.get(k) {
                // |sin| of the angle between the beam and the surface
                if ((dx * uy - dy * ux) / r).abs() < graze_sin {
                    continue;
                }
            }
            let a = (dy.atan2(dx) - la - s.angle_min).rem_euclid(std::f64::consts::TAU);
            let pos = p.pos_sigma + 0.5 * s.speed.abs() * s.scan_time;
            let half = ((half_diag + pos) / r).atan() + p.yaw_sigma;
            let (k0, k1) = (((a - half) / s.angle_inc).floor() as i64, ((a + half) / s.angle_inc).ceil() as i64);
            if k0 < 0 || k1 >= n {
                continue; // (partly) outside the field of view
            }
            let margin = half_diag + p.range_sigma + pos;
            if (k0..=k1).all(|j| reach(j) > r + margin) && c.miss_frame != self.frame {
                c.miss += 1;
                c.miss_frame = self.frame;
                if c.miss >= p.clear_frames {
                    gone.push(*k);
                }
            }
        }
        // a static obstacle moved when a good part of it was seen through within `moved_window` s (moved_min_cells,
        // moved_fraction): one or two edge cells cleared by pose error or the scan smearing at speed are not a move
        // (the static box on the straight turned dynamic and was forgotten after the pass, bag_1796389426 replay)
        let t = self.t;
        let mut any = false;
        for k in gone {
            if let Some(c) = self.cells.remove(&k) {
                let near = (c.x - lx).hypot(c.y - ly) <= self.p.moved_range;
                if c.hits >= self.p.moved_min_hits && !c.dynamic && near {
                    self.recent.push((t, k));
                    any = true;
                }
            }
        }
        let window = self.p.moved_window;
        self.recent.retain(|&(tg, _)| t - tg <= window);
        if !any {
            return;
        }
        let gap = (self.p.cluster_gap.max(self.p.dyn_join) / self.p.cell).ceil() as i64;
        // the obstacle: its static cells and the cells hit in the last scan (a moving face is never hit in 3 scans, so it
        // is never confirmed; without it a driving car's cleared trail had nothing to belong to, sim 2026-12-05)
        let frame = self.frame;
        let static_ok = |c: &Cell, confirm: u32| !c.dynamic && (c.hits >= confirm || c.last_frame + 1 >= frame);
        let mut done = std::collections::HashSet::new();
        let mut moved: Vec<(i64, i64)> = Vec::new();
        let starts: Vec<(i64, i64)> = self
            .recent
            .iter()
            .flat_map(|&(_, r)| (-gap..=gap).flat_map(move |i| (-gap..=gap).map(move |j| (r.0 + i, r.1 + j))))
            .collect();
        for k0 in starts {
            if done.contains(&k0) || !self.cells.get(&k0).is_some_and(|c| static_ok(c, self.p.confirm_frames)) {
                continue;
            }
            let mut members = vec![k0];
            let mut queue = VecDeque::from([k0]);
            done.insert(k0);
            while let Some(k) = queue.pop_front() {
                for i in -gap..=gap {
                    for j in -gap..=gap {
                        let kk = (k.0 + i, k.1 + j);
                        if self.cells.get(&kk).is_some_and(|c| static_ok(c, self.p.confirm_frames)) && done.insert(kk) {
                            members.push(kk);
                            queue.push_back(kk);
                        }
                    }
                }
            }
            // the recently cleared cells next to this cluster
            let rec: std::collections::HashSet<(i64, i64)> = self
                .recent
                .iter()
                .filter(|&&(_, r)| members.iter().any(|m| (r.0 - m.0).abs() <= gap && (r.1 - m.1).abs() <= gap))
                .map(|&(_, r)| r)
                .collect();
            let n = rec.len();
            let n_conf = members.iter().filter(|k| self.cells[k].hits >= self.p.confirm_frames).count();
            if n >= self.p.moved_min_cells && n as f64 >= self.p.moved_fraction * (n_conf + n) as f64 {
                moved.extend(members);
            }
        }
        // what was connected to it moved too
        for k in moved {
            if let Some(c) = self.cells.get_mut(&k) {
                c.dynamic = true;
            }
        }
    }

    /// Occupied static points (kept whether seen or not).
    /// Debug: the cells whose point lies within `r` of (x, y): (x, y, hits, misses, dynamic).
    pub fn cells_near(&self, x: f64, y: f64, r: f64) -> Vec<(f64, f64, u32, u32, bool)> {
        self.cells.values().filter(|c| (c.x - x).hypot(c.y - y) < r).map(|c| (c.x, c.y, c.hits, c.miss, c.dynamic)).collect()
    }

    /// Debug: the confirmed static cells with their keys.
    pub fn static_cells(&self) -> Vec<((i64, i64), (f64, f64))> {
        self.cells.iter().filter(|(_, c)| self.confirmed(c) && !c.dynamic).map(|(k, c)| (*k, (c.x, c.y))).collect()
    }

    pub fn static_points(&self) -> Vec<(f64, f64)> {
        self.cells.values().filter(|c| self.confirmed(c) && !c.dynamic).map(|c| (c.x, c.y)).collect()
    }

    /// Occupied dynamic points (only while recently seen).
    pub fn dynamic_points(&self) -> Vec<(f64, f64)> {
        self.cells.values().filter(|c| self.confirmed(c) && c.dynamic).map(|c| (c.x, c.y)).collect()
    }

    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// Obstacles: occupied cells connected within `cluster_gap`.
    pub fn clusters(&self) -> Vec<Cluster> {
        let keys: Vec<(i64, i64)> = self.cells.iter().filter(|(_, c)| self.confirmed(c)).map(|(k, _)| *k).collect();
        let gap = (self.p.cluster_gap / self.p.cell).ceil() as i64;
        let mut seen = std::collections::HashSet::new();
        let mut out = Vec::new();
        for k0 in keys {
            if !seen.insert(k0) {
                continue;
            }
            let mut members = vec![k0];
            let mut queue = VecDeque::from([k0]);
            while let Some(k) = queue.pop_front() {
                for i in -gap..=gap {
                    for j in -gap..=gap {
                        let kk = (k.0 + i, k.1 + j);
                        if self.cells.get(&kk).is_some_and(|c| self.confirmed(c)) && seen.insert(kk) {
                            members.push(kk);
                            queue.push_back(kk);
                        }
                    }
                }
            }
            let cs: Vec<&Cell> = members.iter().map(|k| &self.cells[k]).collect();
            let n = cs.len() as f64;
            let (cx, cy) = (cs.iter().map(|c| c.x).sum::<f64>() / n, cs.iter().map(|c| c.y).sum::<f64>() / n);
            out.push(Cluster {
                points: cs.iter().map(|c| (c.x, c.y)).collect(),
                cx,
                cy,
                radius: cs.iter().map(|c| (c.x - cx).hypot(c.y - cy)).fold(0.0, f64::max),
                is_static: cs.iter().all(|c| !c.dynamic),
                is_visible: cs.iter().any(|c| c.last_frame == self.frame),
            });
        }
        out
    }
}

/// Distance [m] to the nearest occupied (or unknown) cell of a map grid, for telling walls from obstacles.
pub struct WallField {
    ox: f64,
    oy: f64,
    res: f64,
    w: usize,
    h: usize,
    dist: Vec<f32>,
    /// Free cells connected to the raceline (None until `set_track`: everything counts as track).
    track: Option<Vec<bool>>,
}

impl WallField {
    /// `data` row-major from (`ox`, `oy`), `res` m per cell, values as nav_msgs/OccupancyGrid (0..100, -1 unknown):
    /// >= 50 or unknown is a wall. Two-pass chamfer distance (3-4), within ~2 % of the Euclidean one.
    pub fn new(w: usize, h: usize, res: f64, ox: f64, oy: f64, data: &[i8]) -> Self {
        let big = f32::MAX / 4.0;
        let mut d: Vec<f32> = data.iter().map(|&v| if v < 0 || v >= 50 { 0.0 } else { big }).collect();
        let (a, b) = (1.0f32, std::f32::consts::SQRT_2);
        let at = |x: usize, y: usize| y * w + x;
        for y in 0..h {
            for x in 0..w {
                let mut v = d[at(x, y)];
                if x > 0 {
                    v = v.min(d[at(x - 1, y)] + a);
                }
                if y > 0 {
                    v = v.min(d[at(x, y - 1)] + a);
                    if x > 0 {
                        v = v.min(d[at(x - 1, y - 1)] + b);
                    }
                    if x + 1 < w {
                        v = v.min(d[at(x + 1, y - 1)] + b);
                    }
                }
                d[at(x, y)] = v;
            }
        }
        for y in (0..h).rev() {
            for x in (0..w).rev() {
                let mut v = d[at(x, y)];
                if x + 1 < w {
                    v = v.min(d[at(x + 1, y)] + a);
                }
                if y + 1 < h {
                    v = v.min(d[at(x, y + 1)] + a);
                    if x + 1 < w {
                        v = v.min(d[at(x + 1, y + 1)] + b);
                    }
                    if x > 0 {
                        v = v.min(d[at(x - 1, y + 1)] + b);
                    }
                }
                d[at(x, y)] = v;
            }
        }
        let res32 = res as f32;
        Self { ox, oy, res, w, h, dist: d.into_iter().map(|v| v * res32).collect(), track: None }
    }

    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let (i, j) = (((x - self.ox) / self.res).floor(), ((y - self.oy) / self.res).floor());
        if i < 0.0 || j < 0.0 || i as usize >= self.w || j as usize >= self.h {
            return None;
        }
        Some(j as usize * self.w + i as usize)
    }

    /// The track: free cells reachable from `seeds` (the raceline's points) without crossing a wall cell.
    pub fn set_track(&mut self, seeds: &[(f64, f64)]) {
        let mut inside = vec![false; self.w * self.h];
        let mut queue: VecDeque<usize> = VecDeque::new();
        for &(x, y) in seeds {
            if let Some(c) = self.cell(x, y) {
                if self.dist[c] > 0.0 && !inside[c] {
                    inside[c] = true;
                    queue.push_back(c);
                }
            }
        }
        while let Some(c) = queue.pop_front() {
            let (x, y) = (c % self.w, c / self.w);
            for (dx, dy) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                let (nx, ny) = (x as i64 + dx, y as i64 + dy);
                if nx < 0 || ny < 0 || nx as usize >= self.w || ny as usize >= self.h {
                    continue;
                }
                let n = ny as usize * self.w + nx as usize;
                if !inside[n] && self.dist[n] > 0.0 {
                    inside[n] = true;
                    queue.push_back(n);
                }
            }
        }
        self.track = Some(inside);
    }

    /// On the track (always true before `set_track`; false outside the grid).
    pub fn in_track(&self, x: f64, y: f64) -> bool {
        match (&self.track, self.cell(x, y)) {
            (_, None) => false,
            (None, Some(_)) => true,
            (Some(t), Some(c)) => t[c],
        }
    }

    /// Distance to the nearest wall cell [m]; 0 outside the grid (outside the map is not track).
    pub fn dist(&self, x: f64, y: f64) -> f64 {
        let (i, j) = (((x - self.ox) / self.res).floor(), ((y - self.oy) / self.res).floor());
        if i < 0.0 || j < 0.0 || i as usize >= self.w || j as usize >= self.h {
            return 0.0;
        }
        f64::from(self.dist[j as usize * self.w + i as usize])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A laser at the origin facing +x, 1 deg beams over -90..+90 deg, every beam `r` long except `hits`
    /// (angle deg -> range).
    fn scan(t: f64, r: f32, hits: &[(f64, f32)]) -> (Vec<f32>, f64) {
        let mut v = vec![r; 181];
        for &(deg, rr) in hits {
            v[(deg + 90.0).round() as usize] = rr;
        }
        (v, t)
    }

    fn run(m: &mut ObstacleMap, t: f64, ranges: &[f32]) {
        let s = Scan { t, laser: (0.0, 0.0, 0.0), angle_min: -90f64.to_radians(), angle_inc: 1f64.to_radians(), ranges, range_min: 0.05, range_max: 8.0, speed: 0.0, scan_time: 0.025 };
        m.update(&s, None);
    }

    /// No return within range: free up to range_max, nothing to add.
    const FREE: f32 = 9.0;

    /// Something 1 m ahead across -8..+8 deg, hiding what is behind it.
    fn blocker() -> Vec<(f64, f32)> {
        (-8..=8).map(|d| (f64::from(d), 1.0)).collect()
    }

    /// Points beyond 1.5 m (the objects of these tests, not the blocker).
    fn far(p: Vec<(f64, f64)>) -> usize {
        p.iter().filter(|q| q.0.hypot(q.1) > 1.5).count()
    }

    /// Beams that hit a 0.1 m wide object 2 m ahead (beams -1..+1 deg).
    fn object_at_2m() -> Vec<(f64, f32)> {
        vec![(-1.0, 2.0), (0.0, 2.0), (1.0, 2.0)]
    }

    #[test]
    fn three_scans_make_an_obstacle_and_noise_goes() {
        let mut m = ObstacleMap::new(Params::default());
        let (r, _) = scan(0.0, FREE, &object_at_2m());
        run(&mut m, 0.0, &r);
        run(&mut m, 0.025, &r);
        assert!(m.static_points().is_empty(), "two scans are not enough");
        run(&mut m, 0.05, &r);
        assert!(!m.static_points().is_empty(), "three scans make it an obstacle");
        // a single return elsewhere never becomes one and is dropped
        let (r2, _) = scan(0.0, FREE, &[(30.0, 1.5)]);
        let mut m2 = ObstacleMap::new(Params::default());
        run(&mut m2, 0.0, &r2);
        let (empty, _) = scan(0.0, FREE, &[]);
        for k in 1..12 {
            run(&mut m2, 0.025 * k as f64, &empty[..]);
        }
        assert!(m2.is_empty());
    }

    #[test]
    fn kept_while_hidden_or_out_of_view_cleared_when_seen_through() {
        let mut m = ObstacleMap::new(Params::default());
        let (r, _) = scan(0.0, FREE, &object_at_2m());
        for k in 0..3 {
            run(&mut m, 0.025 * k as f64, &r);
        }
        let n = m.static_points().len();
        // something in front hides it (beams end at 1 m): kept, however long
        let (hidden, _) = scan(0.0, FREE, &blocker());
        for k in 3..200 {
            run(&mut m, 0.025 * k as f64, &hidden);
        }
        assert_eq!(far(m.static_points()), n, "hidden: kept");
        // seen through twice: still there; three times: gone
        let (through, _) = scan(0.0, FREE, &[]);
        run(&mut m, 6.0, &through);
        run(&mut m, 6.025, &through);
        assert_eq!(far(m.static_points()), n);
        run(&mut m, 6.05, &through);
        assert_eq!(far(m.static_points()), 0, "seen through three times: gone");
    }

    #[test]
    fn free_range_clears_on_no_return_inside_it_only() {
        // an obstacle 2 m ahead, then removed with nothing behind it answering (no return = inf)
        let (r, _) = scan(0.0, f32::INFINITY, &object_at_2m());
        let (silent, _) = scan(0.0, f32::INFINITY, &[]);
        for (free, kept) in [(0.0, true), (6.0, false), (1.5, true)] {
            let mut m = ObstacleMap::new(Params { free_range: free, ..Params::default() });
            for k in 0..3 {
                run(&mut m, 0.025 * k as f64, &r);
            }
            assert!(!m.static_points().is_empty());
            for k in 3..10 {
                run(&mut m, 0.025 * k as f64, &silent);
            }
            assert_eq!(!m.static_points().is_empty(), kept, "free_range {free}");
        }
    }

    #[test]
    fn a_removed_obstacle_is_cleared_from_10_m() {
        // an object 10 m ahead (beams -1..+1 at 1 deg are 17 cm apart there: use one beam), then taken away
        let mut m = ObstacleMap::new(Params::default());
        fn s(t: f64, r: &[f32]) -> Scan<'_> {
            Scan { t, laser: (0.0, 0.0, 0.0), angle_min: -90f64.to_radians(), angle_inc: 1f64.to_radians(), ranges: r, range_min: 0.05, range_max: 15.0, speed: 0.0, scan_time: 0.025 }
        }
        let mut with = vec![FREE + 6.0; 181];
        with[90] = 10.0;
        for k in 0..3 {
            m.update(&s(0.025 * k as f64, &with), None);
        }
        assert_eq!(m.static_points().len(), 1);
        let without = vec![FREE + 6.0; 181];
        for k in 3..6 {
            m.update(&s(0.025 * k as f64, &without), None);
        }
        assert!(m.static_points().is_empty(), "seen through from 10 m in 3 scans");
    }

    #[test]
    fn a_beam_grazing_the_edge_does_not_clear_it() {
        let mut m = ObstacleMap::new(Params::default());
        let (r, _) = scan(0.0, FREE, &object_at_2m());
        for k in 0..3 {
            run(&mut m, 0.025 * k as f64, &r);
        }
        let n = m.static_points().len();
        // the object's centre beam still hits, its edge beams pass by: the cone around the edge cells holds a short
        // beam, so nothing is cleared
        let (graze, _) = scan(0.0, FREE, &[(0.0, 2.0)]);
        for k in 3..10 {
            run(&mut m, 0.025 * k as f64, &graze);
        }
        assert_eq!(m.static_points().len(), n);
    }

    #[test]
    fn a_static_box_with_noisy_edges_stays_static() {
        // a 0.2 m box 2 m ahead (beams -3..+3); now and then its edge beams miss it (pose error, smear at speed)
        let mut m = ObstacleMap::new(Params::default());
        let full: Vec<(f64, f32)> = (-3..=3).map(|d| (f64::from(d), 2.0)).collect();
        let (r, _) = scan(0.0, FREE, &full);
        for k in 0..3 {
            run(&mut m, 0.025 * k as f64, &r);
        }
        for k in 3..80 {
            let edge = if k % 2 == 0 { -3 } else { 3 };
            let part: Vec<(f64, f32)> = (-3..=3).filter(|&d| d != edge).map(|d| (f64::from(d), 2.0)).collect();
            let (r, _) = scan(0.0, FREE, &part);
            run(&mut m, 0.025 * k as f64, &r);
        }
        assert!(m.dynamic_points().is_empty(), "edge noise is not a move");
        assert!(!m.static_points().is_empty());
    }

    #[test]
    fn the_real_points_are_kept_not_the_cell() {
        let mut m = ObstacleMap::new(Params::default());
        let (r, _) = scan(0.0, FREE, &[(0.0, 2.013)]);
        for k in 0..3 {
            run(&mut m, 0.025 * k as f64, &r);
        }
        let p = m.static_points();
        assert_eq!(p.len(), 1);
        assert!((p[0].0 - 2.013).abs() < 1e-6 && p[0].1.abs() < 1e-6, "{p:?}");
    }

    #[test]
    fn a_moved_obstacle_becomes_dynamic_and_is_not_kept() {
        let mut m = ObstacleMap::new(Params::default());
        // a 0.3 m wide object 2 m ahead (beams -4..+4 deg)
        let wide: Vec<(f64, f32)> = (-4..=4).map(|d| (f64::from(d), 2.0)).collect();
        let (r, _) = scan(0.0, FREE, &wide);
        for k in 0..3 {
            run(&mut m, 0.025 * k as f64, &r);
        }
        assert!(m.dynamic_points().is_empty() && !m.static_points().is_empty());
        // it moves left by ~0.1 m per scan: its right end is seen through, the rest becomes dynamic
        let mut t = 0.05;
        for step in 1..=10 {
            let moved: Vec<(f64, f32)> = (-4 + 3 * step..=4 + 3 * step).map(|d| (f64::from(d), 2.0)).collect();
            let (r, _) = scan(0.0, FREE, &moved);
            t += 0.025;
            run(&mut m, t, &r);
        }
        assert!(!m.dynamic_points().is_empty(), "moved: dynamic ({} static, {} cells)", m.static_points().len(), m.len());
        let c = m.clusters();
        assert!(c.iter().all(|c| !c.is_static), "{} clusters, all dynamic", c.len());
        // it drives away out of view: its dynamic cells are not kept
        let (empty, _) = scan(0.0, FREE, &[]);
        for k in 0..20 {
            run(&mut m, t + 0.025 * k as f64, &empty);
        }
        assert!(m.dynamic_points().is_empty() && m.static_points().is_empty());
    }

    #[test]
    fn hits_wandering_between_neighbouring_cells_confirm_one_scan_does_not() {
        // a point 4 m ahead that lands in a different 5 cm cell each scan (pose noise and motion at range)
        let at = |m: &mut ObstacleMap, k: usize, pts: &[(f64, f64)]| {
            let mut r = vec![FREE; 181];
            for &(x, y) in pts {
                let deg = y.atan2(x).to_degrees();
                r[(deg + 90.0).round() as usize] = x.hypot(y) as f32;
            }
            run(m, 0.025 * k as f64, &r);
        };
        let mut m = ObstacleMap::new(Params::default());
        for (k, y) in [0.0, 0.07, 0.0, 0.07].iter().enumerate() {
            at(&mut m, k, &[(4.0 + 0.06 * (k % 2) as f64, *y)]);
        }
        assert!(!m.static_points().is_empty(), "4 scans on one spot, never 3 in one cell");
        let mut old = ObstacleMap::new(Params { confirm_radius: 0.0, ..Params::default() });
        for (k, y) in [0.0, 0.07, 0.0, 0.07].iter().enumerate() {
            at(&mut old, k, &[(4.0 + 0.06 * (k % 2) as f64, *y)]);
        }
        assert!(old.static_points().is_empty(), "the per-cell rule does not confirm it");
        // one scan hitting three neighbouring cells is still one scan
        let mut one = ObstacleMap::new(Params::default());
        at(&mut one, 0, &[(2.0, 0.0), (2.0, 0.035), (2.0, 0.07)]);
        at(&mut one, 1, &[]);
        assert!(one.static_points().is_empty());
    }

    #[test]
    fn walls_of_the_map_are_not_obstacles() {
        // 4 x 4 m map at 0.05 m from (-2, -2), a wall column at x = 0
        let (w, h, res) = (80usize, 80usize, 0.05);
        let mut data = vec![0i8; w * h];
        for j in 0..h {
            data[j * w + 40] = 100;
        }
        let f = WallField::new(w, h, res, -2.0, -2.0, &data);
        assert!(f.dist(0.01, 0.0) < 0.06, "on the wall");
        assert!((f.dist(-0.5, 0.0) - 0.5).abs() < 0.06, "0.5 m from it: {}", f.dist(-0.5, 0.0));
        assert_eq!(f.dist(5.0, 0.0), 0.0, "outside the map");
        // a laser at (-1, 0) facing the wall: every beam within 50 deg ends on the wall, except the one at 30 deg,
        // which ends 0.8 m out on something 0.3 m in front of the wall
        let r: Vec<f32> = (0..181)
            .map(|k| {
                let a = f64::from(k - 90).to_radians();
                if k - 90 == 30 {
                    0.8
                } else if a.abs() < 50f64.to_radians() {
                    (1.0 / a.cos()) as f32
                } else {
                    0.0
                }
            })
            .collect();
        let mut m = ObstacleMap::new(Params::default());
        for k in 0..3 {
            let s = Scan { t: 0.025 * k as f64, laser: (-1.0, 0.0, 0.0), angle_min: -90f64.to_radians(), angle_inc: 1f64.to_radians(), ranges: &r, range_min: 0.05, range_max: 8.0, speed: 0.0, scan_time: 0.025 };
            let walls = m.update(&s, Some(&f));
            assert_eq!(walls.len(), 98, "the beams on the wall");
        }
        let p = m.static_points();
        assert_eq!(p.len(), 1, "{p:?}");
    }

    #[test]
    fn points_beyond_the_walls_are_ignored() {
        // a closed box 0..4 m with walls on its border; the track is inside; a point outside the box is not
        let (w, h, res) = (100usize, 100usize, 0.05);
        let mut data = vec![0i8; w * h];
        for k in 0..80 {
            data[k] = 100;
            data[79 * w + k] = 100;
            data[k * w] = 100;
            data[k * w + 79] = 100;
        }
        let mut f = WallField::new(w, h, res, 0.0, 0.0, &data);
        f.set_track(&[(2.0, 2.0)]);
        assert!(f.in_track(2.0, 2.0) && !f.in_track(4.5, 4.5));
        let mut m = ObstacleMap::new(Params::default());
        // laser at (1, 2): one beam to (2, 2) (inside), one to (4.5, 2) (beyond the wall at x = 3.95)
        let mut r = vec![0f32; 181];
        r[90] = 1.0;
        r[91] = 3.5;
        for k in 0..3 {
            let s = Scan { t: 0.025 * k as f64, laser: (1.0, 2.0, 0.0), angle_min: -90f64.to_radians(), angle_inc: 1f64.to_radians(), ranges: &r, range_min: 0.05, range_max: 8.0, speed: 0.0, scan_time: 0.025 };
            m.update(&s, Some(&f));
        }
        assert_eq!(m.static_points().len(), 1, "{:?}", m.static_points());
    }

    #[test]
    fn clusters_and_their_flags() {
        let mut m = ObstacleMap::new(Params::default());
        let (r, _) = scan(0.0, FREE, &[(-20.0, 2.0), (-19.0, 2.0), (20.0, 2.0), (21.0, 2.0)]);
        for k in 0..3 {
            run(&mut m, 0.025 * k as f64, &r);
        }
        let c = m.clusters();
        assert_eq!(c.len(), 2);
        assert!(c.iter().all(|c| c.is_static && c.is_visible));
        let (hidden, _) = scan(0.0, FREE, &(-30..=30).map(|d| (f64::from(d), 1.0)).collect::<Vec<_>>());
        run(&mut m, 0.1, &hidden);
        let far_c: Vec<Cluster> = m.clusters().into_iter().filter(|c| c.cx.hypot(c.cy) > 1.5).collect();
        assert!(far_c.len() == 2 && far_c.iter().all(|c| c.is_static && !c.is_visible), "kept, not visible");
    }
}
