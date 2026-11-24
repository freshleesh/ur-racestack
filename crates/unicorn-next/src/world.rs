//! The per-tick world model shared by the planner and the safety filter.
//!
//! - **Static obstacles are raw scan points** that are not walls of the prior map. A
//!   point is a wall if it lies within two map cells plus twice the range noise of an
//!   occupied cell. Using points rather than the detector's box size matters: the detector
//!   only sees the near faces, and reported a 0.5 m box as 0.3 m.
//! - **Moving objects come from the detector** (default `abd_kf`), predicted by
//!   [`crate::predict`] to follow the track's reference line at their observed offset. Scan points within a car length of a moving detection are not
//!   static obstacles unless they have stayed put for [`STATIC_SPAN`] (see [`Persist`]).

use crate::filter::RANGE_NOISE;
use crate::line::Line;
use crate::predict::{agents_from, Agent};
use std::collections::{HashMap, HashSet};
use unicorn_core::msgs::{LaserScan, Obstacle, Odom};
use unicorn_sim::GridMap;
use unicorn_zoo::RefLine;

/// Scan-to-scan persistence of static points. A non-wall scan point is a static obstacle
/// only if each of the previous `PERSIST_SCANS − 1` distinct scans (different stamps) also
/// had a non-wall point within one cell of it in the map frame. Static objects persist;
/// spurious returns (dust, sunlight, multipath, mixed pixels) do not. Two scans are not
/// enough: with 1 % random false returns, about one scan in five has a false point next
/// to one of the previous scan's. The cost is two scan periods of latency on a new object.
///
/// The same history overrides the detector. The points near a detection the tracker calls
/// moving are still static if their centroid was within `3·loc_sigma` of a centroid seen
/// `STATIC_SPAN` ago, i.e. the object moved slower than ~1 m/s. Under pose noise the
/// tracker reports parked boxes moving at 3–10 m/s, and excluding their points would
/// hide them. (A per-point test is not enough: a passing car's side face lies on the
/// same line 0.2 s later and looks persistent.)
#[derive(Debug, Clone, Default)]
pub struct Persist {
    stamp: Option<f64>,
    /// `(stamp, cells)` of the current scan, then older distinct scans (newest first).
    hist: std::collections::VecDeque<(f64, HashSet<(i64, i64)>)>,
    /// Centroids of the point clusters near "moving" detections, per scan (same order).
    cents: std::collections::VecDeque<Vec<[f64; 2]>>,
    /// Confirmed static points of recent scans, one per cell: `cell → (stamp, [x, y])`.
    mem: HashMap<(i64, i64), (f64, [f64; 2])>,
    /// Space seen free by recent beams near the car: `cell → last stamp`.
    free: HashMap<(i64, i64), f64>,
}

/// Range up to which beams mark the space they pass through as seen free [m]: the near
/// field a reverse escape can reach.
const FREE_RANGE: f64 = 3.0;
/// A beam marks free space up to this short of its return [m] (range noise, the surface).
const FREE_GAP: f64 = 0.15;

/// How long confirmed static points are remembered for the scanner's blind sector [s].
/// Static objects do not move; the memory lets the safety filter certify a reverse
/// against objects the car has passed and can no longer see (the scanner covers 270°).
pub const REAR_SPAN: f64 = 3.0;

/// Number of consecutive scans a static point must appear in.
pub const PERSIST_SCANS: usize = 3;
/// Age of the scan a point near a "moving" detection must also appear in [s].
pub const STATIC_SPAN: f64 = 0.2;

/// Range difference within which two adjacent beams are on the same surface [m]: twice
/// the persistence cell (a surface at 60° incidence 10 m away changes range by 0.08 m per
/// 0.25° beam).
const NEIGHBOUR_DR: f64 = 0.2;

/// Persistence cell [m]: two cells cover the localization jitter between two scans.
const PERSIST_CELL: f64 = 0.1;

pub fn cell(x: f64, y: f64) -> (i64, i64) {
    (
        (x / PERSIST_CELL).floor() as i64,
        (y / PERSIST_CELL).floor() as i64,
    )
}

#[derive(Debug, Clone, Default)]
pub struct World {
    /// Static points `[x, y]`.
    pub pts: Vec<[f64; 2]>,
    /// The same points as `(s, d)` on the line, bucketed by `floor(s / ds)`.
    pub bins: HashMap<i64, Vec<(f64, f64)>>,
    pub bin_ds: f64,
    /// Predicted moving objects.
    pub agents: Vec<Agent>,
    /// Cells (`world::cell`) within `FREE_RANGE` of the car that a beam passed through in
    /// the last `REAR_SPAN`: known free (for the reverse escape behind the scanner).
    pub free_near: HashSet<(i64, i64)>,
}

impl World {
    #[allow(clippy::too_many_arguments)]
    pub fn build(
        line: Option<&Line>,
        map: Option<&GridMap>,
        odom: &Odom,
        scan: &LaserScan,
        laser_x: f64,
        dets: &[Obstacle],
        car_half_l: f64,
        car_half_w: f64,
        reach: f64,
        refline: Option<&RefLine>,
        loc_sigma: f64,
        persist: Option<&mut Persist>,
    ) -> Self {
        // The pose at the scan's own time: the odometry is back-propagated with its
        // measured twist over `odom.stamp − scan.stamp` (constant velocity and yaw rate).
        // A scan paired with a newer pose otherwise smears the walls by v·Δt (0.2–0.4 m
        // live) and walls turn into "obstacles".
        let ps = pose_at_scan(odom, scan);
        let (x_s, y_s, yaw_s) = (ps.x, ps.y, ps.yaw);
        let (sy, cy) = yaw_s.sin_cos();
        let (lx, ly) = (x_s + laser_x * cy, y_s + laser_x * sy);
        // A return within the localization uncertainty (2σ) of a mapped wall is the wall.
        let wall = map.map_or(0.1, |m| 2.0 * m.resolution) + 2.0 * RANGE_NOISE + 2.0 * loc_sigma;
        let moving: Vec<&Obstacle> = dets.iter().filter(|o| !o.is_static).collect();
        let mut w = World {
            bin_ds: line.map_or(0.2, |l| l.ds),
            ..Default::default()
        };
        let mut hint = None;
        let mut rear: Vec<[f64; 2]> = Vec::new();
        let mut surf: Vec<(f64, f64, f64, bool)> = Vec::new();
        for (i, &r) in scan.ranges.iter().enumerate() {
            if !r.is_finite() || r <= scan.range_min || r >= scan.range_max - 0.1 || r > reach {
                continue;
            }
            // An isolated return (no adjacent beam on the same surface) is not an object:
            // a real object spans several beams (an obstacle of the smallest size, 0.2 m, at
            // the scanner's 10 m range covers ≥ 4 beams at 0.25°); a spurious return is one.
            let same = |j: usize| {
                scan.ranges
                    .get(j)
                    .is_some_and(|&q| q.is_finite() && (q - r).abs() < NEIGHBOUR_DR)
            };
            if !(i > 0 && same(i - 1)) && !same(i + 1) {
                continue;
            }
            let a = yaw_s + scan.angle_min + i as f64 * scan.angle_increment;
            let (px, py) = (lx + r * a.cos(), ly + r * a.sin());
            if let Some(m) = map {
                if m.distance_at(px, py) < wall {
                    continue;
                }
            }
            let near_moving = moving
                .iter()
                .any(|o| (o.x_m - px).hypot(o.y_m - py) < 2.0 * car_half_l);
            surf.push((px, py, a, near_moving));
        }
        // Centroid of the points near each moving detection.
        let mut cents: Vec<[f64; 2]> = Vec::new();
        let mut cl: Vec<usize> = vec![usize::MAX; surf.len()];
        for (j, o) in moving.iter().enumerate() {
            let (mut sx, mut sy, mut n) = (0.0, 0.0, 0usize);
            for (q, c) in surf.iter().zip(cl.iter_mut()) {
                if q.3 && *c == usize::MAX && (o.x_m - q.0).hypot(o.y_m - q.1) < 2.0 * car_half_l {
                    *c = j;
                    sx += q.0;
                    sy += q.1;
                    n += 1;
                }
            }
            cents.push(if n > 0 {
                [sx / n as f64, sy / n as f64]
            } else {
                [f64::NAN; 2]
            });
        }
        if let Some(ps) = persist {
            let cur: HashSet<(i64, i64)> = surf.iter().map(|&(x, y, _, _)| cell(x, y)).collect();
            if ps.stamp != Some(scan.stamp) {
                ps.hist.push_front((scan.stamp, cur));
                ps.cents.push_front(cents.clone());
                while ps.hist.len() > PERSIST_SCANS
                    && ps
                        .hist
                        .get(ps.hist.len() - 2)
                        .is_some_and(|h| scan.stamp - h.0 >= STATIC_SPAN)
                {
                    ps.hist.pop_back();
                    ps.cents.pop_back();
                }
                ps.stamp = Some(scan.stamp);
            }
            let near = |h: &HashSet<(i64, i64)>, c: (i64, i64)| {
                (-1..=1).any(|i| (-1..=1).any(|j| h.contains(&(c.0 + i, c.1 + j))))
            };
            let recent: Vec<&HashSet<(i64, i64)>> = ps
                .hist
                .iter()
                .skip(1)
                .take(PERSIST_SCANS - 1)
                .map(|h| &h.1)
                .collect();
            let full = recent.len() + 1 >= PERSIST_SCANS;
            let old = ps
                .hist
                .iter()
                .position(|h| scan.stamp - h.0 >= STATIC_SPAN)
                .and_then(|k| ps.cents.get(k));
            let tol = 3.0 * loc_sigma.max(0.03);
            let still: Vec<bool> = cents
                .iter()
                .map(|c| {
                    old.is_some_and(|o| o.iter().any(|p| (p[0] - c[0]).hypot(p[1] - c[1]) < tol))
                })
                .collect();
            let mut k = 0;
            surf.retain(|&(x, y, _, mv)| {
                let j = cl[k];
                k += 1;
                let c = cell(x, y);
                full && recent.iter().all(|h| near(h, c)) && (!mv || (j != usize::MAX && still[j]))
            });
            // Seen-free memory of the near field (every other beam).
            for (i, &r) in scan.ranges.iter().enumerate().step_by(2) {
                if !r.is_finite() || r <= scan.range_min {
                    continue;
                }
                let a = yaw_s + scan.angle_min + i as f64 * scan.angle_increment;
                let (ca, sa) = (a.cos(), a.sin());
                let end = (r - FREE_GAP).min(FREE_RANGE);
                let mut q = 0.0;
                while q < end {
                    ps.free.insert(cell(lx + q * ca, ly + q * sa), scan.stamp);
                    q += 0.5 * PERSIST_CELL;
                }
            }
            ps.free.retain(|c, t| {
                scan.stamp - *t <= REAR_SPAN
                    && ((c.0 as f64 + 0.5) * PERSIST_CELL - lx)
                        .hypot((c.1 as f64 + 0.5) * PERSIST_CELL - ly)
                        <= FREE_RANGE + 1.0
            });
            w.free_near.extend(ps.free.keys().copied());
            // Remember the confirmed points; hand on the remembered ones the current scan
            // cannot see (outside its angular range) for the blind sector.
            if ps.stamp == Some(scan.stamp) {
                for &(x, y, _, _) in &surf {
                    ps.mem.insert(cell(x, y), (scan.stamp, [x, y]));
                }
                ps.mem.retain(|_, (t, _)| scan.stamp - *t <= REAR_SPAN);
            }
            let a_max =
                scan.angle_min + scan.angle_increment * scan.ranges.len().saturating_sub(1) as f64;
            for &(_, q) in ps.mem.values() {
                let b = unicorn_core::math::wrap_angle((q[1] - ly).atan2(q[0] - lx) - yaw_s);
                if b < scan.angle_min || b > a_max {
                    rear.push(q);
                }
            }
        } else {
            surf.retain(|q| !q.3);
        }
        for &(px, py, a, _) in &surf {
            if let Some(&q) = w.pts.last() {
                if (q[0] - px).hypot(q[1] - py) < 0.02 {
                    continue;
                }
            }
            // Occlusion shadow: the scanner sees only the near face of an object, so the
            // space behind each point is assumed occupied up to one car length deep (the
            // largest object the scenarios contain). Without it, a certified swerve past a
            // box becomes unsafe when the box's hidden side comes into view.
            let (ca, sa) = (a.cos(), a.sin());
            let mut depth = 0.0;
            while depth <= 2.0 * car_half_l + 1e-9 {
                let (qx, qy) = (px + depth * ca, py + depth * sa);
                if depth > 0.0 {
                    if let Some(m) = map {
                        if m.distance_at(qx, qy) < wall {
                            break;
                        }
                    }
                }
                w.pts.push([qx, qy]);
                if let Some(l) = line {
                    let (s, d, j) = l.project(qx, qy, hint, 30);
                    hint = Some(j);
                    // Points outside the corridor plus half a metre are wall-like clutter
                    // (map errors); the corridor already keeps the planner away from them.
                    let (lo, hi) = l.bounds_at(s);
                    if d >= lo - 0.5 && d <= hi + 0.5 {
                        w.bins
                            .entry((s / w.bin_ds).floor() as i64)
                            .or_default()
                            .push((s, d));
                    }
                }
                depth += 0.1;
            }
        }
        // Remembered points in the blind sector go to the safety filter only (`pts`), not
        // to the planner's bins: the planner does not plan backwards. A remembered point
        // inside the car's own body now cannot be a static object (the car is there): it
        // was something that moved, e.g. a slow car through a hairpin.
        let (sy, cy) = odom.yaw.sin_cos();
        w.pts.extend(rear.into_iter().filter(|q| {
            let (dx, dy) = (q[0] - odom.x, q[1] - odom.y);
            let (u, v) = (dx * cy + dy * sy, -dx * sy + dy * cy);
            !(u.abs() <= car_half_l + 2.0 * loc_sigma && v.abs() <= car_half_w + 2.0 * loc_sigma)
        }));
        if let Some(l) = line {
            let mv: Vec<Obstacle> = moving.iter().map(|o| (*o).clone()).collect();
            w.agents = agents_from(&mv, l, refline, car_half_l, car_half_w, reach);
        }
        w
    }

    /// Static points with `s` in `[s_lo, s_hi]` (no wrap handling beyond the bins).
    pub fn statics_near(
        &self,
        s_lo: f64,
        s_hi: f64,
        line: &Line,
    ) -> impl Iterator<Item = &(f64, f64)> {
        let a = (s_lo / self.bin_ds).floor() as i64;
        let b = (s_hi / self.bin_ds).floor() as i64;
        let nb = (line.length / self.bin_ds).floor() as i64 + 1;
        (a..=b).flat_map(move |k| {
            let k = k.rem_euclid(nb);
            self.bins.get(&k).into_iter().flatten()
        })
    }
}

/// The pose at the scan's own time: the odometry back-propagated with its measured twist
/// over `odom.stamp − scan.stamp` (constant velocity and yaw rate, at most 0.2 s), with
/// the scan's stamp. A scan paired with a newer pose otherwise smears the walls by v·Δt
/// (0.2–0.4 m live) and walls turn into "obstacles".
pub fn pose_at_scan(odom: &Odom, scan: &LaserScan) -> Odom {
    let dt = (odom.stamp - scan.stamp).clamp(-0.2, 0.2);
    let dt = if dt.is_finite() { dt } else { 0.0 };
    let yaw_mid = odom.yaw - 0.5 * odom.yaw_rate * dt;
    let (sm, cm) = yaw_mid.sin_cos();
    Odom {
        stamp: odom.stamp - dt,
        x: odom.x - (odom.vx * cm - odom.vy * sm) * dt,
        y: odom.y - (odom.vx * sm + odom.vy * cm) * dt,
        yaw: odom.yaw - odom.yaw_rate * dt,
        ..*odom
    }
}
