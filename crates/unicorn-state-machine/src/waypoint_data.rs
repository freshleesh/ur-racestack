//! `WaypointData`: the latest output of one planner plus its parameters.

use crate::debug::FreeDebug;
use crate::machine::WpntArray;
use crate::params::PlannerParams;
use std::sync::Arc;
use unicorn_core::msgs::Obstacle;
use unicorn_core::Wpnt;

/// The five caches. The original compares them by identity (`is`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheId {
    Gb = 0,
    Recovery = 1,
    Avoidance = 2,
    StaticAvoidance = 3,
    Start = 4,
}

#[derive(Debug, Clone)]
pub struct WaypointData {
    pub params: PlannerParams,
    pub list: Arc<Vec<Wpnt>>,
    /// `[x, y, s, d]` per waypoint. Rebuilt only by `initialize_traj`, so it can disagree with
    /// `list` for the global cache, which `update_waypoints` refreshes without it (as the original).
    pub array: Vec<[f64; 4]>,
    pub stamp: Option<f64>,
    pub is_init: bool,
    pub last_init_sec: Option<f64>,
    pub init_count: u64,
    pub is_gb_track_wpnts: bool,
    pub is_ot_wpnts: bool,
    pub closest_target: Option<Obstacle>,
    pub closest_gap: Option<f64>,
    pub free_dbg: Option<FreeDebug>,
    pub is_closed: bool,
    pub vel_planner_safety_factor: f64,
    pub frozen: bool,
}

impl WaypointData {
    pub(crate) fn new(params: PlannerParams, is_closed: bool) -> Self {
        Self {
            params,
            list: Arc::new(Vec::new()),
            array: Vec::new(),
            stamp: None,
            is_init: false,
            last_init_sec: None,
            init_count: 0,
            is_gb_track_wpnts: false,
            is_ot_wpnts: false,
            closest_target: None,
            closest_gap: None,
            free_dbg: None,
            is_closed,
            vel_planner_safety_factor: 1.0,
            frozen: false,
        }
    }

    pub(crate) fn initialize_traj(&mut self, msg: &WpntArray, now: f64) {
        if msg.wpnts.is_empty() {
            return;
        }
        self.stamp = Some(msg.stamp);
        self.list = Arc::clone(&msg.wpnts);
        self.array.clear();
        self.array
            .extend(msg.wpnts.iter().map(|w| [w.x_m, w.y_m, w.s_m, w.d_m]));
        self.is_init = true;
        self.last_init_sec = Some(now);
        self.init_count += 1;
    }

    /// `np.linalg.norm(array[:, 0:2] - p, axis=1)`, as an iterator.
    pub(crate) fn distances<'a>(&'a self, p: [f64; 2]) -> impl Iterator<Item = f64> + 'a {
        self.array.iter().map(move |a| {
            let (dx, dy) = (a[0] - p[0], a[1] - p[1]);
            (dx * dx + dy * dy).sqrt()
        })
    }

    /// `np.min` of the distances: NaN if any is NaN, +inf for an empty array.
    pub(crate) fn min_distance(&self, p: [f64; 2]) -> f64 {
        let mut best = f64::INFINITY;
        for d in self.distances(p) {
            if d.is_nan() {
                return d;
            }
            if d < best {
                best = d;
            }
        }
        best
    }
}
