//! Per-tick observation and per-run context shared by every slot.

use std::path::Path;
use unicorn_core::msgs::{LaserScan, Obstacle, Odom};
use unicorn_core::spline::SplineError;
use unicorn_core::{FrenetConverter, Wpnt};
use unicorn_sim::{GridMap, VehicleParams};

/// A true object in the world, from the simulator. Only the oracle detector and the
/// benchmark's metrics may read these; drivers must not.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TruthObject {
    pub id: i32,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// Speed along `yaw` [m/s].
    pub v: f64,
    pub length: f64,
    pub width: f64,
    pub is_static: bool,
}

/// Frenet state of the ego car with respect to the reference line.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrenetState {
    pub s: f64,
    pub d: f64,
    pub vs: f64,
    pub vd: f64,
}

/// The line drivers follow: the global raceline when a `global_waypoints.json` exists,
/// otherwise a centreline with a synthetic speed profile (see `unicorn-bench`).
#[derive(Debug, Clone)]
pub struct RefLine {
    /// Closed loop: the last point repeats the first, as in `global_waypoints.json`.
    pub wpnts: Vec<Wpnt>,
    pub conv: FrenetConverter,
    pub length: f64,
}

impl RefLine {
    /// Builds the converter from the waypoints' `x_m`, `y_m`.
    pub fn new(wpnts: Vec<Wpnt>) -> Result<Self, SplineError> {
        let xs: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let ys: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let psi: Vec<f64> = wpnts.iter().map(|w| w.psi_rad).collect();
        let conv = FrenetConverter::new(&xs, &ys, Some(&psi))?;
        let length = conv.length();
        Ok(Self {
            wpnts,
            conv,
            length,
        })
    }

    /// Number of distinct points (the closing duplicate is excluded when present).
    pub fn n_unique(&self) -> usize {
        let n = self.wpnts.len();
        if n > 1 {
            let (a, b) = (self.wpnts[0], self.wpnts[n - 1]);
            if (a.x_m - b.x_m).hypot(a.y_m - b.y_m) < 1e-6 {
                return n - 1;
            }
        }
        n
    }

    /// Global nearest waypoint (full scan).
    pub fn nearest(&self, x: f64, y: f64) -> usize {
        let n = self.n_unique();
        let mut best = (0, f64::INFINITY);
        for (i, w) in self.wpnts[..n].iter().enumerate() {
            let d = (w.x_m - x).powi(2) + (w.y_m - y).powi(2);
            if d < best.1 {
                best = (i, d);
            }
        }
        best.0
    }

    /// Nearest waypoint searched in `[hint - back, hint + fwd]` (wrapping), for per-tick use.
    pub fn nearest_from(&self, x: f64, y: f64, hint: usize, back: usize, fwd: usize) -> usize {
        let n = self.n_unique();
        let mut best = (hint % n, f64::INFINITY);
        for k in 0..=(back + fwd) {
            let i = (hint + n * (1 + back / n) + k - back) % n;
            let w = self.wpnts[i];
            let d = (w.x_m - x).powi(2) + (w.y_m - y).powi(2);
            if d < best.1 {
                best = (i, d);
            }
        }
        best.0
    }

    /// Waypoint `i` modulo the loop.
    pub fn at(&self, i: usize) -> &Wpnt {
        &self.wpnts[i % self.n_unique()]
    }
}

/// Everything a slot may read on one tick. Borrowed, so building it allocates nothing.
pub struct Obs<'a> {
    /// Simulation time in seconds. Slots must use this, never the wall clock.
    pub stamp: f64,
    pub odom: &'a Odom,
    /// Ego Frenet state on [`Obs::refline`]; the runner computes it from the true pose.
    pub frenet: Option<FrenetState>,
    pub scan: &'a LaserScan,
    pub refline: &'a RefLine,
    /// Detector output, or ground truth in oracle mode. Empty in stage 1.
    pub obstacles: &'a [Obstacle],
    /// Current steering angle state, when the platform reports it (the sim does).
    pub steer: f64,
    /// Ground truth; see [`TruthObject`]. Empty on a real car.
    pub truth: &'a [TruthObject],
}

/// Static per-run information handed to [`crate::Driver::reset`].
pub struct SlotCtx<'a> {
    pub vehicle: &'a VehicleParams,
    pub refline: &'a RefLine,
    pub track_name: &'a str,
    /// Control period in seconds.
    pub dt: f64,
    /// Per-run seed for stochastic slots (MPPI).
    pub seed: u64,
    /// Forward offset of the LiDAR from the pose reference point [m] (0.27 in the sim).
    pub laser_x: f64,
    /// The static map as the car knows it before the run (without the scenario's
    /// obstacles), for detectors that filter wall points.
    pub prior_map: Option<&'a GridMap>,
    /// `stack_master/maps/<track>` for stack tracks, when the driver needs the shipped
    /// sector files (the full-stack driver).
    pub track_dir: Option<&'a Path>,
}
