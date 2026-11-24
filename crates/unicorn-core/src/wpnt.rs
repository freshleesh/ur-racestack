//! Waypoint types (`f110_msgs/Wpnt`) and `global_waypoints.json` loading.

use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Wpnt {
    pub id: i32,
    pub s_m: f64,
    pub d_m: f64,
    pub x_m: f64,
    pub y_m: f64,
    pub d_right: f64,
    pub d_left: f64,
    pub psi_rad: f64,
    pub kappa_radpm: f64,
    pub vx_mps: f64,
    pub ax_mps2: f64,
}

#[derive(Debug, Deserialize)]
struct WpntList {
    wpnts: Vec<Wpnt>,
}

#[derive(Debug, Deserialize)]
struct RawFile {
    centerline_waypoints: WpntList,
    global_traj_wpnts_iqp: WpntList,
    global_traj_wpnts_sp: WpntList,
    est_lap_time: Scalar,
}

#[derive(Debug, Deserialize)]
struct Scalar {
    data: f64,
}

/// Contents of a map's `global_waypoints.json`, as written by `gb_optimizer`.
#[derive(Debug, Clone)]
pub struct GlobalWaypoints {
    pub centerline: Vec<Wpnt>,
    /// Minimum-curvature (IQP) raceline, the one published on `/global_waypoints`.
    pub iqp: Vec<Wpnt>,
    /// Shortest-path line.
    pub shortest_path: Vec<Wpnt>,
    pub est_lap_time: f64,
}

#[derive(Debug, thiserror::Error)]
pub enum WaypointError {
    #[error("cannot read waypoints: {0}")]
    Io(#[from] std::io::Error),
    #[error("bad waypoints JSON: {0}")]
    Json(#[from] serde_json::Error),
}

impl GlobalWaypoints {
    pub fn load(path: impl AsRef<Path>) -> Result<Self, WaypointError> {
        let raw: RawFile = serde_json::from_slice(&std::fs::read(path)?)?;
        Ok(Self {
            centerline: raw.centerline_waypoints.wpnts,
            iqp: raw.global_traj_wpnts_iqp.wpnts,
            shortest_path: raw.global_traj_wpnts_sp.wpnts,
            est_lap_time: raw.est_lap_time.data,
        })
    }
}
