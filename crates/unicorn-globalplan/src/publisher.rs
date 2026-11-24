//! Port of `gb_optimizer/global_trajectory_publisher.py`: holds the last message of each topic, seeded from
//! `global_waypoints.json`, and republishes it every 2 s.

use crate::output::{
    Float64Msg, GlobalWaypointsFile, MarkerArray, OutputError, StringMsg, WpntArray,
};
use std::path::Path;

/// `GlobalRepublisher`. Callbacks are methods, the timer body is `step()`.
///
/// The message types are parameters so a ROS node can hold its own message types and republish them
/// without converting on every tick. The defaults are the types in `output.rs`.
#[derive(Debug, Clone)]
pub struct GlobalRepublisher<W = WpntArray, M = MarkerArray, S = StringMsg, F = Float64Msg> {
    pub glb_markers: Option<M>,
    pub glb_wpnts: Option<W>,
    pub track_bounds: Option<M>,
    pub glb_sp_markers: Option<M>,
    pub glb_sp_wpnts: Option<W>,
    pub centerline_wpnts: Option<W>,
    pub centerline_markers: Option<M>,
    pub map_infos: Option<S>,
    pub est_lap_time: Option<F>,
    pub graph_lattice: Option<M>,
    /// The `track_length` parameter `glb_wpnts_cb` sets.
    pub track_length: Option<f64>,
}

impl<W, M, S, F> Default for GlobalRepublisher<W, M, S, F> {
    fn default() -> Self {
        Self {
            glb_markers: None,
            glb_wpnts: None,
            track_bounds: None,
            glb_sp_markers: None,
            glb_sp_wpnts: None,
            centerline_wpnts: None,
            centerline_markers: None,
            map_infos: None,
            est_lap_time: None,
            graph_lattice: None,
            track_length: None,
        }
    }
}

/// One timer tick's publications. `None` means that topic stays quiet on this tick. A pair's marker
/// array is `None` when marker publishing is switched off.
#[derive(Debug, Clone, Copy)]
pub struct Republish<'a, W, M, S, F> {
    pub global_waypoints: Option<(&'a W, Option<&'a M>)>,
    pub shortest_path: Option<(&'a W, Option<&'a M>)>,
    pub centerline: Option<(&'a W, Option<&'a M>)>,
    /// Published regardless of the marker switch: the sector slicers read it as data.
    pub track_bounds: Option<&'a M>,
    pub map_infos: Option<&'a S>,
    /// Published as `std_msgs/Float32`.
    pub est_lap_time: Option<&'a F>,
    pub lattice: Option<&'a M>,
}

impl GlobalRepublisher {
    /// The constructor with a `map` parameter set. A missing file only logs a warning in the original, so
    /// the caller can treat `Io(NotFound)` the same way and use `default()`.
    pub fn from_file(path: &Path) -> Result<Self, OutputError> {
        let f = GlobalWaypointsFile::read(path)?;
        Ok(Self {
            glb_markers: Some(f.global_traj_markers_iqp),
            glb_wpnts: Some(f.global_traj_wpnts_iqp),
            track_bounds: Some(f.trackbounds_markers),
            glb_sp_markers: Some(f.global_traj_markers_sp),
            glb_sp_wpnts: Some(f.global_traj_wpnts_sp),
            centerline_wpnts: Some(f.centerline_waypoints),
            centerline_markers: Some(f.centerline_markers),
            map_infos: Some(f.map_info_str),
            est_lap_time: Some(f.est_lap_time),
            graph_lattice: None,
            track_length: None,
        })
    }

    /// Converts the held messages once, for a node that keeps its own message types.
    pub fn into_messages<W, M, S, F>(
        self,
        w: impl Fn(WpntArray) -> W,
        m: impl Fn(MarkerArray) -> M,
        s: impl Fn(StringMsg) -> S,
        f: impl Fn(Float64Msg) -> F,
    ) -> GlobalRepublisher<W, M, S, F> {
        GlobalRepublisher {
            glb_markers: self.glb_markers.map(&m),
            glb_wpnts: self.glb_wpnts.map(&w),
            track_bounds: self.track_bounds.map(&m),
            glb_sp_markers: self.glb_sp_markers.map(&m),
            glb_sp_wpnts: self.glb_sp_wpnts.map(&w),
            centerline_wpnts: self.centerline_wpnts.map(&w),
            centerline_markers: self.centerline_markers.map(&m),
            map_infos: self.map_infos.map(s),
            est_lap_time: self.est_lap_time.map(f),
            graph_lattice: self.graph_lattice.map(&m),
            track_length: self.track_length,
        }
    }
}

impl<W, M, S, F> GlobalRepublisher<W, M, S, F> {
    /// Timer period of `create_timer(2.0, ...)`, in seconds.
    pub const PERIOD_S: f64 = 2.0;

    /// `glb_wpnts_cb`. `last_s` is the last waypoint's `s_m`. The original raises `IndexError` on an empty
    /// message; here `track_length` just does not change.
    pub fn glb_wpnts_cb(&mut self, msg: W, last_s: Option<f64>) {
        if last_s.is_some() {
            self.track_length = last_s;
        }
        self.glb_wpnts = Some(msg);
    }

    /// `global_republisher`. The original publishes waypoints only together with their markers. With
    /// `with_markers` false the waypoints go out alone, because consumers use them as data.
    pub fn step(&self, with_markers: bool) -> Republish<'_, W, M, S, F> {
        let pair = |w: &'_ Option<W>, m: &'_ Option<M>| -> bool {
            w.is_some() && (m.is_some() || !with_markers)
        };
        Republish {
            global_waypoints: pair(&self.glb_wpnts, &self.glb_markers)
                .then(|| {
                    self.glb_wpnts
                        .as_ref()
                        .map(|w| (w, self.glb_markers.as_ref().filter(|_| with_markers)))
                })
                .flatten(),
            shortest_path: pair(&self.glb_sp_wpnts, &self.glb_sp_markers)
                .then(|| {
                    self.glb_sp_wpnts
                        .as_ref()
                        .map(|w| (w, self.glb_sp_markers.as_ref().filter(|_| with_markers)))
                })
                .flatten(),
            centerline: pair(&self.centerline_wpnts, &self.centerline_markers)
                .then(|| {
                    self.centerline_wpnts
                        .as_ref()
                        .map(|w| (w, self.centerline_markers.as_ref().filter(|_| with_markers)))
                })
                .flatten(),
            track_bounds: self.track_bounds.as_ref(),
            map_infos: self.map_infos.as_ref(),
            est_lap_time: self.est_lap_time.as_ref(),
            lattice: self.graph_lattice.as_ref().filter(|_| with_markers),
        }
    }
}
