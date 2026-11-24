//! `update_waypoints.py`. The three copies under `spliner_planner`, `lane_change_planner` and
//! `sqp_planner` are byte-identical (same MD5). Overwrites waypoint speeds with measured speed.

use crate::error::PlannerError;
use crate::np::np_sign;
use unicorn_core::math::np_argmin;
use unicorn_core::Wpnt;

const HYSTERESIS_TIME: f64 = 2.0;

#[derive(Debug, Clone, PartialEq)]
pub struct UpdateWaypointsParams {
    pub update_waypoints: bool,
    pub speed_offset: f64,
    /// Writes the measured speed to both ends of the closed line at the seam, as the original's
    /// no-op lines (`update_waypoints.py:109-110`) were meant to.
    pub fix_waypoint_sync: bool,
}

impl Default for UpdateWaypointsParams {
    fn default() -> Self {
        Self {
            update_waypoints: true,
            speed_offset: 0.0,
            fix_waypoint_sync: false,
        }
    }
}

pub struct UpdateWaypoints {
    params: UpdateWaypointsParams,
    state: String,
    gb_track_start_time: Option<f64>,
    scaled: Option<Vec<Wpnt>>,
    global_received: bool,
    /// Set when both first messages have arrived, as after `wait_for_messages`.
    s_points: Option<Vec<f64>>,
    max_speed_scaled: f64,
}

impl UpdateWaypoints {
    pub fn new(params: &UpdateWaypointsParams) -> Self {
        Self {
            params: params.clone(),
            state: "GB_TRACK".to_string(),
            gb_track_start_time: None,
            scaled: None,
            global_received: false,
            s_points: None,
            max_speed_scaled: 10.0,
        }
    }

    pub fn set_params(&mut self, params: &UpdateWaypointsParams) {
        self.params = params.clone();
    }

    /// `/state_machine`. `now` is `time.time()` in the original.
    pub fn on_state_machine(&mut self, state: &str, now: f64) {
        self.state = state.to_string();
        if self.state == "GB_TRACK" {
            if self.gb_track_start_time.is_none() {
                self.gb_track_start_time = Some(now);
            }
        } else {
            self.gb_track_start_time = None;
        }
    }

    /// Only the first message is used.
    pub fn on_global_waypoints_scaled(&mut self, wpnts: Vec<Wpnt>) {
        if self.scaled.is_none() {
            self.scaled = Some(wpnts);
            self.init_if_ready();
        }
    }

    /// Only the first message is used.
    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) {
        if !self.global_received {
            self.global_received = true;
            // Python's max() over the speeds; only the marker height uses it.
            self.max_speed_scaled = wpnts
                .iter()
                .map(|w| w.vx_mps)
                .reduce(unicorn_core::math::py_max)
                .unwrap_or(self.max_speed_scaled);
            self.init_if_ready();
        }
    }

    fn init_if_ready(&mut self) {
        if self.global_received && self.s_points.is_none() {
            if let Some(w) = &self.scaled {
                self.s_points = Some(w.iter().map(|w| w.s_m).collect());
            }
        }
    }

    /// `/car_state/odom_frenet`.
    pub fn on_odom_frenet(&mut self, s: f64, vs: f64, now: f64) {
        if !self.params.update_waypoints {
            return;
        }
        let Some(points) = &self.s_points else {
            return;
        };
        // `self.s_points_array.any()`: nonzero counts, and NaN is truthy.
        if !points.iter().any(|&v| v != 0.0 || np_sign(v).is_nan()) {
            return;
        }
        let Some(i) = np_argmin(points.iter().map(|p| (p - s).abs())) else {
            return;
        };
        let held = self
            .gb_track_start_time
            .is_some_and(|t| now - t >= HYSTERESIS_TIME);
        if self.state == "GB_TRACK" && held {
            let speed = vs + self.params.speed_offset;
            if let Some(w) = self.scaled.as_mut() {
                if let Some(p) = w.get_mut(i) {
                    p.vx_mps = speed;
                }
                // The original's closed-loop duplicate handling is two no-op expressions: see report.
                if self.params.fix_waypoint_sync && (i == 0 || i + 1 == w.len()) {
                    let last = w.len() - 1;
                    w[0].vx_mps = speed;
                    w[last].vx_mps = speed;
                }
            }
        }
    }

    /// The 1 Hz `loop`: `/global_waypoints_updated`.
    pub fn step(&self) -> Result<&[Wpnt], PlannerError> {
        if self.s_points.is_none() {
            return Err(PlannerError::NotReady(
                "/global_waypoints_scaled and /global_waypoints",
            ));
        }
        self.scaled
            .as_deref()
            .ok_or(PlannerError::NotReady("/global_waypoints_scaled"))
    }

    pub fn max_speed_scaled(&self) -> f64 {
        self.max_speed_scaled
    }
}
