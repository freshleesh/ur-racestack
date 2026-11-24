//! Lap timing and lateral-error statistics (`lap_analyser/lap_analyser.py`).
//!
//! RViz markers are left out. The points they mark and the log-file lines are returned instead.

use crate::numpy::{mean, std};
use crate::pitwall::Telemetry;
use std::collections::VecDeque;
use unicorn_core::msgs::LapData;
use unicorn_core::Wpnt;

pub const NUM_LAPS_ANALYSED: usize = 10;

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum LapError {
    /// The original raises `ZeroDivisionError`: two finish-line passes with no sample in between.
    #[error("lap completed with no lateral-error samples")]
    NoDatapoints,
}

/// One stored trajectory sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OdomPoint {
    pub x: f64,
    pub y: f64,
    pub d: f64,
    pub dist_to_boundary: f64,
}

/// What the original's `lap_marker` markers show for a finished lap.
#[derive(Debug, Clone, PartialEq)]
pub struct LapMarkers {
    pub trajectory: Vec<OdomPoint>,
    /// Point of least distance to the boundary (`Min boundary: ..`), if any points were stored.
    pub min_boundary: Option<OdomPoint>,
    /// Point of largest `|d|` (`Max d: ..`), if any points were stored.
    pub max_d: Option<OdomPoint>,
}

/// What one lap completion publishes and logs.
#[derive(Debug, Clone, PartialEq)]
pub struct LapEvent {
    pub lap: LapData,
    /// `min_car_distance_to_boundary`, from the second completed lap on.
    pub min_distance: Option<f64>,
    pub markers: Option<LapMarkers>,
    /// Lines appended to the log file, in order.
    pub log_lines: Vec<String>,
    /// `lap_data_vis` text; `None` before the first `/state_marker`, as the original skips it.
    pub text_marker: Option<String>,
}

/// Behaviour fixes, all off by default.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LapAnalyserParams {
    /// Start the error accumulators at the first finish-line pass, as every later pass does, so
    /// lap 1 excludes what came before it and a pair of consecutive wraps does not divide by zero
    /// (`lap_analyser.py:145`, `:228`).
    pub fix_lap_accumulators: bool,
}

#[derive(Debug, Clone)]
pub struct LapAnalyser {
    params: LapAnalyserParams,
    wp: Option<Vec<[f64; 3]>>,
    vis_pos_set: bool,
    latest_xy: Option<(f64, f64)>,
    odom_points: Vec<OdomPoint>,
    car_distance_to_boundary: Vec<f64>,
    lap_start_ns: i64,
    last_s: f64,
    accumulated_error: f64,
    max_error: f64,
    n_datapoints: u64,
    lap_count: i32,
    lap_time_acc: VecDeque<f64>,
    lat_err_acc: VecDeque<f64>,
    max_lat_err_acc: VecDeque<f64>,
}

fn push_cap(q: &mut VecDeque<f64>, v: f64) {
    if q.len() == NUM_LAPS_ANALYSED {
        q.pop_front();
    }
    q.push_back(v);
}

fn stats_line(label: &str, q: &VecDeque<f64>) -> String {
    let v: Vec<f64> = q.iter().copied().collect();
    format!(
        "{label} over the past {NUM_LAPS_ANALYSED} laps: Mean: {:.4}, Std: {:.4}",
        mean(&v),
        std(&v)
    )
}

impl LapAnalyser {
    pub fn new(now_ns: i64) -> Self {
        Self::with_params(now_ns, LapAnalyserParams::default())
    }

    pub fn with_params(now_ns: i64, params: LapAnalyserParams) -> Self {
        Self {
            params,
            wp: None,
            vis_pos_set: false,
            latest_xy: None,
            odom_points: Vec::new(),
            car_distance_to_boundary: Vec::new(),
            lap_start_ns: now_ns,
            last_s: 0.0,
            accumulated_error: 0.0,
            max_error: 0.0,
            n_datapoints: 0,
            lap_count: -1,
            lap_time_acc: VecDeque::with_capacity(NUM_LAPS_ANALYSED),
            lat_err_acc: VecDeque::with_capacity(NUM_LAPS_ANALYSED),
            max_lat_err_acc: VecDeque::with_capacity(NUM_LAPS_ANALYSED),
        }
    }

    pub fn lap_count(&self) -> i32 {
        self.lap_count
    }

    /// `/state_marker`: only latches that the text marker can be placed.
    pub fn on_state_marker(&mut self) {
        self.vis_pos_set = true;
    }

    /// `/global_waypoints`: the first message wins, later ones are ignored.
    pub fn on_waypoints(&mut self, wpnts: &[Wpnt]) {
        if self.wp.is_none() {
            self.wp = Some(wpnts.iter().map(|w| [w.s_m, w.d_right, w.d_left]).collect());
        }
    }

    /// `/car_state/odom`.
    pub fn on_odom_xy(&mut self, x: f64, y: f64) {
        self.latest_xy = Some((x, y));
    }

    /// `/lap_analyser/start`.
    pub fn on_start_log(&mut self) {
        self.accumulated_error = 0.0;
        self.max_error = 0.0;
        self.lap_count = -1;
        self.n_datapoints = 0;
    }

    /// `/car_state/odom_frenet`. `Ok(None)` when no lap finished. Empty waypoints are ignored like
    /// missing ones; the original raises on them.
    pub fn on_frenet_odom(
        &mut self,
        s: f64,
        d: f64,
        now_ns: i64,
        tele: &mut dyn Telemetry,
    ) -> Result<Option<LapEvent>, LapError> {
        if self.wp.as_ref().is_none_or(Vec::is_empty) {
            return Ok(None);
        }
        let mut event = None;
        if self.last_s - s > 1.0 {
            if self.lap_count == -1 {
                self.lap_start_ns = now_ns;
                self.lap_count = 0;
                if self.params.fix_lap_accumulators {
                    self.max_error = d.abs();
                    self.accumulated_error = d.abs();
                    self.n_datapoints = 1;
                }
            } else {
                self.lap_count += 1;
                let mut ev = self.lap_info(now_ns, tele)?;
                if self.lap_count >= 2 {
                    // np.min propagates NaN. The list always has this lap's samples: it is refilled below.
                    let min = if self.car_distance_to_boundary.iter().any(|v| v.is_nan()) {
                        f64::NAN
                    } else {
                        self.car_distance_to_boundary
                            .iter()
                            .copied()
                            .fold(f64::INFINITY, f64::min)
                    };
                    ev.min_distance = Some(min);
                    tele.log("lap/min_dist_to_boundary", min);
                    ev.markers = Some(self.lap_markers());
                }
                self.odom_points.clear();
                self.car_distance_to_boundary.clear();
                self.lap_start_ns = now_ns;
                self.max_error = d.abs();
                self.accumulated_error = d.abs();
                self.n_datapoints = 1;
                if self.lap_count > 0 && (self.lap_count as usize).is_multiple_of(NUM_LAPS_ANALYSED)
                {
                    ev.log_lines
                        .push(stats_line("Lap time", &self.lap_time_acc));
                    ev.log_lines
                        .push(stats_line("Avg Lat Error", &self.lat_err_acc));
                    ev.log_lines
                        .push(stats_line("Max Lat Error", &self.max_lat_err_acc));
                }
                event = Some(ev);
            }
        } else {
            self.accumulated_error += d.abs();
            self.n_datapoints += 1;
            if self.max_error < d.abs() {
                self.max_error = d.abs();
            }
        }
        self.last_s = s;

        let dist = self.distance_at(s, d);
        self.car_distance_to_boundary.push(dist);
        if let Some((x, y)) = self.latest_xy {
            self.odom_points.push(OdomPoint {
                x,
                y,
                d,
                dist_to_boundary: dist,
            });
        }
        Ok(event)
    }

    fn distance_at(&self, s: f64, d: f64) -> f64 {
        let Some(wp) = self.wp.as_deref() else {
            return f64::NAN;
        };
        let idx = unicorn_core::math::np_argmin(wp.iter().map(|w| (w[0] - s).abs())).unwrap_or(0);
        get_distance_to_boundary(d, wp[idx][2], wp[idx][1])
    }

    fn lap_info(&mut self, now_ns: i64, tele: &mut dyn Telemetry) -> Result<LapEvent, LapError> {
        if self.n_datapoints == 0 {
            return Err(LapError::NoDatapoints);
        }
        let lap_time = now_ns.saturating_sub(self.lap_start_ns) as f64 / 1e9;
        let lap = LapData {
            lap_count: self.lap_count,
            lap_time,
            average_lateral_error_to_global_waypoints: self.accumulated_error
                / self.n_datapoints as f64,
            max_lateral_error_to_global_waypoints: self.max_error,
        };
        push_cap(&mut self.lap_time_acc, lap.lap_time);
        push_cap(
            &mut self.lat_err_acc,
            lap.average_lateral_error_to_global_waypoints,
        );
        push_cap(
            &mut self.max_lat_err_acc,
            lap.max_lateral_error_to_global_waypoints,
        );
        tele.log("lap/time", lap.lap_time);
        tele.log("lap/count", f64::from(self.lap_count));
        tele.log(
            "lap/avg_lateral_error",
            lap.average_lateral_error_to_global_waypoints,
        );
        tele.log(
            "lap/max_lateral_error",
            lap.max_lateral_error_to_global_waypoints,
        );
        tele.event(&format!("lap {} completed: {lap_time:.3}s", self.lap_count));
        Ok(LapEvent {
            lap,
            min_distance: None,
            markers: None,
            log_lines: vec![format!("Lap #{}: {lap_time:.4}", self.lap_count)],
            text_marker: self
                .vis_pos_set
                .then(|| format!("Lap {:02} {lap_time:.3}s", self.lap_count)),
        })
    }

    fn lap_markers(&self) -> LapMarkers {
        let min_idx =
            unicorn_core::math::np_argmin(self.odom_points.iter().map(|p| p.dist_to_boundary));
        // np.argmax: first NaN wins, otherwise the first maximum.
        let max_idx = unicorn_core::math::np_argmin(self.odom_points.iter().map(|p| -p.d.abs()));
        LapMarkers {
            trajectory: self.odom_points.clone(),
            min_boundary: min_idx.map(|i| self.odom_points[i]),
            max_d: max_idx.map(|i| self.odom_points[i]),
        }
    }
}

/// `get_distance_to_boundary`.
pub fn get_distance_to_boundary(current_d: f64, d_left: f64, d_right: f64) -> f64 {
    let left = d_left - current_d;
    let right = d_right + current_d;
    if left > right {
        right
    } else {
        left
    }
}
