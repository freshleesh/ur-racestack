//! `DynamicObstaclePublisher` (`creating_autonomous_car/simulator/obstacle_publisher`). Publishes
//! the state marker `gym_bridge` listens to on `/dynamic_obstacle_state`.

use crate::msgs::{MarkerAction, StateMarker};
use crate::util::abs_argmin;
use std::f64::consts::{PI, TAU};
use std::path::Path;
use unicorn_core::math::py_mod;
use unicorn_pf::PfRng;

const MAX_AMPLITUDE_LIMIT: f64 = 0.5;

#[derive(Debug, Clone)]
pub struct DynamicObstacleParams {
    pub update_rate: f64,
    pub speed_scaler: f64,
    pub constant_speed: bool,
    pub starting_s: f64,
    pub obstacle_length_m: f64,
    pub obstacle_width_m: f64,
    pub map_name: String,
    pub trajectory_csv: String,
    pub reactive: bool,
    pub reactive_freq: f64,
}

impl Default for DynamicObstacleParams {
    fn default() -> Self {
        Self {
            update_rate: 20.0,
            speed_scaler: 1.0,
            constant_speed: false,
            starting_s: 0.0,
            obstacle_length_m: 0.65,
            obstacle_width_m: 0.35,
            map_name: "f".into(),
            trajectory_csv: "global_waypoints.csv".into(),
            reactive: false,
            reactive_freq: 0.3,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackPoint {
    pub x_m: f64,
    pub y_m: f64,
    pub s_m: f64,
    pub vx_mps: f64,
    pub heading: f64,
    pub w_right: f64,
    pub w_left: f64,
}

pub struct DynamicObstaclePublisher<R: PfRng> {
    pub params: DynamicObstacleParams,
    pub waypoints: Vec<TrackPoint>,
    pub current_s: f64,
    s_array: Vec<f64>,
    max_s: f64,
    looptime: f64,
    reactive_phase: f64,
    reactive_amplitude: f64,
    prev_d_perturbation: f64,
    rng: R,
}

impl<R: PfRng> DynamicObstaclePublisher<R> {
    /// `map_dir` is `<stack_master>/maps/<map_name>`. A missing CSV gives the dummy circle, an empty
    /// one no waypoints, like `load_trajectory_from_csv`.
    pub fn new(params: DynamicObstacleParams, map_dir: &Path, rng: R) -> Self {
        let path = map_dir.join(&params.trajectory_csv);
        let waypoints = match std::fs::read_to_string(&path) {
            Ok(text) => load_csv(&text, &params),
            Err(_) => dummy_centerline(&params),
        };
        Self::with_waypoints(params, waypoints, rng)
    }

    pub fn with_waypoints(
        params: DynamicObstacleParams,
        waypoints: Vec<TrackPoint>,
        rng: R,
    ) -> Self {
        let s_array: Vec<f64> = waypoints.iter().map(|w| w.s_m).collect();
        let max_s = s_array.last().copied().unwrap_or(0.0);
        Self {
            current_s: params.starting_s,
            looptime: 1.0 / params.update_rate,
            s_array,
            max_s,
            reactive_phase: 0.0,
            reactive_amplitude: 0.0,
            prev_d_perturbation: 0.0,
            params,
            waypoints,
            rng,
        }
    }

    /// `get_obstacle_state`: `(x, y, heading, speed)`.
    pub fn get_obstacle_state(&mut self) -> Option<(f64, f64, f64, f64)> {
        let idx = abs_argmin(&self.s_array, self.current_s)?;
        let w = self.waypoints[idx];
        let (mut x, mut y, mut heading) = (w.x_m, w.y_m, w.heading);
        if self.params.reactive {
            let inc = 2.0 * PI * self.params.reactive_freq * self.looptime;
            let mut new_phase = self.reactive_phase + inc;
            if new_phase >= 2.0 * PI {
                let max_amp = w.w_left.min(w.w_right).min(MAX_AMPLITUDE_LIMIT);
                let lo = 0.3 * max_amp;
                self.reactive_amplitude = lo + (max_amp - lo) * self.rng.uniform();
                new_phase %= TAU;
            }
            self.reactive_phase = new_phase;
            let d = self.reactive_amplitude * self.reactive_phase.sin();
            x += d * -heading.sin();
            y += d * heading.cos();
            let d_dot = (d - self.prev_d_perturbation) / self.looptime;
            self.prev_d_perturbation = d;
            if w.vx_mps > 0.1 {
                heading += d_dot.atan2(w.vx_mps);
            }
        }
        Some((x, y, heading, w.vx_mps))
    }

    /// `timer_callback`: the `/dynamic_obstacle_state` marker, advancing along the path.
    pub fn step(&mut self) -> Option<StateMarker> {
        let (x, y, heading, speed) = self.get_obstacle_state()?;
        let m = StateMarker {
            action: MarkerAction::Add,
            id: 0,
            x,
            y,
            qz: (heading / 2.0).sin(),
            qw: (heading / 2.0).cos(),
            scale_x: self.params.obstacle_length_m,
            scale_y: self.params.obstacle_width_m,
        };
        self.current_s = py_mod(self.current_s + speed * self.looptime, self.max_s);
        Some(m)
    }

    /// `destroy_node`: the marker that makes `gym_bridge` drop the obstacle.
    pub fn shutdown_marker(&self) -> StateMarker {
        StateMarker {
            action: MarkerAction::Delete,
            ..Default::default()
        }
    }
}

/// `load_trajectory_from_csv` with `csv.DictReader` semantics. An unparsable file gives no waypoints.
pub fn load_csv(text: &str, p: &DynamicObstacleParams) -> Vec<TrackPoint> {
    let mut lines = text.lines();
    let Some(head) = lines.next() else {
        return Vec::new();
    };
    let header: Vec<&str> = head.split(',').collect();
    let col = |name: &str| header.iter().position(|h| *h == name);
    let (Some(xi), Some(yi)) = (col("x_m"), col("y_m")) else {
        return Vec::new();
    };
    let (vi, hi, ri, li) = (
        col("vx_mps"),
        col("heading"),
        col("w_tr_right_m"),
        col("w_tr_left_m"),
    );
    let mut rows: Vec<Vec<f64>> = Vec::new();
    for line in lines.filter(|l| !l.is_empty()) {
        let parsed: Result<Vec<f64>, _> =
            line.split(',').map(|c| c.trim().parse::<f64>()).collect();
        match parsed {
            Ok(v) if v.len() >= header.len() => rows.push(v),
            _ => return Vec::new(),
        }
    }
    let n = rows.len();
    if n == 0 {
        return Vec::new();
    }
    let x: Vec<f64> = rows.iter().map(|r| r[xi]).collect();
    let y: Vec<f64> = rows.iter().map(|r| r[yi]).collect();
    // np.diff(x, prepend=x[0]): the first step is zero.
    let mut s = Vec::with_capacity(n);
    let mut acc = 0.0;
    for i in 0..n {
        let (dx, dy) = if i == 0 {
            (0.0, 0.0)
        } else {
            (x[i] - x[i - 1], y[i] - y[i - 1])
        };
        acc += (dx * dx + dy * dy).sqrt();
        s.push(acc);
    }
    (0..n)
        .map(|i| {
            let base = vi.map_or(1.0, |c| rows[i][c]);
            let j = (i + 1) % n;
            TrackPoint {
                x_m: x[i],
                y_m: y[i],
                s_m: s[i],
                vx_mps: if p.constant_speed {
                    p.speed_scaler
                } else {
                    base * p.speed_scaler
                },
                heading: hi.map_or_else(|| (y[j] - y[i]).atan2(x[j] - x[i]), |c| rows[i][c]),
                w_right: ri.map_or(0.5, |c| rows[i][c]),
                w_left: li.map_or(0.5, |c| rows[i][c]),
            }
        })
        .collect()
}

/// `create_dummy_centerline`: a circle of radius 5 m.
pub fn dummy_centerline(p: &DynamicObstacleParams) -> Vec<TrackPoint> {
    let n = 100usize;
    let theta: Vec<f64> = (0..n).map(|i| i as f64 * (TAU / n as f64)).collect();
    let x: Vec<f64> = theta.iter().map(|t| 5.0 * t.cos()).collect();
    let y: Vec<f64> = theta.iter().map(|t| 5.0 * t.sin()).collect();
    let mut acc = 0.0;
    (0..n)
        .map(|i| {
            let k = (i + n - 1) % n;
            let (dx, dy) = (x[i] - x[k], y[i] - y[k]);
            acc += (dx * dx + dy * dy).sqrt();
            TrackPoint {
                x_m: x[i],
                y_m: y[i],
                s_m: acc,
                vx_mps: 2.0 * p.speed_scaler,
                heading: theta[i] + PI / 2.0,
                w_right: 0.5,
                w_left: 0.5,
            }
        })
        .collect()
}
