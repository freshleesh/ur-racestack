//! L1 / pure-pursuit racing controller (`controller/combined/src/Controller.py`).

use serde::Deserialize;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use unicorn_core::math::{
    nearest_point, np_clip, np_mean, py_max, py_mod, search_sorted_left, wrap_angle,
};
use unicorn_core::{FrenetConverter, Wpnt};

/// Behaviour state from the state machine. The controller only distinguishes these.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Start,
    Trailing,
    Overtake,
    Other,
}

impl State {
    pub fn from_name(name: &str) -> Self {
        match name {
            "START" => Self::Start,
            "TRAILING" => Self::Trailing,
            "OVERTAKE" => Self::Overtake,
            _ => Self::Other,
        }
    }
}

/// Tunables from `stack_master/config/controller.yaml`.
#[derive(Debug, Clone, Deserialize)]
#[allow(non_snake_case)]
pub struct L1Params {
    pub t_clip_min: f64,
    pub t_clip_max: f64,
    pub m_l1: f64,
    pub q_l1: f64,
    pub speed_lookahead: f64,
    pub lat_err_coeff: f64,
    pub acc_scaler_for_steer: f64,
    pub dec_scaler_for_steer: f64,
    pub start_scale_speed: f64,
    pub end_scale_speed: f64,
    pub downscale_factor: f64,
    pub speed_lookahead_for_steer: f64,
    pub trailing_gap: f64,
    pub trailing_vel_gain: f64,
    pub trailing_p_gain: f64,
    pub trailing_i_gain: f64,
    pub trailing_d_gain: f64,
    pub blind_trailing_speed: f64,
    pub curvature_factor: f64,
    pub speed_factor_for_lat_err: f64,
    pub speed_factor_for_curvature: f64,
    pub KP: f64,
    pub KI: f64,
    pub KD: f64,
    pub heading_error_thres: f64,
    pub steer_gain_for_speed: f64,
    pub future_constant: f64,
    pub AEB_thres: f64,
    pub speed_diff_thres: f64,
    pub start_speed: f64,
    pub start_curvature_factor: f64,
    #[serde(default = "default_wheelbase")]
    pub wheelbase: f64,
    #[serde(default = "default_loop_rate")]
    pub loop_rate: f64,
    /// Limits how fast the speed command may fall, to [`Self::l1_brake_rate_limit`]. On the single
    /// track model hard braking makes the yaw mode unstable; see `unicorn-stack-race.md`, section 7.
    #[serde(default)]
    pub fix_l1_brake_rate: bool,
    /// m/s^2.
    #[serde(default = "default_brake_rate_limit")]
    pub l1_brake_rate_limit: f64,
    /// Limits steering so that `v^2 tan(steer) / wheelbase` stays within
    /// [`Self::l1_lat_accel_limit`].
    #[serde(default)]
    pub fix_l1_lateral_limit: bool,
    /// m/s^2.
    #[serde(default = "default_lat_accel_limit")]
    pub l1_lat_accel_limit: f64,
    /// Keeps the L1 distance at or above `speed * l1_min_lookahead_time`, so the curvature term
    /// cannot collapse it to `t_clip_min` at speed.
    #[serde(default)]
    pub fix_l1_min_lookahead: bool,
    /// Seconds.
    #[serde(default = "default_min_lookahead_time")]
    pub l1_min_lookahead_time: f64,
}

fn default_brake_rate_limit() -> f64 {
    4.0
}

/// `mu * g` of `stack_master/config/SIM/dynamics.yaml`.
fn default_lat_accel_limit() -> f64 {
    10.3
}

fn default_min_lookahead_time() -> f64 {
    0.3
}

fn default_wheelbase() -> f64 {
    0.321
}

fn default_loop_rate() -> f64 {
    50.0
}

#[derive(Debug, thiserror::Error)]
pub enum ParamError {
    #[error("bad controller yaml: {0}")]
    Yaml(#[from] serde_yaml::Error),
    #[error("yaml has no controller_manager.ros__parameters section")]
    MissingSection,
}

impl L1Params {
    /// Parses a ROS 2 parameter file with a `controller_manager.ros__parameters` section.
    pub fn from_ros_yaml(text: &str) -> Result<Self, ParamError> {
        let doc: serde_yaml::Value = serde_yaml::from_str(text)?;
        let section = doc
            .get("controller_manager")
            .and_then(|c| c.get("ros__parameters"))
            .ok_or(ParamError::MissingSection)?;
        Ok(serde_yaml::from_value(section.clone())?)
    }
}

/// Row of the controller's waypoint array (columns of `waypoint_array_in_map`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LocalWaypoint {
    pub x: f64,
    pub y: f64,
    pub speed: f64,
    pub share: f64,
    pub s: f64,
    pub kappa: f64,
    pub psi: f64,
    pub ax: f64,
    pub d: f64,
}

impl From<&Wpnt> for LocalWaypoint {
    /// Same conversion as `ControllerManager.behavior_cb`.
    fn from(w: &Wpnt) -> Self {
        let width = w.d_right + w.d_left;
        Self {
            x: w.x_m,
            y: w.y_m,
            speed: w.vx_mps,
            share: if width != 0.0 {
                w.d_left.min(w.d_right) / width
            } else {
                0.0
            },
            s: w.s_m,
            kappa: w.kappa_radpm,
            psi: w.psi_rad,
            ax: w.ax_mps2,
            d: w.d_m,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Opponent {
    pub s: f64,
    pub d: f64,
    pub vs: f64,
    pub is_static: bool,
    pub is_visible: bool,
}

pub struct ControlInput<'a> {
    pub state: State,
    /// `[x, y, yaw]` in the map frame.
    pub pose: [f64; 3],
    pub waypoints: &'a [LocalWaypoint],
    pub speed_now: f64,
    pub yaw_rate: f64,
    pub opponent: Option<Opponent>,
    /// `[s, d, vs, vd]`
    pub frenet: [f64; 4],
    /// Last ten longitudinal acceleration samples.
    pub acc_now: [f64; 10],
    pub track_length: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct ControlOutput {
    pub speed: f64,
    pub steering_angle: f64,
    pub l1_point: [f64; 2],
    pub l1_distance: f64,
    pub idx_nearest_waypoint: usize,
    pub curvature_waypoints: f64,
    pub future_position: [f64; 3],
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ControlError {
    #[error("no waypoints to follow")]
    NoWaypoints,
}

/// Non-fatal conditions, reported for logging instead of logging from inside the algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Warnings {
    pub non_finite_speed: bool,
    pub non_finite_steer: bool,
    pub zero_l1_vector: bool,
}

pub struct L1Controller {
    pub params: L1Params,
    converter: FrenetConverter,

    curr_steering_angle: f64,
    current_steer_command: f64,
    last_valid_speed: f64,
    /// Last speed command out, for `fix_l1_brake_rate`.
    last_speed_out: Option<f64>,
    curvature_waypoints: f64,
    i_gap: f64,
    /// Set by a `/save_start_traj` message; see [`Self::request_boost`].
    boost_mode: bool,
    cur_state_speed: f64,
    filtered_heading_error: Option<f64>,
    prev_heading_error: Option<f64>,
    heading_error_integral: f64,
    pub warnings: Warnings,
}

impl L1Controller {
    pub fn new(params: L1Params, converter: FrenetConverter) -> Self {
        let cur_state_speed = params.start_speed;
        Self {
            params,
            converter,
            curr_steering_angle: 0.0,
            current_steer_command: 0.0,
            last_valid_speed: 0.0,
            last_speed_out: None,
            curvature_waypoints: 0.0,
            i_gap: 0.0,
            boost_mode: false,
            cur_state_speed,
            filtered_heading_error: None,
            prev_heading_error: None,
            heading_error_integral: 0.0,
            warnings: Warnings::default(),
        }
    }

    /// Enables launch boost for the START state.
    pub fn request_boost(&mut self) {
        self.boost_mode = true;
        self.cur_state_speed = self.params.start_speed;
    }

    pub fn step(&mut self, input: &ControlInput) -> Result<ControlOutput, ControlError> {
        let wps = input.waypoints;
        if wps.is_empty() {
            return Err(ControlError::NoWaypoints);
        }
        self.warnings = Warnings::default();

        let p = input.pose;
        let (yaw, speed_now) = (p[2], input.speed_now);
        let v = [yaw.cos() * speed_now, yaw.sin() * speed_now];
        let future = self.future_position(p, speed_now);

        let idx_nearest = nearest(p[0], p[1], wps);

        if wps.len() - idx_nearest > 2 {
            let lo = (idx_nearest + 10).min(wps.len());
            let hi = (idx_nearest + 20).min(wps.len());
            let kappas: Vec<f64> = wps[lo..hi].iter().map(|w| w.kappa.abs()).collect();
            // An empty window gives NaN and is caught by the safety nets below,
            // exactly as in the original.
            self.curvature_waypoints = np_mean(&kappas);
        }

        let (lat_e_norm, lat_err) = self.future_lateral_error(future, wps);

        // Longitudinal control.
        let mut speed_cmd = self.speed_command(input, v, lat_e_norm);
        speed_cmd = self.speed_adjust_heading(speed_cmd, yaw, wps[idx_nearest].psi);

        let speed = if speed_cmd.is_finite() {
            let s = py_max(speed_cmd, 0.0);
            self.last_valid_speed = s;
            s
        } else {
            self.warnings.non_finite_speed = true;
            self.last_valid_speed
        };

        // Lateral control.
        let idx_future = nearest(future[0], future[1], wps);
        let l1_distance = self.l1_distance(input.state, speed_now, speed_cmd, lat_err);
        let l1_point = waypoint_at_distance(l1_distance, wps, idx_future);

        let mut steering = self.steering(
            input,
            l1_point,
            l1_distance,
            yaw,
            lat_e_norm,
            lat_err,
            v,
            future,
        );
        self.current_steer_command = steering;
        if !steering.is_finite() {
            self.warnings.non_finite_steer = true;
            steering = self.curr_steering_angle;
            self.current_steer_command = steering;
        }

        let nearest_wp = &wps[idx_nearest];
        let dist = ((p[0] - nearest_wp.x).powi(2) + (p[1] - nearest_wp.y).powi(2)).sqrt();
        let mut speed = if dist >= self.params.AEB_thres {
            2.0
        } else {
            speed
        };
        if self.params.fix_l1_brake_rate {
            // Includes the AEB_thres slowdown: that is the same hard braking.
            if let Some(last) = self.last_speed_out {
                let floor = last - self.params.l1_brake_rate_limit / self.params.loop_rate;
                speed = py_max(speed, floor);
            }
            self.last_speed_out = Some(speed);
        }

        Ok(ControlOutput {
            speed,
            steering_angle: steering,
            l1_point,
            l1_distance,
            idx_nearest_waypoint: idx_nearest,
            curvature_waypoints: self.curvature_waypoints,
            future_position: future,
        })
    }

    fn future_position(&self, pose: [f64; 3], v: f64) -> [f64; 3] {
        let t = self.params.future_constant;
        let total = self.params.wheelbase;
        let (lf, lr) = (0.52 * total, 0.48 * total);
        let beta = ((lr / (lf + lr)) * self.current_steer_command.tan()).atan();
        // The original also computes an IMU-based slip and heading but weights them at
        // zero, so they do not affect the result and are not computed here.
        let psi = pose[2] + (v / (lf + lr)) * beta.sin() * t;
        [
            pose[0] + v * (pose[2] + beta).cos() * t,
            pose[1] + v * (pose[2] + beta).sin() * t,
            psi.sin().atan2(psi.cos()),
        ]
    }

    fn future_lateral_error(&self, future: [f64; 3], wps: &[LocalWaypoint]) -> (f64, f64) {
        let idx = nearest(future[0], future[1], wps);
        let (_, d) = self.converter.get_frenet(future[0], future[1]);
        let err = d.abs() - wps[idx].d.abs();
        (np_clip(err, 0.0, 1.0), err)
    }

    fn speed_command(&mut self, input: &ControlInput, v: [f64; 2], lat_e_norm: f64) -> f64 {
        let p = &self.params;
        let wps = input.waypoints;
        let la = p.speed_lookahead;
        let idx = nearest(input.pose[0] + v[0] * la, input.pose[1] + v[1] * la, wps);
        let mut global_speed = wps[(idx + 2).min(wps.len() - 1)].speed;
        let cur_speed = input.speed_now.max(0.0);

        if input.state == State::Start && self.boost_mode && wps[0].ax > 0.0 {
            if global_speed - cur_speed > 0.0 {
                global_speed = p.start_speed;
            } else if self.cur_state_speed - cur_speed > 0.0 {
                self.cur_state_speed -= p.speed_diff_thres * (self.cur_state_speed - cur_speed);
                global_speed = self.cur_state_speed;
            } else {
                self.boost_mode = false;
            }
        } else {
            self.boost_mode = false;
        }

        let cmd = match (input.state, input.opponent) {
            (State::Trailing, Some(opp)) => self.trailing(input, opp, global_speed),
            _ => {
                self.i_gap = 0.0;
                global_speed
            }
        };
        self.speed_adjust_lat_err(cmd, lat_e_norm)
    }

    fn trailing(&mut self, input: &ControlInput, opp: Opponent, global_speed: f64) -> f64 {
        let p = &self.params;
        let gap = py_mod(opp.s - input.frenet[0], input.track_length);
        let gap_should = p.trailing_vel_gain * input.speed_now + p.trailing_gap;
        let gap_error = gap_should - gap;
        let v_diff = input.frenet[2] - opp.vs;
        self.i_gap = np_clip(self.i_gap + gap_error / p.loop_rate, -10.0, 10.0);
        let cmd = np_clip(
            opp.vs
                - gap_error * p.trailing_p_gain
                - self.i_gap * p.trailing_i_gain
                - v_diff * p.trailing_d_gain,
            0.0,
            global_speed,
        );
        if !opp.is_visible && gap > gap_should {
            py_max(p.blind_trailing_speed, cmd)
        } else {
            cmd
        }
    }

    fn speed_adjust_lat_err(&self, speed: f64, lat_e_norm: f64) -> f64 {
        let p = &self.params;
        let norm = lat_e_norm * p.speed_factor_for_lat_err;
        let curv = np_clip(2.0 * (self.curvature_waypoints / 0.8) - 2.0, 0.0, 1.0)
            * p.speed_factor_for_curvature;
        speed * (1.0 - p.lat_err_coeff + p.lat_err_coeff * (-norm * curv).exp())
    }

    fn speed_adjust_heading(&self, speed: f64, heading: f64, map_heading: f64) -> f64 {
        let diff = (heading - map_heading).abs();
        let error = if diff > PI { TAU - diff } else { diff };
        if error < self.params.heading_error_thres * PI / 180.0 {
            speed
        } else if error < FRAC_PI_2 {
            speed * (1.0 - 0.5 * error / FRAC_PI_2)
        } else {
            speed * 0.5
        }
    }

    fn l1_distance(&self, state: State, speed_now: f64, speed_cmd: f64, lat_err: f64) -> f64 {
        let p = &self.params;
        let speed_scaler = if speed_now < 2.0 {
            p.m_l1 * np_clip(speed_cmd, speed_now - 1.0, speed_now + 1.0)
        } else {
            p.m_l1 * speed_now
        };
        let curvature_scaler = if state == State::Start {
            p.start_curvature_factor * self.curvature_waypoints
        } else {
            p.curvature_factor * self.curvature_waypoints * speed_now * speed_now
        };
        let mut lower = py_max(p.t_clip_min, std::f64::consts::SQRT_2 * lat_err);
        if p.fix_l1_min_lookahead {
            lower = py_max(lower, speed_now * p.l1_min_lookahead_time);
        }
        np_clip(
            speed_scaler - curvature_scaler + p.q_l1,
            lower,
            p.t_clip_max,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn steering(
        &mut self,
        input: &ControlInput,
        l1_point: [f64; 2],
        l1_distance: f64,
        yaw: f64,
        lat_e_norm: f64,
        lat_err: f64,
        v: [f64; 2],
        future: [f64; 3],
    ) -> f64 {
        let speed_now = input.speed_now;
        let wps = input.waypoints;
        let speed_for_lu = if input.state == State::Trailing && input.opponent.is_some() {
            speed_now
        } else {
            let t = self.params.speed_lookahead_for_steer;
            wps[nearest(future[0] + v[0] * t, future[1] + v[1] * t, wps)].speed
        };
        let speed_for_lu = self.speed_adjust_lat_err(speed_for_lu, lat_e_norm);

        let l1_vec = [l1_point[0] - future[0], l1_point[1] - future[1]];
        let l1_norm = l1_vec[0].hypot(l1_vec[1]);
        let eta = if l1_norm < 1e-6 {
            self.warnings.zero_l1_vector = true;
            0.0
        } else {
            let sin_eta = (-yaw.sin() * l1_vec[0] + yaw.cos() * l1_vec[1]) / l1_norm;
            np_clip(sin_eta, -1.0, 1.0).asin()
        };

        let wheelbase = self.params.wheelbase;
        let mut steer = (2.0 * wheelbase * eta.sin() / l1_distance).atan();
        steer += self.heading_correction(l1_vec, yaw, speed_now, input.state);
        steer = self.acc_scaling(steer, input);
        steer = self.speed_steer_scaling(steer, speed_for_lu);
        steer *= np_clip(
            1.0 + speed_now / 10.0,
            1.0,
            self.params.steer_gain_for_speed,
        );
        steer *= (std::f64::consts::LN_2 * lat_err).exp();
        if self.params.fix_l1_lateral_limit {
            let v = speed_now.abs().max(1.0);
            let limit = (self.params.l1_lat_accel_limit * wheelbase / (v * v)).atan();
            steer = np_clip(steer, -limit, limit);
        }

        // Limit rate, then range.
        let threshold = 0.4;
        steer = np_clip(
            steer,
            self.curr_steering_angle - threshold,
            self.curr_steering_angle + threshold,
        );
        steer = np_clip(steer, -0.53, 0.53);
        if steer.is_finite() {
            self.curr_steering_angle = steer;
        }
        steer
    }

    fn heading_correction(&mut self, l1_vec: [f64; 2], yaw: f64, speed: f64, state: State) -> f64 {
        const ALPHA: f64 = 0.1;
        const V_THRESHOLD: f64 = 15.0;
        let dt = 1.0 / self.params.loop_rate;
        let error = wrap_angle(l1_vec[1].atan2(l1_vec[0]) - yaw);

        let filtered = ALPHA * error + (1.0 - ALPHA) * self.filtered_heading_error.unwrap_or(error);
        self.filtered_heading_error = Some(filtered);

        let mut gain = if speed < V_THRESHOLD {
            self.params.KP * (speed / V_THRESHOLD)
        } else {
            self.params.KP
        };
        if state == State::Overtake {
            gain *= 0.65;
        }

        let prev = self.prev_heading_error.unwrap_or(filtered);
        self.heading_error_integral += filtered * dt;
        let derivative = if dt > 0.0 {
            (filtered - prev) / dt
        } else {
            0.0
        };
        self.prev_heading_error = Some(filtered);

        gain * filtered + self.params.KI * self.heading_error_integral + self.params.KD * derivative
    }

    fn acc_scaling(&self, steer: f64, input: &ControlInput) -> f64 {
        let mean = np_mean(&input.acc_now);
        if mean >= 1.0 {
            steer * self.params.acc_scaler_for_steer
        } else if mean <= -3.0 {
            if input.state == State::Start {
                steer * 0.7
            } else {
                steer * self.params.dec_scaler_for_steer
            }
        } else {
            steer
        }
    }

    fn speed_steer_scaling(&self, steer: f64, speed: f64) -> f64 {
        let p = &self.params;
        let diff = py_max(0.1, p.end_scale_speed - p.start_scale_speed);
        steer * (1.0 - np_clip((speed - p.start_scale_speed) / diff, 0.0, 1.0) * p.downscale_factor)
    }
}

fn nearest(x: f64, y: f64, wps: &[LocalWaypoint]) -> usize {
    nearest_point(x, y, wps.iter().map(|w| [w.x, w.y]))
        .expect("caller checked waypoints are non-empty")
}

/// Waypoint at `distance` of cumulative path length ahead of `start`.
fn waypoint_at_distance(distance: f64, wps: &[LocalWaypoint], start: usize) -> [f64; 2] {
    let ahead = &wps[start..];
    let mut cumulative = Vec::with_capacity(ahead.len().saturating_sub(1));
    let mut total = 0.0;
    for pair in ahead.windows(2) {
        total += (pair[1].x - pair[0].x).hypot(pair[1].y - pair[0].y);
        cumulative.push(total);
    }
    let i = search_sorted_left(&cumulative, distance).min(ahead.len() - 1);
    [ahead[i].x, ahead[i].y]
}
