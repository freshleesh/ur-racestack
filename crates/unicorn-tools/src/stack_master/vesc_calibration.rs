//! Active one-point VESC calibration (`stack_master/scripts/vesc_calibration_node.py`).
//!
//! The original runs the sequence on a thread with `time.sleep`. Here it is a state machine: call
//! [`VescCalibration::step`] with the current time at or after [`VescCalibration::next_wake`].
//! Service clients and parameter pushes belong to the node layer; the decisions they need are here.

use crate::numpy::{mean, polyfit, py_repr, unwrap};
use crate::pitwall::Telemetry;
use std::collections::VecDeque;
use unicorn_core::math::{py_max, py_min};

#[derive(Debug, Clone, PartialEq)]
pub struct VescCalibParams {
    pub wheelbase: f64,
    pub path_max_len: usize,
    pub cur_speed_to_erpm_gain: f64,
    pub cur_speed_to_erpm_offset: f64,
    pub cur_steering_angle_to_servo_gain: f64,
    pub cur_steering_angle_to_servo_offset: f64,
    pub cmd_speed: f64,
    pub cmd_steer: f64,
    pub steer_zero_tol: f64,
    pub settle_time: f64,
    pub settle_timeout: f64,
    pub steady_window: f64,
    pub steady_band: f64,
    pub measure_time: f64,
    pub pause_time: f64,
    pub ramp_time: f64,
    pub cmd_rate: f64,
    pub min_speed: f64,
    pub max_abs_speed: f64,
    pub max_abs_steer: f64,
    pub manual_enable: bool,
    pub joy_autostart_enable: bool,
    pub joy_autostart_button: i64,
    pub joy_abort_button: i64,
    /// Zero the command at once on a joystick abort, and treat a NaN setpoint as zero rather than
    /// `+cap` (`vesc_calibration_node.py:423`, `:441`). Default false.
    pub fix_calibration_abort: bool,
}

impl Default for VescCalibParams {
    fn default() -> Self {
        Self {
            wheelbase: 0.33,
            path_max_len: 3000,
            cur_speed_to_erpm_gain: 3117.0,
            cur_speed_to_erpm_offset: 0.0,
            cur_steering_angle_to_servo_gain: 0.7579,
            cur_steering_angle_to_servo_offset: 0.4264,
            cmd_speed: 1.5,
            cmd_steer: 0.0,
            steer_zero_tol: 0.02,
            settle_time: 1.0,
            settle_timeout: 4.0,
            steady_window: 0.6,
            steady_band: 0.10,
            measure_time: 1.5,
            pause_time: 1.0,
            ramp_time: 0.5,
            cmd_rate: 50.0,
            min_speed: 0.05,
            max_abs_speed: 3.0,
            max_abs_steer: 0.4,
            manual_enable: false,
            joy_autostart_enable: true,
            joy_autostart_button: 5,
            joy_abort_button: 4,
            fix_calibration_abort: false,
        }
    }
}

/// The four gains the VESC nodes share.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VescGains {
    pub speed_to_erpm_gain: f64,
    pub speed_to_erpm_offset: f64,
    pub steering_angle_to_servo_gain: f64,
    pub steering_angle_to_servo_offset: f64,
}

/// `_last_results`: a straight run fills `speed` and `servo_offset`, a turn fills `steering`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CalibResult {
    pub speed_to_erpm_gain: Option<f64>,
    pub steering_angle_to_servo_offset: Option<f64>,
    pub steering_angle_to_servo_gain: Option<f64>,
}

/// One pose appended to `~/expected_path` or `~/estimated_path`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathPose {
    pub stamp_ns: i64,
    pub x: f64,
    pub y: f64,
    pub qz: f64,
    pub qw: f64,
}

/// An odometry-derived path relative to its first pose in the session.
#[derive(Debug, Clone, Default)]
pub struct RelativePath {
    p0: Option<(f64, f64, f64)>,
    pub poses: VecDeque<PathPose>,
}

impl RelativePath {
    fn append(&mut self, stamp_ns: i64, x: f64, y: f64, yaw: f64, max_len: usize) {
        let (x0, y0, yaw0) = *self.p0.get_or_insert((x, y, yaw));
        let (dx, dy) = (x - x0, y - y0);
        let (c, s) = ((-yaw0).cos(), (-yaw0).sin());
        let ryaw = yaw - yaw0;
        self.poses.push_back(PathPose {
            stamp_ns,
            x: c * dx - s * dy,
            y: s * dx + c * dy,
            qz: (ryaw / 2.0).sin(),
            qw: (ryaw / 2.0).cos(),
        });
        while self.poses.len() > max_len {
            self.poses.pop_front();
        }
    }

    fn clear(&mut self) {
        self.p0 = None;
        self.poses.clear();
    }
}

/// `nav_msgs/Odometry` as this node reads it.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CalibOdom {
    pub stamp_ns: i64,
    pub x: f64,
    pub y: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

fn yaw_from_quat(o: &CalibOdom) -> f64 {
    (2.0 * (o.qw * o.qz + o.qx * o.qy)).atan2(1.0 - 2.0 * (o.qy * o.qy + o.qz * o.qz))
}

#[derive(Debug, Clone)]
enum Phase {
    Idle,
    Ramp {
        start: f64,
        target: f64,
        i: usize,
        steps: usize,
    },
    /// `_wait_steady`'s initial `settle_time` sleep.
    Settle,
    /// One trailing window of the plateau test. `win` holds the samples so far.
    Steady {
        t_start: f64,
        t0: f64,
        win: Vec<f64>,
    },
    Measure,
}

/// `_dir`: the direction a value must move.
pub fn direction(cur: f64, est: f64, tol: f64) -> &'static str {
    if (est - cur).abs() <= tol {
        "OK (no change)"
    } else if est > cur {
        "RAISE"
    } else {
        "LOWER"
    }
}

/// Python's `max(-cap, min(cap, x))`. A NaN `x` yields `+cap`, as in the original.
fn clamp_cap(x: f64, cap: f64) -> f64 {
    py_max(-cap, py_min(cap, x))
}

#[derive(Debug, Clone)]
pub struct VescCalibration {
    p: VescCalibParams,
    sp_speed: f64,
    sp_steer: f64,
    manual_enable: bool,
    cur: VescGains,
    cmd_speed: f64,
    cmd_steer: f64,
    last_v: f64,
    last_w: f64,
    collecting: bool,
    v_buf: Vec<f64>,
    w_buf: Vec<f64>,
    t_buf: Vec<f64>,
    yaw_buf: Vec<f64>,
    x_buf: Vec<f64>,
    y_buf: Vec<f64>,
    last_results: Option<CalibResult>,
    running: bool,
    abort: bool,
    prev_auto: bool,
    pub expected_path: RelativePath,
    pub estimated_path: RelativePath,
    phase: Phase,
    wake: f64,
    v_cmd: f64,
    d_cmd: f64,
    straight: bool,
}

impl VescCalibration {
    pub fn new(p: VescCalibParams) -> Self {
        Self {
            sp_speed: p.cmd_speed,
            sp_steer: p.cmd_steer,
            manual_enable: p.manual_enable,
            cur: VescGains {
                speed_to_erpm_gain: p.cur_speed_to_erpm_gain,
                speed_to_erpm_offset: p.cur_speed_to_erpm_offset,
                steering_angle_to_servo_gain: p.cur_steering_angle_to_servo_gain,
                steering_angle_to_servo_offset: p.cur_steering_angle_to_servo_offset,
            },
            p,
            cmd_speed: 0.0,
            cmd_steer: 0.0,
            last_v: 0.0,
            last_w: 0.0,
            collecting: false,
            v_buf: Vec::new(),
            w_buf: Vec::new(),
            t_buf: Vec::new(),
            yaw_buf: Vec::new(),
            x_buf: Vec::new(),
            y_buf: Vec::new(),
            last_results: None,
            running: false,
            abort: false,
            prev_auto: false,
            expected_path: RelativePath::default(),
            estimated_path: RelativePath::default(),
            phase: Phase::Idle,
            wake: f64::INFINITY,
            v_cmd: 0.0,
            d_cmd: 0.0,
            straight: true,
        }
    }

    pub fn running(&self) -> bool {
        self.running
    }

    pub fn current_gains(&self) -> VescGains {
        self.cur
    }

    pub fn last_results(&self) -> Option<CalibResult> {
        self.last_results
    }

    /// Restores a remembered result, as a saved session or a test would.
    pub fn set_last_results(&mut self, r: Option<CalibResult>) {
        self.last_results = r;
    }

    /// When the sequence next needs [`Self::step`]; infinite while idle.
    pub fn next_wake(&self) -> f64 {
        self.wake
    }

    /// `_on_set_params` for the live parameters.
    pub fn set_manual_enable(&mut self, on: bool) {
        self.manual_enable = on;
    }
    pub fn set_setpoint(&mut self, speed: f64, steer: f64) {
        self.sp_speed = speed;
        self.sp_steer = steer;
    }

    /// `_read_current_gains`: zero means "unset" for all but the speed offset, as `or` does there.
    pub fn apply_fetched_gains(&mut self, g: VescGains) {
        if g.speed_to_erpm_gain != 0.0 {
            self.cur.speed_to_erpm_gain = g.speed_to_erpm_gain;
        }
        self.cur.speed_to_erpm_offset = g.speed_to_erpm_offset;
        if g.steering_angle_to_servo_gain != 0.0 {
            self.cur.steering_angle_to_servo_gain = g.steering_angle_to_servo_gain;
        }
        if g.steering_angle_to_servo_offset != 0.0 {
            self.cur.steering_angle_to_servo_offset = g.steering_angle_to_servo_offset;
        }
    }

    /// `_save_config`'s direct assignment: unlike [`Self::apply_fetched_gains`], zero is a value.
    pub fn set_current_gains(&mut self, g: VescGains) {
        self.cur = g;
    }

    /// `_odom_cb`. `now` is wall time on the sequence's clock.
    pub fn on_odom(&mut self, msg: &CalibOdom, now: f64, tele: &mut dyn Telemetry) {
        let v = msg.vx.hypot(msg.vy).copysign(msg.vx);
        let yaw = yaw_from_quat(msg);
        self.last_v = v;
        self.last_w = msg.wz;
        if self.collecting {
            self.v_buf.push(v);
            self.w_buf.push(msg.wz);
            self.t_buf.push(now);
            self.yaw_buf.push(yaw);
            self.x_buf.push(msg.x);
            self.y_buf.push(msg.y);
        }
        tele.log("calib/v_meas", v);
        tele.log("calib/yaw_rate", msg.wz);
        if self.running {
            self.estimated_path
                .append(msg.stamp_ns, msg.x, msg.y, yaw, self.p.path_max_len);
        }
    }

    /// `_vesc_odom_cb`.
    pub fn on_vesc_odom(&mut self, msg: &CalibOdom) {
        if self.running {
            let yaw = yaw_from_quat(msg);
            self.expected_path
                .append(msg.stamp_ns, msg.x, msg.y, yaw, self.p.path_max_len);
        }
    }

    /// `_imu_cb`.
    pub fn on_imu(&self, yaw_rate: f64, tele: &mut dyn Telemetry) {
        tele.log("calib/imu_yaw_rate", yaw_rate);
    }

    /// `_joy_cb`.
    pub fn on_joy(&mut self, buttons: &[i32], now: f64, tele: &mut dyn Telemetry) {
        if !self.p.joy_autostart_enable {
            return;
        }
        let pressed = |idx: i64| {
            let i = if idx < 0 {
                idx + buttons.len() as i64
            } else {
                idx
            };
            usize::try_from(i)
                .ok()
                .and_then(|i| buttons.get(i))
                .is_some_and(|&b| b != 0)
        };
        let auto = pressed(self.p.joy_autostart_button);
        let human = pressed(self.p.joy_abort_button);
        if human && self.running {
            self.abort = true;
            if self.p.fix_calibration_abort {
                self.cmd_speed = 0.0;
                self.cmd_steer = 0.0;
            }
            tele.event("humandrive deadman - calibration aborted");
        }
        if auto && !self.prev_auto {
            self.start_sequence(now, tele);
        }
        self.prev_auto = auto;
    }

    /// `_cmd_tick`, at `cmd_rate`: `(speed, steering)` for the command topic.
    pub fn cmd_tick(&self, tele: &mut dyn Telemetry) -> (f64, f64) {
        let (speed, steer) = if self.running {
            (self.cmd_speed, self.cmd_steer)
        } else if self.manual_enable {
            (self.sp_speed, self.sp_steer)
        } else {
            (0.0, 0.0)
        };
        let speed = self.limit(speed, self.p.max_abs_speed);
        let steer = self.limit(steer, self.p.max_abs_steer);
        tele.log("calib/speed_cmd", speed);
        tele.log("calib/steer_cmd", steer);
        (speed, steer)
    }

    /// The original's clamp, with `fix_calibration_abort`'s handling of NaN.
    fn limit(&self, x: f64, cap: f64) -> f64 {
        if self.p.fix_calibration_abort && x.is_nan() {
            0.0
        } else {
            clamp_cap(x, cap)
        }
    }

    /// `~/stop`.
    pub fn on_stop(&mut self) {
        self.abort = true;
        self.cmd_speed = 0.0;
        self.cmd_steer = 0.0;
    }

    /// `~/reset`.
    pub fn on_reset(&mut self, tele: &mut dyn Telemetry) {
        self.last_results = None;
        self.reset_paths();
        tele.event("reset");
    }

    fn reset_paths(&mut self) {
        self.expected_path.clear();
        self.estimated_path.clear();
    }

    fn start_sequence(&mut self, now: f64, tele: &mut dyn Telemetry) {
        if self.running {
            return;
        }
        self.abort = false;
        self.reset_paths();
        tele.event("autodrive engaged - calibration started");
        // _run_sequence's first statements run on the new thread without sleeping.
        self.running = true;
        self.v_cmd = self.limit(self.sp_speed, self.p.max_abs_speed);
        self.d_cmd = self.limit(self.sp_steer, self.p.max_abs_steer);
        self.straight = self.d_cmd.abs() <= self.p.steer_zero_tol;
        tele.event(&format!(
            "point v={:.2} delta={:.3}",
            self.v_cmd, self.d_cmd
        ));
        self.cmd_steer = self.d_cmd;
        let steps = ((self.p.ramp_time * 50.0) as i64).max(1) as usize;
        self.phase = Phase::Ramp {
            start: self.cmd_speed,
            target: self.v_cmd,
            i: 0,
            steps,
        };
        self.wake = now;
        self.advance(now, tele);
    }

    /// Runs the sequence forward if its sleep has elapsed.
    pub fn step(&mut self, now: f64, tele: &mut dyn Telemetry) {
        if now >= self.wake {
            self.advance(now, tele);
        }
    }

    fn advance(&mut self, now: f64, tele: &mut dyn Telemetry) {
        match std::mem::replace(&mut self.phase, Phase::Idle) {
            Phase::Idle => self.wake = f64::INFINITY,
            Phase::Ramp {
                start,
                target,
                i,
                steps,
            } => {
                if i >= steps || self.abort {
                    self.enter_settle(now);
                } else {
                    let i = i + 1;
                    self.cmd_speed = start + (target - start) * i as f64 / steps as f64;
                    self.phase = Phase::Ramp {
                        start,
                        target,
                        i,
                        steps,
                    };
                    self.wake = now + self.p.ramp_time / steps as f64;
                }
            }
            Phase::Settle => self.steady_outer(now, now, tele),
            Phase::Steady {
                t_start,
                t0,
                mut win,
            } => {
                if now - t0 < self.p.steady_window {
                    win.push(self.last_v);
                    self.phase = Phase::Steady { t_start, t0, win };
                    self.wake = now + 0.05;
                } else {
                    // Python's min and max over a list keep the first element against NaN.
                    let first = win.first().copied().unwrap_or(f64::NAN);
                    let lo = win.iter().fold(first, |a, &v| py_min(a, v));
                    let hi = win.iter().fold(first, |a, &v| py_max(a, v));
                    if !win.is_empty() && hi - lo <= self.p.steady_band {
                        tele.log("calib/settle_extra_s", now - t_start);
                        self.enter_measure(now);
                    } else {
                        self.steady_outer(now, t_start, tele);
                    }
                }
            }
            Phase::Measure => self.finish_measure(tele),
        }
    }

    fn enter_settle(&mut self, now: f64) {
        self.phase = Phase::Settle;
        self.wake = now + self.p.settle_time;
    }

    /// The `while` head of `_wait_steady`.
    fn steady_outer(&mut self, now: f64, t_start: f64, tele: &mut dyn Telemetry) {
        if !self.abort && now - t_start < self.p.settle_timeout {
            self.phase = Phase::Steady {
                t_start,
                t0: now,
                win: Vec::new(),
            };
            self.advance(now, tele);
        } else {
            if !self.abort {
                tele.event("settle timeout - measuring anyway");
            }
            self.enter_measure(now);
        }
    }

    fn enter_measure(&mut self, now: f64) {
        self.collecting = true;
        self.v_buf.clear();
        self.w_buf.clear();
        self.t_buf.clear();
        self.yaw_buf.clear();
        self.x_buf.clear();
        self.y_buf.clear();
        self.phase = Phase::Measure;
        self.wake = now + self.p.measure_time;
    }

    /// The rest of `_measure` and of `_run_sequence`.
    fn finish_measure(&mut self, tele: &mut dyn Telemetry) {
        self.collecting = false;
        self.wake = f64::INFINITY;
        let v_twist = if self.v_buf.is_empty() {
            self.last_v
        } else {
            mean(&self.v_buf)
        };
        let w_twist = if self.w_buf.is_empty() {
            self.last_w
        } else {
            mean(&self.w_buf)
        };
        let t = &self.t_buf;
        let w = if self.yaw_buf.len() >= 3 {
            let rel: Vec<f64> = t.iter().map(|v| v - t[0]).collect();
            polyfit(&rel, &unwrap(&self.yaw_buf), 1)[0]
        } else {
            w_twist
        };
        let mut v = v_twist;
        if self.x_buf.len() >= 2 && t[t.len() - 1] - t[0] > 1e-3 {
            let arc: f64 = (1..self.x_buf.len())
                .map(|i| {
                    (self.x_buf[i] - self.x_buf[i - 1]).hypot(self.y_buf[i] - self.y_buf[i - 1])
                })
                .sum();
            let v_pose = arc / (t[t.len() - 1] - t[0]);
            tele.log("calib/v_pose", v_pose);
            if v_twist.abs() < self.p.min_speed && v_pose >= self.p.min_speed {
                v = v_pose.copysign(if v_twist.abs() > 1e-9 { v_twist } else { 1.0 });
            }
        }
        tele.log("calib/yaw_rate_pose", w);

        self.cmd_speed = 0.0;
        self.cmd_steer = 0.0;
        self.running = false;
        if self.abort || v.abs() < self.p.min_speed {
            return;
        }
        self.record_result(v, w, tele);
    }

    fn record_result(&mut self, v_meas: f64, w: f64, tele: &mut dyn Telemetry) {
        let delta_meas = (w * self.p.wheelbase / v_meas).atan();
        let (v_cmd, d_cmd) = (self.v_cmd, self.d_cmd);
        let cur = self.cur;
        let mut res = CalibResult::default();
        if self.straight {
            let erpm_sent = cur.speed_to_erpm_gain * v_cmd + cur.speed_to_erpm_offset;
            let g_est = if v_meas.abs() > 1e-6 {
                erpm_sent / v_meas
            } else {
                cur.speed_to_erpm_gain
            };
            let off_est =
                cur.steering_angle_to_servo_offset - cur.steering_angle_to_servo_gain * delta_meas;
            let off_tol = cur.steering_angle_to_servo_gain.abs() * self.p.steer_zero_tol;
            res.speed_to_erpm_gain = Some(g_est);
            res.steering_angle_to_servo_offset = Some(off_est);
            tele.log("calib/v_meas_pt", v_meas);
            tele.log("calib/drift_pt", delta_meas);
            tele.event(&format!(
                "CMD speed={v_cmd:.2} | expect={v_cmd:.2} meas={v_meas:.2} m/s"
            ));
            tele.event(&format!(
                "  -> speed_to_erpm_gain: {}",
                direction(cur.speed_to_erpm_gain, g_est, 1e-6)
            ));
            tele.event(&format!(
                "  -> drift {delta_meas:.3}rad -> steering_servo_offset: {}",
                direction(cur.steering_angle_to_servo_offset, off_est, off_tol)
            ));
        } else {
            let servo_sent =
                cur.steering_angle_to_servo_gain * d_cmd + cur.steering_angle_to_servo_offset;
            let g_est = if delta_meas.abs() > 1e-6 {
                (servo_sent - cur.steering_angle_to_servo_offset) / delta_meas
            } else {
                cur.steering_angle_to_servo_gain
            };
            res.steering_angle_to_servo_gain = Some(g_est);
            tele.log("calib/delta_meas_pt", delta_meas);
            tele.event(&format!(
                "CMD steer={d_cmd:.3} | expect={d_cmd:.3} meas={delta_meas:.3} rad"
            ));
            tele.event(&format!(
                "  -> steering_angle_to_servo_gain: {}",
                direction(cur.steering_angle_to_servo_gain, g_est, 1e-6)
            ));
        }
        self.last_results = Some(res);
    }

    /// `~/apply`, first half: the parameters to push to every sync node, or `None` if no result.
    pub fn apply_plan(&self) -> Option<Vec<(&'static str, f64)>> {
        let r = self.last_results?;
        let mut params = Vec::new();
        if let Some(g) = r.speed_to_erpm_gain {
            params.push(("speed_to_erpm_gain", g));
        }
        if let Some(o) = r.steering_angle_to_servo_offset {
            params.push(("steering_angle_to_servo_offset", o));
        }
        if let Some(g) = r.steering_angle_to_servo_gain {
            params.push(("steering_angle_to_servo_gain", g));
        }
        Some(params)
    }

    /// `~/apply`, second half, when all nodes accepted the push.
    pub fn commit_applied(&mut self) {
        if let Some(r) = self.last_results {
            if let Some(g) = r.speed_to_erpm_gain {
                self.cur.speed_to_erpm_gain = g;
            }
            if let Some(o) = r.steering_angle_to_servo_offset {
                self.cur.steering_angle_to_servo_offset = o;
            }
            if let Some(g) = r.steering_angle_to_servo_gain {
                self.cur.steering_angle_to_servo_gain = g;
            }
        }
    }
}

fn gain_value(g: &VescGains, name: &str) -> Option<f64> {
    match name {
        "speed_to_erpm_gain" => Some(g.speed_to_erpm_gain),
        "speed_to_erpm_offset" => Some(g.speed_to_erpm_offset),
        "steering_angle_to_servo_gain" => Some(g.steering_angle_to_servo_gain),
        "steering_angle_to_servo_offset" => Some(g.steering_angle_to_servo_offset),
        _ => None,
    }
}

/// `_write_yaml_gains` on the file's text: rewrites the four gain lines inside the `vesc/**` block.
pub fn write_yaml_gains(text: &str, gains: &VescGains) -> String {
    let mut in_vesc = false;
    let mut out = String::with_capacity(text.len());
    for ln in text.split_inclusive('\n') {
        let first_is_space = ln.chars().next().is_some_and(char::is_whitespace);
        if !ln.is_empty() && !first_is_space && ln.trim_end().ends_with(':') {
            in_vesc = ln.starts_with("vesc/");
            out.push_str(ln);
            continue;
        }
        if in_vesc {
            let body = ln.trim_start();
            let indent = &ln[..ln.len() - body.len()];
            if let Some((key, _)) = body.split_once(':') {
                let is_ident = key
                    .chars()
                    .next()
                    .is_some_and(|c| c.is_alphabetic() || c == '_')
                    && key.chars().all(|c| c.is_alphanumeric() || c == '_');
                if let (true, Some(v)) = (is_ident, gain_value(gains, key)) {
                    out.push_str(&format!("{indent}{key}: {}\n", py_repr(v)));
                    continue;
                }
            }
        }
        out.push_str(ln);
    }
    out
}
