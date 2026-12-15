//! `DriveGate`: the improved replacement for `simple_mux`, and deliberately not a port.
//!
//! `unicorn_tools::stack_master::simple_mux` keeps the original behaviour for comparison.
//! This gate differs on purpose (see `docs/reports/unicorn-safety.md`):
//!
//! - On the real car autodrive runs only while its button is held (or, [`AutoEngage::Toggle`],
//!   from one press to the next), and needs a live joystick.
//! - Every output is finite and within limits; a non-finite input stops the car.
//! - Timeouts use the time a message was received, on a clock the caller supplies, so a wrong
//!   or future stamp cannot keep a command alive.
//! - Autodrive stops when localization or the scan goes stale ([`SensorCheck`]), with or without
//!   the time-to-collision stop; with that stop enabled, missing or stale sensors stop any mode.
//!
//! The state is decided from scratch in each [`DriveGate::step`], so no input can latch motion
//! except the simulator-only [`AutoEngage::Latch`] mode and [`AutoEngage::Toggle`], whose toggle
//! any stop clears.

pub mod compare;

use unicorn_core::msgs::LaserScan;
use unicorn_tools::stack_master::simple_mux::EStop;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutoEngage {
    /// Autodrive runs only while the button is held. Required on the real car.
    Hold,
    /// A press selects autodrive until a human press replaces it, as `simple_mux` does. Only
    /// allowed in simulation, where launch and the pitwall panel rely on it.
    Latch,
    /// A radio arbiter inside the motor controller decides (UNICORN nuc14, 2026-12-04:
    /// unicorn-racing/vesc-elrs-arbiter). The joystick is ignored: autodrive passes only while
    /// the arbiter's state is fresh (`joy_timeout`) and its mode is auto. Manual driving and the
    /// stop happen in the controller's firmware, which also drops the computer's commands then.
    Arbiter,
    /// Real car with a pad (UNICORN car11, 2026-12-15): a press of the auto button turns autodrive
    /// on, the next press turns it off. The human button cancels it; so does every stop (pad lost or
    /// silent, stale or bad command, stale sensors, time-to-collision): after a stop autodrive needs
    /// a new press. Unlike `Latch`, the pad must stay alive the whole time.
    Toggle,
}

/// Arbiter mode that lets autodrive through (`AutoEngage::Arbiter`).
pub const ARBITER_MODE_AUTO: i32 = 2;

/// Inputs that must be fresh (younger than `sensor_timeout`) for autodrive. Manual driving does
/// not need them: the driver sees the car.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorCheck {
    Off,
    /// Localization odometry (`/car_state/odom`).
    Odom,
    /// Localization odometry and the scan.
    OdomAndScan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GateParams {
    pub engage: AutoEngage,
    pub joy_timeout: f64,
    pub auto_timeout: f64,
    pub human_button: usize,
    pub auto_button: usize,
    pub speed_axis: usize,
    pub steer_axis: usize,
    /// Manual stick scaling, as `joy_max_speed` and `joy_max_steer`.
    pub joy_max_speed: f64,
    pub joy_max_steer: f64,
    /// Autodrive speed limit (absolute value).
    pub max_auto_speed: f64,
    /// Steering limit for every source (absolute value).
    pub max_steering: f64,
    /// `None` disables the time-to-collision stop.
    pub ttc_threshold: Option<f64>,
    /// What autodrive needs fresh, independent of `ttc_threshold`.
    pub auto_sensors: SensorCheck,
    pub sensor_timeout: f64,
}

impl GateParams {
    /// Defaults for the car. `max_auto_speed` must cover the raceline in use: 10 m/s matches
    /// `start_speed` in `controller.yaml`, and map `f` peaks at 8.69 m/s. `max_steering` matches
    /// the controller's own limit; the VESC's servo range is narrower (about 0.387 rad with the
    /// shipped calibration) and is enforced by the driver.
    pub fn real_car() -> Self {
        Self {
            engage: AutoEngage::Hold,
            joy_timeout: 0.5,
            auto_timeout: 0.2,
            human_button: 4,
            auto_button: 5,
            speed_axis: 1,
            steer_axis: 3,
            joy_max_speed: 4.0,
            joy_max_steer: 0.4,
            max_auto_speed: 10.0,
            max_steering: 0.53,
            ttc_threshold: None,
            auto_sensors: SensorCheck::OdomAndScan,
            sensor_timeout: 0.2,
        }
    }

    pub fn simulation() -> Self {
        Self {
            engage: AutoEngage::Latch,
            max_auto_speed: 20.0,
            // Simulator launches may run without localization (ground-truth odometry).
            auto_sensors: SensorCheck::Off,
            ..Self::real_car()
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum GateConfigError {
    /// A limit or timeout is negative, zero, or not finite.
    BadLimit(&'static str),
}

impl std::fmt::Display for GateConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::BadLimit(name) => write!(f, "{name} must be finite and positive"),
        }
    }
}

impl std::error::Error for GateConfigError {}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Stopped,
    Manual,
    Autonomous,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopReason {
    /// No input selected a driver.
    NotEngaged,
    /// No joystick message within `joy_timeout`.
    JoystickLost,
    /// The stick values were NaN or infinite, or the message lacked the needed axes.
    BadJoystick,
    /// No autonomous command within `auto_timeout`.
    AutoCommandStale,
    /// The autonomous command was NaN or infinite.
    BadAutoCommand,
    /// The time-to-collision stop fired.
    TimeToCollision,
    /// `AutoEngage::Arbiter`: no arbiter state within `joy_timeout`.
    ArbiterLost,
    /// `AutoEngage::Arbiter`: the arbiter is not in auto mode (stop or manual).
    ArbiterNotAuto,
    /// Autodrive (see [`SensorCheck`]) or the time-to-collision stop needs odometry or the scan,
    /// and it is missing or stale.
    SensorsStale,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GateOutput {
    pub mode: Mode,
    pub reason: Option<StopReason>,
    pub speed: f64,
    pub steering: f64,
}

impl GateOutput {
    fn stopped(reason: StopReason) -> Self {
        Self {
            mode: Mode::Stopped,
            reason: Some(reason),
            speed: 0.0,
            steering: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JoySource {
    Pad,
    Keyboard,
}

#[derive(Debug, Clone, Copy)]
struct JoyState {
    received: f64,
    human: bool,
    auto: bool,
    speed: f64,
    steering: f64,
    /// Sticks valid while `human` is true.
    valid: bool,
}

#[derive(Debug, Clone)]
pub struct DriveGate {
    params: GateParams,
    estop: Option<EStop>,
    use_keyboard: bool,
    joy: Option<JoyState>,
    latched_auto: bool,
    /// `Toggle`: the auto button's state in the previous pad message (presses are rising edges).
    auto_was_pressed: bool,
    auto_cmd: Option<(f64, f64, f64)>,
    scan: Option<(f64, LaserScan)>,
    odom: Option<(f64, f64)>,
    arbiter: Option<(f64, i32)>,
}

impl DriveGate {
    pub fn new(params: GateParams) -> Result<Self, GateConfigError> {
        let positive: [(&'static str, f64); 6] = [
            ("joy_timeout", params.joy_timeout),
            ("auto_timeout", params.auto_timeout),
            ("joy_max_speed", params.joy_max_speed),
            ("joy_max_steer", params.joy_max_steer),
            ("max_auto_speed", params.max_auto_speed),
            ("max_steering", params.max_steering),
        ];
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(GateConfigError::BadLimit(name));
            }
        }
        if let Some(t) = params.ttc_threshold {
            if !(t.is_finite() && t > 0.0) {
                return Err(GateConfigError::BadLimit("ttc_threshold"));
            }
        }
        if (params.ttc_threshold.is_some() || params.auto_sensors != SensorCheck::Off)
            && !(params.sensor_timeout.is_finite() && params.sensor_timeout > 0.0)
        {
            return Err(GateConfigError::BadLimit("sensor_timeout"));
        }
        Ok(Self {
            estop: params.ttc_threshold.map(EStop::new),
            params,
            use_keyboard: false,
            joy: None,
            latched_auto: false,
            auto_was_pressed: false,
            auto_cmd: None,
            scan: None,
            odom: None,
            arbiter: None,
        })
    }

    /// Switching the source drops everything learned from the old one, so the new source must
    /// engage on its own.
    pub fn set_use_keyboard(&mut self, use_keyboard: bool) {
        if use_keyboard != self.use_keyboard {
            self.use_keyboard = use_keyboard;
            self.joy = None;
            self.latched_auto = false;
            self.auto_was_pressed = false;
        }
    }

    pub fn on_joy(&mut self, now: f64, source: JoySource, axes: &[f64], buttons: &[i32]) {
        if (source == JoySource::Keyboard) != self.use_keyboard {
            return;
        }
        let pressed = |i: usize| buttons.get(i).is_some_and(|&b| b != 0);
        let human = pressed(self.params.human_button);
        let auto = pressed(self.params.auto_button);
        let axis = |i: usize| axes.get(i).copied();
        let (speed, steering, valid) =
            match (axis(self.params.speed_axis), axis(self.params.steer_axis)) {
                (Some(v), Some(s)) if v.is_finite() && s.is_finite() => (
                    (v * self.params.joy_max_speed)
                        .clamp(-self.params.joy_max_speed, self.params.joy_max_speed),
                    (s * self.params.joy_max_steer)
                        .clamp(-self.params.joy_max_steer, self.params.joy_max_steer),
                    true,
                ),
                _ => (0.0, 0.0, false),
            };
        self.joy = Some(JoyState {
            received: now,
            human,
            auto,
            speed,
            steering,
            valid,
        });
        if self.params.engage == AutoEngage::Toggle {
            let press = auto && !self.auto_was_pressed;
            self.auto_was_pressed = auto;
            if human {
                self.latched_auto = false;
            } else if press {
                self.latched_auto = !self.latched_auto;
            }
        } else if human {
            self.latched_auto = false;
        } else if auto {
            self.latched_auto = true;
        }
    }

    pub fn on_auto_cmd(&mut self, now: f64, speed: f64, steering: f64) {
        self.auto_cmd = Some((now, speed, steering));
    }

    pub fn on_scan(&mut self, now: f64, scan: LaserScan) {
        self.scan = Some((now, scan));
    }

    pub fn on_odom(&mut self, now: f64, vx: f64) {
        self.odom = Some((now, vx));
    }

    /// Arbiter mode (0 stop, 1 manual, 2 auto), for `AutoEngage::Arbiter`.
    pub fn on_arbiter(&mut self, now: f64, mode: i32) {
        self.arbiter = Some((now, mode));
    }

    fn fresh(&self, received: f64, now: f64, timeout: f64) -> bool {
        // A receive time ahead of `now` means the clock went backwards: not trusted.
        let age = now - received;
        (0.0..timeout).contains(&age)
    }

    /// Decides this tick's command from current inputs only.
    pub fn step(&mut self, now: f64) -> GateOutput {
        let out = self.step_inner(now);
        // Toggle: any stop other than "not engaged" ends autodrive; it needs a new press.
        if self.params.engage == AutoEngage::Toggle
            && out.mode == Mode::Stopped
            && out.reason != Some(StopReason::NotEngaged)
        {
            self.latched_auto = false;
        }
        out
    }

    /// `AutoEngage::Toggle`: whether autodrive is toggled on (for status displays).
    pub fn auto_toggled(&self) -> bool {
        self.latched_auto
    }

    fn step_inner(&mut self, now: f64) -> GateOutput {
        let out = self.select(now);
        if out.mode == Mode::Autonomous && !self.auto_sensors_fresh(now) {
            return GateOutput::stopped(StopReason::SensorsStale);
        }
        if out.mode == Mode::Stopped || self.estop.is_none() {
            return out;
        }
        self.apply_estop(now, out)
    }

    fn select(&self, now: f64) -> GateOutput {
        let p = &self.params;
        if p.engage == AutoEngage::Arbiter {
            let Some((received, mode)) = self.arbiter else {
                return GateOutput::stopped(StopReason::ArbiterLost);
            };
            if !self.fresh(received, now, p.joy_timeout) {
                return GateOutput::stopped(StopReason::ArbiterLost);
            }
            if mode != ARBITER_MODE_AUTO {
                return GateOutput::stopped(StopReason::ArbiterNotAuto);
            }
            return self.auto_output(now);
        }
        let Some(joy) = self.joy else {
            return GateOutput::stopped(StopReason::NotEngaged);
        };
        let joy_alive = self.fresh(joy.received, now, p.joy_timeout);

        if joy.human {
            if !joy_alive {
                return GateOutput::stopped(StopReason::JoystickLost);
            }
            if !joy.valid {
                return GateOutput::stopped(StopReason::BadJoystick);
            }
            return GateOutput {
                mode: Mode::Manual,
                reason: None,
                speed: joy.speed,
                steering: joy.steering.clamp(-p.max_steering, p.max_steering),
            };
        }

        let engaged = match p.engage {
            AutoEngage::Hold => {
                if !joy_alive {
                    return GateOutput::stopped(StopReason::JoystickLost);
                }
                joy.auto
            }
            // The simulator has no radio to lose; `joy_alive` is not required.
            AutoEngage::Latch => self.latched_auto,
            AutoEngage::Toggle => {
                if !joy_alive {
                    return GateOutput::stopped(StopReason::JoystickLost);
                }
                self.latched_auto
            }
            AutoEngage::Arbiter => unreachable!("handled above"),
        };
        if !engaged {
            return GateOutput::stopped(StopReason::NotEngaged);
        }
        self.auto_output(now)
    }

    /// The autonomous command, if fresh and finite, within the limits.
    fn auto_output(&self, now: f64) -> GateOutput {
        let p = &self.params;
        let Some((received, speed, steering)) = self.auto_cmd else {
            return GateOutput::stopped(StopReason::AutoCommandStale);
        };
        if !self.fresh(received, now, p.auto_timeout) {
            return GateOutput::stopped(StopReason::AutoCommandStale);
        }
        if !speed.is_finite() || !steering.is_finite() {
            return GateOutput::stopped(StopReason::BadAutoCommand);
        }
        GateOutput {
            mode: Mode::Autonomous,
            reason: None,
            speed: speed.clamp(-p.max_auto_speed, p.max_auto_speed),
            steering: steering.clamp(-p.max_steering, p.max_steering),
        }
    }

    fn auto_sensors_fresh(&self, now: f64) -> bool {
        let timeout = self.params.sensor_timeout;
        let odom = || self.odom.is_some_and(|(t, _)| self.fresh(t, now, timeout));
        let scan = || {
            self.scan
                .as_ref()
                .is_some_and(|(t, _)| self.fresh(*t, now, timeout))
        };
        match self.params.auto_sensors {
            SensorCheck::Off => true,
            SensorCheck::Odom => odom(),
            SensorCheck::OdomAndScan => odom() && scan(),
        }
    }

    fn apply_estop(&self, now: f64, out: GateOutput) -> GateOutput {
        let timeout = self.params.sensor_timeout;
        let (Some((scan_t, scan)), Some((odom_t, vx))) = (&self.scan, self.odom) else {
            return GateOutput::stopped(StopReason::SensorsStale);
        };
        if !self.fresh(*scan_t, now, timeout) || !self.fresh(odom_t, now, timeout) {
            return GateOutput::stopped(StopReason::SensorsStale);
        }
        let estop = self.estop.as_ref().expect("checked by step");
        if estop.triggers(scan, vx) {
            return GateOutput::stopped(StopReason::TimeToCollision);
        }
        out
    }
}
