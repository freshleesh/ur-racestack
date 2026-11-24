//! Command mux (`stack_master/scripts/simple_mux_node.py`) and its time-to-collision stop
//! (`controller/controller/estop.py`), from both stacks.
//!
//! This decides what reaches the car, so the semantics are deliberately literal, including the
//! ones that look unsafe. They are listed in the report. In particular no input here is a deadman
//! for autodrive: once engaged, autodrive stays selected until a human press replaces it.

use unicorn_core::msgs::{LaserScan, Odom};

/// Which copy of the script to behave as. `creating_autonomous_car` differs in safety-relevant
/// ways: its idle mux publishes zero commands where UNICORN's publishes nothing, and its `EStop` is
/// an unfinished exercise that zeroes the speed of every command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MuxFlavor {
    Unicorn,
    CreatingAutonomousCar,
}

/// `ackermann_msgs/AckermannDriveStamped`, carrying every field the mux forwards.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DriveStamped {
    pub stamp_ns: i64,
    pub frame_id: String,
    pub steering_angle: f64,
    pub steering_angle_velocity: f64,
    pub speed: f64,
    pub acceleration: f64,
    pub jerk: f64,
}

/// `sensor_msgs/Joy` as the mux reads it.
#[derive(Debug, Clone, Copy)]
pub struct JoyInput<'a> {
    pub axes: &'a [f64],
    pub buttons: &'a [i32],
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimpleMuxParams {
    pub rate_hz: f64,
    pub joy_max_speed: f64,
    pub joy_max_steer: f64,
    pub joy_freshness_threshold: f64,
    pub servo_min: f64,
    pub servo_max: f64,
    pub steering_angle_to_servo_offset: f64,
    pub steering_angle_to_servo_gain: f64,
    pub use_estop: bool,
    pub sim: bool,
    pub use_keyboard: bool,
    pub estop_ttc_threshold: f64,
}

impl Default for SimpleMuxParams {
    fn default() -> Self {
        Self {
            rate_hz: 50.0,
            joy_max_speed: 4.0,
            joy_max_steer: 0.4,
            joy_freshness_threshold: 1.0,
            servo_min: 0.15,
            servo_max: 0.85,
            steering_angle_to_servo_offset: 0.5,
            steering_angle_to_servo_gain: -1.2135,
            use_estop: false,
            sim: false,
            use_keyboard: false,
            estop_ttc_threshold: 0.35,
        }
    }
}

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum MuxError {
    /// The original raises `ZeroDivisionError` at startup.
    #[error("steering_angle_to_servo_gain must not be zero")]
    ZeroServoGain,
}

/// `controller.estop.EStop`: zeroes the speed if any front beam's instantaneous TTC is too short.
#[derive(Debug, Clone, Copy)]
pub struct EStop {
    pub ttc_thresh: f64,
    fov: f64,
    /// `creating_autonomous_car`'s `if True:` placeholder.
    always: bool,
}

impl EStop {
    pub fn new(ttc_thresh: f64) -> Self {
        Self {
            ttc_thresh,
            fov: 70f64.to_radians(),
            always: false,
        }
    }

    /// `creating_autonomous_car/controller/controller/estop.py`, whose TTC logic is a `TODO` and
    /// which stops unconditionally, with or without scan and odometry.
    pub fn always_stop() -> Self {
        Self {
            always: true,
            ..Self::new(f64::NAN)
        }
    }

    /// True if the original would stop. Ranges are compared in `f32`, as `np.float32` arrays are.
    pub fn triggers(&self, scan: &LaserScan, v: f64) -> bool {
        if v <= 0.1 {
            return false;
        }
        scan.ranges.iter().enumerate().any(|(i, &r)| {
            let r = r as f32;
            let angle = scan.angle_min + i as f64 * scan.angle_increment;
            // np.maximum propagates NaN, unlike f64::max.
            let c = v * angle.cos();
            let closing = if c.is_nan() || c > 0.01 { c } else { 0.01 };
            let ittc = f64::from(r) / closing;
            angle.abs() < self.fov && r.is_finite() && r > 0.05 && ittc < self.ttc_thresh
        })
    }

    /// `should_stop`: no scan or no odometry means no protection.
    pub fn apply(&self, scan: Option<&LaserScan>, odom: Option<&Odom>, cmd: &mut DriveStamped) {
        if self.always {
            cmd.speed = 0.0;
        } else if let (Some(scan), Some(odom)) = (scan, odom) {
            if self.triggers(scan, odom.vx) {
                cmd.speed = 0.0;
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Host {
    Autodrive,
    Humandrive,
}

/// What produced a published command, for logging and tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MuxSource {
    Autodrive,
    Humandrive,
    Zero,
}

#[derive(Debug, Clone)]
pub struct SimpleMux {
    flavor: MuxFlavor,
    params: SimpleMuxParams,
    servo_max_abs: f64,
    current_host: Option<Host>,
    human_drive: Option<DriveStamped>,
    autodrive: Option<DriveStamped>,
    scan: Option<LaserScan>,
    odom: Option<Odom>,
    use_keyboard: bool,
    estop: Option<EStop>,
}

impl SimpleMux {
    pub fn new(flavor: MuxFlavor, params: SimpleMuxParams) -> Result<Self, MuxError> {
        let gain = params.steering_angle_to_servo_gain;
        if gain == 0.0 {
            return Err(MuxError::ZeroServoGain);
        }
        let offset = params.steering_angle_to_servo_offset;
        let a = ((params.servo_max - offset) / gain).abs();
        let b = ((params.servo_min - offset) / gain).abs();
        let current_host = match flavor {
            MuxFlavor::CreatingAutonomousCar if params.sim => Some(Host::Autodrive),
            _ => None,
        };
        Ok(Self {
            flavor,
            servo_max_abs: if b < a { b } else { a },
            current_host,
            human_drive: None,
            autodrive: None,
            scan: None,
            odom: None,
            use_keyboard: flavor == MuxFlavor::Unicorn && params.use_keyboard,
            estop: params.use_estop.then(|| match flavor {
                MuxFlavor::Unicorn => EStop::new(params.estop_ttc_threshold),
                MuxFlavor::CreatingAutonomousCar => EStop::always_stop(),
            }),
            params,
        })
    }

    pub fn current_host(&self) -> Option<Host> {
        self.current_host
    }

    pub fn use_keyboard(&self) -> bool {
        self.use_keyboard
    }

    /// Timer period of the original's `_loop`.
    pub fn period_s(&self) -> f64 {
        1.0 / self.params.rate_hz
    }

    /// `in_topic` callback.
    pub fn on_drive(&mut self, msg: DriveStamped) {
        self.autodrive = Some(msg);
    }

    /// `scan_topic` callback. The original subscribes only when `use_estop` is set.
    pub fn on_scan(&mut self, msg: LaserScan) {
        if self.estop.is_some() {
            self.scan = Some(msg);
        }
    }

    /// `odom_topic` callback. The original subscribes only when `use_estop` is set.
    pub fn on_odom(&mut self, msg: Odom) {
        if self.estop.is_some() {
            self.odom = Some(msg);
        }
    }

    /// `ego_control_topic` callback. Absent from `creating_autonomous_car`.
    pub fn on_ego_control(&mut self, use_keyboard: bool) {
        if self.flavor == MuxFlavor::Unicorn {
            self.use_keyboard = use_keyboard;
        }
    }

    /// `joy_topic` callback: the physical pad, honoured only while it is the selected source.
    pub fn on_joy(&mut self, msg: JoyInput<'_>, now_ns: i64) {
        if !self.use_keyboard {
            self.handle_joy(msg, now_ns);
        }
    }

    /// `keyboard_joy_topic` callback. Absent from `creating_autonomous_car`.
    pub fn on_joy_keyboard(&mut self, msg: JoyInput<'_>, now_ns: i64) {
        if self.flavor == MuxFlavor::Unicorn && self.use_keyboard {
            self.handle_joy(msg, now_ns);
        }
    }

    fn handle_joy(&mut self, msg: JoyInput<'_>, now_ns: i64) {
        let pressed = |i: usize| msg.buttons.get(i).is_some_and(|&b| b != 0);
        if pressed(4) {
            self.human_drive = Some(DriveStamped {
                stamp_ns: now_ns,
                steering_angle: msg
                    .axes
                    .get(3)
                    .map_or(0.0, |a| a * self.params.joy_max_steer),
                speed: msg
                    .axes
                    .get(1)
                    .map_or(0.0, |a| a * self.params.joy_max_speed),
                ..DriveStamped::default()
            });
            self.current_host = Some(Host::Humandrive);
        } else if pressed(5) {
            self.current_host = Some(Host::Autodrive);
        }
    }

    fn fresh<'a>(&self, msg: &'a Option<DriveStamped>, now_ns: i64) -> Option<&'a DriveStamped> {
        let msg = msg.as_ref()?;
        let dt = now_ns.saturating_sub(msg.stamp_ns) as f64 / 1e9;
        (dt.abs() < self.params.joy_freshness_threshold).then_some(msg)
    }

    /// `_loop`: the command to publish on `out_topic`, or `None` to publish nothing.
    pub fn step(&self, now_ns: i64) -> Option<(DriveStamped, MuxSource)> {
        if self.flavor == MuxFlavor::Unicorn && self.current_host.is_none() {
            return None;
        }
        let selected = match self.current_host {
            Some(Host::Autodrive) => self
                .fresh(&self.autodrive, now_ns)
                .map(|m| (m, MuxSource::Autodrive)),
            Some(Host::Humandrive) => self
                .fresh(&self.human_drive, now_ns)
                .map(|m| (m, MuxSource::Humandrive)),
            None => None,
        };
        let (mut out, source) = match selected {
            Some((m, source)) => (m.clone(), source),
            None => (
                DriveStamped {
                    stamp_ns: now_ns,
                    ..DriveStamped::default()
                },
                MuxSource::Zero,
            ),
        };
        if let Some(estop) = &self.estop {
            estop.apply(self.scan.as_ref(), self.odom.as_ref(), &mut out);
        }
        Some((out, source))
    }

    /// The original's `_clip`, which it never calls: both call sites are commented out, so steering
    /// reaches the output unclipped. Kept for the node layer in case that is ever re-enabled.
    pub fn clip(&self, msg: &DriveStamped) -> DriveStamped {
        let limit = self.servo_max_abs;
        let inner = if msg.steering_angle < limit {
            msg.steering_angle
        } else {
            limit
        };
        DriveStamped {
            steering_angle: if inner > -limit { inner } else { -limit },
            ..msg.clone()
        }
    }

    pub fn servo_max_abs(&self) -> f64 {
        self.servo_max_abs
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AUTO: JoyInput<'static> = JoyInput {
        axes: &[],
        buttons: &[0, 0, 0, 0, 0, 1],
    };

    fn drive(stamp_ns: i64, speed: f64) -> DriveStamped {
        DriveStamped {
            stamp_ns,
            speed,
            ..DriveStamped::default()
        }
    }

    #[test]
    fn idle_differs_between_flavors() {
        let u = SimpleMux::new(MuxFlavor::Unicorn, SimpleMuxParams::default()).unwrap();
        assert!(u.step(0).is_none());
        let c =
            SimpleMux::new(MuxFlavor::CreatingAutonomousCar, SimpleMuxParams::default()).unwrap();
        assert_eq!(c.step(0).unwrap().1, MuxSource::Zero);
    }

    #[test]
    fn releasing_every_button_does_not_stop_autodrive() {
        let mut m = SimpleMux::new(MuxFlavor::Unicorn, SimpleMuxParams::default()).unwrap();
        m.on_joy(AUTO, 0);
        m.on_joy(
            JoyInput {
                axes: &[],
                buttons: &[0; 6],
            },
            1,
        );
        m.on_drive(drive(10, 3.0));
        assert_eq!(m.step(20).unwrap().0.speed, 3.0);
    }

    #[test]
    fn zero_gain_is_an_error_not_a_panic() {
        let p = SimpleMuxParams {
            steering_angle_to_servo_gain: 0.0,
            ..SimpleMuxParams::default()
        };
        assert_eq!(
            SimpleMux::new(MuxFlavor::Unicorn, p).unwrap_err(),
            MuxError::ZeroServoGain
        );
    }
}
