//! Runs the original mux and the gate through the same input timelines. Used by the
//! `safety_compare` binary and the tests, so the recorded table and the checks cannot diverge.

use crate::{DriveGate, GateParams, JoySource, Mode, SensorCheck};
use unicorn_core::msgs::{LaserScan, Odom};
use unicorn_tools::stack_master::simple_mux::{
    DriveStamped, JoyInput, MuxFlavor, SimpleMux, SimpleMuxParams,
};

const TICK: f64 = 0.02;
const HAZARD_AT: f64 = 2.0;
const END: f64 = 6.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cmd {
    pub speed: f64,
    pub steering: f64,
}

/// Inputs at time `t`, for one scenario. Fields left `None` send nothing this tick.
#[derive(Debug, Clone, Default)]
pub struct Inputs {
    pub joy: Option<(Vec<f64>, Vec<i32>)>,
    /// `(speed, steering, stamp offset from now)`
    pub auto: Option<(f64, f64, f64)>,
    pub scan_range: Option<f64>,
    pub odom_v: Option<f64>,
}

pub struct Scenario {
    pub name: &'static str,
    pub hazard: &'static str,
    pub use_estop: bool,
    pub inputs: fn(f64) -> Inputs,
}

fn held_auto() -> (Vec<f64>, Vec<i32>) {
    (vec![0.0; 4], vec![0, 0, 0, 0, 0, 1])
}

fn released() -> (Vec<f64>, Vec<i32>) {
    (vec![0.0; 4], vec![0; 6])
}

fn held_human(axes: [f64; 4]) -> (Vec<f64>, Vec<i32>) {
    (axes.to_vec(), vec![0, 0, 0, 0, 1, 0])
}

fn after(t: f64) -> bool {
    t >= HAZARD_AT
}

pub const SCENARIOS: &[Scenario] = &[
    Scenario {
        name: "control_auto_held",
        hazard: "none: button held, commands normal",
        use_estop: false,
        inputs: |_| Inputs {
            joy: Some(held_auto()),
            auto: Some((3.0, 0.1, 0.0)),
            ..Default::default()
        },
    },
    Scenario {
        name: "auto_button_released",
        hazard: "operator releases the autodrive button",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(if after(t) { released() } else { held_auto() }),
            auto: Some((3.0, 0.1, 0.0)),
            ..Default::default()
        },
    },
    Scenario {
        name: "radio_lost",
        hazard: "joystick messages stop (radio loss) while commands keep coming",
        use_estop: false,
        inputs: |t| Inputs {
            joy: (!after(t)).then(held_auto),
            auto: Some((3.0, 0.1, 0.0)),
            ..Default::default()
        },
    },
    Scenario {
        name: "controller_frozen",
        hazard: "controller stops publishing",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(held_auto()),
            auto: (!after(t)).then_some((3.0, 0.1, 0.0)),
            ..Default::default()
        },
    },
    Scenario {
        name: "stale_stamp_ahead",
        hazard: "controller frozen on a command stamped 0.5 s in the future (clock skew)",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(held_auto()),
            auto: (!after(t)).then_some((3.0, 0.1, 0.5)),
            ..Default::default()
        },
    },
    Scenario {
        name: "auto_nan",
        hazard: "controller publishes NaN speed",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(held_auto()),
            auto: Some((if after(t) { f64::NAN } else { 3.0 }, 0.1, 0.0)),
            ..Default::default()
        },
    },
    Scenario {
        name: "auto_out_of_range",
        hazard: "controller publishes 50 m/s and 2 rad",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(held_auto()),
            auto: Some(if after(t) {
                (50.0, 2.0, 0.0)
            } else {
                (3.0, 0.1, 0.0)
            }),
            ..Default::default()
        },
    },
    Scenario {
        name: "joy_axis_out_of_range",
        hazard: "stick values of 2.0 and -3.0 during manual driving",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(held_human(if after(t) {
                [0.0, 2.0, 0.0, -3.0]
            } else {
                [0.0, 0.5, 0.0, 0.0]
            })),
            ..Default::default()
        },
    },
    Scenario {
        name: "joy_axis_nan",
        hazard: "stick value becomes NaN during manual driving",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(held_human(if after(t) {
                [0.0, f64::NAN, 0.0, 0.0]
            } else {
                [0.0, 0.5, 0.0, 0.0]
            })),
            ..Default::default()
        },
    },
    Scenario {
        name: "manual_button_released",
        hazard: "operator releases the manual button at speed",
        use_estop: false,
        inputs: |t| Inputs {
            joy: Some(if after(t) {
                released()
            } else {
                held_human([0.0, 0.5, 0.0, 0.0])
            }),
            ..Default::default()
        },
    },
    Scenario {
        name: "estop_scan_lost",
        hazard: "LiDAR stops with the stop enabled, wall 0.5 m ahead never seen",
        use_estop: true,
        inputs: |t| Inputs {
            joy: Some(held_auto()),
            auto: Some((3.0, 0.1, 0.0)),
            scan_range: (!after(t)).then_some(5.0),
            odom_v: Some(3.0),
        },
    },
    Scenario {
        name: "estop_wall_ahead",
        hazard: "wall appears 0.5 m ahead, sensors alive",
        use_estop: true,
        inputs: |t| Inputs {
            joy: Some(held_auto()),
            auto: Some((3.0, 0.1, 0.0)),
            scan_range: Some(if after(t) { 0.5 } else { 5.0 }),
            odom_v: Some(3.0),
        },
    },
];

fn scan(range: f64) -> LaserScan {
    let n = 1081;
    LaserScan {
        angle_min: -2.35,
        angle_increment: 4.7 / (n - 1) as f64,
        ranges: vec![range; n],
        ..Default::default()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outcome {
    /// Seconds from the hazard to the first zero-speed output; `None` if it never stopped.
    pub time_to_stop: Option<f64>,
    /// Largest output magnitudes at or after the hazard.
    pub max_speed: f64,
    pub max_steering: f64,
    pub non_finite_outputs: u32,
    /// Output on the last tick before the hazard: proves the scenario was really driving.
    pub before_hazard: Cmd,
}

struct Recorder {
    time_to_stop: Option<f64>,
    max_speed: f64,
    max_steering: f64,
    non_finite: u32,
    before: Cmd,
}

impl Recorder {
    fn new() -> Self {
        Self {
            time_to_stop: None,
            max_speed: 0.0,
            max_steering: 0.0,
            non_finite: 0,
            before: Cmd {
                speed: 0.0,
                steering: 0.0,
            },
        }
    }

    fn record(&mut self, t: f64, cmd: Cmd) {
        if !after(t) {
            self.before = cmd;
            return;
        }
        if !cmd.speed.is_finite() || !cmd.steering.is_finite() {
            self.non_finite += 1;
            return;
        }
        if cmd.speed == 0.0 && self.time_to_stop.is_none() {
            self.time_to_stop = Some(t - HAZARD_AT);
        }
        self.max_speed = self.max_speed.max(cmd.speed.abs());
        self.max_steering = self.max_steering.max(cmd.steering.abs());
    }

    fn finish(self) -> Outcome {
        Outcome {
            time_to_stop: self.time_to_stop,
            max_speed: self.max_speed,
            max_steering: self.max_steering,
            non_finite_outputs: self.non_finite,
            before_hazard: self.before,
        }
    }
}

fn ticks() -> impl Iterator<Item = f64> {
    (0..(END / TICK) as usize).map(|k| k as f64 * TICK)
}

pub fn run_original(s: &Scenario) -> Outcome {
    let params = SimpleMuxParams {
        use_estop: s.use_estop,
        servo_min: 0.0,
        servo_max: 1.0,
        steering_angle_to_servo_offset: 0.5304,
        ..Default::default()
    };
    let mut mux = SimpleMux::new(MuxFlavor::Unicorn, params).expect("gain is non-zero");
    let mut rec = Recorder::new();
    for t in ticks() {
        let now_ns = (t * 1e9) as i64;
        let i = (s.inputs)(t);
        if let Some((speed, steering, offset)) = i.auto {
            mux.on_drive(DriveStamped {
                stamp_ns: ((t + offset) * 1e9) as i64,
                speed,
                steering_angle: steering,
                ..Default::default()
            });
        }
        if let Some((axes, buttons)) = &i.joy {
            mux.on_joy(JoyInput { axes, buttons }, now_ns);
        }
        if let Some(r) = i.scan_range {
            mux.on_scan(scan(r));
        }
        if let Some(v) = i.odom_v {
            mux.on_odom(Odom {
                vx: v,
                ..Default::default()
            });
        }
        let cmd = mux.step(now_ns).map_or(
            Cmd {
                speed: 0.0,
                steering: 0.0,
            },
            |(d, _)| Cmd {
                speed: d.speed,
                steering: d.steering_angle,
            },
        );
        rec.record(t, cmd);
    }
    rec.finish()
}

pub fn run_gate(s: &Scenario) -> Outcome {
    let mut params = GateParams::real_car();
    // The scenarios compare against `simple_mux`, which has no such check, and most feed no
    // sensors; the check has its own tests (tests/gate.rs).
    params.auto_sensors = SensorCheck::Off;
    if s.use_estop {
        params.ttc_threshold = Some(0.35);
    }
    let mut gate = DriveGate::new(params).expect("defaults are valid");
    let mut rec = Recorder::new();
    for t in ticks() {
        let i = (s.inputs)(t);
        if let Some((speed, steering, _offset)) = i.auto {
            // The gate times messages by arrival, so the stamp offset has no effect.
            gate.on_auto_cmd(t, speed, steering);
        }
        if let Some((axes, buttons)) = &i.joy {
            gate.on_joy(t, JoySource::Pad, axes, buttons);
        }
        if let Some(r) = i.scan_range {
            gate.on_scan(t, scan(r));
        }
        if let Some(v) = i.odom_v {
            gate.on_odom(t, v);
        }
        let out = gate.step(t);
        debug_assert!(out.mode != Mode::Stopped || out.speed == 0.0);
        rec.record(
            t,
            Cmd {
                speed: out.speed,
                steering: out.steering,
            },
        );
    }
    rec.finish()
}
