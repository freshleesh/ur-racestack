//! Open-loop excitation profiles for system identification (`id_controller/controller_node.py`).

use unicorn_core::math::py_mod;

#[derive(Debug, Clone, PartialEq)]
pub struct IdParams {
    pub experiment: i64,
    pub const_erpm: f64,
    pub const_servo: f64,
    pub const_curr: f64,
    pub const_brake: f64,
    pub accel_time: f64,
    pub decel_time: f64,
    pub const_accel: f64,
    pub const_decel: f64,
    pub angle_time: f64,
    pub start_pos: f64,
    pub end_pos: f64,
    pub start_angle: f64,
    pub end_angle: f64,
    pub const_speed: f64,
    pub acc_profile: i64,
    pub period: f64,
    pub repetitions: i64,
    pub bangbang_steer: f64,
}

impl Default for IdParams {
    fn default() -> Self {
        Self {
            experiment: 5,
            const_erpm: 3000.0,
            const_servo: 0.415,
            const_curr: 40.0,
            const_brake: 50.0,
            accel_time: 1.5,
            decel_time: 1.5,
            const_accel: 5.0,
            const_decel: -5.0,
            angle_time: 20.0,
            start_pos: -0.1,
            end_pos: 0.4,
            start_angle: 0.1,
            end_angle: 0.4,
            const_speed: 3.0,
            acc_profile: 3,
            period: 3.0,
            repetitions: 5,
            bangbang_steer: 0.1,
        }
    }
}

/// One published message. `Drive` goes to `drive_topic`, the rest to `/vesc/commands/motor/*` and
/// `/vesc/commands/servo/position`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum IdCommand {
    Erpm(f64),
    Servo(f64),
    Current(f64),
    Brake(f64),
    Drive {
        steering_angle: f64,
        speed: f64,
        acceleration: f64,
        jerk: f64,
    },
}

fn drive(steering_angle: f64, speed: f64, acceleration: f64, jerk: f64) -> IdCommand {
    IdCommand::Drive {
        steering_angle,
        speed,
        acceleration,
        jerk,
    }
}

/// `loop` at 30 Hz. `t` is seconds since start. Up to two commands per tick.
pub fn step(p: &IdParams, t: f64) -> Vec<IdCommand> {
    let (acc, dec) = (p.accel_time, p.accel_time + p.decel_time);
    match p.experiment {
        1 => vec![
            IdCommand::Erpm(p.const_erpm),
            IdCommand::Servo(p.const_servo),
        ],
        2 => {
            let mut out = vec![IdCommand::Servo(p.const_servo)];
            if t < acc {
                out.push(IdCommand::Current(p.const_curr));
            } else if t < dec {
                out.push(IdCommand::Brake(p.const_brake));
            }
            out
        }
        3 => {
            if t < 3.0 {
                vec![]
            } else if t < acc + 3.0 {
                vec![drive(0.0, 0.0, p.const_accel, 512.0)]
            } else if t < dec + 3.0 {
                vec![drive(0.0, 0.0, p.const_decel, 512.0)]
            } else {
                vec![]
            }
        }
        4 => {
            let f = t / p.angle_time;
            if f <= 1.0 {
                let angle = p.end_pos * f + p.start_pos * (1.0 - f);
                vec![IdCommand::Erpm(p.const_erpm), IdCommand::Servo(angle)]
            } else {
                vec![]
            }
        }
        5 => {
            let f = t / p.angle_time;
            if f <= 1.0 {
                vec![drive(
                    p.end_angle * f + p.start_angle * (1.0 - f),
                    p.const_speed,
                    0.0,
                    0.0,
                )]
            } else {
                vec![]
            }
        }
        6 => acc_profile(p, t),
        7 => {
            let f = t / p.period;
            let sign = if py_mod(f, 1.0) < 0.5 { 1.0 } else { -1.0 };
            if f <= p.repetitions as f64 {
                vec![drive(sign * p.bangbang_steer, p.const_speed, 0.0, 0.0)]
            } else {
                vec![]
            }
        }
        _ => vec![],
    }
}

fn acc_profile(p: &IdParams, t: f64) -> Vec<IdCommand> {
    let (acc, dec) = (p.accel_time, p.accel_time + p.decel_time);
    match p.acc_profile {
        1 => {
            let speed = if t < 2.0 || t > 6.0 { 0.0 } else { 3.0 };
            vec![drive(0.0, speed, 0.0, 0.0)]
        }
        2 => {
            if t < acc {
                vec![drive(0.0, 0.0, 100.0, 512.0)]
            } else if t < dec {
                vec![drive(0.0, 0.0, -100.0, 512.0)]
            } else {
                vec![]
            }
        }
        3 => {
            let duration = 6.0_f64;
            let (speed1, speed2) = (3.0, 5.0);
            let speed = if t < 2.0 || t > 2.0 + duration {
                0.0
            } else if t > duration / 3.0 + 2.0 && t < duration / 3.0 * 2.0 + 2.0 {
                speed2
            } else if t > duration / 3.0 * 2.0 + 2.0 && t < duration + 2.0 {
                // The original's comment says "decelerate to speed 1" but it commands speed 2.
                speed2
            } else {
                speed1
            };
            vec![drive(0.0, speed, 0.0, 0.0)]
        }
        _ => {
            if t < acc {
                vec![drive(0.0, 1.0, p.const_accel, 512.0)]
            } else if t < dec {
                vec![drive(0.0, 1.0, p.const_decel, 512.0)]
            } else {
                vec![]
            }
        }
    }
}
