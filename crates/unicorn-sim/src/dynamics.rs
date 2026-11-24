//! Single-track vehicle dynamics (`f110_gym/envs/dynamic_models.py`).
//!
//! State layout: `[x, y, steer, v, yaw, yaw_rate, slip]`.

use serde::Deserialize;

pub type State = [f64; 7];

const G: f64 = 9.81;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Integrator {
    /// Matches the default of `F110Env`, and therefore of `gym_bridge`.
    #[default]
    Rk4,
    Euler,
}

/// Vehicle parameters, deserializable from `config/SIM/dynamics.yaml`.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub struct VehicleParams {
    pub mu: f64,
    #[serde(rename = "C_Sf")]
    pub c_sf: f64,
    #[serde(rename = "C_Sr")]
    pub c_sr: f64,
    pub lf: f64,
    pub lr: f64,
    pub h: f64,
    pub m: f64,
    #[serde(rename = "I")]
    pub i: f64,
    pub s_min: f64,
    pub s_max: f64,
    pub sv_min: f64,
    pub sv_max: f64,
    pub v_switch: f64,
    pub a_max: f64,
    pub v_min: f64,
    pub v_max: f64,
    pub width: f64,
    pub length: f64,
}

impl Default for VehicleParams {
    /// Values from `stack_master/config/SIM/dynamics.yaml`'s F1TENTH defaults.
    fn default() -> Self {
        Self {
            mu: 1.0489,
            c_sf: 4.718,
            c_sr: 5.4562,
            lf: 0.15875,
            lr: 0.17145,
            h: 0.074,
            m: 3.47,
            i: 0.04712,
            s_min: -0.4189,
            s_max: 0.4189,
            sv_min: -3.2,
            sv_max: 3.2,
            v_switch: 7.319,
            a_max: 9.51,
            v_min: -5.0,
            v_max: 20.0,
            width: 0.2032,
            length: 0.58,
        }
    }
}

pub fn accl_constraints(vel: f64, accl: f64, p: &VehicleParams) -> f64 {
    let pos_limit = if vel > p.v_switch {
        p.a_max * p.v_switch / vel
    } else {
        p.a_max
    };
    if (vel <= p.v_min && accl <= 0.0) || (vel >= p.v_max && accl >= 0.0) {
        0.0
    } else if accl <= -p.a_max {
        -p.a_max
    } else if accl >= pos_limit {
        pos_limit
    } else {
        accl
    }
}

pub fn steering_constraint(steer: f64, sv: f64, p: &VehicleParams) -> f64 {
    if (steer <= p.s_min && sv <= 0.0) || (steer >= p.s_max && sv >= 0.0) {
        0.0
    } else if sv <= p.sv_min {
        p.sv_min
    } else if sv >= p.sv_max {
        p.sv_max
    } else {
        sv
    }
}

/// Dynamic single-track model, falling back to kinematic below 0.5 m/s and in reverse.
pub fn vehicle_dynamics_st(x: &State, u_init: [f64; 2], p: &VehicleParams) -> State {
    let u0 = steering_constraint(x[2], u_init[0], p);
    let u1 = accl_constraints(x[3], u_init[1], p);
    let (lf, lr, mu, m, i) = (p.lf, p.lr, p.mu, p.m, p.i);
    let lwb = lf + lr;

    if x[3].abs() < 0.5 || x[3] < 0.0 {
        // The original passes the constrained input through the constraints a second
        // time inside `vehicle_dynamics_ks`; both functions are idempotent except at the
        // limits, where re-applying them is what the original does.
        let u0k = steering_constraint(x[2], u0, p);
        let u1k = accl_constraints(x[3], u1, p);
        let cos_d = x[2].cos();
        return [
            x[3] * x[4].cos(),
            x[3] * x[4].sin(),
            u0k,
            u1k,
            x[3] / lwb * x[2].tan(),
            u1 / lwb * x[2].tan() + x[3] / (lwb * (cos_d * cos_d)) * u0,
            0.0,
        ];
    }

    let front = g_load_front(p, u1);
    let rear = g_load_rear(p, u1);
    let v = x[3];
    [
        v * (x[6] + x[4]).cos(),
        v * (x[6] + x[4]).sin(),
        u0,
        u1,
        x[5],
        -mu * m / (v * i * (lr + lf)) * (lf * lf * p.c_sf * front + lr * lr * p.c_sr * rear) * x[5]
            + mu * m / (i * (lr + lf)) * (lr * p.c_sr * rear - lf * p.c_sf * front) * x[6]
            + mu * m / (i * (lr + lf)) * lf * p.c_sf * front * x[2],
        (mu / (v * v * (lr + lf)) * (p.c_sr * rear * lr - p.c_sf * front * lf) - 1.0) * x[5]
            - mu / (v * (lr + lf)) * (p.c_sr * rear + p.c_sf * front) * x[6]
            + mu / (v * (lr + lf)) * (p.c_sf * front) * x[2],
    ]
}

#[inline]
fn g_load_front(p: &VehicleParams, a: f64) -> f64 {
    G * p.lr - a * p.h
}

#[inline]
fn g_load_rear(p: &VehicleParams, a: f64) -> f64 {
    G * p.lf + a * p.h
}

/// Speed/steer target to `(accel, steer_velocity)`.
pub fn pid(
    speed: f64,
    steer: f64,
    cur_speed: f64,
    cur_steer: f64,
    p: &VehicleParams,
) -> (f64, f64) {
    let steer_diff = steer - cur_steer;
    let sv = if steer_diff.abs() > 1e-4 {
        (steer_diff / steer_diff.abs()) * p.sv_max
    } else {
        0.0
    };
    let vel_diff = speed - cur_speed;
    let kp = if cur_speed > 0.0 {
        if vel_diff > 0.0 {
            10.0 * p.a_max / p.v_max
        } else {
            10.0 * p.a_max / (-p.v_min)
        }
    } else if vel_diff > 0.0 {
        2.0 * p.a_max / p.v_max
    } else {
        2.0 * p.a_max / (-p.v_min)
    };
    (kp * vel_diff, sv)
}

#[inline]
fn axpy(x: &State, h: f64, k: &State) -> State {
    let mut out = *x;
    for i in 0..7 {
        out[i] += h * k[i];
    }
    out
}

/// One integration step. The input is held across RK4 stages, as in the original.
pub fn integrate(x: &State, u: [f64; 2], dt: f64, p: &VehicleParams, method: Integrator) -> State {
    match method {
        Integrator::Euler => axpy(x, dt, &vehicle_dynamics_st(x, u, p)),
        Integrator::Rk4 => {
            let k1 = vehicle_dynamics_st(x, u, p);
            let k2 = vehicle_dynamics_st(&axpy(x, dt / 2.0, &k1), u, p);
            let k3 = vehicle_dynamics_st(&axpy(x, dt / 2.0, &k2), u, p);
            let k4 = vehicle_dynamics_st(&axpy(x, dt, &k3), u, p);
            let mut out = *x;
            for i in 0..7 {
                out[i] += dt * (1.0 / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            }
            out
        }
    }
}
