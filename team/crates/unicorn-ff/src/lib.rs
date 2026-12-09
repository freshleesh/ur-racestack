//! Curvature feed-forward + feedback path tracking ("ff"), ROS-free core: Rust port of
//! team/ros/unicorn_control/unicorn_control/ff_core.py (2026-12-09), same formulas and defaults.
//!
//!     kappa_cmd = kappa_path(s + v·ff_preview) [+ slip feed-forward + ILC] - k_e·e - k_psi·e_psi
//!     delta     = atan(L · kappa_cmd / g_eff),  g_eff = g · g_table(v) · (g_right for right turns)
//!     omega = min(1/(4 tau), v / l_min),  k_e = omega² / v²,  k_psi = 2 zeta omega / v
//!   e: lateral error (+ = car left of the path); e_psi: heading error (+ = car turned left of the path), taken
//!   against the expected course heading + beta, beta = slip_offset - slip_k · a_y (body slip, left / right).
//! Longitudinal: planned speed `speed_preview` s ahead × speed_scale, rate limited.

pub mod controller;
pub mod learner;
pub mod raceline;

pub use controller::{FFController, Out, Params};
pub use learner::GainLearner;
pub use raceline::Raceline;

/// (a + π) mod 2π - π with a non-negative modulo (Python's %).
pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}
