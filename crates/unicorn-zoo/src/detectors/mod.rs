//! Detectors for the `Detector` slot. All produce `f110_msgs/Obstacle`-shaped output in
//! the Frenet frame of the reference line, with `id`, `vs`/`vd` and `is_static` when they
//! track.
//!
//! - [`AbdKf`]: the stack's perception, `unicorn_perception::{Detect, StaticDynamic}`
//!   (adaptive breakpoint clustering + L-shape fit, then the static/dynamic EKF tracker).
//! - [`Dbscan`]: a baseline (DBSCAN on in-track scan points + nearest-neighbour tracking).
//! - [`Oracle`]: ground truth from the simulator, within a range gate.

pub mod abd_kf;
pub mod dbscan;
pub mod oracle;

pub use abd_kf::{AbdKf, DEFAULT_TRACKER_YAML};
pub use dbscan::{Dbscan, DbscanParams};
pub use oracle::{Oracle, OracleParams};

use unicorn_core::math::py_mod;
use unicorn_core::msgs::Obstacle;
use unicorn_core::FrenetConverter;

/// Fills the Frenet box fields of `o` from its centre and size on `conv`.
pub(crate) fn frenet_box(o: &mut Obstacle, conv: &FrenetConverter, s_hint: Option<f64>) {
    let (s, d) = match s_hint {
        Some(h) => conv.get_frenet_seeded(o.x_m, o.y_m, h),
        None => conv.get_frenet(o.x_m, o.y_m),
    };
    // As the stack's tracker publishes them: `s` values wrapped onto [0, L).
    let len = conv.length();
    let half = 0.5 * o.size.max(0.05);
    o.s_center = py_mod(s, len);
    o.d_center = d;
    o.s_start = py_mod(s - half, len);
    o.s_end = py_mod(s + half, len);
    o.d_left = d + half;
    o.d_right = d - half;
}
