//! Conversions between `unicorn-sim` state and the slot observation types.

use unicorn_core::math::wrap_angle;
use unicorn_core::msgs::{LaserScan, Odom};
use unicorn_sim::SimulatorConfig;

/// LiDAR offset ahead of the pose reference point in `unicorn-sim` (`LASER_DISTANCE`).
pub const SIM_LASER_X: f64 = 0.27;
/// `ScanSimulator::new`'s maximum range.
pub const SIM_RANGE_MAX: f64 = 30.0;

/// Scan metadata matching the simulator's beams: first beam at `-fov/2`, step
/// `fov / (n - 1)`.
pub fn laser_scan_for(cfg: &SimulatorConfig) -> LaserScan {
    LaserScan {
        stamp: 0.0,
        angle_min: -cfg.fov / 2.0,
        angle_increment: cfg.fov / (cfg.num_beams.max(2) - 1) as f64,
        range_min: 0.0,
        range_max: SIM_RANGE_MAX,
        ranges: vec![0.0; cfg.num_beams],
    }
}

/// Odometry from the simulator state `[x, y, steer, v, yaw, yaw_rate, slip]`.
pub fn odom_from_state(st: &[f64; 7], stamp: f64) -> Odom {
    let (v, beta) = (st[3], st[6]);
    Odom {
        stamp,
        x: st[0],
        y: st[1],
        yaw: wrap_angle(st[4]),
        vx: v * beta.cos(),
        vy: v * beta.sin(),
        yaw_rate: st[5],
    }
}
