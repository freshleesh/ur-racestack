//! 2D lidar mapper of UNICORN Racing (Rust port of tools/loc_data/locest/mapper.py, 2026-12-09).
//!
//! Same sensor model as the localizer: dead reckoning from the IMU yaw rate (gyro bias from the still start) and the
//! wheel speed; every scan deskewed per beam with it; keyframes every 0.3 m / 8 deg; each keyframe matched against a
//! distance field of the previous keyframes (Cauchy weights, the match's Hessian is its information, so along a
//! corridor the odometry decides); loop closures against earlier laps; a pose graph with the wheel scale and a residual
//! gyro bias as variables. The map is every scan placed with the corrected trajectory, cells hit `min_hits` times.
//!
//! Data goes in time order (`Mapper::push_*`), so the same code maps a bag offline and the car live.

pub mod dr;
pub mod field;
pub mod graph;
pub mod mapper;
pub mod math;
pub mod npz;

pub use mapper::{Mapper, Params, Scan};
