//! ROS-free foundations shared by every UNICORN crate.

pub mod frenet;
pub mod math;
pub mod msgs;
pub mod spline;
pub mod wpnt;

pub use frenet::FrenetConverter;
pub use spline::CubicSpline;
pub use wpnt::{GlobalWaypoints, Wpnt};
