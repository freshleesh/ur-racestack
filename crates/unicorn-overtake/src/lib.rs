//! Overtaking planners, free of ROS.
//!
//! - [`sqp`] ports `sqp_planner/sqp_avoidance_node.py`
//! - [`lane_change`] ports `lane_change_planner/change_avoidance_node.py`
//! - [`slsqp`] ports the SLSQP solver in scipy 1.18.1 (`optimize/src/slsqp.c`, `nnls.c`)

pub mod ccma;
pub mod grid_filter;
pub mod head_curv;
pub mod lane_change;
mod lsq;
mod nnls;
pub mod npy;
pub mod slsqp;
pub mod sqp;

pub use nnls::nnls;
