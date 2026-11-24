//! ROS-free port of the global raceline generator.
//!
//! This is the path `stack_master/launch/raceline_generator.launch.xml` runs: a saved map goes through
//! morphological opening, skeletonisation, centerline extraction and smoothing, track bounds, IQP minimum
//! curvature, shortest path and the velocity profile, and comes out as `global_waypoints.json`.
//!
//! See `docs/reports/unicorn-globalplan.md` for what is and is not ported, and how it was checked.

pub mod config;
pub mod contours;
pub mod fitpack;
pub mod image_ops;
pub mod nelder_mead;
pub mod np;
pub mod optimizer;
pub mod output;
pub mod planner;
pub mod publisher;
pub mod qp;
pub mod savgol;
pub mod skeleton;
pub mod teaching;
pub mod tph;
pub mod vel_planner;

pub use planner::{GlobalPlanner, PlanError, PlanResult, PlannerParams};
