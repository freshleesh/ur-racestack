//! ROS-free ports of the spline-based local planners.
//!
//! Each original node is a struct: callbacks are `on_*` methods and the timer body is `step()`.
//! Where the Python would raise (and the node would die in its timer callback), `step()`
//! returns `Err`. Debug markers and plots are left out.

pub mod ccma;
pub mod common;
pub mod dynamic_avoidance;
pub mod error;
pub mod grid_filter;
pub mod interp;
pub mod local_planning;
pub mod np;
pub mod recovery;
pub mod savgol;
pub mod spliner;
pub mod start_spline;
pub mod static_avoidance;
pub mod tph;
pub mod update_waypoints;

pub use common::quat2euler_yaw;
pub use dynamic_avoidance::DynamicAvoidance;
pub use error::PlannerError;
pub use grid_filter::{GridFilter, OccupancyGrid};
pub use local_planning::LocalPlanning;
pub use recovery::RecoverySpliner;
pub use spliner::ObstacleSpliner;
pub use start_spline::{StartSplineV1, StartSplineV2};
pub use static_avoidance::StaticAvoidance;
pub use update_waypoints::UpdateWaypoints;
