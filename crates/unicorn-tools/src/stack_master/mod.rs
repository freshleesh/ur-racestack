//! `stack_master/scripts`. Plumbing-only scripts (`map_relay_node`, `static_tf_publisher`,
//! `pose_to_odom_node`, `set_initial_pose_node`) have no library here; their ROS interfaces are
//! documented in the report for the node layer.

pub mod carto_metrics;
pub mod finish_map;
pub mod global_velocity_planner;
pub mod imu_mount_calibration;
pub mod keyboard_joy;
pub mod simple_mux;
pub mod vesc_calibration;
