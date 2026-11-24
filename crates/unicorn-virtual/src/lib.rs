//! ROS-free logic of the simulator bridge and the virtual perception nodes. Each original node is a
//! struct: subscriptions become methods and timer bodies become `step`/`tick`/`publish` methods
//! that return what the node would publish.
//!
//! Checked against the Python originals by `tests/golden_parity.rs` with fixtures from
//! `baseline/gen_unicorn_virtual_fixtures.py`.

pub mod bridge;
pub mod collision_detector;
pub mod draw;
pub mod dynamic_obstacle_publisher;
pub mod follow_the_gap;
pub mod msgs;
pub mod obstacle_publisher;
pub mod opponent_controller;
pub mod opponent_vehicle;
pub mod scan_overlay;
pub mod static_obstacle_manager;
pub mod tracking_merger;
pub mod util;
