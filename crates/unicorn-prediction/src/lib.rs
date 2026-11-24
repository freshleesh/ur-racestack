//! Opponent trajectory prediction (`prediction/gp_traj_predictor`), free of ROS.
//!
//! `race.launch.xml` starts three of the package's nodes, which form a pipeline:
//! [`opponent_trajectory`] collects half laps, [`gaussian_process_opp_traj`] fits them, and
//! [`opp_prediction`] propagates the opponent along the result.
//! [`predictor_opponent_trajectory`] is installed by the package but not launched.

pub mod ccma;
pub mod gaussian_process_opp_traj;
pub mod gp;
pub mod interp;
pub mod lbfgsb;
pub mod opp_prediction;
pub mod opponent_trajectory;
pub mod predictor_opponent_trajectory;

use unicorn_core::msgs::Obstacle;

/// `f110_msgs/ObstacleArray`, which `unicorn_core::msgs` does not define.
/// `stamp` is `header.stamp` as `sec + nanosec * 1e-9`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ObstacleArray {
    pub stamp: f64,
    pub obstacles: Vec<Obstacle>,
}
