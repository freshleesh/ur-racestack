//! ROS-free equivalents of `f110_msgs`. Field names match the `.msg` files, so the ROS 2
//! node layer can convert field by field. Timestamps are `f64` seconds.

use crate::wpnt::Wpnt;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Obstacle {
    pub id: i32,
    pub s_start: f64,
    pub s_end: f64,
    pub d_right: f64,
    pub d_left: f64,
    pub x_m: f64,
    pub y_m: f64,
    pub theta: f64,
    pub is_actually_a_gap: bool,
    pub s_center: f64,
    pub d_center: f64,
    pub size: f64,
    pub vs: f64,
    pub vd: f64,
    pub s_var: f64,
    pub d_var: f64,
    pub vs_var: f64,
    pub vd_var: f64,
    pub is_static: bool,
    pub is_visible: bool,
    pub sector_id: i32,
    pub in_static_obs_sector: bool,
    pub s_start_fixed: f64,
    pub s_end_fixed: f64,
    pub d_right_fixed: f64,
    pub d_left_fixed: f64,
    pub s_center_fixed: f64,
    pub d_center_fixed: f64,
    pub vs_fixed: f64,
    pub vd_fixed: f64,
    pub s_var_fixed: f64,
    pub d_var_fixed: f64,
    pub vs_var_fixed: f64,
    pub vd_var_fixed: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BehaviorStrategy {
    pub local_wpnts: Vec<Wpnt>,
    pub need_vel_planner: bool,
    pub state: String,
    pub overtaking_targets: Vec<Obstacle>,
    pub trailing_targets: Vec<Obstacle>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct OtWpntArray {
    pub stamp: f64,
    pub last_switch_time: f64,
    pub side_switch: bool,
    pub ot_side: String,
    pub ot_line: String,
    pub wpnts: Vec<Wpnt>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OppWpnt {
    pub id: i32,
    pub s_m: f64,
    pub d_m: f64,
    pub x_m: f64,
    pub y_m: f64,
    pub proj_vs_mps: f64,
    pub vd_mps: f64,
    pub d_var: f64,
    pub vs_var: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct OpponentTrajectory {
    pub lap_count: f64,
    pub opp_is_on_trajectory: bool,
    pub oppwpnts: Vec<OppWpnt>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Prediction {
    pub id: i32,
    pub pred_x: f64,
    pub pred_y: f64,
    pub pred_yaw: f64,
    pub pred_vx: f64,
    pub pred_s: f64,
    pub pred_d: f64,
    pub pred_epsi: f64,
    pub pred_vs: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct PredictionArray {
    pub id: i32,
    /// Time step between consecutive predictions, in seconds.
    pub dt: f64,
    pub predictions: Vec<Prediction>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ProjOppPoint {
    pub s: f64,
    pub d: f64,
    pub vs: f64,
    pub vd: f64,
    pub is_static: bool,
    pub is_visible: bool,
    pub time: f64,
    pub s_var: f64,
    pub d_var: f64,
    pub vs_var: f64,
    pub vd_var: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ProjOppTraj {
    pub lapcount: f64,
    pub nrofpoints: f64,
    pub opp_is_on_trajectory: bool,
    pub detections: Vec<ProjOppPoint>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LapData {
    pub lap_count: i32,
    pub lap_time: f64,
    pub average_lateral_error_to_global_waypoints: f64,
    pub max_lateral_error_to_global_waypoints: f64,
}

/// `nav_msgs/Odometry` reduced to what the stack reads.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Odom {
    pub stamp: f64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub vx: f64,
    pub vy: f64,
    pub yaw_rate: f64,
}

/// `sensor_msgs/LaserScan` reduced to what the stack reads.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaserScan {
    pub stamp: f64,
    pub angle_min: f64,
    pub angle_increment: f64,
    pub range_min: f64,
    pub range_max: f64,
    pub ranges: Vec<f64>,
}

/// `ackermann_msgs/AckermannDriveStamped` reduced to what the stack reads.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AckermannCmd {
    pub stamp: f64,
    pub steering_angle: f64,
    pub speed: f64,
    pub acceleration: f64,
    pub jerk: f64,
}
