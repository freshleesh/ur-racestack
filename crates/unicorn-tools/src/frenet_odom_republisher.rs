//! Odometry in the Frenet frame (`frenet_odom_republisher_node.py`).

use crate::frenet_conversion_server::converter_from_wpnts;
use unicorn_core::spline::SplineError;
use unicorn_core::{FrenetConverter, Wpnt};

/// `nav_msgs/Odometry` fields the node reads.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OdomInput {
    pub x: f64,
    pub y: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
    pub vx: f64,
    pub vy: f64,
}

/// Replaces the input's pose and twist on `/car_state/frenet/odom`; `s` and `d` also go on
/// `/car_state/frenet/pose`. `child_frame_id` becomes the decimal `closest_index`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrenetOdom {
    pub s: f64,
    pub d: f64,
    pub s_dot: f64,
    pub d_dot: f64,
    pub closest_index: usize,
}

/// Yaw as `tf_transformations.euler_from_quaternion` computes it: through the normalised rotation
/// matrix, with its gimbal-lock branch.
pub fn euler_yaw(qx: f64, qy: f64, qz: f64, qw: f64) -> f64 {
    let n = qx * qx + qy * qy + qz * qz + qw * qw;
    const EPS: f64 = f64::EPSILON * 4.0;
    if n < EPS {
        return 0.0;
    }
    let k = 2.0 / n;
    let m00 = 1.0 - k * (qy * qy + qz * qz);
    let m10 = k * (qx * qy + qz * qw);
    let cy = (m00 * m00 + m10 * m10).sqrt();
    if cy > EPS {
        m10.atan2(m00)
    } else {
        0.0
    }
}

#[derive(Debug, Clone, Default)]
pub struct FrenetOdomRepublisher {
    converter: Option<FrenetConverter>,
}

impl FrenetOdomRepublisher {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), SplineError> {
        self.converter = Some(converter_from_wpnts(wpnts)?);
        Ok(())
    }

    /// `odom_callback`; `None` until a trajectory has arrived.
    pub fn on_odom(&self, msg: &OdomInput) -> Option<FrenetOdom> {
        let c = self.converter.as_ref()?;
        let theta = euler_yaw(msg.qx, msg.qy, msg.qz, msg.qw);
        let (s, d) = c.get_frenet(msg.x, msg.y);
        let closest_index = c.closest_index(msg.x, msg.y);
        let (s_dot, d_dot) = c.frenet_velocities(closest_index, msg.vx, msg.vy, theta)?;
        Some(FrenetOdom {
            s,
            d,
            s_dot,
            d_dot,
            closest_index,
        })
    }
}
