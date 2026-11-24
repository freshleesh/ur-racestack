//! Replaces `stack_master/scripts/static_tf_publisher.py`: publishes static transforms listed in
//! parameters, once, on the transient-local `/tf_static`.

use r2r::geometry_msgs::msg::TransformStamped;
use r2r::tf2_msgs::msg::TFMessage;
use unicorn_nodes::tools::{now_of, ros_clock, Params};
use unicorn_nodes::{latched_qos, spin, stamp_from, NodeResult};

/// `tf_transformations.quaternion_from_euler(r, p, y)` in its default `sxyz` axes: `[x, y, z, w]`.
fn quaternion_from_euler(r: f64, p: f64, y: f64) -> [f64; 4] {
    let (sr, cr) = (r / 2.0).sin_cos();
    let (sp, cp) = (p / 2.0).sin_cos();
    let (sy, cy) = (y / 2.0).sin_cos();
    [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "static_tf_publisher", "")?;
    let logger = node.logger().to_owned();
    let p = Params::of(&node);
    let clock = ros_clock(&mut node);
    let publisher = node.create_publisher::<TFMessage>("/tf_static", latched_qos())?;
    let names = p.strings("transforms").unwrap_or_default();
    if names.is_empty() {
        r2r::log_warn!(
            &logger,
            "no \"transforms\" list in params - nothing to publish"
        );
    }
    let stamp = now_of(&clock).map(stamp_from).unwrap_or_default();
    let mut msg = TFMessage::default();
    for n in &names {
        let (parent, child, xyz, rpy) = (
            p.0.get(&format!("{n}.parent"))
                .map(|_| p.string(&format!("{n}.parent"), "")),
            p.0.get(&format!("{n}.child"))
                .map(|_| p.string(&format!("{n}.child"), "")),
            p.f64s(&format!("{n}.xyz")).filter(|v| v.len() >= 3),
            p.f64s(&format!("{n}.rpy")).filter(|v| v.len() >= 3),
        );
        let (Some(parent), Some(child), Some(xyz), Some(rpy)) = (parent, child, xyz, rpy) else {
            r2r::log_error!(
                &logger,
                "transform \"{n}\" missing parent/child/xyz/rpy - skipped"
            );
            continue;
        };
        let mut t = TransformStamped::default();
        t.header.stamp = stamp.clone();
        t.header.frame_id = parent.clone();
        t.child_frame_id = child.clone();
        t.transform.translation.x = xyz[0];
        t.transform.translation.y = xyz[1];
        t.transform.translation.z = xyz[2];
        let q = quaternion_from_euler(rpy[0], rpy[1], rpy[2]);
        t.transform.rotation.x = q[0];
        t.transform.rotation.y = q[1];
        t.transform.rotation.z = q[2];
        t.transform.rotation.w = q[3];
        msg.transforms.push(t);
        r2r::log_info!(&logger, "  {parent} -> {child}  xyz={xyz:?} rpy={rpy:?}");
    }
    if !msg.transforms.is_empty() {
        publisher.publish(&msg)?;
        r2r::log_info!(
            &logger,
            "published {} static transform(s)",
            msg.transforms.len()
        );
    }
    spin(node, futures::executor::LocalPool::new())
}
