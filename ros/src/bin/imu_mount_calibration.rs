//! ROS 2 node for `unicorn_tools::stack_master::imu_mount_calibration`. Prints the yaml block and
//! exits, as the original does.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::sensor_msgs::msg::Imu;
use std::path::PathBuf;
use unicorn_nodes::tools::{now_of, package_share, ros_clock, Params};
use unicorn_nodes::{sensor_qos, spin, NodeResult};
use unicorn_tools::stack_master::imu_mount_calibration::{
    yaw_from_config, ImuMountCalibration, YawSource,
};

fn current_yaw(yaw_param: f64, logger: &str) -> (f64, YawSource) {
    if !yaw_param.is_nan() {
        return (yaw_param, YawSource::Parameter);
    }
    let cfg = package_share("stack_master").map_or_else(PathBuf::new, |s| {
        s.join("config/CAR/static_transforms.yaml")
    });
    let name = cfg.display().to_string();
    let found = std::fs::read_to_string(&cfg)
        .map_err(|e| e.to_string())
        .and_then(|t| yaw_from_config(&t).map_err(|e| e.to_string()));
    match found {
        Ok(Some(y)) => (y, YawSource::Config(name)),
        Ok(None) => {
            r2r::log_warn!(
                logger,
                "could not read yaw from {name} (missing key) - using 0.0"
            );
            (0.0, YawSource::Fallback)
        }
        Err(e) => {
            r2r::log_warn!(logger, "could not read yaw from {name} ({e}) - using 0.0");
            (0.0, YawSource::Fallback)
        }
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "imu_mount_calibration", "")?;
    let p = Params::of(&node);
    let duration = p.f64("duration", 2.0);
    let yaw_param = p.f64("yaw", f64::NAN);
    let topic = p.string("imu_topic", "/vesc/sensors/imu");
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);
    r2r::log_info!(
        &logger,
        "keep the car STILL on level ground - collecting {duration:.1}s of {topic} ..."
    );
    let mut sub = node.subscribe::<Imu>(&topic, sensor_qos())?;
    let pool = LocalPool::new();
    pool.spawner().spawn_local(async move {
        let mut cal = ImuMountCalibration::new(duration);
        while let Some(m) = sub.next().await {
            let Some(now) = now_of(&clock) else {
                continue;
            };
            let a = &m.linear_acceleration;
            if cal.on_imu(now.as_nanos() as i64, [a.x, a.y, a.z]) {
                let (yaw, source) = current_yaw(yaw_param, &logger);
                let r = cal.finish(yaw, source);
                r2r::log_info!(&logger, "{} samples   mean={:+.3?} m/s^2   |mean|={:.3}", r.n, r.mean, r.norm);
                r2r::log_info!(
                    &logger,
                    "gravity tilt vs IMU z-axis: {:.2} deg   roll={:+.2} deg  pitch={:+.2} deg  yaw from {:?}: {:+.1} deg",
                    r.tilt_deg,
                    r.roll.to_degrees(),
                    r.pitch.to_degrees(),
                    r.yaw_source,
                    r.yaw.to_degrees()
                );
                r2r::log_info!(&logger, "check: calibrated gravity direction in vesc_imu_rot = {:+.4?} (want [0 0 1])", r.check_up);
                if !r.ok {
                    r2r::log_warn!(&logger, "a sanity check failed (too few samples, |mean| far from g, or high std): result may be unreliable");
                }
                print!("{}", r.yaml_block);
                std::process::exit(0);
            }
        }
    })?;
    spin(node, pool)
}
