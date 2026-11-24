//! ROS 2 node for `unicorn_tools::stack_master::simple_mux`. Replaces
//! `stack_master/scripts/simple_mux_node.py`. This decides what reaches the car.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::{Joy, LaserScan};
use r2r::std_msgs::msg::{Bool as BoolMsg, Header};
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::tools::{now_of, ns_of, ros_clock, Params};
use unicorn_nodes::{convert, sensor_qos, spin, stamp_from, NodeResult};
use unicorn_tools::stack_master::simple_mux::{
    DriveStamped, JoyInput, MuxFlavor, SimpleMux, SimpleMuxParams,
};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "simple_mux", "")?;
    let p = Params::of(&node);
    let d = SimpleMuxParams::default();
    let params = SimpleMuxParams {
        rate_hz: p.f64("rate_hz", d.rate_hz),
        joy_max_speed: p.f64("joy_max_speed", d.joy_max_speed),
        joy_max_steer: p.f64("joy_max_steer", d.joy_max_steer),
        joy_freshness_threshold: p.f64("joy_freshness_threshold", d.joy_freshness_threshold),
        servo_min: p.f64("servo_min", d.servo_min),
        servo_max: p.f64("servo_max", d.servo_max),
        steering_angle_to_servo_offset: p.f64(
            "steering_angle_to_servo_offset",
            d.steering_angle_to_servo_offset,
        ),
        steering_angle_to_servo_gain: p.f64(
            "steering_angle_to_servo_gain",
            d.steering_angle_to_servo_gain,
        ),
        use_estop: p.bool("use_estop", d.use_estop),
        sim: p.bool("sim", d.sim),
        use_keyboard: p.bool("use_keyboard", d.use_keyboard),
        estop_ttc_threshold: p.f64("estop_ttc_threshold", d.estop_ttc_threshold),
    };
    if !(params.rate_hz > 0.0) {
        return Err(format!("rate_hz must be positive, got {}", params.rate_hz).into());
    }
    let use_estop = params.use_estop;
    let mux = Rc::new(RefCell::new(SimpleMux::new(MuxFlavor::Unicorn, params)?));
    let period = mux.borrow().period_s();
    let clock = ros_clock(&mut node);

    let out = node.create_publisher::<AckermannDriveStamped>(
        &p.string("out_topic", "low_level/ackermann_cmd_mux/output"),
        QosProfile::default(),
    )?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<AckermannDriveStamped>(
        &p.string("in_topic", "high_level/ackermann_cmd"),
        QosProfile::default(),
    )?;
    let m = mux.clone();
    spawner.spawn_local(async move {
        while let Some(msg) = sub.next().await {
            m.borrow_mut().on_drive(DriveStamped {
                stamp_ns: ns_of(&msg.header.stamp),
                frame_id: msg.header.frame_id,
                steering_angle: f64::from(msg.drive.steering_angle),
                steering_angle_velocity: f64::from(msg.drive.steering_angle_velocity),
                speed: f64::from(msg.drive.speed),
                acceleration: f64::from(msg.drive.acceleration),
                jerk: f64::from(msg.drive.jerk),
            });
        }
    })?;

    for keyboard in [false, true] {
        let topic = if keyboard {
            p.string("keyboard_joy_topic", "/joy_keyboard")
        } else {
            p.string("joy_topic", "/joy")
        };
        let mut sub = node.subscribe::<Joy>(&topic, QosProfile::default())?;
        let (m, c) = (mux.clone(), clock.clone());
        spawner.spawn_local(async move {
            while let Some(msg) = sub.next().await {
                let Some(now) = now_of(&c) else {
                    continue;
                };
                let axes: Vec<f64> = msg.axes.iter().map(|&a| f64::from(a)).collect();
                let input = JoyInput {
                    axes: &axes,
                    buttons: &msg.buttons,
                };
                let now_ns = now.as_nanos() as i64;
                if keyboard {
                    m.borrow_mut().on_joy_keyboard(input, now_ns);
                } else {
                    m.borrow_mut().on_joy(input, now_ns);
                }
            }
        })?;
    }

    let mut sub = node.subscribe::<BoolMsg>(
        &p.string("ego_control_topic", "/ego/use_keyboard"),
        QosProfile::default(),
    )?;
    let m = mux.clone();
    spawner.spawn_local(async move {
        while let Some(msg) = sub.next().await {
            m.borrow_mut().on_ego_control(msg.data);
        }
    })?;

    if use_estop {
        let mut sub =
            node.subscribe::<LaserScan>(&p.string("scan_topic", "/scan"), sensor_qos())?;
        let m = mux.clone();
        spawner.spawn_local(async move {
            while let Some(msg) = sub.next().await {
                m.borrow_mut().on_scan(convert::scan_from(&msg));
            }
        })?;
        let mut sub = node
            .subscribe::<Odometry>(&p.string("odom_topic", "/vesc/odom"), QosProfile::default())?;
        let m = mux.clone();
        spawner.spawn_local(async move {
            while let Some(msg) = sub.next().await {
                m.borrow_mut().on_odom(convert::odom_from(&msg));
            }
        })?;
    }

    let mut timer = node.create_timer(Duration::from_secs_f64(period))?;
    let logger = node.logger().to_owned();
    spawner.spawn_local(async move {
        while timer.tick().await.is_ok() {
            let Some(now) = now_of(&clock) else {
                continue;
            };
            let Some((cmd, _)) = mux.borrow().step(now.as_nanos() as i64) else {
                continue;
            };
            let nanos = cmd.stamp_ns.max(0) as u64;
            let mut msg = AckermannDriveStamped {
                header: Header {
                    stamp: stamp_from(Duration::from_nanos(nanos)),
                    frame_id: cmd.frame_id,
                },
                ..Default::default()
            };
            msg.drive.steering_angle = cmd.steering_angle as f32;
            msg.drive.steering_angle_velocity = cmd.steering_angle_velocity as f32;
            msg.drive.speed = cmd.speed as f32;
            msg.drive.acceleration = cmd.acceleration as f32;
            msg.drive.jerk = cmd.jerk as f32;
            if let Err(e) = out.publish(&msg) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        }
    })?;

    spin(node, pool)
}
