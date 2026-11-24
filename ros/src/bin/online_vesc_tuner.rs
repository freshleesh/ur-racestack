//! ROS 2 node for `unicorn_tools::odom_calib::online_tuner`. Replaces
//! `odom_calib/online_tuner_node.py`. Passive: it never commands the car.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::Float64;
use r2r::vesc_msgs::msg::VescStateStamped;
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_nodes::tools::{now_of, ros_clock, Params, Pitwall};
use unicorn_nodes::{spin, yaw_from_quat, NodeResult};
use unicorn_tools::odom_calib::online_tuner::{OnlineTunerParams, OnlineVescTuner};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "online_vesc_tuner", "")?;
    let p = Params::of(&node);
    let d = OnlineTunerParams::default();
    let params = OnlineTunerParams {
        wheelbase: p.f64("wheelbase", d.wheelbase),
        window_s: p.f64("window_s", d.window_s),
        publish_period: p.f64("publish_period", d.publish_period),
        max_stale: p.f64("max_stale", d.max_stale),
        v_min: p.f64("v_min", d.v_min),
        v_min_steer: p.f64("v_min_steer", d.v_min_steer),
        min_samples: p.i64("min_samples", d.min_samples as i64).max(0) as usize,
        steer_excite_min: p.f64("steer_excite_min", d.steer_excite_min),
        ewma_alpha: p.f64("ewma_alpha", d.ewma_alpha),
    };
    if !(params.publish_period > 0.0) {
        return Err(format!(
            "publish_period must be positive, got {}",
            params.publish_period
        )
        .into());
    }
    let period = params.publish_period;
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);
    let mut pitwall = Pitwall::new(
        &mut node,
        &[
            "online_calib/speed_to_erpm_gain",
            "online_calib/speed_fit_r2",
            "online_calib/speed_n",
            "online_calib/steering_angle_to_servo_gain",
            "online_calib/steering_angle_to_servo_offset",
            "online_calib/steer_excite_rad",
            "online_calib/steer_n",
        ],
    )?;
    let tuner = Rc::new(RefCell::new(OnlineVescTuner::new(params)));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<Odometry>(
        &p.string("odom_topic", "/car_state/odom"),
        QosProfile::default().keep_last(30),
    )?;
    let (t, c) = (tuner.clone(), clock.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(now) = now_of(&c) {
                let v = &m.twist.twist;
                t.borrow_mut().on_odom(
                    now.as_secs_f64(),
                    v.linear.x,
                    v.linear.y,
                    v.angular.z,
                    yaw_from_quat(&m.pose.pose.orientation),
                );
            }
        }
    })?;

    let mut sub = node.subscribe::<VescStateStamped>(
        &p.string("core_topic", "/vesc/sensors/core"),
        QosProfile::default().keep_last(50),
    )?;
    let (t, c) = (tuner.clone(), clock.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(now) = now_of(&c) {
                t.borrow_mut().on_core(now.as_secs_f64(), m.state.speed);
            }
        }
    })?;

    let mut sub = node.subscribe::<Float64>(
        &p.string("servo_topic", "/vesc/sensors/servo_position_command"),
        QosProfile::default().keep_last(50),
    )?;
    let (t, c) = (tuner.clone(), clock.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            if let Some(now) = now_of(&c) {
                t.borrow_mut().on_servo(now.as_secs_f64(), m.data);
            }
        }
    })?;

    let mut timer = node.create_timer(Duration::from_secs_f64(period))?;
    spawner.spawn_local(async move {
        while timer.tick().await.is_ok() {
            let Some(now) = now_of(&clock) else {
                continue;
            };
            match tuner.borrow_mut().on_tick(now.as_secs_f64(), &mut pitwall) {
                Some(line) => r2r::log_info!(&logger, "{line}"),
                None => r2r::log_info!(&logger, "warming up / no fresh motion"),
            }
        }
    })?;
    r2r::log_info!(
        node.logger(),
        "online_vesc_tuner ready (PASSIVE - never commands the car)."
    );
    spin(node, pool)
}
