//! Scripted inputs for the hardware comparison test (2026-12-15): the same steering steps / circle speed steps /
//! launches on every car. Publishes AckermannDriveStamped on `drive_topic` (default /vesc/high_level/ackermann_cmd,
//! the controller's slot: stop the Control module first; the drive gate and its deadman still apply) at 50 Hz, then
//! stops and exits. Analyse the bag with `hwtest <bag> steer|lateral|accel`.
//!
//!     ros2 run unicorn_nodes hw_test_driver --ros-args -p mode:=step   -p speed:=1.0 -p steer:=0.2 -p hold:=1.5 -p n:=5
//!     ros2 run unicorn_nodes hw_test_driver --ros-args -p mode:=circle -p steer:=0.25 -p v0:=1.0 -p dv:=0.5 -p v_max:=4.0 -p hold:=4.0
//!     ros2 run unicorn_nodes hw_test_driver --ros-args -p mode:=launch -p v_max:=5.0 -p accel_s:=1.5 -p brake_s:=2.0
//!
//! step  : 2 s straight at `speed`, then n times: +steer for `hold`, 0 for `hold`, -steer for `hold`, 0 for `hold`
//!         (the speed stays; a step is an instant change of the steering command).
//! circle: steering `steer` held, speed v0, v0 + dv, ... up to v_max, `hold` seconds each (watch the car: stop it with
//!         the deadman when it slides).
//! launch: speed command v_max for `accel_s` (full throttle up to the VESC current limit), then 0 for `brake_s`
//!         (the VESC brakes to standstill), straight.
//! Always: `start_delay` s of zeros first (default 2), zeros for 1 s at the end and on Ctrl-C.

use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::std_msgs::msg::Header;
use r2r::QosProfile;
use std::time::{Duration, Instant};
use unicorn_nodes::node_util::{f64_or, str_or};
use unicorn_nodes::{install_shutdown_handler, params_to_yaml, shutdown_requested, NodeResult};

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "hw_test_driver", "")?;
    let y = params_to_yaml(&node);
    let mode = str_or(&y, "mode", "step");
    let drive_topic = str_or(&y, "drive_topic", "/vesc/high_level/ackermann_cmd");
    let (speed, steer, hold) = (f64_or(&y, "speed", 1.0), f64_or(&y, "steer", 0.2), f64_or(&y, "hold", 1.5));
    let n = f64_or(&y, "n", 5.0) as usize;
    let (v0, dv, v_max) = (f64_or(&y, "v0", 1.0), f64_or(&y, "dv", 0.5), f64_or(&y, "v_max", 4.0));
    let (accel_s, brake_s, start_delay) = (f64_or(&y, "accel_s", 1.5), f64_or(&y, "brake_s", 2.0), f64_or(&y, "start_delay", 2.0));
    // the plan: (duration, speed, steering)
    let mut plan: Vec<(f64, f64, f64)> = vec![(start_delay, 0.0, 0.0)];
    match mode.as_str() {
        "step" => {
            plan.push((2.0, speed, 0.0));
            for _ in 0..n {
                plan.extend([(hold, speed, steer), (hold, speed, 0.0), (hold, speed, -steer), (hold, speed, 0.0)]);
            }
        }
        "circle" => {
            let mut v = v0;
            while v <= v_max + 1e-9 {
                plan.push((hold, v, steer));
                v += dv;
            }
        }
        "launch" => plan.extend([(accel_s, v_max, 0.0), (brake_s, 0.0, 0.0)]),
        m => return Err(format!("mode:={m} (step | circle | launch)").into()),
    }
    plan.push((1.0, 0.0, 0.0));
    let total: f64 = plan.iter().map(|p| p.0).sum();
    let logger = node.logger().to_owned();
    r2r::log_info!(&logger, "hw_test_driver {mode} on {drive_topic}: {} segments, {total:.1} s", plan.len());
    let publ = node.create_publisher::<AckermannDriveStamped>(&drive_topic, QosProfile::default().keep_last(10))?;
    let mut clock = r2r::Clock::create(r2r::ClockType::RosTime)?;
    let send = |clock: &mut r2r::Clock, v: f64, d: f64| {
        let (_, stamp) = unicorn_nodes::node_util::now(clock);
        let mut m = AckermannDriveStamped { header: Header { stamp, frame_id: "base_link".into() }, ..Default::default() };
        m.drive.speed = v as f32;
        m.drive.steering_angle = d as f32;
        publ.publish(&m).ok();
    };
    install_shutdown_handler();
    let t0 = Instant::now();
    let mut seg_end = 0.0;
    let mut k = 0;
    while !shutdown_requested() {
        let t = t0.elapsed().as_secs_f64();
        while k < plan.len() && t >= seg_end + plan[k].0 {
            seg_end += plan[k].0;
            k += 1;
            if k < plan.len() {
                r2r::log_info!(&logger, "t {:.1} s: speed {:.2} m/s, steering {:+.3} rad for {:.1} s", seg_end, plan[k].1, plan[k].2, plan[k].0);
            }
        }
        if k >= plan.len() {
            break;
        }
        send(&mut clock, plan[k].1, plan[k].2);
        node.spin_once(Duration::from_millis(1));
        std::thread::sleep(Duration::from_millis(20).saturating_sub(Duration::from_secs_f64((t0.elapsed().as_secs_f64() - t).min(0.02))));
    }
    for _ in 0..10 {
        send(&mut clock, 0.0, 0.0);
        std::thread::sleep(Duration::from_millis(20));
    }
    r2r::log_info!(&logger, "done ({:.1} s)", t0.elapsed().as_secs_f64());
    Ok(())
}
