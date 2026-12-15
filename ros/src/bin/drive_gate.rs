//! Fail-closed replacement for `simple_mux_node`, with the same topics. Timing uses the steady
//! clock and arrival time, so message stamps and simulated time cannot keep a command alive.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::{Joy, LaserScan};
use r2r::std_msgs::msg::{Bool as BoolMsg, Header, Int16MultiArray, String as StringMsg};
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::{Duration, Instant};
use unicorn_nodes::{convert, params_to_yaml, sensor_qos, spin, stamp_from, NodeResult};
use unicorn_safety::{AutoEngage, DriveGate, GateParams, JoySource, Mode, SensorCheck};

fn build_params(y: &serde_yaml::Value) -> Result<GateParams, String> {
    let sim = y
        .get("sim")
        .and_then(serde_yaml::Value::as_bool)
        .unwrap_or(false);
    let mut p = if sim {
        GateParams::simulation()
    } else {
        GateParams::real_car()
    };
    let f = |key: &str| y.get(key).and_then(serde_yaml::Value::as_f64);
    let u = |key: &str| {
        y.get(key)
            .and_then(serde_yaml::Value::as_u64)
            .map(|v| v as usize)
    };
    if let Some(v) = f("joy_max_speed") {
        p.joy_max_speed = v;
    }
    if let Some(v) = f("joy_max_steer") {
        p.joy_max_steer = v;
    }
    if let Some(v) = f("joy_timeout") {
        p.joy_timeout = v;
    }
    if let Some(v) = f("auto_timeout") {
        p.auto_timeout = v;
    }
    if let Some(v) = f("max_auto_speed") {
        p.max_auto_speed = v;
    }
    if let Some(v) = f("max_steering") {
        p.max_steering = v;
    }
    if let Some(v) = f("sensor_timeout") {
        p.sensor_timeout = v;
    }
    if let Some(v) = u("human_button") {
        p.human_button = v;
    }
    if let Some(v) = u("auto_button") {
        p.auto_button = v;
    }
    if let Some(v) = u("speed_axis") {
        p.speed_axis = v;
    }
    if let Some(v) = u("steer_axis") {
        p.steer_axis = v;
    }
    if y.get("use_estop")
        .and_then(serde_yaml::Value::as_bool)
        .unwrap_or(false)
    {
        p.ttc_threshold = Some(f("estop_ttc_threshold").unwrap_or(0.35));
    }
    match y
        .get("auto_sensor_check")
        .and_then(serde_yaml::Value::as_str)
    {
        None => {}
        Some("off") => p.auto_sensors = SensorCheck::Off,
        Some("odom") => p.auto_sensors = SensorCheck::Odom,
        Some("odom_scan") => p.auto_sensors = SensorCheck::OdomAndScan,
        Some(other) => {
            return Err(format!(
                "unknown auto_sensor_check '{other}' (off | odom | odom_scan)"
            ))
        }
    }
    match y.get("auto_engage").and_then(serde_yaml::Value::as_str) {
        None | Some("") => {}
        Some("hold") => p.engage = AutoEngage::Hold,
        // nuc14 (2026-12-04): an ELRS arbiter in the VESC decides; the joystick is ignored
        Some("arbiter") => p.engage = AutoEngage::Arbiter,
        // car11 (2026-12-15): a press of the auto button turns autodrive on, the next one off
        Some("toggle") => p.engage = AutoEngage::Toggle,
        Some("latch") if sim => p.engage = AutoEngage::Latch,
        Some("latch") => return Err("auto_engage=latch is refused unless sim=true".to_owned()),
        Some(other) => return Err(format!("unknown auto_engage '{other}'")),
    }
    Ok(p)
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "simple_mux", "")?;
    let y = params_to_yaml(&node);
    let params = build_params(&y)?;
    let use_estop = params.ttc_threshold.is_some();
    let needs_sensors = use_estop || params.auto_sensors != SensorCheck::Off;
    let topic = |key: &str, default: &str| {
        y.get(key)
            .and_then(serde_yaml::Value::as_str)
            .unwrap_or(default)
            .to_owned()
    };
    let rate = y
        .get("rate_hz")
        .and_then(serde_yaml::Value::as_f64)
        .unwrap_or(50.0);
    if !(rate.is_finite() && rate > 0.0) {
        return Err("rate_hz must be positive".into());
    }

    let logger = node.logger().to_owned();
    r2r::log_info!(&logger, "drive_gate: {:?}, starting stopped; caps: autodrive {} m/s, gamepad {} m/s, steering {} rad; autodrive needs fresh {:?} (< {} s)", params.engage, params.max_auto_speed, params.joy_max_speed, params.max_steering, params.auto_sensors, params.sensor_timeout);
    let params_engage = params.engage;
    let gate = Rc::new(RefCell::new(DriveGate::new(params)?));
    if y.get("use_keyboard")
        .and_then(serde_yaml::Value::as_bool)
        .unwrap_or(false)
    {
        gate.borrow_mut().set_use_keyboard(true);
    }
    let start = Instant::now();
    let now = move || start.elapsed().as_secs_f64();

    let drive_pub = node.create_publisher::<AckermannDriveStamped>(
        &topic("out_topic", "/vesc/ackermann_cmd"),
        QosProfile::default(),
    )?;
    let state_pub =
        node.create_publisher::<StringMsg>("drive_gate/state", QosProfile::default())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let mut sub = node.subscribe::<AckermannDriveStamped>(
        &topic("in_topic", "/vesc/high_level/ackermann_cmd"),
        QosProfile::default(),
    )?;
    let g = gate.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            g.borrow_mut().on_auto_cmd(
                now(),
                f64::from(m.drive.speed),
                f64::from(m.drive.steering_angle),
            );
        }
    })?;

    for (key, default, source) in [
        ("joy_topic", "/joy", JoySource::Pad),
        ("keyboard_joy_topic", "/joy_keyboard", JoySource::Keyboard),
    ] {
        let mut sub = node.subscribe::<Joy>(&topic(key, default), QosProfile::default())?;
        let g = gate.clone();
        spawner.spawn_local(async move {
            while let Some(m) = sub.next().await {
                let axes: Vec<f64> = m.axes.iter().map(|&a| f64::from(a)).collect();
                g.borrow_mut().on_joy(now(), source, &axes, &m.buttons);
            }
        })?;
    }

    if params_engage == AutoEngage::Arbiter {
        // [mode, servo, rc_steer, rc_throttle] (x1000) from vesc_driver's arbiter/state
        let mut sub = node.subscribe::<Int16MultiArray>(
            &topic("arbiter_topic", "/vesc/arbiter/state"),
            QosProfile::default(),
        )?;
        let g = gate.clone();
        spawner.spawn_local(async move {
            while let Some(m) = sub.next().await {
                if let Some(&mode) = m.data.first() {
                    g.borrow_mut().on_arbiter(now(), i32::from(mode));
                }
            }
        })?;
    }

    let mut sub = node.subscribe::<BoolMsg>(
        &topic("ego_control_topic", "/ego/use_keyboard"),
        QosProfile::default(),
    )?;
    let g = gate.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            g.borrow_mut().set_use_keyboard(m.data);
        }
    })?;

    if needs_sensors {
        let mut sub = node.subscribe::<LaserScan>(&topic("scan_topic", "/scan"), sensor_qos())?;
        let g = gate.clone();
        spawner.spawn_local(async move {
            while let Some(m) = sub.next().await {
                g.borrow_mut().on_scan(now(), convert::scan_from(&m));
            }
        })?;
        let mut sub = node.subscribe::<Odometry>(
            &topic("odom_topic", "/car_state/odom"),
            QosProfile::default(),
        )?;
        let g = gate.clone();
        spawner.spawn_local(async move {
            while let Some(m) = sub.next().await {
                g.borrow_mut().on_odom(now(), m.twist.twist.linear.x);
            }
        })?;
    }

    let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / rate))?;
    let mut clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        let mut last = None;
        while timer.tick().await.is_ok() {
            let out = gate.borrow_mut().step(now());
            let key = (out.mode, out.reason);
            if last != Some(key) {
                last = Some(key);
                let text = format!("{:?} {:?}", out.mode, out.reason);
                if out.mode == Mode::Stopped {
                    r2r::log_warn!(&logger, "{text}");
                } else {
                    r2r::log_info!(&logger, "{text}");
                }
                let _ = state_pub.publish(&StringMsg { data: text });
            }
            let stamp = clock.get_now().map(stamp_from).unwrap_or_default();
            let mut msg = AckermannDriveStamped {
                header: Header {
                    stamp,
                    frame_id: "base_link".into(),
                },
                ..Default::default()
            };
            msg.drive.speed = out.speed as f32;
            msg.drive.steering_angle = out.steering as f32;
            if let Err(e) = drive_pub.publish(&msg) {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        }
    })?;

    spin(node, pool)
}
