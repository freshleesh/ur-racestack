//! ROS 2 node for `unicorn_tools::stack_master::vesc_calibration`. Replaces
//! `stack_master/scripts/vesc_calibration_node.py`. Node name `vesc_calibration`.
//!
//! The original's sequence thread is a state machine stepped on a 2 ms wall timer, so no callback
//! blocks. Parameter requests to the VESC nodes run on their own tasks, with the original's timeouts.
//! Commands stop when this process dies, as the mux treats them as stale after 1 s. The original
//! also publishes five zero commands on Ctrl-C, which this does not: r2r exposes no shutdown hook.

use futures::future::{select, Either};
use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::nav_msgs::msg::{Odometry, Path};
use r2r::rcl_interfaces::msg::{Parameter, ParameterValue as ValueMsg};
use r2r::rcl_interfaces::srv::{GetParameters, SetParameters};
use r2r::sensor_msgs::msg::{Imu, Joy};
use r2r::std_srvs::srv::Trigger;
use r2r::{Client, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use unicorn_nodes::tools::{delay, now_of, ns_of, package_share, ros_clock, Params, Pitwall};
use unicorn_nodes::{spin, stamp_from, NodeResult};
use unicorn_tools::pitwall::Telemetry;
use unicorn_tools::stack_master::vesc_calibration::{
    write_yaml_gains, CalibOdom, RelativePath, VescCalibParams, VescCalibration, VescGains,
};

const GAIN_NAMES: [&str; 4] = [
    "speed_to_erpm_gain",
    "speed_to_erpm_offset",
    "steering_angle_to_servo_gain",
    "steering_angle_to_servo_offset",
];

/// The original's sequence uses `time.time()`, not the ROS clock.
fn wall() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn calib_odom(m: &Odometry) -> CalibOdom {
    let (p, q, t) = (
        &m.pose.pose.position,
        &m.pose.pose.orientation,
        &m.twist.twist,
    );
    CalibOdom {
        stamp_ns: ns_of(&m.header.stamp),
        x: p.x,
        y: p.y,
        qx: q.x,
        qy: q.y,
        qz: q.z,
        qw: q.w,
        vx: t.linear.x,
        vy: t.linear.y,
        wz: t.angular.z,
    }
}

fn path_msg(path: &RelativePath, frame: &str) -> Path {
    let mut out = Path::default();
    out.header.frame_id = frame.to_owned();
    if let Some(last) = path.poses.back() {
        out.header.stamp = stamp_from(Duration::from_nanos(last.stamp_ns.max(0) as u64));
    }
    out.poses = path
        .poses
        .iter()
        .map(|p| {
            let mut s = PoseStamped::default();
            s.header.stamp = stamp_from(Duration::from_nanos(p.stamp_ns.max(0) as u64));
            s.header.frame_id = frame.to_owned();
            s.pose.position.x = p.x;
            s.pose.position.y = p.y;
            s.pose.orientation.z = p.qz;
            s.pose.orientation.w = p.qw;
            s
        })
        .collect();
    out
}

/// `wait_for_service`: a request sent before discovery would be lost.
async fn wait_for<T: 'static + r2r::WrappedServiceTypeSupport>(
    client: &Client<T>,
    timeout: Duration,
) -> Option<()> {
    let available = r2r::Node::is_available(client).ok()?;
    match select(Box::pin(available), Box::pin(delay(timeout))).await {
        Either::Left((Ok(()), _)) => Some(()),
        _ => None,
    }
}

/// The clients for one VESC node.
struct VescClient {
    name: String,
    get: Client<GetParameters::Service>,
    set: Client<SetParameters::Service>,
}

impl VescClient {
    fn create(node: &mut r2r::Node, name: &str) -> r2r::Result<Self> {
        Ok(Self {
            name: name.to_owned(),
            get: node.create_client::<GetParameters::Service>(
                &format!("{name}/get_parameters"),
                QosProfile::default(),
            )?,
            set: node.create_client::<SetParameters::Service>(
                &format!("{name}/set_parameters"),
                QosProfile::default(),
            )?,
        })
    }

    /// `_fetch_gains`.
    async fn fetch(&self, timeout: Duration) -> Option<VescGains> {
        wait_for(&self.get, timeout).await?;
        let req = GetParameters::Request {
            names: GAIN_NAMES.iter().map(ToString::to_string).collect(),
        };
        let fut = self.get.request(&req).ok()?;
        let res = match select(Box::pin(fut), Box::pin(delay(timeout))).await {
            Either::Left((Ok(r), _)) => r,
            _ => return None,
        };
        let v = |i: usize| res.values.get(i).map_or(0.0, |x: &ValueMsg| x.double_value);
        Some(VescGains {
            speed_to_erpm_gain: v(0),
            speed_to_erpm_offset: v(1),
            steering_angle_to_servo_gain: v(2),
            steering_angle_to_servo_offset: v(3),
        })
    }

    /// One node of `_push_params`.
    async fn push(&self, params: &[(&str, f64)], timeout: Duration) -> bool {
        if wait_for(&self.set, timeout).await.is_none() {
            return false;
        }
        let parameters = params
            .iter()
            .map(|(n, v)| Parameter {
                name: (*n).to_owned(),
                value: ValueMsg {
                    type_: 3,
                    double_value: *v,
                    ..Default::default()
                },
            })
            .collect();
        let Ok(fut) = self.set.request(&SetParameters::Request { parameters }) else {
            return false;
        };
        match select(Box::pin(fut), Box::pin(delay(timeout))).await {
            Either::Left((Ok(r), _)) => r.results.iter().all(|x| x.successful),
            _ => false,
        }
    }
}

struct Shared {
    calib: RefCell<VescCalibration>,
    pitwall: RefCell<Pitwall>,
    sync: Vec<VescClient>,
    source: VescClient,
    config_path: PathBuf,
    logger: String,
}

impl Shared {
    async fn push_all(&self, params: &[(&str, f64)]) -> bool {
        let mut all_ok = true;
        for c in &self.sync {
            if !c.push(params, Duration::from_secs(3)).await {
                r2r::log_warn!(
                    &self.logger,
                    "{} rejected some params or is unreachable",
                    c.name
                );
                all_ok = false;
            }
        }
        all_ok
    }

    /// `_save_config`.
    async fn save(&self) -> (bool, String) {
        let gains = match self.source.fetch(Duration::from_secs(3)).await {
            Some(g) => g,
            None => {
                r2r::log_warn!(
                    &self.logger,
                    "could not read live gains from {}; saving last-known cur_* values",
                    self.source.name
                );
                self.calib.borrow().current_gains()
            }
        };
        let path = self.config_path.display().to_string();
        let written = std::fs::read_to_string(&self.config_path)
            .and_then(|t| std::fs::write(&self.config_path, write_yaml_gains(&t, &gains)));
        if let Err(e) = written {
            r2r::log_error!(&self.logger, "write {path} failed: {e}");
            return (false, format!("failed to write {path}"));
        }
        let params = [
            (GAIN_NAMES[0], gains.speed_to_erpm_gain),
            (GAIN_NAMES[1], gains.speed_to_erpm_offset),
            (GAIN_NAMES[2], gains.steering_angle_to_servo_gain),
            (GAIN_NAMES[3], gains.steering_angle_to_servo_offset),
        ];
        self.push_all(&params).await;
        self.calib.borrow_mut().set_current_gains(gains);
        self.pitwall
            .borrow_mut()
            .event("saved vesc config -> vehicle_config.yaml");
        let msg = format!(
            "saved vesc gains to {path} (speed_gain={:.1} steer_gain={:.4} steer_offset={:.4})",
            gains.speed_to_erpm_gain,
            gains.steering_angle_to_servo_gain,
            gains.steering_angle_to_servo_offset
        );
        r2r::log_info!(&self.logger, "{msg}");
        (true, msg)
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "vesc_calibration", "")?;
    let p = Params::of(&node);
    let d = VescCalibParams::default();
    let params = VescCalibParams {
        wheelbase: p.f64("wheelbase", d.wheelbase),
        path_max_len: p.i64("path_max_len", d.path_max_len as i64).max(0) as usize,
        cur_speed_to_erpm_gain: p.f64("cur_speed_to_erpm_gain", d.cur_speed_to_erpm_gain),
        cur_speed_to_erpm_offset: p.f64("cur_speed_to_erpm_offset", d.cur_speed_to_erpm_offset),
        cur_steering_angle_to_servo_gain: p.f64(
            "cur_steering_angle_to_servo_gain",
            d.cur_steering_angle_to_servo_gain,
        ),
        cur_steering_angle_to_servo_offset: p.f64(
            "cur_steering_angle_to_servo_offset",
            d.cur_steering_angle_to_servo_offset,
        ),
        cmd_speed: p.f64("cmd_speed", d.cmd_speed),
        cmd_steer: p.f64("cmd_steer", d.cmd_steer),
        steer_zero_tol: p.f64("steer_zero_tol", d.steer_zero_tol),
        settle_time: p.f64("settle_time", d.settle_time),
        settle_timeout: p.f64("settle_timeout", d.settle_timeout),
        steady_window: p.f64("steady_window", d.steady_window),
        steady_band: p.f64("steady_band", d.steady_band),
        measure_time: p.f64("measure_time", d.measure_time),
        pause_time: p.f64("pause_time", d.pause_time),
        ramp_time: p.f64("ramp_time", d.ramp_time),
        cmd_rate: p.f64("cmd_rate", d.cmd_rate),
        min_speed: p.f64("min_speed", d.min_speed),
        max_abs_speed: p.f64("max_abs_speed", d.max_abs_speed),
        max_abs_steer: p.f64("max_abs_steer", d.max_abs_steer),
        manual_enable: p.bool("manual_enable", d.manual_enable),
        joy_autostart_enable: p.bool("joy_autostart_enable", d.joy_autostart_enable),
        joy_autostart_button: p.i64("joy_autostart_button", d.joy_autostart_button),
        joy_abort_button: p.i64("joy_abort_button", d.joy_abort_button),
        fix_calibration_abort: p.bool("fix_calibration_abort", d.fix_calibration_abort),
    };
    if !(params.cmd_rate > 0.0) {
        return Err(format!("cmd_rate must be positive, got {}", params.cmd_rate).into());
    }
    let cmd_rate = params.cmd_rate;
    let frame = p.string("path_frame", "odom");
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);

    let source_name = p.string("source_node", "/vesc/ackermann_to_vesc_node");
    let sync_names = p.strings("sync_nodes").unwrap_or_else(|| {
        vec![
            "/vesc/ackermann_to_vesc_node".into(),
            "/vesc/vesc_to_odom_node".into(),
        ]
    });
    let configured = p.string("vehicle_config_path", "");
    let config_path = if configured.is_empty() {
        package_share("stack_master")
            .map_or_else(PathBuf::new, |s| s.join("config/CAR/vehicle_config.yaml"))
    } else {
        PathBuf::from(configured)
    };

    let cmd_pub = node.create_publisher::<AckermannDriveStamped>(
        &p.string("cmd_topic", "/vesc/high_level/ackermann_cmd"),
        QosProfile::default(),
    )?;
    let exp_pub = Rc::new(
        node.create_publisher::<Path>("~/expected_path", QosProfile::default().keep_last(1))?,
    );
    let est_pub = Rc::new(
        node.create_publisher::<Path>("~/estimated_path", QosProfile::default().keep_last(1))?,
    );

    let pitwall = Pitwall::new(
        &mut node,
        &[
            "calib/v_meas",
            "calib/yaw_rate",
            "calib/imu_yaw_rate",
            "calib/speed_cmd",
            "calib/steer_cmd",
            "calib/settle_extra_s",
            "calib/v_pose",
            "calib/yaw_rate_pose",
            "calib/v_meas_pt",
            "calib/drift_pt",
            "calib/delta_meas_pt",
        ],
    )?;
    let mut sync = Vec::with_capacity(sync_names.len());
    for n in &sync_names {
        sync.push(VescClient::create(&mut node, n)?);
    }
    let source = VescClient::create(&mut node, &source_name)?;
    let shared = Rc::new(Shared {
        calib: RefCell::new(VescCalibration::new(params)),
        pitwall: RefCell::new(pitwall),
        sync,
        source,
        config_path,
        logger: logger.clone(),
    });

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // `_read_current_gains`: best effort, after the original's 5 s wait for the service.
    let s = shared.clone();
    spawner.spawn_local(async move {
        match s.source.fetch(Duration::from_secs(5)).await {
            Some(g) => {
                s.calib.borrow_mut().apply_fetched_gains(g);
                let c = s.calib.borrow().current_gains();
                r2r::log_info!(&s.logger, "read current gains from {}: speed_gain={:.1} steer_gain={:.4} steer_offset={:.4}", s.source.name, c.speed_to_erpm_gain, c.steering_angle_to_servo_gain, c.steering_angle_to_servo_offset);
            }
            None => r2r::log_warn!(&s.logger, "source_node {} gains unreadable; using config-default current gains", s.source.name),
        }
    })?;

    let mut sub = node.subscribe::<Odometry>(
        &p.string("odom_topic", "/car_state/odom"),
        QosProfile::default().keep_last(20),
    )?;
    let (s, pubr, f) = (shared.clone(), est_pub.clone(), frame.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut calib = s.calib.borrow_mut();
            calib.on_odom(&calib_odom(&m), wall(), &mut *s.pitwall.borrow_mut());
            if calib.running() {
                let _ = pubr.publish(&path_msg(&calib.estimated_path, &f));
            }
        }
    })?;

    let mut sub = node.subscribe::<Odometry>(
        &p.string("expected_odom_topic", "/vesc/odom"),
        QosProfile::default().keep_last(20),
    )?;
    let (s, pubr, f) = (shared.clone(), exp_pub.clone(), frame.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut calib = s.calib.borrow_mut();
            calib.on_vesc_odom(&calib_odom(&m));
            if calib.running() {
                let _ = pubr.publish(&path_msg(&calib.expected_path, &f));
            }
        }
    })?;

    let mut sub = node.subscribe::<Imu>(
        &p.string("imu_topic", "/vesc/sensors/imu"),
        QosProfile::default().keep_last(50),
    )?;
    let s = shared.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            s.calib
                .borrow()
                .on_imu(m.angular_velocity.z, &mut *s.pitwall.borrow_mut());
        }
    })?;

    let mut sub = node.subscribe::<Joy>(&p.string("joy_topic", "/joy"), QosProfile::default())?;
    let (s, ep, ap, f) = (
        shared.clone(),
        exp_pub.clone(),
        est_pub.clone(),
        frame.clone(),
    );
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut calib = s.calib.borrow_mut();
            let was_running = calib.running();
            calib.on_joy(&m.buttons, wall(), &mut *s.pitwall.borrow_mut());
            if calib.running() && !was_running {
                // The new session cleared both paths.
                let _ = ep.publish(&path_msg(&calib.expected_path, &f));
                let _ = ap.publish(&path_msg(&calib.estimated_path, &f));
            }
        }
    })?;

    let mut timer = node.create_timer(Duration::from_secs_f64(1.0 / cmd_rate))?;
    let (s, log) = (shared.clone(), logger.clone());
    spawner.spawn_local(async move {
        while timer.tick().await.is_ok() {
            let (speed, steer) = s.calib.borrow().cmd_tick(&mut *s.pitwall.borrow_mut());
            let mut msg = AckermannDriveStamped::default();
            msg.header.stamp = now_of(&clock).map(stamp_from).unwrap_or_default();
            msg.drive.speed = speed as f32;
            msg.drive.steering_angle = steer as f32;
            if let Err(e) = cmd_pub.publish(&msg) {
                r2r::log_error!(&log, "publish failed: {e}");
            }
        }
    })?;

    let mut stepper = node.create_wall_timer(Duration::from_millis(2))?;
    let s = shared.clone();
    spawner.spawn_local(async move {
        while stepper.tick().await.is_ok() {
            let now = wall();
            let mut calib = s.calib.borrow_mut();
            if now >= calib.next_wake() {
                calib.step(now, &mut *s.pitwall.borrow_mut());
            }
        }
    })?;

    let mut srv = node.create_service::<Trigger::Service>("~/stop", QosProfile::default())?;
    let s = shared.clone();
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            s.calib.borrow_mut().on_stop();
            let _ = req.respond(Trigger::Response {
                success: true,
                message: "abort requested; motion stopped".into(),
            });
        }
    })?;

    let mut srv = node.create_service::<Trigger::Service>("~/reset", QosProfile::default())?;
    let (s, ep, ap, f) = (shared.clone(), exp_pub, est_pub, frame);
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let mut calib = s.calib.borrow_mut();
            calib.on_reset(&mut *s.pitwall.borrow_mut());
            let _ = ep.publish(&path_msg(&calib.expected_path, &f));
            let _ = ap.publish(&path_msg(&calib.estimated_path, &f));
            let _ = req.respond(Trigger::Response {
                success: true,
                message: "reset".into(),
            });
        }
    })?;

    let mut srv = node.create_service::<Trigger::Service>("~/apply", QosProfile::default())?;
    let s = shared.clone();
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let Some(plan) = s.calib.borrow().apply_plan() else {
                let _ = req.respond(Trigger::Response {
                    success: false,
                    message: "no result yet to apply".into(),
                });
                continue;
            };
            let ok = s.push_all(&plan).await;
            if ok {
                s.calib.borrow_mut().commit_applied();
            }
            let message = if ok {
                format!("applied {} params to {} node(s)", plan.len(), s.sync.len())
            } else {
                "some nodes rejected params (see log)".to_owned()
            };
            r2r::log_info!(&s.logger, "{message}");
            s.pitwall.borrow_mut().event(&format!(
                "applied calibration to {} vesc node(s)",
                s.sync.len()
            ));
            let _ = req.respond(Trigger::Response {
                success: ok,
                message,
            });
        }
    })?;

    let mut srv = node.create_service::<Trigger::Service>("~/save", QosProfile::default())?;
    let s = shared.clone();
    spawner.spawn_local(async move {
        while let Some(req) = srv.next().await {
            let (success, message) = s.save().await;
            let _ = req.respond(Trigger::Response { success, message });
        }
    })?;

    let (handler, mut changes) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    let params_map = node.params.clone();
    let s = shared;
    spawner.spawn_local(async move {
        let (mut sp, mut st) = (p.f64("cmd_speed", 1.5), p.f64("cmd_steer", 0.0));
        while let Some((name, value)) = changes.next().await {
            let number = match &value {
                ParameterValue::Double(d) => Some(*d),
                ParameterValue::Integer(i) => Some(*i as f64),
                _ => None,
            };
            match (name.as_str(), &value, number) {
                ("manual_enable", ParameterValue::Bool(b), _) => {
                    s.calib.borrow_mut().set_manual_enable(*b)
                }
                ("cmd_speed", _, Some(v)) => {
                    sp = v;
                    s.calib.borrow_mut().set_setpoint(sp, st);
                }
                ("cmd_steer", _, Some(v)) => {
                    st = v;
                    s.calib.borrow_mut().set_setpoint(sp, st);
                }
                ("save_config", ParameterValue::Bool(true), _) => {
                    let (_, msg) = s.save().await;
                    r2r::log_info!(&s.logger, "save_config toggle: {msg}");
                    delay(Duration::from_millis(200)).await;
                    if let Ok(mut map) = params_map.lock() {
                        if let Some(entry) = map.get_mut("save_config") {
                            entry.value = ParameterValue::Bool(false);
                        }
                    }
                }
                _ => {}
            }
        }
    })?;

    r2r::log_info!(&logger, "vesc_calibration ready. Set cmd_speed/cmd_steer, then press AUTODRIVE on the joystick to drive that ONE point.");
    spin(node, pool)
}
