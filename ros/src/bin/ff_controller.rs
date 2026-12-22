//! ff path-tracking controller (UNICORN Racing): raceline (or a local plan) + localization -> drive command.
//! Rust port of team/ros/unicorn_control/unicorn_control/ff_controller.py (2026-12-09) on the core crate
//! team/crates/unicorn-ff (checked against ff_core.py on a bag: same outputs to 1e-9).
//!
//!     ros2 run unicorn_nodes ff_controller --ros-args --params-file team/ros/unicorn_control/config/ff_controller.yaml
//!         -p raceline:=<raceline.csv> -p pose_topic:=/car_state/odom -p imu_topic:=/imu/data
//!         -p drive_topic:=/vesc/high_level/ackermann_cmd -p path_topic:=/behavior_strategy
//!
//! In : `pose_topic` (Odometry: pose in map), /vesc/odom (wheel speed), `imu_topic` (yaw rate, rotated into base_link
//!      with /tf_static base_frame -> imu_frame), `path_topic` (ur_msgs/BehaviorStrategy local_wpnts: followed while
//!      fresh, else the raceline; '' = raceline only), /ilc/kappa (latched [ds, k...]: added to the feed-forward
//!      while on the raceline).
//! Out: `drive_topic` (AckermannDriveStamped), /ff/debug (Float64MultiArray: e, e_psi, kappa_ff, kappa_cmd, delta,
//!      v_cmd, g_eff, s, v, yaw_rate, on raceline 1/0, raceline s, ILC weight 0..1 (1 on the raceline or a plan
//!      within 5 cm of it, 0 from 15 cm), the plan's offset from the raceline around the car [m]; 2026-12-22),
//!      /ff/target (preview point), /ff/state (JSON, 1 Hz),
//!      /ff/raceline (Path, latched).
//! Safety: pose older than pose_timeout -> stop; off_line_stop (|e| / |e_psi| too large) -> stop, auto_resume once
//! back on the line and still for resume_hold; `enabled` false -> stop; `resume` true clears a latched stop.
//! Live parameters: ilc, ilc_speed (the /ilc/speed factor, 2026-12-22), g_right, slip_per_ay, slip_ff, slip_right, slip_offset, speed_scale, v_max, tau,
//! ff_preview, zeta, l_min, enabled, resume, learn_g, auto_resume, off_line_stop.

use futures::executor::LocalPool;
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::geometry_msgs::msg::{PointStamped, PoseStamped};
use r2r::nav_msgs::msg::{Odometry, Path};
use r2r::sensor_msgs::msg::Imu;
use r2r::std_msgs::msg::{Float64MultiArray, Header, String as StringMsg};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::BehaviorStrategy;
use r2r::{Clock, ClockType, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_ff::raceline::Field;
use unicorn_ff::{FFController, GainLearner, Params, Raceline};
use unicorn_nodes::node_util::{f64_or, now, on_msg, on_timer, str_or};
use unicorn_nodes::planner_node::watch_params;
use unicorn_nodes::{install_shutdown_handler, latched_qos, params_to_yaml, quat_from_yaw, sensor_qos, shutdown_requested, tf, NodeResult};

struct State {
    ctrl: FFController,
    global: Raceline,
    on_global: bool,
    learner: GainLearner,
    learn_g: bool,
    learn_ay_max: f64,
    use_ilc: bool,
    ilc_table: Option<(f64, Vec<f64>)>,
    use_ilc_speed: bool,
    speed_table: Option<(f64, Vec<f64>)>,
    enabled: bool,
    pose: Option<(f64, f64, f64, f64)>,
    v: f64,
    yaw_rate: f64,
    imu_row: Option<[f64; 3]>,
    path: Option<(f64, Raceline)>,
    path_timeout: f64,
    pose_timeout: f64,
    off_line_stop: bool,
    max_e: f64,
    max_epsi: f64,
    auto_resume: bool,
    resume_e: f64,
    resume_epsi: f64,
    resume_hold: f64,
    resume_since: Option<f64>,
    latched: Option<String>,
    ghint: Option<usize>,
    lap_s: Option<f64>,
    lap_t0: Option<f64>,
    laps: u32,
    t_last: Option<f64>,
    rate: f64,
    no_pose_warned: f64,
}

fn bool_or(y: &serde_yaml::Value, k: &str, d: bool) -> bool {
    y.get(k).and_then(serde_yaml::Value::as_bool).unwrap_or(d)
}

/// A double (or integer) array parameter (params_to_yaml leaves arrays out); empty when not set.
fn list_or(node: &r2r::Node, k: &str) -> Vec<f64> {
    let Ok(p) = node.params.lock() else { return vec![] };
    match p.get(k).map(|x| &x.value) {
        Some(ParameterValue::DoubleArray(v)) => v.clone(),
        Some(ParameterValue::IntegerArray(v)) => v.iter().map(|&i| i as f64).collect(),
        _ => vec![],
    }
}

fn path_msg(line: &Raceline) -> Path {
    Path {
        header: Header { frame_id: "map".into(), ..Default::default() },
        poses: (0..line.n())
            .map(|i| {
                let mut ps = PoseStamped { header: Header { frame_id: "map".into(), ..Default::default() }, ..Default::default() };
                ps.pose.position.x = line.x[i];
                ps.pose.position.y = line.y[i];
                ps.pose.orientation = quat_from_yaw(line.psi[i]);
                ps
            })
            .collect(),
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "ff_controller", "")?;
    let y = params_to_yaml(&node);
    let logger = node.logger().to_owned();
    let map = str_or(&y, "map", "");
    let ws = std::env::var("UNICORN_WS").unwrap_or_else(|_| format!("{}/unicorn_ws", std::env::var("HOME").unwrap_or_default()));
    let mut csv = str_or(&y, "raceline", "");
    if csv.is_empty() {
        csv = format!("{ws}/maps/{map}/raceline/raceline.csv");
    }
    let line = Raceline::from_csv(std::path::Path::new(&csv)).map_err(|e| format!("raceline: {e}"))?;
    let tau = f64_or(&y, "tau", 0.08);
    let sr = f64_or(&y, "slip_right", -1.0);
    let p = Params {
        l: f64_or(&y, "wheelbase", 0.33),
        tau,
        zeta: f64_or(&y, "zeta", 0.9),
        l_min: f64_or(&y, "l_min", 1.0),
        steer_max_left: f64_or(&y, "steer_max_left", 0.31),
        steer_max_right: f64_or(&y, "steer_max_right", 0.31),
        steer_rate: f64_or(&y, "steer_rate", 8.0),
        speed_scale: f64_or(&y, "speed_scale", 0.3),
        v_max: f64_or(&y, "v_max", 2.0),
        v_min_cmd: f64_or(&y, "v_min_cmd", 0.5),
        accel: f64_or(&y, "accel", 1.5),
        decel: f64_or(&y, "decel", 3.0),
        speed_preview: f64_or(&y, "speed_preview", 0.25),
        v_gain_floor: 0.5,
        ff_preview: Some(f64_or(&y, "ff_preview", 0.2)),
        slip_per_ay: f64_or(&y, "slip_per_ay", 0.0),
        slip_right: (sr >= 0.0).then_some(sr),
        slip_offset: f64_or(&y, "slip_offset", 0.0),
        slip_ff: f64_or(&y, "slip_ff", 0.0),
        g_right: f64_or(&y, "g_right", 1.0),
    };
    let mut ctrl = FFController::new(line.clone(), p.clone(), f64_or(&y, "g0", 1.0));
    ctrl.set_g_table(&list_or(&node, "g_table_v"), &list_or(&node, "g_table_g"));
    let mut learner = GainLearner::new(ctrl.g, f64_or(&y, "learn_delay", tau), p.l, f64_or(&y, "g_min", 0.6), f64_or(&y, "g_max", 1.8));
    learner.right = p.g_right;
    let rate = f64_or(&y, "rate", 50.0);
    r2r::log_info!(
        &logger,
        "raceline {csv}: {} pts, {:.1} m | speed_scale {}, v_max {}, tau {}, ff_preview {:?}, g0 {}, learn_g {} | g table {}",
        line.n(),
        line.length,
        p.speed_scale,
        p.v_max,
        p.tau,
        p.ff_preview,
        ctrl.g,
        bool_or(&y, "learn_g", true),
        if ctrl.has_g_table() { format!("{:?} -> {:?}", list_or(&node, "g_table_v"), list_or(&node, "g_table_g")) } else { "none".into() }
    );
    let st = Rc::new(RefCell::new(State {
        ctrl,
        global: line.clone(),
        on_global: true,
        learner,
        learn_g: bool_or(&y, "learn_g", true),
        learn_ay_max: f64_or(&y, "learn_ay_max", 3.5),
        use_ilc: bool_or(&y, "ilc", true),
        ilc_table: None,
        use_ilc_speed: bool_or(&y, "ilc_speed", true),
        speed_table: None,
        enabled: bool_or(&y, "enabled", true),
        pose: None,
        v: 0.0,
        yaw_rate: 0.0,
        imu_row: None,
        path: None,
        path_timeout: f64_or(&y, "path_timeout", 0.3),
        pose_timeout: f64_or(&y, "pose_timeout", 0.2),
        off_line_stop: bool_or(&y, "off_line_stop", false),
        max_e: f64_or(&y, "max_lateral_error", 0.6),
        max_epsi: f64_or(&y, "max_heading_error", 1.0),
        auto_resume: bool_or(&y, "auto_resume", true),
        resume_e: f64_or(&y, "resume_lateral_error", 0.15),
        resume_epsi: f64_or(&y, "resume_heading_error", 0.35),
        resume_hold: f64_or(&y, "resume_hold", 1.0),
        resume_since: None,
        latched: None,
        ghint: None,
        lap_s: None,
        lap_t0: None,
        laps: 0,
        t_last: None,
        rate,
        no_pose_warned: f64::NEG_INFINITY,
    }));
    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let clock = Rc::new(RefCell::new(Clock::create(ClockType::RosTime)?));
    let tnow = {
        let c = clock.clone();
        move || now(&mut c.borrow_mut())
    };

    // live parameters
    {
        let (s, lg) = (st.clone(), logger.clone());
        watch_params(&mut node, &spawner, move |name, v| {
            let f = match v {
                ParameterValue::Double(x) => Some(*x),
                ParameterValue::Integer(i) => Some(*i as f64),
                _ => None,
            };
            let b = match v {
                ParameterValue::Bool(x) => Some(*x),
                _ => None,
            };
            let mut st = s.borrow_mut();
            let st = &mut *st;
            let ok = match (name, f, b) {
                ("g_right", Some(x), _) => {
                    st.ctrl.p.g_right = x;
                    st.learner.right = x;
                    true
                }
                ("slip_per_ay", Some(x), _) => {
                    st.ctrl.p.slip_per_ay = x;
                    true
                }
                ("slip_ff", Some(x), _) => {
                    st.ctrl.p.slip_ff = x;
                    true
                }
                ("slip_right", Some(x), _) => {
                    st.ctrl.p.slip_right = (x >= 0.0).then_some(x);
                    true
                }
                ("slip_offset", Some(x), _) => {
                    st.ctrl.p.slip_offset = x;
                    true
                }
                ("speed_scale", Some(x), _) if (0.0..=1.0).contains(&x) => {
                    st.ctrl.p.speed_scale = x;
                    true
                }
                ("v_max", Some(x), _) => {
                    st.ctrl.p.v_max = x;
                    true
                }
                ("tau", Some(x), _) => {
                    st.ctrl.p.tau = x;
                    true
                }
                ("ff_preview", Some(x), _) => {
                    st.ctrl.p.ff_preview = Some(x);
                    true
                }
                ("zeta", Some(x), _) => {
                    st.ctrl.p.zeta = x;
                    true
                }
                ("l_min", Some(x), _) => {
                    st.ctrl.p.l_min = x;
                    true
                }
                ("ilc_speed", _, Some(x)) => {
                    st.use_ilc_speed = x;
                    true
                }
                ("ilc", _, Some(x)) => {
                    st.use_ilc = x;
                    true
                }
                ("auto_resume", _, Some(x)) => {
                    st.auto_resume = x;
                    true
                }
                ("off_line_stop", _, Some(x)) => {
                    st.off_line_stop = x;
                    true
                }
                ("learn_g", _, Some(x)) => {
                    st.learn_g = x;
                    true
                }
                ("enabled", _, Some(x)) => {
                    st.enabled = x;
                    if !x {
                        st.ctrl.v_cmd = 0.0;
                    }
                    true
                }
                ("resume", _, Some(true)) => {
                    r2r::log_warn!(&lg, "resume after latched stop ({:?})", st.latched);
                    st.latched = None;
                    st.ctrl.reset();
                    true
                }
                ("resume", _, Some(false)) => true,
                _ => false,
            };
            if ok {
                r2r::log_info!(&lg, "parameter {name} = {v:?}");
            } else {
                r2r::log_warn!(&lg, "parameter {name} = {v:?} not applied (not live or out of range)");
            }
        })?;
    }
    // inputs
    {
        let (s, t) = (st.clone(), tnow.clone());
        on_msg::<Odometry, _>(&mut node, &spawner, &str_or(&y, "pose_topic", "/car_state/odom"), sensor_qos(), move |m| {
            let p = &m.pose.pose;
            s.borrow_mut().pose = Some((t().0, p.position.x, p.position.y, unicorn_nodes::yaw_from_quat(&p.orientation)));
        })?;
    }
    {
        let s = st.clone();
        on_msg::<Odometry, _>(&mut node, &spawner, "/vesc/odom", QosProfile::default().keep_last(10), move |m| s.borrow_mut().v = m.twist.twist.linear.x)?;
    }
    {
        let (s, base, imu) = (st.clone(), str_or(&y, "base_frame", "base_link"), str_or(&y, "imu_frame", "imu_link"));
        on_msg::<TFMessage, _>(&mut node, &spawner, "/tf_static", tf::static_qos(), move |m| {
            for t in &m.transforms {
                if t.header.frame_id == base && t.child_frame_id == imu {
                    let q = &t.transform.rotation;
                    s.borrow_mut().imu_row = Some([2.0 * (q.x * q.z - q.y * q.w), 2.0 * (q.y * q.z + q.x * q.w), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)]);
                }
            }
        })?;
    }
    {
        let s = st.clone();
        on_msg::<Imu, _>(&mut node, &spawner, &str_or(&y, "imu_topic", "/microstrain/imu/data"), sensor_qos(), move |m| {
            let mut st = s.borrow_mut();
            if let Some(r) = st.imu_row {
                let w = &m.angular_velocity;
                st.yaw_rate = r[0] * w.x + r[1] * w.y + r[2] * w.z;
            }
        })?;
    }
    let path_topic = str_or(&y, "path_topic", "");
    if !path_topic.is_empty() {
        let (s, t) = (st.clone(), tnow.clone());
        on_msg::<BehaviorStrategy, _>(&mut node, &spawner, &path_topic, QosProfile::default().keep_last(5), move |m| {
            let w = &m.local_wpnts;
            if w.len() < 3 {
                return;
            }
            let line = Raceline::new(
                w.iter().map(|p| p.x_m).collect(),
                w.iter().map(|p| p.y_m).collect(),
                w.iter().map(|p| p.kappa_radpm).collect(),
                w.iter().map(|p| p.vx_mps).collect(),
                false,
            );
            s.borrow_mut().path = Some((t().0, line));
        })?;
        r2r::log_info!(&logger, "following the local plan on {path_topic} (raceline when none for {} s)", f64_or(&y, "path_timeout", 0.3));
    }
    {
        let s = st.clone();
        on_msg::<Float64MultiArray, _>(&mut node, &spawner, "/ilc/kappa", latched_qos(), move |m| {
            let d = &m.data;
            if d.len() > 9 && d[0] > 0.0 {
                s.borrow_mut().ilc_table = Some((d[0], d[1..].to_vec()));
            }
        })?;
    }
    {
        let s = st.clone();
        on_msg::<Float64MultiArray, _>(&mut node, &spawner, "/ilc/speed", latched_qos(), move |m| {
            let d = &m.data;
            if d.len() > 9 && d[0] > 0.0 && d[1..].iter().all(|f| f.is_finite() && (0.5..=1.5).contains(f)) {
                s.borrow_mut().speed_table = Some((d[0], d[1..].to_vec()));
            }
        })?;
    }
    // outputs
    let drive_pub = node.create_publisher::<AckermannDriveStamped>(&str_or(&y, "drive_topic", "/drive"), QosProfile::default().keep_last(10))?;
    let dbg_pub = node.create_publisher::<Float64MultiArray>("/ff/debug", QosProfile::default().keep_last(10))?;
    let tgt_pub = node.create_publisher::<PointStamped>("/ff/target", QosProfile::default().keep_last(10))?;
    let state_pub = node.create_publisher::<StringMsg>("/ff/state", QosProfile::default().keep_last(10))?;
    let path_pub = node.create_publisher::<Path>("/ff/raceline", latched_qos())?;
    path_pub.publish(&path_msg(&line))?;
    let base = str_or(&y, "base_frame", "base_link");
    let drive = Rc::new(move |stamp: r2r::builtin_interfaces::msg::Time, speed: f64, steer: f64| {
        let mut m = AckermannDriveStamped { header: Header { stamp, frame_id: base.clone() }, ..Default::default() };
        m.drive.speed = speed as f32;
        m.drive.steering_angle = steer as f32;
        drive_pub.publish(&m).ok();
    });
    {
        let (s, t, lg, drive) = (st.clone(), tnow.clone(), logger.clone(), drive.clone());
        on_timer(&mut node, &spawner, Duration::from_secs_f64(1.0 / rate), move || {
            let (now_s, stamp) = t();
            let mut st = s.borrow_mut();
            let st = &mut *st;
            let dt = st.t_last.map_or(1.0 / st.rate, |tl| (now_s - tl).clamp(1e-3, 0.1));
            st.t_last = Some(now_s);
            let stop = |st: &mut State| {
                st.ctrl.v_cmd = 0.0;
                drive(stamp.clone(), 0.0, st.ctrl.delta);
            };
            let Some((_, x, yy, yaw)) = st.pose.filter(|p| now_s - p.0 <= st.pose_timeout) else {
                if now_s - st.no_pose_warned > 2.0 {
                    r2r::log_warn!(&lg, "no fresh pose -> stop");
                    st.no_pose_warned = now_s;
                }
                return stop(st);
            };
            if st.latched.is_some() {
                // auto resume: back on the raceline, nearly still, for resume_hold
                if st.auto_resume {
                    let pr = st.global.project(x, yy, None);
                    let epsi = unicorn_ff::wrap(yaw - pr.psi);
                    if pr.e.abs() < st.resume_e && epsi.abs() < st.resume_epsi && st.v.abs() < 0.2 {
                        let since = *st.resume_since.get_or_insert(now_s);
                        if now_s - since >= st.resume_hold {
                            r2r::log_warn!(&lg, "back on the line (e {:.2} m at s {:.1}) -> resume (was: {:?})", pr.e, pr.s, st.latched);
                            st.latched = None;
                            st.resume_since = None;
                            st.ctrl.reset();
                            st.lap_s = None;
                            st.lap_t0 = None;
                        }
                    } else {
                        st.resume_since = None;
                    }
                }
                if st.latched.is_some() {
                    return stop(st);
                }
            }
            if !st.enabled {
                return stop(st);
            }
            // the line: a fresh local plan, else the raceline
            let fresh = st.path.as_ref().is_some_and(|(tr, _)| now_s - tr < st.path_timeout);
            if fresh {
                let l = st.path.as_ref().unwrap().1.clone();
                st.ctrl.set_line(l);
                st.on_global = false;
            } else if !st.on_global {
                let g = st.global.clone();
                st.ctrl.set_line(g);
                st.on_global = true;
            }
            let mut s_glob_local = None;
            let mut plan_off = 0.0;
            if st.on_global {
                st.ctrl.ilc = if st.use_ilc { st.ilc_table.clone() } else { None };
                st.ctrl.ilc_s_override = None;
                st.ctrl.ilc_weight = 1.0;
            } else {
                let pr_g = st.global.project(x, yy, st.ghint);
                st.ghint = Some(pr_g.i);
                s_glob_local = Some(pr_g.s);
                // How far the local PLAN (not the car) is from the raceline around the car: from 2 m behind to 2 m
                // past the preview point. A plan on the raceline with the car pushed wide is where the ILC must act
                // and learn; a plan around an obstacle (and the 2 m where it leaves / rejoins) is not (2026-12-22:
                // the car's own offset faded the ILC out exactly when it slid wide).
                {
                    let pr_l = st.ctrl.line.project(x, yy, st.ctrl.hint);
                    let pre = st.ctrl.p.ff_preview.unwrap_or(st.ctrl.p.tau);
                    let (a, b) = (pr_l.s - 2.0, pr_l.s + st.v.max(0.0) * pre + 2.0);
                    let mut hint = Some(pr_g.i);
                    let mut sq = a;
                    while sq <= b {
                        let (px, py) = (st.ctrl.line.at(sq, Field::X), st.ctrl.line.at(sq, Field::Y));
                        let pr = st.global.project(px, py, hint);
                        hint = Some(pr.i);
                        plan_off = f64::max(plan_off, pr.e.abs());
                        sq += 0.2;
                    }
                }
                if st.use_ilc && st.ilc_table.is_some() {
                    // full ILC while the plan is within 5 cm of the raceline, none from 15 cm
                    let w = ((0.15 - plan_off) / (0.15 - 0.05)).clamp(0.0, 1.0);
                    st.ctrl.ilc = st.ilc_table.clone();
                    st.ctrl.ilc_s_override = Some(pr_g.s);
                    st.ctrl.ilc_weight = w;
                } else {
                    st.ctrl.ilc = None;
                    st.ctrl.ilc_s_override = None;
                    st.ctrl.ilc_weight = 0.0;
                }
            }
            st.ctrl.speed_ilc = if st.use_ilc && st.use_ilc_speed { st.speed_table.clone() } else { None };
            let o = st.ctrl.step(x, yy, yaw, st.v, dt);
            if st.off_line_stop && (o.e.abs() > st.max_e || o.e_psi.abs() > st.max_epsi) {
                let why = format!("e {:.2} m, e_psi {:.0} deg at s {:.1}", o.e, o.e_psi.to_degrees(), o.s);
                r2r::log_error!(&lg, "off the raceline ({why}) -> stop{}", if st.auto_resume { ", resumes when back on the line" } else { " (latched)" });
                st.latched = Some(why);
                return stop(st);
            }
            st.learner.push_cmd(now_s, o.delta);
            if st.learn_g {
                let near = (st.v * st.yaw_rate).abs() > st.learn_ay_max;
                let c = st.ctrl.clone();
                let tbl = move |v: f64| c.g_table(v);
                let norm: Option<&dyn Fn(f64) -> f64> = if st.ctrl.has_g_table() { Some(&tbl) } else { None };
                let (v, w) = (st.v, st.yaw_rate);
                st.ctrl.g = st.learner.update(now_s, v, w, dt, o.saturated || near, norm);
            }
            let s_glob = if st.on_global {
                st.ghint = Some(o.i);
                o.s
            } else {
                s_glob_local.unwrap_or_else(|| {
                    let pr = st.global.project(x, yy, st.ghint);
                    st.ghint = Some(pr.i);
                    pr.s
                })
            };
            // laps
            if st.lap_s.is_some_and(|ls| s_glob < ls - st.global.length / 2.0) {
                if let Some(t0) = st.lap_t0 {
                    st.laps += 1;
                    r2r::log_info!(&lg, "lap {}: {:.2} s, g {:.3}", st.laps, now_s - t0, st.ctrl.g);
                }
                st.lap_t0 = Some(now_s);
            }
            st.lap_s = Some(s_glob);
            drive(stamp.clone(), o.v_cmd, o.delta);
            dbg_pub
                .publish(&Float64MultiArray {
                    data: vec![o.e, o.e_psi, o.kappa_ff, o.kappa_cmd, o.delta, o.v_cmd, o.g_eff, o.s, st.v, st.yaw_rate, if st.on_global { 1.0 } else { 0.0 }, s_glob, st.ctrl.ilc_weight, plan_off],
                    ..Default::default()
                })
                .ok();
            let sp = o.s + st.v.max(0.0) * st.ctrl.p.ff_preview.unwrap_or(st.ctrl.p.tau);
            let mut tg = PointStamped { header: Header { stamp, frame_id: "map".into() }, ..Default::default() };
            tg.point.x = st.ctrl.line.at(sp, Field::X);
            tg.point.y = st.ctrl.line.at(sp, Field::Y);
            tgt_pub.publish(&tg).ok();
        })?;
    }
    {
        let s = st.clone();
        on_timer(&mut node, &spawner, Duration::from_secs(1), move || {
            let st = s.borrow();
            let latched = st.latched.as_ref().map_or("null".to_string(), |l| format!("\"{l}\""));
            let json = format!(
                "{{\"latched\": {latched}, \"enabled\": {}, \"laps\": {}, \"g\": {:.3}, \"speed_scale\": {}, \"pose_ok\": {}}}",
                st.enabled,
                st.laps,
                st.ctrl.g,
                st.ctrl.p.speed_scale,
                st.pose.is_some()
            );
            state_pub.publish(&StringMsg { data: json }).ok();
        })?;
    }
    // spin; on SIGINT / SIGTERM send one stop (speed 0, wheels straight) before exiting, as the Python node did
    install_shutdown_handler();
    let (mut node, mut pool) = (node, pool);
    while !shutdown_requested() {
        node.spin_once(Duration::from_millis(2));
        pool.run_until_stalled();
    }
    let (_, stamp) = tnow();
    drive(stamp, 0.0, 0.0);
    node.spin_once(Duration::from_millis(20));
    drop(pool);
    drop(node);
    std::process::exit(0)
}
