//! ROS 2 node for `unicorn_state_machine`. Replaces `state_machine/state_machine_node.py`: same node
//! name, topics, QoS, parameter file and timer rate.

use futures::{executor::LocalPool, executor::LocalSpawner, task::LocalSpawnExt, StreamExt};
use r2r::nav_msgs::msg::Odometry;
use r2r::rcl_interfaces::msg::{ParameterEvent, ParameterValue as ParameterValueMsg};
use r2r::std_msgs::msg::{
    Bool as BoolMsg, Float32, Float32MultiArray, Header, String as StringMsg,
};
use r2r::ur_msgs::msg as ur;
use r2r::vesc_msgs::msg::VescStateStamped;
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, Parameter, ParameterValue, Publisher, QosProfile, RosParams};
use std::cell::{Cell, RefCell};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use unicorn_core::msgs::PredictionArray;
use unicorn_core::Wpnt;
use unicorn_nodes::convert::{self, prediction_from, stamp_secs, wpnts_from, wpnts_to};
use unicorn_nodes::{markers, params_to_yaml, stamp_from, NodeResult};
use unicorn_state_machine::{
    GlobalplanVelocity, ParamValue, PlannerSet, Sectors, StateMachine, StateMachineParams,
    StateType, StepError, VehicleParams, VelocityPlanner, WpntArray,
};

/// `QoSProfile(depth=10)`: reliable and volatile, as every original subscription.
fn qos10() -> QosProfile {
    QosProfile::default().keep_last(10).reliable().volatile()
}

fn qos_depth(depth: usize) -> QosProfile {
    QosProfile::default().keep_last(depth).reliable().volatile()
}

/// `get_package_share_directory`: the first `<prefix>/share/<package>` on `AMENT_PREFIX_PATH`.
fn package_share(package: &str) -> Option<PathBuf> {
    let prefixes = std::env::var("AMENT_PREFIX_PATH").ok()?;
    prefixes
        .split(':')
        .map(|p| Path::new(p).join("share").join(package))
        .find(|p| p.is_dir())
}

fn to_param_value(v: &ParameterValue) -> ParamValue {
    match v {
        ParameterValue::Bool(b) => ParamValue::Bool(*b),
        ParameterValue::Integer(i) => ParamValue::Int(*i),
        ParameterValue::Double(d) => ParamValue::Double(*d),
        ParameterValue::String(s) => ParamValue::Str(s.clone()),
        _ => ParamValue::Other,
    }
}

fn from_param_value(v: ParamValue) -> ParameterValue {
    match v {
        ParamValue::Bool(b) => ParameterValue::Bool(b),
        ParamValue::Int(i) => ParameterValue::Integer(i),
        ParamValue::Double(d) => ParameterValue::Double(d),
        ParamValue::Str(s) => ParameterValue::String(s),
        ParamValue::Other => ParameterValue::NotSet,
    }
}

/// `_param_msg_value`: bool, integer and double only.
fn event_value(v: &ParameterValueMsg) -> ParamValue {
    match v.type_ {
        1 => ParamValue::Bool(v.bool_value),
        2 => ParamValue::Int(v.integer_value),
        3 => ParamValue::Double(v.double_value),
        _ => ParamValue::Other,
    }
}

/// Rejects what the original's parameter descriptors reject, by answering the set-parameter service
/// with a failure. It holds no values: reads fall through to the node's own map.
struct RangeCheck(StateMachineParams);

impl RosParams for RangeCheck {
    fn register_parameters(
        &mut self,
        _prefix: &str,
        _param: Option<Parameter>,
        _params: &mut r2r::indexmap::IndexMap<String, Parameter>,
    ) -> r2r::Result<()> {
        Ok(())
    }

    fn get_parameter(&mut self, param_name: &str) -> r2r::Result<ParameterValue> {
        Err(r2r::Error::InvalidParameterName {
            name: param_name.to_owned(),
        })
    }

    fn set_parameter(&mut self, param_name: &str, param_val: &ParameterValue) -> r2r::Result<()> {
        self.check_parameter(param_name, param_val)?;
        self.0
            .store_checked(param_name, &to_param_value(param_val))
            .map_err(|e| r2r::Error::ParameterValueConv {
                name: param_name.to_owned(),
                msg: e.to_string(),
            })
    }

    fn check_parameter(&self, param_name: &str, param_val: &ParameterValue) -> r2r::Result<()> {
        self.0
            .check(param_name, &to_param_value(param_val))
            .map_err(|e| r2r::Error::ParameterValueConv {
                name: param_name.to_owned(),
                msg: e.to_string(),
            })
    }
}

/// At most one log line per period, for conditions that repeat every tick.
struct Throttle {
    period: Duration,
    last: Cell<Option<Instant>>,
}

impl Throttle {
    fn new(secs: f64) -> Self {
        Self {
            period: Duration::from_secs_f64(secs),
            last: Cell::new(None),
        }
    }

    fn ready(&self) -> bool {
        let now = Instant::now();
        let due = self
            .last
            .get()
            .is_none_or(|t| now.duration_since(t) >= self.period);
        if due {
            self.last.set(Some(now));
        }
        due
    }
}

struct Pubs {
    behavior_strategy: Publisher<ur::BehaviorStrategy>,
    local_wpnts: Publisher<ur::WpntArray>,
    local_markers: Publisher<MarkerArray>,
    state: Publisher<StringMsg>,
    debug: Publisher<StringMsg>,
    state_marker: Publisher<Marker>,
    emergency: Publisher<Marker>,
    ot_section_check: Publisher<BoolMsg>,
    save_start_traj: Publisher<BoolMsg>,
    trailing_marker: Publisher<Marker>,
    overtaking_marker: Publisher<Marker>,
    latency: Option<Publisher<Float32>>,
}

struct Shared {
    sm: RefCell<StateMachine>,
    clock: RefCell<Clock>,
    pubs: Pubs,
    logger: String,
    markers: bool,
    params: Arc<Mutex<r2r::indexmap::IndexMap<String, Parameter>>>,
    stack_master: Option<PathBuf>,
    timer_generation: Cell<u64>,
    pending_rate: Cell<Option<f64>>,
    step_error_log: Throttle,
    low_volt_log: Throttle,
    ftg_log: Throttle,
    vel_failures_seen: Cell<u64>,
}

impl Shared {
    fn now(&self) -> Option<Duration> {
        match self.clock.borrow_mut().get_now() {
            Ok(d) => Some(d),
            Err(e) => {
                r2r::log_error!(&self.logger, "clock read failed: {e}");
                None
            }
        }
    }

    /// `now_sec()`: the same formula as `time_to_float`. A callback needing it is skipped if the
    /// clock cannot be read.
    fn now_secs(&self) -> Option<f64> {
        self.now().map(|d| stamp_secs(&stamp_from(d)))
    }

    /// The original dies on these; here it is logged, and the planner's speeds stay.
    fn log_vel_failures(&self) {
        let total = self.sm.borrow().vel_plan_failures;
        if total != self.vel_failures_seen.replace(total) {
            r2r::log_error!(
                &self.logger,
                "velocity planner failed ({total} so far); keeping planner speeds"
            );
        }
    }

    /// Resets a momentary rqt button, as `_handle_momentary_params` does.
    fn reset_button(&self, name: &str) {
        match self.params.lock() {
            Ok(mut p) => {
                p.insert(name.to_owned(), Parameter::new(ParameterValue::Bool(false)));
            }
            Err(e) => r2r::log_error!(&self.logger, "parameter lock failed: {e}"),
        }
    }

    fn publish<T: r2r::WrappedTypesupport + 'static>(&self, publisher: &Publisher<T>, msg: &T) {
        if let Err(e) = publisher.publish(msg) {
            r2r::log_error!(&self.logger, "publish failed: {e}");
        }
    }

    /// `loop()`.
    fn tick(&self) {
        let start = Instant::now();
        let Some(now) = self.now() else {
            return;
        };
        let stamp = stamp_from(now);
        let mut sm = self.sm.borrow_mut();
        let out = match sm.step(stamp_secs(&stamp)) {
            Ok(out) => out.clone(),
            Err(e @ StepError::NotReady(_)) => {
                if self.step_error_log.ready() {
                    r2r::log_info!(&self.logger, "{e}");
                }
                return;
            }
            Err(e) => {
                if self.step_error_log.ready() {
                    r2r::log_error!(&self.logger, "tick skipped: {e}");
                }
                return;
            }
        };
        let raceline_center = out.low_voltage.then(|| sm.raceline_mean_xy());
        if out.save_params_requested {
            match &self.stack_master {
                Some(share) => {
                    let path = share.join("config/state_machine_params.yaml");
                    match sm.save_params_to_yaml(&path) {
                        Ok(()) => {
                            r2r::log_info!(&self.logger, "saved params to {}", path.display())
                        }
                        Err(e) => r2r::log_error!(&self.logger, "failed to save params: {e}"),
                    }
                }
                None => r2r::log_error!(&self.logger, "cannot locate state_machine_params.yaml"),
            }
            self.reset_button("save_params");
        }
        drop(sm);

        let pubs = &self.pubs;
        if out.publish_save_start_traj {
            self.publish(&pubs.save_start_traj, &BoolMsg { data: true });
            self.reset_button("save_start_traj");
        }
        for inside in &out.ot_section_checks {
            self.publish(&pubs.ot_section_check, &BoolMsg { data: *inside });
        }
        if out.low_voltage && self.low_volt_log.ready() {
            r2r::log_error!(&self.logger, "VOLTS TOO LOW, STOP THE CAR");
        }
        if out.decided_by == Some(unicorn_state_machine::Override::FtgZone) && self.ftg_log.ready()
        {
            r2r::log_warn!(&self.logger, "FTGONLY sector !!!");
        }

        if let Some(debug) = &out.debug {
            self.publish(
                &pubs.debug,
                &StringMsg {
                    data: debug.to_json().to_string(),
                },
            );
        }

        let local = wpnts_to(&out.local_wpnts);
        self.publish(
            &pubs.behavior_strategy,
            &ur::BehaviorStrategy {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: String::new(),
                },
                local_wpnts: local.clone(),
                need_vel_planner: out.need_vel_planner,
                state: out.state.as_str().to_owned(),
                overtaking_targets: convert::obstacles_to(&out.overtaking_targets),
                trailing_targets: convert::obstacles_to(&out.trailing_targets),
            },
        );
        self.publish(
            &pubs.state,
            &StringMsg {
                data: out.state.as_str().to_owned(),
            },
        );
        self.publish(
            &pubs.state_marker,
            &state_marker(&out.state_marker_xy, out.state, &stamp),
        );
        self.publish(
            &pubs.local_wpnts,
            &ur::WpntArray {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: "map".to_owned(),
                },
                wpnts: local,
            },
        );

        if self.markers {
            self.publish(
                &pubs.local_markers,
                &local_markers(&out.local_wpnts, &stamp),
            );
            let first = |v: &[unicorn_core::msgs::Obstacle]| v.first().map(|o| [o.x_m, o.y_m]);
            self.publish(
                &pubs.overtaking_marker,
                &target_marker(first(&out.overtaking_targets), [0.0, 0.0, 1.0, 1.0]),
            );
            self.publish(
                &pubs.trailing_marker,
                &target_marker(first(&out.trailing_targets), [0.0, 1.0, 0.0, 1.0]),
            );
        }
        // The operator's battery warning, not debug output, so `markers` does not control it.
        if let Some(center) = raceline_center {
            self.publish(&pubs.emergency, &battery_marker(center, &stamp));
        }

        if let Some(latency) = &pubs.latency {
            let data = 1.0 / start.elapsed().as_secs_f32();
            self.publish(latency, &Float32 { data });
        }
    }
}

fn state_marker(
    xy: &[f64; 2],
    state: StateType,
    stamp: &r2r::builtin_interfaces::msg::Time,
) -> Marker {
    let [r, g, b] = state.marker_color();
    let mut m = markers::at("map", 1, markers::SPHERE, xy[0], xy[1], 1.0, [r, g, b, 1.0]);
    m.header.stamp = stamp.clone();
    m
}

/// One line in place of the original's sphere per waypoint; RViz is the only reader.
fn local_markers(wpnts: &[Wpnt], stamp: &r2r::builtin_interfaces::msg::Time) -> MarkerArray {
    let clear = Marker {
        action: markers::DELETEALL,
        ..Default::default()
    };
    let mut line = markers::line(
        "map",
        1,
        0.15,
        [0.0, 1.0, 0.0, 1.0],
        wpnts.iter().map(|w| [w.x_m, w.y_m]),
    );
    line.header.stamp = stamp.clone();
    MarkerArray {
        markers: vec![clear, line],
    }
}

fn target_marker(xy: Option<[f64; 2]>, color: [f32; 4]) -> Marker {
    match xy {
        Some([x, y]) => markers::at("map", 0, markers::SPHERE, x, y, 0.5, color),
        None => Marker {
            header: Header {
                frame_id: "map".to_owned(),
                ..Default::default()
            },
            action: markers::DELETEALL,
            ..Default::default()
        },
    }
}

/// `publish_not_ready_marker`.
fn battery_marker(center: [f64; 2], stamp: &r2r::builtin_interfaces::msg::Time) -> Marker {
    let mut m = markers::at(
        "map",
        1,
        markers::TEXT,
        center[0],
        center[1],
        4.69,
        [1.0, 0.0, 0.0, 1.0],
    );
    m.header.stamp = stamp.clone();
    m.pose.position.z = 1.0;
    m.text = "BATTERY TOO LOW!!!".to_owned();
    m
}

fn on<T: r2r::WrappedTypesupport + 'static>(
    node: &mut r2r::Node,
    spawner: &LocalSpawner,
    topic: &str,
    qos: QosProfile,
    mut f: impl FnMut(T) + 'static,
) -> NodeResult {
    let mut sub = node.subscribe::<T>(topic, qos)?;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            f(m);
        }
    })?;
    Ok(())
}

fn wpnt_array(m: &ur::WpntArray) -> WpntArray {
    WpntArray {
        stamp: stamp_secs(&m.header.stamp),
        wpnts: Arc::new(wpnts_from(&m.wpnts)),
    }
}

fn prediction_array(m: &ur::PredictionArray) -> PredictionArray {
    PredictionArray {
        id: m.id,
        dt: m.dt,
        predictions: m.predictions.iter().map(prediction_from).collect(),
    }
}

/// Runs `tick` until a `rate` change starts a replacement with a new period.
fn spawn_timer(
    node: &mut r2r::Node,
    spawner: &LocalSpawner,
    s: &Rc<Shared>,
    rate: f64,
) -> NodeResult {
    let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / rate))?;
    let generation = s.timer_generation.get() + 1;
    s.timer_generation.set(generation);
    let s = s.clone();
    spawner.spawn_local(async move {
        while timer.tick().await.is_ok() {
            if s.timer_generation.get() != generation {
                break;
            }
            s.tick();
        }
    })?;
    Ok(())
}

fn subscribe_all(
    node: &mut r2r::Node,
    spawner: &LocalSpawner,
    s: &Rc<Shared>,
    ot_planner: &str,
    sim: bool,
) -> NodeResult {
    macro_rules! sub {
        ($topic:expr, $ty:ty, |$sh:ident, $m:ident| $body:expr) => {{
            let $sh = s.clone();
            on::<$ty>(node, spawner, $topic, qos10(), move |$m| $body)?;
        }};
    }

    sub!("/car_state/odom", Odometry, |s, m| s
        .sm
        .borrow_mut()
        .odom_cb(&convert::odom_from(&m)));
    sub!("/car_state/odom_frenet", Odometry, |s, m| s
        .sm
        .borrow_mut()
        .frenet_pose_cb(&convert::odom_from(&m)));
    sub!("/global_waypoints_scaled", ur::WpntArray, |s, m| {
        if let Err(e) = s.sm.borrow_mut().glb_wpnts_cb(wpnt_array(&m)) {
            r2r::log_error!(&s.logger, "rejected /global_waypoints_scaled: {e}");
        }
    });
    sub!("/global_waypoints", ur::WpntArray, |s, m| s
        .sm
        .borrow_mut()
        .glb_wpnts_og_cb(&wpnts_from(&m.wpnts)));
    sub!("/global_waypoints/overtaking", ur::WpntArray, |s, m| s
        .sm
        .borrow_mut()
        .overtake_cb(wpnts_from(&m.wpnts)));
    sub!("/planner/recovery/wpnts", ur::WpntArray, |s, m| {
        if let Some(now) = s.now_secs() {
            s.sm.borrow_mut().recovery_wpnts_cb(wpnt_array(&m), now);
            s.log_vel_failures();
        }
    });
    sub!(
        "/planner/ot_blended_recovery/wpnts",
        ur::WpntArray,
        |s, m| {
            if let Some(now) = s.now_secs() {
                s.sm.borrow_mut()
                    .ot_blended_recovery_cb(wpnt_array(&m), now);
                s.log_vel_failures();
            }
        }
    );
    sub!("/tracking/obstacles", ur::ObstacleArray, |s, m| s
        .sm
        .borrow_mut()
        .obstacle_perception_cb(convert::obstacles_from(
            &m.obstacles
        )));
    sub!(
        "/opponent_prediction/obstacles_pred",
        ur::PredictionArray,
        |s, m| s
            .sm
            .borrow_mut()
            .obstacle_prediction_cb(prediction_array(&m))
    );
    sub!(
        "/mpc_controller/ego_prediction",
        ur::PredictionArray,
        |s, m| {
            let p = prediction_array(&m);
            r2r::log_debug!(
                &s.logger,
                "ego prediction: id {} first {:?}",
                p.id,
                p.predictions.first()
            );
            s.sm.borrow_mut().ego_prediction_cb(p);
        }
    );
    sub!("/planner/start_wpnts", ur::OTWpntArray, |s, m| s
        .sm
        .borrow_mut()
        .start_wpnts_cb(convert::ot_wpnts_from(&m)));
    sub!("/save_start_traj", BoolMsg, |s, _m| {
        if let Some(now) = s.now_secs() {
            s.sm.borrow_mut().save_start_traj_cb(now);
            s.log_vel_failures();
        }
    });

    let sqp_like = matches!(ot_planner, "sqp" | "lane_change");
    if sqp_like || ot_planner == "spliner" {
        sub!("/planner/avoidance/otwpnts", ur::OTWpntArray, |s, m| {
            s.sm.borrow_mut().avoidance_cb(convert::ot_wpnts_from(&m));
            s.log_vel_failures();
        });
    }
    if sqp_like {
        sub!(
            "/planner/avoidance/static_otwpnts",
            ur::OTWpntArray,
            |s, m| {
                s.sm.borrow_mut()
                    .static_avoidance_cb(convert::ot_wpnts_from(&m));
                s.log_vel_failures();
            }
        );
        sub!("/planner/avoidance/merger", Float32MultiArray, |s, m| {
            r2r::log_debug!(&s.logger, "merger: {:?}", m.data);
            s.sm.borrow_mut().merger_cb(m.data);
        });
        sub!("/opponent_prediction/force_trailing", BoolMsg, |s, m| {
            let mut sm = s.sm.borrow_mut();
            sm.force_trailing_cb(m.data);
            r2r::log_debug!(
                &s.logger,
                "force_trailing: {} -> {}",
                m.data,
                sm.force_trailing
            );
        });
        sub!("planner/avoidance/fail_trailing", BoolMsg, |s, m| {
            r2r::log_debug!(&s.logger, "fail_trailing: {}", m.data);
            s.sm.borrow_mut().fail_trailing_cb(m.data);
        });
    }

    if !sim {
        sub!("/vesc/sensors/core", VescStateStamped, |s, m| s
            .sm
            .borrow_mut()
            .vesc_state_cb(m.state.voltage_input));
    }

    // `ParameterEventHandler` subscribes with the parameter-events QoS.
    let shared = s.clone();
    on::<ParameterEvent>(
        node,
        spawner,
        "/parameter_events",
        QosProfile::parameter_events(),
        move |ev| {
            let changed: Vec<(String, ParamValue)> = ev
                .new_parameters
                .iter()
                .chain(&ev.changed_parameters)
                .map(|p| (p.name.clone(), event_value(&p.value)))
                .collect();
            shared
                .sm
                .borrow_mut()
                .sector_param_event(&ev.node, &changed);
        },
    )?;
    Ok(())
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "state_machine", "")?;
    let yaml = params_to_yaml(&node);
    let params: StateMachineParams = serde_yaml::from_value(yaml.clone())
        .map_err(|e| format!("bad state_machine parameters: {e}"))?;
    let logger = node.logger().to_owned();

    let sm_share = package_share("state_machine");
    let stack_master = package_share("stack_master");
    let planners = PlannerSet::from_dir_and_overrides(
        sm_share
            .as_deref()
            .map(|s| s.join("config/planners"))
            .as_deref(),
        &yaml,
    )
    .map_err(|e| format!("{e}; is the state_machine package on AMENT_PREFIX_PATH?"))?;

    let sectors = match &stack_master {
        Some(share) => {
            let dir = unicorn_globalplan::output::maps_root(share).join(&params.map);
            for f in ["speed_scaling.yaml", "ot_sectors.yaml"] {
                if !dir.join(f).exists() {
                    r2r::log_warn!(
                        &logger,
                        "{} not found; no zones from it",
                        dir.join(f).display()
                    );
                }
            }
            Sectors::load_map_dir(&dir)
                .map_err(|e| format!("bad sector yaml in {}: {e}", dir.display()))?
        }
        None => {
            r2r::log_warn!(
                &logger,
                "could not locate stack_master maps dir; no sectors loaded"
            );
            Sectors::from_yaml(None, None)?
        }
    };

    // The original falls back only when the ini is absent. A present but broken one raises.
    let config_dir = stack_master
        .as_ref()
        .map(|s| s.join("config").join(&params.racecar_version));
    let (vehicle, velocity): (VehicleParams, Option<Box<dyn VelocityPlanner>>) = match &config_dir {
        Some(dir) if dir.join("racecar_f110.ini").is_file() => {
            let vehicle = VehicleParams::load(dir.join("racecar_f110.ini"))?;
            let planner = GlobalplanVelocity::load(dir)
                .map_err(|e| format!("vehicle dynamics in {}: {e}", dir.display()))?;
            (vehicle, Some(Box::new(planner)))
        }
        _ => {
            r2r::log_warn!(&logger, "racecar_f110.ini not found; using default vehicle params (velocity replanning degraded)");
            (VehicleParams::default(), None)
        }
    };

    // Declare everything, as the original does, so it can be listed and set.
    {
        let mut declared = node
            .params
            .lock()
            .map_err(|e| format!("parameter lock failed: {e}"))?;
        for (name, value) in params.entries() {
            declared
                .entry(name.to_owned())
                .or_insert_with(|| Parameter::new(from_param_value(value)));
        }
        for (name, value) in planners.entries() {
            declared
                .entry(name)
                .or_insert_with(|| Parameter::new(ParameterValue::Double(value)));
        }
    }

    let pubs = Pubs {
        behavior_strategy: node.create_publisher("behavior_strategy", qos_depth(1))?,
        trailing_marker: node.create_publisher("/state_machine/trailing_target", qos10())?,
        overtaking_marker: node.create_publisher("/state_machine/overtaking_target", qos10())?,
        local_wpnts: node.create_publisher("local_waypoints", qos_depth(1))?,
        local_markers: node.create_publisher("local_waypoints/markers", qos10())?,
        state: node.create_publisher("state_machine", qos_depth(1))?,
        debug: node.create_publisher("/state_machine/debug", qos10())?,
        state_marker: node.create_publisher("/state_marker", qos10())?,
        emergency: node.create_publisher("/emergency_marker", qos_depth(5))?,
        ot_section_check: node.create_publisher("/ot_section_check", qos_depth(1))?,
        save_start_traj: node.create_publisher("/save_start_traj", qos_depth(1))?,
        latency: if params.measure {
            Some(node.create_publisher("/state_machine/latency", qos10())?)
        } else {
            None
        },
    };

    if params.fix_heading_check {
        r2r::log_info!(
            &logger,
            "fix_heading_check is on: close_to_raceline checks the heading"
        );
    }
    let rate = params.rate as f64;
    let (ot_planner, sim) = (params.ot_planner.clone(), params.sim);
    let range_check: Arc<Mutex<dyn RosParams + Send>> =
        Arc::new(Mutex::new(RangeCheck(params.clone())));
    let shared = Rc::new(Shared {
        sm: RefCell::new(StateMachine::new(
            params, planners, vehicle, sectors, velocity,
        )?),
        clock: RefCell::new(Clock::create(ClockType::RosTime)?),
        pubs,
        logger: logger.clone(),
        markers: markers::enabled(&yaml),
        params: node.params.clone(),
        stack_master,
        timer_generation: Cell::new(0),
        pending_rate: Cell::new(None),
        step_error_log: Throttle::new(1.0),
        low_volt_log: Throttle::new(1.0),
        ftg_log: Throttle::new(1.0),
        vel_failures_seen: Cell::new(0),
    });

    let mut pool = LocalPool::new();
    let spawner = pool.spawner();

    let (param_service, mut param_events) = node.make_derived_parameter_handler(range_check)?;
    spawner.spawn_local(param_service)?;
    let s = shared.clone();
    spawner.spawn_local(async move {
        while let Some((name, value)) = param_events.next().await {
            let value = to_param_value(&value);
            match s.sm.borrow_mut().set_param(&name, value.clone()) {
                Ok(()) => r2r::log_info!(&s.logger, "Parameter '{name}' was set to {value:?}"),
                Err(e) => {
                    r2r::log_error!(&s.logger, "{e}");
                    continue;
                }
            }
            if name == "rate" {
                if let ParamValue::Int(r) = value {
                    s.pending_rate.set(Some(r as f64));
                } else if let ParamValue::Double(r) = value {
                    s.pending_rate.set(Some(r));
                }
            }
        }
    })?;

    subscribe_all(&mut node, &spawner, &shared, &ot_planner, sim)?;
    spawn_timer(&mut node, &spawner, &shared, rate)?;

    // `spin` plus the live period change, which needs the node to make a new timer.
    unicorn_nodes::install_shutdown_handler();
    while !unicorn_nodes::shutdown_requested() {
        node.spin_once(unicorn_nodes::SPIN_IDLE);
        pool.run_until_stalled();
        if let Some(rate) = shared.pending_rate.take() {
            if let Err(e) = spawn_timer(&mut node, &spawner, &shared, rate) {
                r2r::log_error!(&logger, "could not change the timer to {rate} Hz: {e}");
            }
        }
    }
    drop(pool);
    drop(node);
    std::process::exit(0)
}
