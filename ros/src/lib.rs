//! Shared helpers for the ROS 2 node layer.

use r2r::QosProfile;
use std::time::Duration;
use unicorn_core::Wpnt;

pub type NodeResult = Result<(), Box<dyn std::error::Error>>;

/// `qos_profile_sensor_data`: best effort, depth 5.
pub fn sensor_qos() -> QosProfile {
    QosProfile::sensor_data()
}

/// Reliable, transient-local, depth 1, for topics whose publisher is transient-local
/// (`/map`). A transient-local subscription does not match a volatile publisher, so check
/// the publisher's QoS before using this. `/global_waypoints`, for one, is volatile.
pub fn latched_qos() -> QosProfile {
    QosProfile::default()
        .keep_last(1)
        .reliable()
        .transient_local()
}

pub fn wpnt_from_msg(m: &r2r::ur_msgs::msg::Wpnt) -> Wpnt {
    Wpnt {
        id: m.id,
        s_m: m.s_m,
        d_m: m.d_m,
        x_m: m.x_m,
        y_m: m.y_m,
        d_right: m.d_right,
        d_left: m.d_left,
        psi_rad: m.psi_rad,
        kappa_radpm: m.kappa_radpm,
        vx_mps: m.vx_mps,
        ax_mps2: m.ax_mps2,
    }
}

pub fn wpnt_to_msg(w: &Wpnt) -> r2r::ur_msgs::msg::Wpnt {
    r2r::ur_msgs::msg::Wpnt {
        id: w.id,
        s_m: w.s_m,
        d_m: w.d_m,
        x_m: w.x_m,
        y_m: w.y_m,
        d_right: w.d_right,
        d_left: w.d_left,
        psi_rad: w.psi_rad,
        kappa_radpm: w.kappa_radpm,
        vx_mps: w.vx_mps,
        ax_mps2: w.ax_mps2,
    }
}

/// Yaw from a quaternion, with the same result as `euler_from_quaternion(...)[2]`.
pub fn yaw_from_quat(q: &r2r::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

pub fn quat_from_yaw(yaw: f64) -> r2r::geometry_msgs::msg::Quaternion {
    let (s, c) = (yaw / 2.0).sin_cos();
    r2r::geometry_msgs::msg::Quaternion {
        x: 0.0,
        y: 0.0,
        z: s,
        w: c,
    }
}

/// Converts a duration since the epoch to a message stamp.
pub fn stamp_from(d: Duration) -> r2r::builtin_interfaces::msg::Time {
    r2r::builtin_interfaces::msg::Time {
        sec: d.as_secs() as i32,
        nanosec: d.subsec_nanos(),
    }
}

/// Reads a node's parameter overrides into a yaml mapping, so `serde` structs can be
/// filled from the same `--params-file` the Python nodes use.
pub fn params_to_yaml(node: &r2r::Node) -> serde_yaml::Value {
    params_arc_to_yaml(&node.params)
}

/// [`params_to_yaml`] from the node's shared parameter map (usable after the node moved into `spin`).
pub fn params_arc_to_yaml<M>(params: &std::sync::Arc<std::sync::Mutex<M>>) -> serde_yaml::Value
where
    for<'a> &'a M: IntoIterator<Item = (&'a String, &'a r2r::Parameter)>,
{
    use r2r::ParameterValue as P;
    use serde_yaml::Value as V;
    let params = params.lock().expect("parameter mutex is not poisoned");
    let mut map = serde_yaml::Mapping::new();
    for (name, p) in &*params {
        let value = match &p.value {
            P::Bool(b) => V::Bool(*b),
            P::Integer(i) => V::Number((*i).into()),
            P::Double(d) => V::Number((*d).into()),
            P::String(s) => V::String(s.clone()),
            _ => continue,
        };
        map.insert(V::String(name.clone()), value);
    }
    V::Mapping(map)
}

/// Longest time `spin_once` blocks when nothing is ready. Subscriptions, timers, services and
/// parameter events all end the wait early, so this only sets how often an idle node wakes up
/// (and how fast it notices a shutdown signal). It was 1 ms, which cost ~1.5-2% CPU per idle node.
pub const SPIN_IDLE: Duration = Duration::from_millis(100);

static SHUTDOWN: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    // Only an atomic store: async-signal-safe.
    SHUTDOWN.store(true, std::sync::atomic::Ordering::SeqCst);
}

/// Installs SIGINT/SIGTERM handlers that request a clean exit. Called by `spin`; nodes with their
/// own loop call it once and poll `shutdown_requested`.
pub fn install_shutdown_handler() {
    let handler = on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t;
    // SAFETY: the handler only performs an atomic store.
    unsafe {
        libc::signal(libc::SIGINT, handler);
        libc::signal(libc::SIGTERM, handler);
    }
}

pub fn shutdown_requested() -> bool {
    SHUTDOWN.load(std::sync::atomic::Ordering::SeqCst)
}

/// Pumps a node and its local tasks until SIGINT/SIGTERM, then drops both (destroying the ROS
/// entities) and exits with status 0, so `ros2 launch` reports a clean finish instead of
/// "process has died".
pub fn spin(mut node: r2r::Node, mut pool: futures::executor::LocalPool) -> ! {
    install_shutdown_handler();
    while !shutdown_requested() {
        node.spin_once(SPIN_IDLE);
        pool.run_until_stalled();
    }
    drop(pool);
    drop(node);
    std::process::exit(0)
}

/// Field-by-field conversions between `ur_msgs` and `unicorn_core::msgs`.
pub mod convert {
    use r2r::ur_msgs::msg as m;
    use unicorn_core::msgs as c;
    use unicorn_core::Wpnt;

    pub fn stamp_secs(t: &r2r::builtin_interfaces::msg::Time) -> f64 {
        f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
    }

    pub fn stamp_of(secs: f64) -> r2r::builtin_interfaces::msg::Time {
        let sec = secs.floor();
        r2r::builtin_interfaces::msg::Time {
            sec: sec as i32,
            nanosec: ((secs - sec) * 1e9) as u32,
        }
    }

    pub fn wpnts_from(v: &[m::Wpnt]) -> Vec<Wpnt> {
        v.iter().map(super::wpnt_from_msg).collect()
    }

    pub fn wpnts_to(v: &[Wpnt]) -> Vec<m::Wpnt> {
        v.iter().map(super::wpnt_to_msg).collect()
    }

    /// Writes one line per field in both directions from a single list, so the two
    /// conversions cannot drift apart.
    macro_rules! both_ways {
        ($from:ident, $to:ident, $msg:path, $core:path, [$($f:ident),* $(,)?]) => {
            pub fn $from(x: &$msg) -> $core {
                $core { $($f: x.$f.clone(),)* }
            }
            pub fn $to(x: &$core) -> $msg {
                $msg { $($f: x.$f.clone(),)* }
            }
        };
    }

    both_ways!(
        obstacle_from,
        obstacle_to,
        m::Obstacle,
        c::Obstacle,
        [
            id,
            s_start,
            s_end,
            d_right,
            d_left,
            x_m,
            y_m,
            theta,
            is_actually_a_gap,
            s_center,
            d_center,
            size,
            vs,
            vd,
            s_var,
            d_var,
            vs_var,
            vd_var,
            is_static,
            is_visible,
            sector_id,
            in_static_obs_sector,
            s_start_fixed,
            s_end_fixed,
            d_right_fixed,
            d_left_fixed,
            s_center_fixed,
            d_center_fixed,
            vs_fixed,
            vd_fixed,
            s_var_fixed,
            d_var_fixed,
            vs_var_fixed,
            vd_var_fixed,
        ]
    );
    both_ways!(
        opp_wpnt_from,
        opp_wpnt_to,
        m::OppWpnt,
        c::OppWpnt,
        [id, s_m, d_m, x_m, y_m, proj_vs_mps, vd_mps, d_var, vs_var,]
    );
    both_ways!(
        proj_point_from,
        proj_point_to,
        m::ProjOppPoint,
        c::ProjOppPoint,
        [s, d, vs, vd, is_static, is_visible, time, s_var, d_var, vs_var, vd_var,]
    );

    // `Prediction` has a header that the core type does not carry, so it is written by hand.
    pub fn prediction_from(x: &m::Prediction) -> c::Prediction {
        c::Prediction {
            id: x.id,
            pred_x: x.pred_x,
            pred_y: x.pred_y,
            pred_yaw: x.pred_yaw,
            pred_vx: x.pred_vx,
            pred_s: x.pred_s,
            pred_d: x.pred_d,
            pred_epsi: x.pred_epsi,
            pred_vs: x.pred_vs,
        }
    }

    pub fn prediction_to(x: &c::Prediction) -> m::Prediction {
        m::Prediction {
            id: x.id,
            pred_x: x.pred_x,
            pred_y: x.pred_y,
            pred_yaw: x.pred_yaw,
            pred_vx: x.pred_vx,
            pred_s: x.pred_s,
            pred_d: x.pred_d,
            pred_epsi: x.pred_epsi,
            pred_vs: x.pred_vs,
            ..Default::default()
        }
    }

    pub fn obstacles_from(v: &[m::Obstacle]) -> Vec<c::Obstacle> {
        v.iter().map(obstacle_from).collect()
    }

    pub fn obstacles_to(v: &[c::Obstacle]) -> Vec<m::Obstacle> {
        v.iter().map(obstacle_to).collect()
    }

    pub fn ot_wpnts_from(x: &m::OTWpntArray) -> c::OtWpntArray {
        c::OtWpntArray {
            stamp: stamp_secs(&x.header.stamp),
            last_switch_time: stamp_secs(&x.last_switch_time),
            side_switch: x.side_switch,
            ot_side: x.ot_side.clone(),
            ot_line: x.ot_line.clone(),
            wpnts: wpnts_from(&x.wpnts),
        }
    }

    pub fn ot_wpnts_to(x: &c::OtWpntArray, frame_id: &str) -> m::OTWpntArray {
        m::OTWpntArray {
            header: r2r::std_msgs::msg::Header {
                stamp: stamp_of(x.stamp),
                frame_id: frame_id.to_owned(),
            },
            last_switch_time: stamp_of(x.last_switch_time),
            side_switch: x.side_switch,
            ot_side: x.ot_side.clone(),
            ot_line: x.ot_line.clone(),
            wpnts: wpnts_to(&x.wpnts),
        }
    }

    pub fn behavior_to(x: &c::BehaviorStrategy, stamp: f64) -> m::BehaviorStrategy {
        m::BehaviorStrategy {
            header: r2r::std_msgs::msg::Header {
                stamp: stamp_of(stamp),
                frame_id: "map".to_owned(),
            },
            local_wpnts: wpnts_to(&x.local_wpnts),
            need_vel_planner: x.need_vel_planner,
            state: x.state.clone(),
            overtaking_targets: obstacles_to(&x.overtaking_targets),
            trailing_targets: obstacles_to(&x.trailing_targets),
        }
    }

    pub fn scan_from(x: &r2r::sensor_msgs::msg::LaserScan) -> c::LaserScan {
        c::LaserScan {
            stamp: stamp_secs(&x.header.stamp),
            angle_min: f64::from(x.angle_min),
            angle_increment: f64::from(x.angle_increment),
            range_min: f64::from(x.range_min),
            range_max: f64::from(x.range_max),
            ranges: x.ranges.iter().map(|&r| f64::from(r)).collect(),
        }
    }

    pub fn odom_from(x: &r2r::nav_msgs::msg::Odometry) -> c::Odom {
        let p = &x.pose.pose;
        c::Odom {
            stamp: stamp_secs(&x.header.stamp),
            x: p.position.x,
            y: p.position.y,
            yaw: super::yaw_from_quat(&p.orientation),
            vx: x.twist.twist.linear.x,
            vy: x.twist.twist.linear.y,
            yaw_rate: x.twist.twist.angular.z,
        }
    }

    pub fn ack_from(x: &r2r::ackermann_msgs::msg::AckermannDriveStamped) -> c::AckermannCmd {
        c::AckermannCmd {
            stamp: stamp_secs(&x.header.stamp),
            steering_angle: f64::from(x.drive.steering_angle),
            speed: f64::from(x.drive.speed),
            acceleration: f64::from(x.drive.acceleration),
            jerk: f64::from(x.drive.jerk),
        }
    }

    pub fn ack_to(
        x: &c::AckermannCmd,
        frame_id: &str,
    ) -> r2r::ackermann_msgs::msg::AckermannDriveStamped {
        let mut out = r2r::ackermann_msgs::msg::AckermannDriveStamped::default();
        out.header.stamp = stamp_of(x.stamp);
        out.header.frame_id = frame_id.to_owned();
        out.drive.steering_angle = x.steering_angle as f32;
        out.drive.speed = x.speed as f32;
        out.drive.acceleration = x.acceleration as f32;
        out.drive.jerk = x.jerk as f32;
        out
    }
}

/// Debug markers. A node reads `markers` (default true) with [`markers_enabled`] and skips all
/// marker work when it is false; nothing in the control path may read a marker topic's data.
pub mod markers {
    use r2r::std_msgs::msg::Header;
    use r2r::visualization_msgs::msg::Marker;

    pub const SPHERE: i32 = 2;
    pub const CYLINDER: i32 = 3;
    pub const LINE_STRIP: i32 = 4;
    pub const TEXT: i32 = 9;
    pub const DELETEALL: i32 = 3;

    pub fn enabled(params: &serde_yaml::Value) -> bool {
        params
            .get("markers")
            .and_then(serde_yaml::Value::as_bool)
            .unwrap_or(true)
    }

    /// A marker at `(x, y)` with the given scale and `[r, g, b, a]` colour.
    pub fn at(
        frame: &str,
        id: i32,
        kind: i32,
        x: f64,
        y: f64,
        scale: f64,
        color: [f32; 4],
    ) -> Marker {
        let mut m = Marker {
            header: Header {
                frame_id: frame.to_owned(),
                ..Default::default()
            },
            id,
            type_: kind,
            ..Default::default()
        };
        m.pose.position.x = x;
        m.pose.position.y = y;
        m.pose.orientation.w = 1.0;
        m.scale.x = scale;
        m.scale.y = scale;
        m.scale.z = scale;
        m.color.r = color[0];
        m.color.g = color[1];
        m.color.b = color[2];
        m.color.a = color[3];
        m
    }

    /// One `LINE_STRIP` through `points`, in place of one marker per point.
    pub fn line(
        frame: &str,
        id: i32,
        width: f64,
        color: [f32; 4],
        points: impl IntoIterator<Item = [f64; 2]>,
    ) -> Marker {
        let mut m = at(frame, id, LINE_STRIP, 0.0, 0.0, width, color);
        m.points = points
            .into_iter()
            .map(|p| r2r::geometry_msgs::msg::Point {
                x: p[0],
                y: p[1],
                z: 0.0,
            })
            .collect();
        m
    }
}

/// Conversions from `unicorn_globalplan::output` to ROS messages, for `global_planner_node` and
/// `global_trajectory_publisher`. Markers keep one entry per point because `sector_slicer` and
/// `ot_sector_slicer` read `/trackbounds/markers` as data.
pub mod globalplan {
    use r2r::ur_msgs::msg as ur;
    use r2r::visualization_msgs::msg as vis;
    use unicorn_globalplan::output as out;

    pub fn wpnts_to_msg(w: &out::WpntArray) -> ur::WpntArray {
        ur::WpntArray {
            header: header_to_msg(&w.header),
            wpnts: super::convert::wpnts_to(&w.wpnts),
        }
    }

    pub fn markers_to_msg(m: &out::MarkerArray) -> vis::MarkerArray {
        vis::MarkerArray {
            markers: m.markers.iter().map(marker_to_msg).collect(),
        }
    }

    fn header_to_msg(h: &out::Header) -> r2r::std_msgs::msg::Header {
        r2r::std_msgs::msg::Header {
            stamp: r2r::builtin_interfaces::msg::Time {
                sec: h.stamp.sec,
                nanosec: h.stamp.nanosec,
            },
            frame_id: h.frame_id.clone(),
        }
    }

    /// The texture, mesh and UV fields stay empty: they are empty in every `global_waypoints.json`.
    fn marker_to_msg(m: &out::Marker) -> vis::Marker {
        let mut o = vis::Marker {
            header: header_to_msg(&m.header),
            ns: m.ns.clone(),
            id: m.id,
            type_: m.kind,
            action: m.action,
            frame_locked: m.frame_locked,
            text: m.text.clone(),
            ..Default::default()
        };
        let p = &m.pose;
        o.pose.position.x = p.position.x;
        o.pose.position.y = p.position.y;
        o.pose.position.z = p.position.z;
        o.pose.orientation.x = p.orientation.x;
        o.pose.orientation.y = p.orientation.y;
        o.pose.orientation.z = p.orientation.z;
        o.pose.orientation.w = p.orientation.w;
        o.scale.x = m.scale.x;
        o.scale.y = m.scale.y;
        o.scale.z = m.scale.z;
        o.color.r = m.color.r as f32;
        o.color.g = m.color.g as f32;
        o.color.b = m.color.b as f32;
        o.color.a = m.color.a as f32;
        o.lifetime.sec = m.lifetime.sec;
        o.lifetime.nanosec = m.lifetime.nanosec;
        o
    }
}

/// Callback-style subscriptions and timers, plus parameter readers.
pub mod node_util {
    use futures::{executor::LocalSpawner, task::LocalSpawnExt, StreamExt};
    use r2r::{Node, QosProfile, WrappedTypesupport};
    use serde_yaml::Value;
    use std::time::Duration;

    /// Runs `f` on every message of `topic`.
    pub fn on_msg<T, F>(
        node: &mut Node,
        spawner: &LocalSpawner,
        topic: &str,
        qos: QosProfile,
        mut f: F,
    ) -> crate::NodeResult
    where
        T: WrappedTypesupport + 'static,
        F: FnMut(T) + 'static,
    {
        let mut sub = node.subscribe::<T>(topic, qos)?;
        spawner.spawn_local(async move {
            while let Some(m) = sub.next().await {
                f(m);
            }
        })?;
        Ok(())
    }

    /// Runs `f` at the given period.
    pub fn on_timer<F>(
        node: &mut Node,
        spawner: &LocalSpawner,
        period: Duration,
        mut f: F,
    ) -> crate::NodeResult
    where
        F: FnMut() + 'static,
    {
        let mut timer = node.create_wall_timer(period)?;
        spawner.spawn_local(async move {
            while timer.tick().await.is_ok() {
                f();
            }
        })?;
        Ok(())
    }

    /// Current ROS time in seconds and as a stamp; zero if the clock cannot be read.
    pub fn now(clock: &mut r2r::Clock) -> (f64, r2r::builtin_interfaces::msg::Time) {
        let d = clock.get_now().unwrap_or_default();
        (d.as_secs_f64(), crate::stamp_from(d))
    }

    pub fn f64_or(y: &Value, key: &str, default: f64) -> f64 {
        y.get(key).and_then(Value::as_f64).unwrap_or(default)
    }

    pub fn i64_or(y: &Value, key: &str, default: i64) -> i64 {
        y.get(key).and_then(Value::as_i64).unwrap_or(default)
    }

    pub fn bool_or(y: &Value, key: &str, default: bool) -> bool {
        y.get(key).and_then(Value::as_bool).unwrap_or(default)
    }

    pub fn str_or(y: &Value, key: &str, default: &str) -> String {
        y.get(key)
            .and_then(Value::as_str)
            .unwrap_or(default)
            .to_owned()
    }

    /// A string array parameter, which [`crate::params_to_yaml`] does not carry.
    pub fn string_array_or(node: &Node, key: &str, default: &[&str]) -> Vec<String> {
        let params = node.params.lock().expect("parameter mutex is not poisoned");
        match params.get(key).map(|p| &p.value) {
            Some(r2r::ParameterValue::StringArray(v)) => v.clone(),
            _ => default.iter().map(|s| (*s).to_owned()).collect(),
        }
    }

    pub fn point_from(p: &r2r::geometry_msgs::msg::PointStamped) -> (f64, f64) {
        (p.point.x, p.point.y)
    }
}

/// A planar TF buffer: enough of `tf2_ros.Buffer` for the lookups the nodes make. Roll, pitch and z
/// are dropped, which matches how the originals read the transforms (x, y, yaw).
pub mod tf {
    use r2r::geometry_msgs::msg::{Transform, TransformStamped};
    use r2r::QosProfile;
    use std::collections::{HashMap, VecDeque};

    /// `tf2`'s default buffer length.
    const CACHE_SECS: f64 = 10.0;

    /// `DynamicListenerQoS` / `DynamicBroadcasterQoS`.
    pub fn dynamic_qos() -> QosProfile {
        QosProfile::default().keep_last(100)
    }

    /// `StaticListenerQoS`.
    pub fn static_qos() -> QosProfile {
        QosProfile::default()
            .keep_last(100)
            .reliable()
            .transient_local()
    }

    #[derive(Default)]
    struct Frame {
        parent: String,
        is_static: bool,
        samples: VecDeque<(f64, [f64; 3])>,
    }

    #[derive(Default)]
    pub struct Buffer {
        frames: HashMap<String, Frame>,
    }

    fn compose(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        let (s, c) = a[2].sin_cos();
        [
            a[0] + c * b[0] - s * b[1],
            a[1] + s * b[0] + c * b[1],
            a[2] + b[2],
        ]
    }

    fn invert(a: [f64; 3]) -> [f64; 3] {
        let (s, c) = a[2].sin_cos();
        [-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2]]
    }

    fn clean(name: &str) -> &str {
        name.strip_prefix('/').unwrap_or(name)
    }

    impl Buffer {
        pub fn add(&mut self, transforms: &[TransformStamped], is_static: bool) {
            for t in transforms {
                let stamp = crate::convert::stamp_secs(&t.header.stamp);
                let f = self
                    .frames
                    .entry(clean(&t.child_frame_id).to_owned())
                    .or_default();
                f.parent = clean(&t.header.frame_id).to_owned();
                f.is_static = is_static;
                let p = [
                    t.transform.translation.x,
                    t.transform.translation.y,
                    crate::yaw_from_quat(&t.transform.rotation),
                ];
                if is_static {
                    f.samples.clear();
                }
                // Out-of-order messages are rare; keep the list sorted by inserting from the back.
                let at = f
                    .samples
                    .iter()
                    .rposition(|s| s.0 <= stamp)
                    .map_or(0, |i| i + 1);
                f.samples.insert(at, (stamp, p));
                let newest = f.samples.back().map_or(stamp, |s| s.0);
                while f.samples.front().is_some_and(|s| newest - s.0 > CACHE_SECS) {
                    f.samples.pop_front();
                }
            }
        }

        /// Pose of `frame` in its parent at `time`, `None` when extrapolation would be needed.
        fn sample(f: &Frame, time: Option<f64>) -> Option<[f64; 3]> {
            let last = f.samples.back()?;
            let Some(t) = time.filter(|_| !f.is_static) else {
                return Some(last.1);
            };
            let i = f.samples.iter().position(|s| s.0 >= t)?;
            let b = f.samples[i];
            if b.0 == t {
                return Some(b.1);
            }
            let a = *f.samples.get(i.checked_sub(1)?)?;
            let k = (t - a.0) / (b.0 - a.0);
            let dyaw = (b.1[2] - a.1[2]).sin().atan2((b.1[2] - a.1[2]).cos());
            Some([
                a.1[0] + k * (b.1[0] - a.1[0]),
                a.1[1] + k * (b.1[1] - a.1[1]),
                a.1[2] + k * dyaw,
            ])
        }

        /// Pose of `frame` in the root of its tree, and the root's name.
        fn to_root(&self, frame: &str, time: Option<f64>) -> Option<(String, [f64; 3])> {
            let mut pose = [0.0; 3];
            let mut name = clean(frame).to_owned();
            for _ in 0..64 {
                let Some(f) = self.frames.get(&name) else {
                    return Some((name, pose));
                };
                pose = compose(Self::sample(f, time)?, pose);
                name = f.parent.clone();
            }
            None
        }

        /// `lookup_transform(target, source, time)` as `[x, y, yaw]`: the pose of `source` in
        /// `target`. `time = None` is the latest sample of each link. `None` when the frames are
        /// not connected or the time is outside the cached samples.
        pub fn lookup(&self, target: &str, source: &str, time: Option<f64>) -> Option<[f64; 3]> {
            let (root_s, s) = self.to_root(source, time)?;
            let (root_t, t) = self.to_root(target, time)?;
            (root_s == root_t
                && (self.frames.contains_key(clean(source))
                    || self.frames.contains_key(clean(target))))
            .then(|| compose(invert(t), s))
        }
    }

    /// A `TransformStamped` from a planar pose.
    pub fn stamped(
        stamp: &r2r::builtin_interfaces::msg::Time,
        parent: &str,
        child: &str,
        x: f64,
        y: f64,
        yaw: f64,
    ) -> TransformStamped {
        let mut transform = Transform {
            rotation: crate::quat_from_yaw(yaw),
            ..Default::default()
        };
        transform.translation.x = x;
        transform.translation.y = y;
        TransformStamped {
            header: r2r::std_msgs::msg::Header {
                stamp: stamp.clone(),
                frame_id: parent.to_owned(),
            },
            child_frame_id: child.to_owned(),
            transform,
        }
    }
}

/// Helpers shared by the spline planner nodes (`unicorn-planner`).
pub mod planner_node {
    use super::{convert, markers, NodeResult};
    use futures::{executor::LocalSpawner, task::LocalSpawnExt, StreamExt};
    use r2r::std_msgs::msg::Header;
    use r2r::ur_msgs::msg::WpntArray;
    use r2r::visualization_msgs::msg::{Marker, MarkerArray};
    use r2r::{Node, Parameter, ParameterValue, QosProfile, WrappedTypesupport};
    use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
    use unicorn_core::Wpnt;
    use unicorn_planner::OccupancyGrid;

    /// Runs `f` on each message of `topic`.
    pub fn on_msg<T>(
        node: &mut Node,
        spawner: &LocalSpawner,
        topic: &str,
        qos: QosProfile,
        mut f: impl FnMut(T) + 'static,
    ) -> NodeResult
    where
        T: WrappedTypesupport + 'static,
    {
        let mut sub = node.subscribe::<T>(topic, qos)?;
        spawner.spawn_local(async move {
            while let Some(m) = sub.next().await {
                f(m);
            }
        })?;
        Ok(())
    }

    /// Runs `f` at `rate_hz`.
    pub fn every(
        node: &mut Node,
        spawner: &LocalSpawner,
        rate_hz: f64,
        mut f: impl FnMut() + 'static,
    ) -> NodeResult {
        let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / rate_hz))?;
        spawner.spawn_local(async move {
            while timer.tick().await.is_ok() {
                f();
            }
        })?;
        Ok(())
    }

    /// The stack runs with `use_sim_time` false, so ROS time is system time.
    pub fn now_secs() -> f64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64())
    }

    /// Lets a repeating failure log at most once per second.
    pub struct Throttle(Option<Instant>);

    impl Throttle {
        pub fn new() -> Self {
            Self(None)
        }

        pub fn ready(&mut self) -> bool {
            if self.0.is_some_and(|t| t.elapsed() < Duration::from_secs(1)) {
                return false;
            }
            self.0 = Some(Instant::now());
            true
        }
    }

    impl Default for Throttle {
        fn default() -> Self {
            Self::new()
        }
    }

    /// A numeric parameter value within the original descriptor's range. The descriptors' 0.001
    /// step is not enforced.
    pub fn num_in(v: &ParameterValue, lo: f64, hi: f64) -> Result<f64, String> {
        let x = match v {
            ParameterValue::Double(d) => *d,
            ParameterValue::Integer(i) => *i as f64,
            other => return Err(format!("expected a number, got {other:?}")),
        };
        if x >= lo && x <= hi {
            Ok(x)
        } else {
            Err(format!("{x} is outside [{lo}, {hi}]"))
        }
    }

    pub fn int_in(v: &ParameterValue, lo: i64, hi: i64) -> Result<i64, String> {
        match v {
            ParameterValue::Integer(i) if *i >= lo && *i <= hi => Ok(*i),
            other => Err(format!(
                "expected an integer in [{lo}, {hi}], got {other:?}"
            )),
        }
    }

    pub fn bool_of(v: &ParameterValue) -> Result<bool, String> {
        match v {
            ParameterValue::Bool(b) => Ok(*b),
            other => Err(format!("expected a bool, got {other:?}")),
        }
    }

    /// Applies each override from the command line or `--params-file` through `set`, then makes
    /// the defaults visible to `ros2 param`. A rejected override is a startup error.
    pub fn load_params(
        node: &Node,
        mut set: impl FnMut(&str, &ParameterValue) -> Result<(), String>,
        defaults: &[(&str, ParameterValue)],
    ) -> NodeResult {
        let mut params = node.params.lock().map_err(|_| "parameter mutex poisoned")?;
        for (name, p) in params.iter() {
            set(name, &p.value).map_err(|e| format!("bad parameter {name}: {e}"))?;
        }
        for (name, value) in defaults {
            params
                .entry((*name).to_owned())
                .or_insert_with(|| Parameter::new(value.clone()));
        }
        Ok(())
    }

    /// Serves the parameter services and calls `f` on each external change. Unlike rclpy's
    /// descriptors, r2r cannot refuse a set, so `f` logs and ignores a bad value, while
    /// `ros2 param get` will show it.
    pub fn watch_params(
        node: &mut Node,
        spawner: &LocalSpawner,
        mut f: impl FnMut(&str, &ParameterValue) + 'static,
    ) -> NodeResult {
        let (handler, mut events) = node.make_parameter_handler()?;
        spawner.spawn_local(handler)?;
        spawner.spawn_local(async move {
            while let Some((name, value)) = events.next().await {
                f(&name, &value);
            }
        })?;
        Ok(())
    }

    pub fn occupancy_from(m: &r2r::nav_msgs::msg::OccupancyGrid) -> OccupancyGrid {
        OccupancyGrid {
            width: m.info.width as usize,
            height: m.info.height as usize,
            resolution: f64::from(m.info.resolution),
            origin_x: m.info.origin.position.x,
            origin_y: m.info.origin.position.y,
            data: m.data.clone(),
        }
    }

    pub fn wpnt_array(stamp: f64, frame_id: &str, wpnts: &[Wpnt]) -> WpntArray {
        WpntArray {
            header: Header {
                stamp: convert::stamp_of(stamp),
                frame_id: frame_id.to_owned(),
            },
            wpnts: convert::wpnts_to(wpnts),
        }
    }

    /// `DELETEALL`, then one line through the path, replacing the original's per-point cylinders.
    pub fn path_markers(wpnts: &[Wpnt], color: [f32; 4]) -> MarkerArray {
        let clear = Marker {
            action: markers::DELETEALL,
            ..Default::default()
        };
        let mut out = vec![clear];
        if !wpnts.is_empty() {
            out.push(markers::line(
                "map",
                0,
                0.1,
                color,
                wpnts.iter().map(|w| [w.x_m, w.y_m]),
            ));
        }
        MarkerArray { markers: out }
    }
}

/// Helpers shared by the opponent-prediction nodes (`unicorn_prediction`).
pub mod prediction {
    use r2r::std_msgs::msg::Header;
    use r2r::ur_msgs::msg as m;
    use r2r::ParameterValue;
    use std::time::{Duration, Instant};
    use unicorn_core::msgs as c;

    pub fn obstacle_array_from(x: &m::ObstacleArray) -> unicorn_prediction::ObstacleArray {
        unicorn_prediction::ObstacleArray {
            stamp: super::convert::stamp_secs(&x.header.stamp),
            obstacles: super::convert::obstacles_from(&x.obstacles),
        }
    }

    pub fn proj_traj_from(x: &m::ProjOppTraj) -> c::ProjOppTraj {
        c::ProjOppTraj {
            lapcount: x.lapcount,
            nrofpoints: x.nrofpoints,
            opp_is_on_trajectory: x.opp_is_on_trajectory,
            detections: x
                .detections
                .iter()
                .map(super::convert::proj_point_from)
                .collect(),
        }
    }

    pub fn proj_traj_to(x: &c::ProjOppTraj) -> m::ProjOppTraj {
        m::ProjOppTraj {
            lapcount: x.lapcount,
            nrofpoints: x.nrofpoints,
            opp_is_on_trajectory: x.opp_is_on_trajectory,
            detections: x
                .detections
                .iter()
                .map(super::convert::proj_point_to)
                .collect(),
        }
    }

    pub fn opp_traj_from(x: &m::OpponentTrajectory) -> c::OpponentTrajectory {
        c::OpponentTrajectory {
            lap_count: x.lap_count,
            opp_is_on_trajectory: x.opp_is_on_trajectory,
            oppwpnts: x
                .oppwpnts
                .iter()
                .map(super::convert::opp_wpnt_from)
                .collect(),
        }
    }

    /// With the stamp and frame the GP nodes publish.
    pub fn opp_traj_to(x: &c::OpponentTrajectory, stamp: Duration) -> m::OpponentTrajectory {
        m::OpponentTrajectory {
            header: Header {
                stamp: super::stamp_from(stamp),
                frame_id: "opponent_trajectory".to_owned(),
            },
            lap_count: x.lap_count,
            opp_is_on_trajectory: x.opp_is_on_trajectory,
            oppwpnts: x.oppwpnts.iter().map(super::convert::opp_wpnt_to).collect(),
        }
    }

    /// Passes at most once per second, for errors that may repeat.
    #[derive(Default)]
    pub struct Throttle(Option<Instant>);

    impl Throttle {
        pub fn ready(&mut self) -> bool {
            let now = Instant::now();
            let ready = self
                .0
                .is_none_or(|t| now.duration_since(t) >= Duration::from_secs(1));
            if ready {
                self.0 = Some(now);
            }
            ready
        }
    }

    /// `declare_parameter`: keeps a value from `--params-file` or `-p`, otherwise sets the default.
    pub fn declare(node: &r2r::Node, name: &str, default: ParameterValue) {
        let mut params = node.params.lock().expect("parameter mutex is not poisoned");
        params
            .entry(name.to_owned())
            .or_insert_with(|| r2r::Parameter::new(default));
    }

    /// A numeric parameter from [`crate::params_to_yaml`]. A wrong type is bad startup configuration.
    pub fn number(yaml: &serde_yaml::Value, name: &str) -> Result<f64, String> {
        yaml.get(name)
            .and_then(serde_yaml::Value::as_f64)
            .ok_or_else(|| format!("parameter `{name}` must be a number"))
    }

    /// A `fix_*` flag, default false. Read at startup. A wrong type is bad startup configuration.
    pub fn flag(node: &r2r::Node, yaml: &serde_yaml::Value, name: &str) -> Result<bool, String> {
        declare(node, name, ParameterValue::Bool(false));
        match yaml.get(name) {
            None => Ok(false),
            Some(v) => v
                .as_bool()
                .ok_or_else(|| format!("parameter `{name}` must be a boolean")),
        }
    }

    /// The numeric value of a runtime parameter update.
    pub fn value_f64(v: &ParameterValue) -> Option<f64> {
        match v {
            ParameterValue::Double(d) => Some(*d),
            ParameterValue::Integer(i) => Some(*i as f64),
            _ => None,
        }
    }
}

/// Helpers for the utility nodes (`unicorn-tools`).
pub mod tools {
    use r2r::ParameterValue as P;
    use std::collections::HashMap;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, Instant};

    /// All parameter overrides, including the arrays [`super::params_to_yaml`] leaves out.
    pub struct Params(pub HashMap<String, P>);

    impl Params {
        pub fn of(node: &r2r::Node) -> Self {
            let params = node.params.lock().expect("parameter mutex is not poisoned");
            Self(
                params
                    .iter()
                    .map(|(k, v)| (k.clone(), v.value.clone()))
                    .collect(),
            )
        }

        pub fn f64(&self, k: &str, default: f64) -> f64 {
            match self.0.get(k) {
                Some(P::Double(d)) => *d,
                Some(P::Integer(i)) => *i as f64,
                _ => default,
            }
        }

        pub fn i64(&self, k: &str, default: i64) -> i64 {
            match self.0.get(k) {
                Some(P::Integer(i)) => *i,
                Some(P::Double(d)) => *d as i64,
                _ => default,
            }
        }

        pub fn bool(&self, k: &str, default: bool) -> bool {
            match self.0.get(k) {
                Some(P::Bool(b)) => *b,
                _ => default,
            }
        }

        pub fn string(&self, k: &str, default: &str) -> String {
            match self.0.get(k) {
                Some(P::String(s)) => s.clone(),
                _ => default.to_owned(),
            }
        }

        pub fn f64s(&self, k: &str) -> Option<Vec<f64>> {
            match self.0.get(k) {
                Some(P::DoubleArray(v)) => Some(v.clone()),
                Some(P::IntegerArray(v)) => Some(v.iter().map(|&i| i as f64).collect()),
                _ => None,
            }
        }

        pub fn i64s(&self, k: &str) -> Option<Vec<i64>> {
            match self.0.get(k) {
                Some(P::IntegerArray(v)) => Some(v.clone()),
                Some(P::DoubleArray(v)) => Some(v.iter().map(|&d| d as i64).collect()),
                _ => None,
            }
        }

        pub fn strings(&self, k: &str) -> Option<Vec<String>> {
            match self.0.get(k) {
                Some(P::StringArray(v)) => Some(v.clone()),
                _ => None,
            }
        }
    }

    /// The node's ROS clock. `rosgraph_msgs` is not in the build filter, so r2r has no `/clock` source: this is system time
    /// and `use_sim_time` is not honoured; the launch files set it false on the car.
    pub fn ros_clock(node: &mut r2r::Node) -> Arc<Mutex<r2r::Clock>> {
        if Params::of(node).bool("use_sim_time", false) {
            r2r::log_warn!(
                node.logger(),
                "use_sim_time is set but not supported; using system time"
            );
        }
        node.get_ros_clock()
    }

    pub fn now_of(clock: &Arc<Mutex<r2r::Clock>>) -> Option<Duration> {
        clock.lock().ok()?.get_now().ok()
    }

    pub fn ns_of(t: &r2r::builtin_interfaces::msg::Time) -> i64 {
        i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
    }

    /// Allows one event per period, for "log at a throttled rate".
    pub struct Throttle {
        period: Duration,
        last: Option<Instant>,
    }

    impl Throttle {
        pub fn every(period: Duration) -> Self {
            Self { period, last: None }
        }

        pub fn ready(&mut self) -> bool {
            let due = self.last.is_none_or(|l| l.elapsed() >= self.period);
            if due {
                self.last = Some(Instant::now());
            }
            due
        }
    }

    /// `get_package_share_directory`, from `AMENT_PREFIX_PATH`.
    pub fn package_share(package: &str) -> Option<PathBuf> {
        std::env::var("AMENT_PREFIX_PATH")
            .ok()?
            .split(':')
            .map(|prefix| PathBuf::from(prefix).join("share").join(package))
            .find(|p| p.is_dir())
    }

    /// Resolves after `d`, without blocking the executor. For rare service timeouts and delays.
    pub async fn delay(d: Duration) {
        let (tx, rx) = futures::channel::oneshot::channel::<()>();
        std::thread::spawn(move || {
            std::thread::sleep(d);
            let _ = tx.send(());
        });
        let _ = rx.await;
    }

    /// [`super::params_to_yaml`] from a borrowed parameter map, for use once the node is spinning.
    pub fn yaml_of<'a>(
        params: impl Iterator<Item = (&'a String, &'a r2r::Parameter)>,
    ) -> serde_yaml::Value {
        use serde_yaml::Value as V;
        let mut map = serde_yaml::Mapping::new();
        for (name, p) in params {
            let value = match &p.value {
                P::Bool(b) => V::Bool(*b),
                P::Integer(i) => V::Number((*i).into()),
                P::Double(d) => V::Number((*d).into()),
                P::String(s) => V::String(s.clone()),
                _ => continue,
            };
            map.insert(V::String(name.clone()), value);
        }
        V::Mapping(map)
    }

    /// `Sector0.start: 1` style parameter names back into nested yaml, wrapped under `node` as a
    /// parameter file, which is what the `unicorn-tools` loaders read.
    pub fn parameter_file_text(
        flat: &serde_yaml::Value,
        node: &str,
    ) -> Result<String, serde_yaml::Error> {
        use serde_yaml::{Mapping, Value as V};
        let mut root = Mapping::new();
        if let Some(map) = flat.as_mapping() {
            for (k, v) in map {
                let Some(name) = k.as_str() else {
                    continue;
                };
                let mut parts: Vec<&str> = name.split('.').collect();
                let Some(last) = parts.pop() else {
                    continue;
                };
                let mut cursor = &mut root;
                for part in parts {
                    let entry = cursor
                        .entry(V::String(part.to_owned()))
                        .or_insert_with(|| V::Mapping(Mapping::new()));
                    if !entry.is_mapping() {
                        *entry = V::Mapping(Mapping::new());
                    }
                    let V::Mapping(next) = entry else {
                        unreachable!("set to a mapping just above");
                    };
                    cursor = next;
                }
                cursor.insert(V::String(last.to_owned()), v.clone());
            }
        }
        let mut params = Mapping::new();
        params.insert(V::String("ros__parameters".into()), V::Mapping(root));
        let mut file = Mapping::new();
        file.insert(V::String(node.to_owned()), V::Mapping(params));
        serde_yaml::to_string(&V::Mapping(file))
    }

    fn parameter_value_msg(value: &P) -> r2r::rcl_interfaces::msg::ParameterValue {
        use r2r::rcl_interfaces::msg::ParameterValue as V;
        match value {
            P::Bool(b) => V {
                type_: 1,
                bool_value: *b,
                ..Default::default()
            },
            P::Integer(i) => V {
                type_: 2,
                integer_value: *i,
                ..Default::default()
            },
            P::Double(d) => V {
                type_: 3,
                double_value: *d,
                ..Default::default()
            },
            P::String(s) => V {
                type_: 4,
                string_value: s.clone(),
                ..Default::default()
            },
            P::ByteArray(v) => V {
                type_: 5,
                byte_array_value: v.clone(),
                ..Default::default()
            },
            P::BoolArray(v) => V {
                type_: 6,
                bool_array_value: v.clone(),
                ..Default::default()
            },
            P::IntegerArray(v) => V {
                type_: 7,
                integer_array_value: v.clone(),
                ..Default::default()
            },
            P::DoubleArray(v) => V {
                type_: 8,
                double_array_value: v.clone(),
                ..Default::default()
            },
            P::StringArray(v) => V {
                type_: 9,
                string_array_value: v.clone(),
                ..Default::default()
            },
            P::NotSet => V::default(),
        }
    }

    /// One `rcl_interfaces/ParameterEvent`, which r2r does not publish by itself. Peers such as
    /// `ot_interpolator` watch `/parameter_events` for `/speed_sector_tuner`.
    pub fn parameter_event(
        node: &str,
        name: &str,
        value: &P,
        stamp: r2r::builtin_interfaces::msg::Time,
    ) -> r2r::rcl_interfaces::msg::ParameterEvent {
        r2r::rcl_interfaces::msg::ParameterEvent {
            stamp,
            node: node.to_owned(),
            changed_parameters: vec![r2r::rcl_interfaces::msg::Parameter {
                name: name.to_owned(),
                value: parameter_value_msg(value),
            }],
            ..Default::default()
        }
    }

    /// `pitwall.log` and `pitwall.event`. The originals create publishers lazily; here the node
    /// lists its keys at startup, because publishers cannot be created once the node is spinning.
    /// Publishing is gated on a subscriber, as in the original.
    pub struct Pitwall {
        scalars: HashMap<String, r2r::Publisher<r2r::std_msgs::msg::Float64>>,
        events: r2r::Publisher<r2r::std_msgs::msg::String>,
    }

    impl Pitwall {
        pub fn new(node: &mut r2r::Node, keys: &[&str]) -> r2r::Result<Self> {
            use unicorn_tools::pitwall::{event_topic, scalar_topic, topic_prefix};
            let env = std::env::var("PITWALL_TOPIC_PREFIX").ok();
            let prefix = topic_prefix(env.as_deref());
            let qos = r2r::QosProfile::default().keep_last(50);
            let mut scalars = HashMap::new();
            for k in keys {
                scalars.insert(
                    (*k).to_owned(),
                    node.create_publisher(&scalar_topic(&prefix, k), qos.clone())?,
                );
            }
            let events = node.create_publisher(&event_topic(&prefix), qos)?;
            Ok(Self { scalars, events })
        }
    }

    impl unicorn_tools::pitwall::Telemetry for Pitwall {
        fn log(&mut self, key: &str, value: f64) {
            if let Some(p) = self.scalars.get(key) {
                if p.get_inter_process_subscription_count().unwrap_or(0) > 0 {
                    let _ = p.publish(&r2r::std_msgs::msg::Float64 { data: value });
                }
            }
        }

        fn event(&mut self, name: &str) {
            if self
                .events
                .get_inter_process_subscription_count()
                .unwrap_or(0)
                > 0
            {
                let _ = self.events.publish(&r2r::std_msgs::msg::String {
                    data: name.to_owned(),
                });
            }
        }
    }

    /// The arrow and label the sector tuners publish at each sector start.
    pub fn sector_markers(
        wpnts: &[unicorn_core::Wpnt],
        starts: &[i64],
        label: &str,
        text_color: [f32; 4],
        stamp: r2r::builtin_interfaces::msg::Time,
    ) -> r2r::visualization_msgs::msg::MarkerArray {
        use r2r::visualization_msgs::msg::{Marker, MarkerArray};
        const ARROW: i32 = 0;
        let n = starts.len() as i32;
        let mut out = MarkerArray::default();
        for (i, &start) in starts.iter().enumerate() {
            let Some(s) = usize::try_from(start).ok().filter(|&s| s < wpnts.len()) else {
                continue;
            };
            let next = if s == wpnts.len() - 1 { 0 } else { s + 1 };
            let theta = (wpnts[next].y_m - wpnts[s].y_m).atan2(wpnts[next].x_m - wpnts[s].x_m);
            let mut arrow = Marker {
                id: i as i32,
                type_: ARROW,
                ..Default::default()
            };
            arrow.header.frame_id = "map".into();
            arrow.header.stamp = stamp.clone();
            arrow.scale.x = 0.5;
            arrow.scale.y = 0.05;
            arrow.scale.z = 0.15;
            arrow.color.r = 1.0;
            arrow.color.a = 1.0;
            arrow.pose.position.x = wpnts[s].x_m;
            arrow.pose.position.y = wpnts[s].y_m;
            arrow.pose.orientation = super::quat_from_yaw(theta);
            let mut text = Marker {
                id: i as i32 + n,
                type_: super::markers::TEXT,
                text: format!("{label} {i}"),
                ..Default::default()
            };
            text.header.frame_id = "map".into();
            text.header.stamp = stamp.clone();
            text.scale.z = 0.4;
            text.color.r = text_color[0];
            text.color.g = text_color[1];
            text.color.b = text_color[2];
            text.color.a = text_color[3];
            text.pose.position.x = wpnts[s].x_m;
            text.pose.position.y = wpnts[s].y_m;
            text.pose.position.z = 1.5;
            text.pose.orientation.z = 0.0436194;
            text.pose.orientation.w = 0.9990482;
            out.markers.push(arrow);
            out.markers.push(text);
        }
        out
    }
}

/// Helpers shared by `change_avoidance_node` and `sqp_avoidance_node`.
pub mod overtake_node {
    use super::planner_node::Throttle;
    use std::cell::RefCell;
    use std::collections::BTreeMap;

    /// Holds a planner that cannot be built until `/global_waypoints` arrives. The originals
    /// subscribe first and block in the constructor, so messages from before then are kept.
    /// This keeps only the latest per topic, so a missing raceline cannot grow memory.
    pub struct Deferred<N> {
        node: Option<N>,
        pending: BTreeMap<&'static str, Box<dyn FnOnce(&mut N)>>,
    }

    impl<N> Deferred<N> {
        pub fn new() -> Self {
            Self {
                node: None,
                pending: BTreeMap::new(),
            }
        }

        /// Runs `f` on the planner now, or when it exists.
        pub fn apply(&mut self, topic: &'static str, f: impl FnOnce(&mut N) + 'static) {
            match &mut self.node {
                Some(n) => f(n),
                None => {
                    self.pending.insert(topic, Box::new(f));
                }
            }
        }

        /// Sets the planner and replays what was kept. Later calls are not expected.
        pub fn install(&mut self, mut node: N) {
            for f in std::mem::take(&mut self.pending).into_values() {
                f(&mut node);
            }
            self.node = Some(node);
        }

        pub fn get_mut(&mut self) -> Option<&mut N> {
            self.node.as_mut()
        }
    }

    impl<N> Default for Deferred<N> {
        fn default() -> Self {
            Self::new()
        }
    }

    /// Logs repeating failures at most once per second, across the whole node.
    pub struct Log {
        pub name: String,
        throttle: RefCell<Throttle>,
    }

    impl Log {
        pub fn new(name: &str) -> Self {
            Self {
                name: name.to_owned(),
                throttle: RefCell::new(Throttle::new()),
            }
        }

        pub fn warn(&self, what: &str, e: impl std::fmt::Display) {
            if self.throttle.borrow_mut().ready() {
                r2r::log_warn!(&self.name, "{what}: {e}");
            }
        }

        pub fn check<E: std::fmt::Display>(&self, what: &str, r: Result<(), E>) {
            if let Err(e) = r {
                self.warn(what, e);
            }
        }
    }
}
