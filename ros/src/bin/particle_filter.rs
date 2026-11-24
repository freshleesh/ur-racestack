//! ROS 2 node for `unicorn_pf::ParticleFilter`. Replaces `state_estimation/particle_filter`.
//!
//! The original blocks in its constructor on `/map_server/map`; here a task waits for the service and
//! the callbacks do nothing until the map has arrived.
//!
//! New parameters, all optional: `threads` (default 1, the original's behaviour), `seed` (default from
//! the clock), `trig_mode` (`table` or `exact`), `odom_model` (`velocity` for the unicorn stack,
//! `pose_delta` for creating_autonomous_car).

use futures::{executor::LocalPool, task::LocalSpawnExt};
use r2r::geometry_msgs::msg::{
    PointStamped, Pose, PoseArray, PoseStamped, PoseWithCovarianceStamped,
};
use r2r::nav_msgs::msg::Odometry;
use r2r::nav_msgs::srv::GetMap;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::std_msgs::msg::Header;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::{Clock, ClockType, Publisher, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::node_util::{i64_or, now, on_msg, str_or};
use unicorn_nodes::{
    convert, params_to_yaml, quat_from_yaw, sensor_qos, spin, tf, yaw_from_quat, NodeResult,
};
use unicorn_pf::utils::MapInfo;
use unicorn_pf::{
    ChaChaPfRng, OccupancyGrid, OdomModel, ParticleFilter, PfParams, PfUpdate, ScanInput, TrigMode,
};

struct Pubs {
    odom: Option<Publisher<Odometry>>,
    pose: Publisher<PoseStamped>,
    particles: Publisher<PoseArray>,
    fake_scan: Publisher<LaserScan>,
    tf: Option<Publisher<TFMessage>>,
}

struct State {
    pf: Option<ParticleFilter<ChaChaPfRng>>,
    buffer: tf::Buffer,
    bl2laser_set: bool,
    uses_base_link: bool,
    last_stamp: r2r::builtin_interfaces::msg::Time,
    clock: Clock,
    pubs: Pubs,
    viz: bool,
    logger: String,
    errors: u32,
}

impl State {
    /// `_ensure_bl2laser`, then `publish_tf` and `visualize`.
    fn publish(&mut self, up: PfUpdate) {
        let (_, now_stamp) = now(&mut self.clock);
        let last_stamp = self.last_stamp.clone();
        if let (Some(p), true) = (&self.pubs.tf, up.publish_tf) {
            let [x, y, th] = up.inferred_pose;
            let _ = p.publish(&TFMessage {
                transforms: vec![tf::stamped(&last_stamp, "map", "laser", x, y, th)],
            });
        }
        if let (Some(p), Some(o)) = (&self.pubs.odom, &up.odom) {
            let mut m = Odometry {
                header: Header {
                    stamp: now_stamp.clone(),
                    frame_id: "map".into(),
                },
                child_frame_id: "base_link".into(),
                ..Default::default()
            };
            m.pose.pose.position.x = o.pose[0];
            m.pose.pose.position.y = o.pose[1];
            m.pose.pose.orientation = quat_from_yaw(o.pose[2]);
            m.pose.covariance.copy_from_slice(&o.pose_covariance);
            m.twist.twist.linear.x = o.speed;
            let _ = p.publish(&m);
        }
        if !self.viz {
            return;
        }
        let Some(pf) = self.pf.as_mut() else {
            return;
        };
        let has_subs = |n: r2r::Result<usize>| n.unwrap_or(0) > 0;
        if has_subs(self.pubs.pose.get_inter_process_subscription_count()) {
            let mut m = PoseStamped {
                header: Header {
                    stamp: now_stamp.clone(),
                    frame_id: "/map".into(),
                },
                ..Default::default()
            };
            m.pose.position.x = up.inferred_pose[0];
            m.pose.position.y = up.inferred_pose[1];
            m.pose.orientation = quat_from_yaw(up.inferred_pose[2]);
            let _ = self.pubs.pose.publish(&m);
        }
        if has_subs(self.pubs.particles.get_inter_process_subscription_count()) {
            let poses = pf
                .viz_particles()
                .iter()
                .map(|p| {
                    let mut pose = Pose::default();
                    pose.position.x = p[0];
                    pose.position.y = p[1];
                    pose.orientation = quat_from_yaw(p[2]);
                    pose
                })
                .collect();
            let m = PoseArray {
                header: Header {
                    stamp: now_stamp,
                    frame_id: "/map".into(),
                },
                poses,
            };
            let _ = self.pubs.particles.publish(&m);
        }
        if has_subs(self.pubs.fake_scan.get_inter_process_subscription_count()) {
            let angles = pf.downsampled_angles();
            if let (Some(ranges), [first, second, ..]) = (pf.fake_scan(), angles) {
                let m = LaserScan {
                    header: Header {
                        stamp: last_stamp,
                        frame_id: "/laser".into(),
                    },
                    angle_min: angles.iter().copied().fold(f32::INFINITY, f32::min),
                    angle_max: angles.iter().copied().fold(f32::NEG_INFINITY, f32::max),
                    angle_increment: (first - second).abs(),
                    range_min: 0.0,
                    range_max: ranges.iter().copied().fold(f32::NEG_INFINITY, f32::max),
                    ranges,
                    ..Default::default()
                };
                let _ = self.pubs.fake_scan.publish(&m);
            }
        }
    }

    fn ensure_bl2laser(&mut self) {
        if self.bl2laser_set || !self.uses_base_link {
            return;
        }
        if let (Some(t), Some(pf)) = (
            self.buffer.lookup("base_link", "laser", None),
            self.pf.as_mut(),
        ) {
            pf.set_base_to_laser(t[0], t[1], t[2]);
            self.bl2laser_set = true;
            r2r::log_info!(
                &self.logger,
                "[pf] base_link->laser offset = ({:.3}, {:.3}, {:.3} rad)",
                t[0],
                t[1],
                t[2]
            );
        }
    }

    fn scan(&mut self, m: &LaserScan) {
        self.last_stamp = m.header.stamp.clone();
        self.ensure_bl2laser();
        let Some(pf) = self.pf.as_mut() else {
            return;
        };
        let input = ScanInput {
            stamp: convert::stamp_secs(&m.header.stamp),
            angle_min: f64::from(m.angle_min),
            angle_max: f64::from(m.angle_max),
            ranges: &m.ranges,
        };
        match pf.lidar_cb(&input) {
            Ok(Some(up)) => self.publish(up),
            Ok(None) => {}
            Err(e) => {
                if self.errors % 40 == 0 {
                    r2r::log_error!(&self.logger, "bad scan: {e}");
                }
                self.errors = self.errors.wrapping_add(1);
            }
        }
    }
}

fn grid_from(
    m: &r2r::nav_msgs::msg::OccupancyGrid,
) -> Result<OccupancyGrid, unicorn_pf::PfMapError> {
    OccupancyGrid::new(
        m.info.width as usize,
        m.info.height as usize,
        MapInfo {
            resolution: f64::from(m.info.resolution),
            origin_x: m.info.origin.position.x,
            origin_y: m.info.origin.position.y,
            origin_yaw: yaw_from_quat(&m.info.origin.orientation),
        },
        m.data.clone(),
    )
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "particle_filter", "")?;
    let y = params_to_yaml(&node);
    let params: PfParams = serde_yaml::from_value(y.clone())
        .map_err(|e| format!("bad particle_filter parameters: {e}"))?;
    let scan_topic = params
        .scan_topic
        .clone()
        .ok_or("missing required parameter 'scan_topic'")?;
    let odom_topic = params
        .odometry_topic
        .clone()
        .ok_or("missing required parameter 'odometry_topic'")?;
    let threads = i64_or(&y, "threads", 1).max(1) as usize;
    let odom_model = match str_or(&y, "odom_model", "velocity").as_str() {
        "velocity" => OdomModel::Velocity,
        "pose_delta" => OdomModel::PoseDelta,
        other => {
            return Err(format!("odom_model must be velocity or pose_delta, got '{other}'").into())
        }
    };
    let trig = match str_or(&y, "trig_mode", "table").as_str() {
        "table" => TrigMode::Table,
        "exact" => TrigMode::Exact,
        other => return Err(format!("trig_mode must be table or exact, got '{other}'").into()),
    };
    let mut clock = Clock::create(ClockType::RosTime)?;
    let (t_now, _) = now(&mut clock);
    let seed = i64_or(&y, "seed", t_now as i64) as u64;
    let logger = node.logger().to_owned();

    let q1 = || QosProfile::default().keep_last(1);
    let pubs = Pubs {
        odom: if params.publish_odom != 0 {
            Some(node.create_publisher::<Odometry>("/pf/pose/odom", q1())?)
        } else {
            None
        },
        pose: node.create_publisher::<PoseStamped>("/pf/viz/inferred_pose", q1())?,
        particles: node.create_publisher::<PoseArray>("/pf/viz/particles", q1())?,
        fake_scan: node.create_publisher::<LaserScan>("/pf/viz/fake_scan", q1())?,
        tf: if params.publish_tf {
            Some(node.create_publisher::<TFMessage>("/tf", tf::dynamic_qos())?)
        } else {
            None
        },
    };
    let state = Rc::new(RefCell::new(State {
        pf: None,
        buffer: tf::Buffer::default(),
        bl2laser_set: false,
        uses_base_link: odom_model == OdomModel::Velocity && params.publish_odom != 0,
        last_stamp: Default::default(),
        clock,
        pubs,
        viz: params.viz != 0,
        logger: logger.clone(),
        errors: 0,
    }));

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let s = state.clone();
    on_msg::<LaserScan, _>(
        &mut node,
        &spawner,
        &scan_topic,
        if odom_model == OdomModel::Velocity {
            sensor_qos()
        } else {
            q1()
        },
        move |m| {
            s.borrow_mut().scan(&m);
        },
    )?;
    let s = state.clone();
    on_msg::<Odometry, _>(&mut node, &spawner, &odom_topic, q1(), move |m| {
        let mut st = s.borrow_mut();
        let p = &m.pose.pose;
        let pose = [p.position.x, p.position.y, yaw_from_quat(&p.orientation)];
        let update = st
            .pf
            .as_mut()
            .and_then(|pf| pf.odom_cb(pose, m.twist.twist.linear.x, m.twist.twist.angular.z));
        if let Some(up) = update {
            st.publish(up);
        }
    })?;
    let s = state.clone();
    on_msg::<PoseWithCovarianceStamped, _>(&mut node, &spawner, "/initialpose", q1(), move |m| {
        if let Some(pf) = s.borrow_mut().pf.as_mut() {
            let p = &m.pose.pose;
            pf.initialize_pose(p.position.x, p.position.y, yaw_from_quat(&p.orientation));
        }
    })?;
    let s = state.clone();
    on_msg::<PointStamped, _>(&mut node, &spawner, "/clicked_point", q1(), move |_| {
        if let Some(pf) = s.borrow_mut().pf.as_mut() {
            pf.initialize_global();
        }
    })?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf", tf::dynamic_qos(), move |m| {
        s.borrow_mut().buffer.add(&m.transforms, false)
    })?;
    let s = state.clone();
    on_msg::<TFMessage, _>(
        &mut node,
        &spawner,
        "/tf_static",
        tf::static_qos(),
        move |m| s.borrow_mut().buffer.add(&m.transforms, true),
    )?;

    let client = node.create_client::<GetMap::Service>("/map_server/map", QosProfile::default())?;
    let available = r2r::Node::is_available(&client)?;
    let s = state.clone();
    let log = logger.clone();
    spawner.spawn_local(async move {
        r2r::log_info!(&log, "Get map service not available, waiting...");
        if available.await.is_err() {
            r2r::log_error!(&log, "waiting for /map_server/map failed");
            return;
        }
        let response = match client.request(&GetMap::Request::default()) {
            Ok(f) => f.await,
            Err(e) => Err(e),
        };
        let map = match response {
            Ok(r) => r.map,
            Err(e) => {
                r2r::log_error!(&log, "GetMap failed: {e}");
                return;
            }
        };
        let built = grid_from(&map).map_err(|e| e.to_string()).and_then(|g| {
            ParticleFilter::new(params, odom_model, &g, ChaChaPfRng::seed(seed), threads)
                .map_err(|e| e.to_string())
        });
        match built {
            Ok(mut pf) => {
                pf.set_trig_mode(trig);
                s.borrow_mut().pf = Some(pf);
                r2r::log_info!(
                    &log,
                    "Finished initializing, waiting on messages... ({threads} thread(s))"
                );
            }
            Err(e) => r2r::log_error!(&log, "cannot initialize from the map: {e}"),
        }
    })?;
    spin(node, pool)
}
