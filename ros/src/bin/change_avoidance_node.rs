//! ROS 2 node for `unicorn_overtake::lane_change`. Replaces
//! `lane_change_planner/change_avoidance_node.py`: same topics, QoS, parameters and 20 Hz loop.

use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::std_msgs::msg::{Bool as BoolMsg, Float32, Float32MultiArray};
use r2r::ur_msgs::msg::{BehaviorStrategy, ObstacleArray, PredictionArray, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{ParameterValue as P, Publisher, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;
use unicorn_core::msgs as core_msgs;
use unicorn_nodes::overtake_node::{Deferred, Log};
use unicorn_nodes::planner_node::{
    bool_of, every, load_params, now_secs, num_in, on_msg, path_markers, watch_params,
};
use unicorn_nodes::{convert, latched_qos, markers, spin, NodeResult};
use unicorn_overtake::grid_filter;
use unicorn_overtake::lane_change::{LaneChange, LaneChangeDebug, LaneChangeParams};

const LOOP_RATE: f64 = 20.0;
const LANE_VIZ_RATE: f64 = 5.0;
const PATH_COLOR: [f32; 4] = [0.63, 0.13, 0.94, 1.0];

#[derive(Debug, Default, Clone, Copy)]
struct Flags {
    measure: bool,
    vis: bool,
    markers: bool,
}

/// Applies one parameter, with the ranges from the original's descriptors.
fn set_param(p: &mut LaneChangeParams, flags: &mut Flags, name: &str, v: &P) -> Result<(), String> {
    match name {
        "evasion_dist" => p.evasion_dist = num_in(v, 0.0, 1.25)?,
        "safety_margin" => p.safety_margin = num_in(v, 0.0, 1.0)?,
        "back_to_raceline_before" => p.back_to_raceline_before = num_in(v, 0.0, 30.0)?,
        "back_to_raceline_after" => p.back_to_raceline_after = num_in(v, 0.0, 30.0)?,
        "obs_traj_tresh" => p.obs_traj_tresh = num_in(v, 0.1, 2.0)?,
        "spline_bound_mindist" => p.spline_bound_mindist = num_in(v, 0.05, 1.0)?,
        "lane_offset" => p.lane_offset = num_in(v, 0.0, 1.5)?,
        "pred_timeout" => p.pred_timeout = num_in(v, 0.05, 5.0)?,
        "max_evasion_start_offset" => p.max_evasion_start_offset = num_in(v, 0.1, 2.0)?,
        "fix_lane_prediction_mutation" => p.fix_lane_prediction_mutation = bool_of(v)?,
        "fix_lane_gap_average" => p.fix_lane_gap_average = bool_of(v)?,
        "measure" => flags.measure = bool_of(v)?,
        "vis" => flags.vis = bool_of(v)?,
        "markers" => flags.markers = bool_of(v)?,
        _ => {}
    }
    Ok(())
}

fn defaults(p: &LaneChangeParams) -> Vec<(&'static str, P)> {
    vec![
        ("evasion_dist", P::Double(p.evasion_dist)),
        ("safety_margin", P::Double(p.safety_margin)),
        (
            "back_to_raceline_before",
            P::Double(p.back_to_raceline_before),
        ),
        (
            "back_to_raceline_after",
            P::Double(p.back_to_raceline_after),
        ),
        ("obs_traj_tresh", P::Double(p.obs_traj_tresh)),
        ("spline_bound_mindist", P::Double(p.spline_bound_mindist)),
        ("lane_offset", P::Double(p.lane_offset)),
        ("pred_timeout", P::Double(p.pred_timeout)),
        (
            "max_evasion_start_offset",
            P::Double(p.max_evasion_start_offset),
        ),
        ("fix_lane_prediction_mutation", P::Bool(false)),
        ("fix_lane_gap_average", P::Bool(false)),
        ("measure", P::Bool(false)),
        ("vis", P::Bool(false)),
        ("markers", P::Bool(true)),
    ]
}

struct State {
    planner: Deferred<LaneChange>,
    params: LaneChangeParams,
    center_xy: Vec<[f64; 2]>,
}

fn clear_array(stamp: f64) -> MarkerArray {
    let mut m = path_markers(&[], PATH_COLOR);
    for marker in &mut m.markers {
        marker.header.stamp = convert::stamp_of(stamp);
        marker.header.frame_id = "map".to_owned();
    }
    m
}

fn lifetime(mut m: Marker, nanosec: u32) -> Marker {
    m.lifetime = r2r::builtin_interfaces::msg::Duration { sec: 0, nanosec };
    m
}

struct DebugPubs {
    path: Publisher<MarkerArray>,
    samples: Publisher<MarkerArray>,
    start_end: Publisher<MarkerArray>,
}

impl DebugPubs {
    fn clear(&self, now: f64, log: &Log) {
        let m = clear_array(now);
        for p in [&self.path, &self.samples, &self.start_end] {
            log.check("marker publish failed", p.publish(&m));
        }
    }

    fn draw(&self, now: f64, debug: &LaneChangeDebug, path: &[unicorn_core::Wpnt], log: &Log) {
        let stamp = convert::stamp_of(now);
        let mut array = path_markers(path, PATH_COLOR);
        for m in &mut array.markers {
            m.header.stamp = stamp.clone();
            m.header.frame_id = "map".to_owned();
        }
        if let Some(line) = array.markers.pop() {
            array.markers.push(lifetime(line, 300_000_000));
        }
        log.check("marker publish failed", self.path.publish(&array));

        let mut line = markers::line(
            "map",
            0,
            0.05,
            [0.2, 0.8, 0.2, 1.0],
            debug.samples.iter().copied(),
        );
        line.header.stamp = stamp.clone();
        line.ns = "spline_samples".to_owned();
        let samples = MarkerArray {
            markers: vec![lifetime(line, 200_000_000)],
        };
        log.check("marker publish failed", self.samples.publish(&samples));

        let colors = [
            [0.0, 1.0, 1.0, 0.9],
            [1.0, 1.0, 0.0, 0.9],
            [1.0, 0.5, 0.0, 0.9],
            [1.0, 0.0, 1.0, 0.9],
        ];
        let mut spheres = MarkerArray::default();
        for (i, (p, c)) in debug.start_end.iter().zip(colors).enumerate() {
            let mut m = markers::at("map", i as i32, markers::SPHERE, p[0], p[1], 0.4, c);
            m.header.stamp = stamp.clone();
            m.ns = "avoidance_start_end".to_owned();
            m.pose.position.z = 0.2;
            spheres.markers.push(m);
        }
        log.check("marker publish failed", self.start_end.publish(&spheres));
    }
}

fn lane_markers(
    center: &[[f64; 2]],
    outer: &[unicorn_core::Wpnt],
    inner: &[unicorn_core::Wpnt],
    now: f64,
) -> MarkerArray {
    let stamp = convert::stamp_of(now);
    let strip = |id: i32, ns: &str, color: [f32; 4], points: Vec<[f64; 2]>| {
        let mut m = markers::line("map", id, 0.03, color, points);
        m.header.stamp = stamp.clone();
        m.ns = ns.to_owned();
        m
    };
    let xy = |w: &[unicorn_core::Wpnt]| w.iter().map(|p| [p.x_m, p.y_m]).collect::<Vec<_>>();
    MarkerArray {
        markers: vec![
            strip(0, "center", [1.0, 1.0, 1.0, 1.0], center.to_vec()),
            strip(1, "outer_left", [0.1, 0.9, 0.1, 1.0], xy(outer)),
            strip(2, "inner_right", [0.9, 0.1, 0.1, 1.0], xy(inner)),
        ],
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "change_avoidance_node", "")?;
    let log = Rc::new(Log::new(node.logger()));
    let pool = futures::executor::LocalPool::new();
    let spawner = pool.spawner();

    let mut params = LaneChangeParams::default();
    let mut flags = Flags {
        markers: true,
        ..Default::default()
    };
    load_params(
        &node,
        |name, v| set_param(&mut params, &mut flags, name, v),
        &defaults(&LaneChangeParams::default()),
    )?;
    if flags.vis {
        r2r::log_warn!(
            &log.name,
            "vis is ignored: the matplotlib lane plot is not ported"
        );
    }

    let state = Rc::new(RefCell::new(State {
        planner: Deferred::new(),
        params,
        center_xy: Vec::new(),
    }));

    // Every original subscription and publisher uses QoSProfile(depth=10), except /map.
    let qos = || QosProfile::default().keep_last(10).reliable().volatile();

    let evasion_pub = node
        .create_publisher::<r2r::ur_msgs::msg::OTWpntArray>("/planner/avoidance/otwpnts", qos())?;
    let merger_pub =
        node.create_publisher::<Float32MultiArray>("/planner/avoidance/merger", qos())?;
    let debug_pubs = DebugPubs {
        path: node.create_publisher("/planner/avoidance/markers_sqp", qos())?,
        samples: node.create_publisher("/spline_sample_points", qos())?,
        start_end: node.create_publisher("/planner/avoidance/start_end_markers", qos())?,
    };
    let lane_mrks_pub =
        node.create_publisher::<MarkerArray>("/planner/avoidance/lane_markers", qos())?;
    let lane_offset_pub =
        node.create_publisher::<Float32MultiArray>("/planner/avoidance/lane_offset", qos())?;
    let measure_pub = if flags.measure {
        Some(node.create_publisher::<Float32>("/planner/pspliner_sqp/latency", qos())?)
    } else {
        None
    };

    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/tracking/obstacles",
        qos(),
        move |m: ObstacleArray| {
            let obstacles = convert::obstacles_from(&m.obstacles);
            s.borrow_mut()
                .planner
                .apply("tracking", move |n| n.obs_perception_cb(&obstacles));
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/opponent_prediction/obstacles",
        qos(),
        move |m: ObstacleArray| {
            let obstacles = convert::obstacles_from(&m.obstacles);
            s.borrow_mut()
                .planner
                .apply("prediction", move |n| n.obs_prediction_cb(&obstacles));
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/opponent_prediction/obstacles_pred",
        qos(),
        move |m: PredictionArray| {
            let pred = core_msgs::PredictionArray {
                id: m.id,
                dt: m.dt,
                predictions: m.predictions.iter().map(convert::prediction_from).collect(),
            };
            // The freshness clock starts on receipt, not on replay.
            let now = now_secs();
            s.borrow_mut().planner.apply("obstacles_pred", move |n| {
                n.obstacle_prediction_cb(&pred, now)
            });
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/opponent_prediction/force_trailing",
        qos(),
        move |m: BoolMsg| {
            s.borrow_mut()
                .planner
                .apply("force_trailing", move |n| n.force_trailing_cb(m.data));
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/car_state/odom_frenet",
        qos(),
        move |m: Odometry| {
            let p = m.pose.pose.position;
            s.borrow_mut()
                .planner
                .apply("odom_frenet", move |n| n.state_frenet_cb(p.x, p.y));
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/car_state/odom",
        qos(),
        move |_: Odometry| {
            s.borrow_mut()
                .planner
                .apply("odom", |n| n.state_cartesian_cb());
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/behavior_strategy",
        qos(),
        move |_: BehaviorStrategy| {
            s.borrow_mut()
                .planner
                .apply("behavior", |n| n.behavior_cb());
        },
    )?;
    let (s, l) = (state.clone(), log.clone());
    on_msg(
        &mut node,
        &spawner,
        "/global_waypoints_scaled",
        qos(),
        move |m: WpntArray| {
            let wpnts = convert::wpnts_from(&m.wpnts);
            let l = l.clone();
            s.borrow_mut().planner.apply("scaled", move |n| {
                l.check(
                    "rejected /global_waypoints_scaled",
                    n.scaled_wpnts_cb(&wpnts),
                )
            });
        },
    )?;
    // The original stores these and never reads them in planning.
    on_msg(
        &mut node,
        &spawner,
        "/global_waypoints_updated",
        qos(),
        |_: WpntArray| {},
    )?;
    let (s, l) = (state.clone(), log.clone());
    on_msg(
        &mut node,
        &spawner,
        "/centerline_waypoints",
        qos(),
        move |m: WpntArray| {
            let wpnts = convert::wpnts_from(&m.wpnts);
            let l = l.clone();
            let mut st = s.borrow_mut();
            st.center_xy = wpnts.iter().map(|w| [w.x_m, w.y_m]).collect();
            st.planner.apply("center", move |n| {
                l.check("rejected /centerline_waypoints", n.center_wpnts_cb(&wpnts))
            });
        },
    )?;
    let (s, l) = (state.clone(), log.clone());
    on_msg(
        &mut node,
        &spawner,
        "/map",
        latched_qos(),
        move |m: OccupancyGrid| {
            let grid = grid_filter::OccupancyGrid {
                resolution: f64::from(m.info.resolution),
                origin_x: m.info.origin.position.x,
                origin_y: m.info.origin.position.y,
                width: m.info.width as usize,
                height: m.info.height as usize,
                data: m.data,
            };
            let l = l.clone();
            s.borrow_mut()
                .planner
                .apply("map", move |n| l.check("rejected /map", n.map_cb(&grid)));
        },
    )?;
    // Must stay volatile: `global_republisher` publishes volatile every 2 s.
    let (s, l) = (state.clone(), log.clone());
    let mut built = false;
    on_msg(
        &mut node,
        &spawner,
        "/global_waypoints",
        qos(),
        move |m: WpntArray| {
            if built {
                return;
            }
            let mut st = s.borrow_mut();
            match LaneChange::new(st.params.clone(), &convert::wpnts_from(&m.wpnts)) {
                Ok(planner) => {
                    st.planner.install(planner);
                    built = true;
                    r2r::log_info!(&l.name, "initialized FrenetConverter");
                }
                Err(e) => l.warn("rejected /global_waypoints", e),
            }
        },
    )?;

    let (s, l) = (state.clone(), log.clone());
    watch_params(&mut node, &spawner, move |name, v| {
        if name.starts_with("fix_") {
            r2r::log_warn!(&l.name, "{name} is read at startup only; ignored");
            return;
        }
        let mut st = s.borrow_mut();
        let mut f = Flags::default();
        let mut next = st.params.clone();
        if let Err(e) = set_param(&mut next, &mut f, name, v) {
            r2r::log_warn!(&l.name, "ignored parameter {name}: {e}");
            return;
        }
        st.params = next.clone();
        if let Some(n) = st.planner.get_mut() {
            l.check(
                "could not regenerate lanes",
                n.set_lane_offset(next.lane_offset),
            );
            n.params = next;
        }
    })?;

    let (s, l) = (state.clone(), log.clone());
    let show_markers = flags.markers;
    let mut was_ready = false;
    every(&mut node, &spawner, LOOP_RATE, move || {
        let start = Instant::now();
        let now = now_secs();
        let mut st = s.borrow_mut();
        let Some(planner) = st.planner.get_mut() else {
            return;
        };
        if !planner.ready() {
            return;
        }
        if !was_ready {
            was_ready = true;
            r2r::log_info!(&l.name, "[OBS Spliner] Ready!");
        }
        let out = match planner.step(now) {
            Ok(out) => out,
            Err(e) => {
                l.warn("planning failed", e);
                return;
            }
        };
        if let Some(msg) = &out.evasion {
            l.check(
                "publish failed",
                evasion_pub.publish(&convert::ot_wpnts_to(msg, "map")),
            );
            if show_markers {
                if let Some(debug) = &out.debug {
                    debug_pubs.draw(now, debug, &msg.wpnts, &l);
                }
            }
        }
        if let Some(m) = out.merger {
            let msg = Float32MultiArray {
                data: vec![m[0] as f32, m[1] as f32],
                ..Default::default()
            };
            l.check("publish failed", merger_pub.publish(&msg));
        }
        if out.cleared && show_markers {
            debug_pubs.clear(now, &l);
        }
        if let Some(p) = &measure_pub {
            l.check(
                "publish failed",
                p.publish(&Float32 {
                    data: start.elapsed().as_secs_f32(),
                }),
            );
        }
    })?;

    let (s, l) = (state, log);
    every(&mut node, &spawner, LANE_VIZ_RATE, move || {
        let mut st = s.borrow_mut();
        let center = std::mem::take(&mut st.center_xy);
        let offset = st.params.lane_offset;
        if let Some(lanes) = st.planner.get_mut().and_then(|p| p.lanes()) {
            if show_markers {
                let m = lane_markers(&center, &lanes.outer, &lanes.inner, now_secs());
                l.check("marker publish failed", lane_mrks_pub.publish(&m));
            }
            let data = vec![offset as f32, -offset as f32];
            l.check(
                "publish failed",
                lane_offset_pub.publish(&Float32MultiArray {
                    data,
                    ..Default::default()
                }),
            );
        }
        st.center_xy = center;
    })?;

    spin(node, pool)
}
