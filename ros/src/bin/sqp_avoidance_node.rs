//! ROS 2 node for `unicorn_overtake::sqp`. Replaces `sqp_planner/sqp_avoidance_node.py`: same
//! topics, QoS, parameters and 20 Hz loop.

use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::{Bool as BoolMsg, Float32, Float32MultiArray};
use r2r::ur_msgs::msg::{
    BehaviorStrategy, OTWpntArray, ObstacleArray, OpponentTrajectory, WpntArray,
};
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue as P, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;
use unicorn_core::msgs as core_msgs;
use unicorn_nodes::overtake_node::{Deferred, Log};
use unicorn_nodes::planner_node::{
    bool_of, every, int_in, load_params, now_secs, num_in, on_msg, path_markers, watch_params,
};
use unicorn_nodes::{convert, markers, spin, NodeResult};
use unicorn_overtake::sqp::{SqpAvoidance, SqpParams};

const LOOP_RATE: f64 = 20.0;
const PATH_COLOR: [f32; 4] = [0.63, 0.13, 0.94, 1.0];

#[derive(Debug, Default, Clone, Copy)]
struct Flags {
    measure: bool,
    markers: bool,
}

/// Applies one parameter, with the ranges from the original's descriptors.
fn set_param(p: &mut SqpParams, flags: &mut Flags, name: &str, v: &P) -> Result<(), String> {
    match name {
        "evasion_dist" => p.evasion_dist = num_in(v, 0.0, 1.25)?,
        "obs_traj_tresh" => p.obs_traj_tresh = num_in(v, 0.1, 2.0)?,
        "spline_bound_mindist" => p.spline_bound_mindist = num_in(v, 0.05, 1.0)?,
        "lookahead_dist" => p.lookahead_dist = num_in(v, 1.0, 50.0)?,
        "avoidance_resolution" => p.avoidance_resolution = int_in(v, 10, 100)? as usize,
        "back_to_raceline_before" => p.back_to_raceline_before = num_in(v, 0.5, 10.0)?,
        "back_to_raceline_after" => p.back_to_raceline_after = num_in(v, 0.5, 10.0)?,
        "avoid_static_obs" => p.avoid_static_obs = bool_of(v)?,
        "fix_sqp_wrap" => p.fix_sqp_wrap = bool_of(v)?,
        "fix_sqp_obs_alias" => p.fix_sqp_obs_alias = bool_of(v)?,
        "fix_sqp_desired_dd" => p.fix_sqp_desired_dd = bool_of(v)?,
        "fix_sqp_consecutive_constraint" => p.fix_sqp_consecutive_constraint = bool_of(v)?,
        "measure" => flags.measure = bool_of(v)?,
        "markers" => flags.markers = bool_of(v)?,
        _ => {}
    }
    Ok(())
}

fn defaults(p: &SqpParams) -> Vec<(&'static str, P)> {
    vec![
        ("evasion_dist", P::Double(p.evasion_dist)),
        ("obs_traj_tresh", P::Double(p.obs_traj_tresh)),
        ("spline_bound_mindist", P::Double(p.spline_bound_mindist)),
        ("lookahead_dist", P::Double(p.lookahead_dist)),
        (
            "avoidance_resolution",
            P::Integer(p.avoidance_resolution as i64),
        ),
        (
            "back_to_raceline_before",
            P::Double(p.back_to_raceline_before),
        ),
        (
            "back_to_raceline_after",
            P::Double(p.back_to_raceline_after),
        ),
        ("avoid_static_obs", P::Bool(p.avoid_static_obs)),
        ("fix_sqp_wrap", P::Bool(false)),
        ("fix_sqp_obs_alias", P::Bool(false)),
        ("fix_sqp_desired_dd", P::Bool(false)),
        ("fix_sqp_consecutive_constraint", P::Bool(false)),
        ("measure", P::Bool(false)),
        ("markers", P::Bool(true)),
    ]
}

struct State {
    planner: Deferred<SqpAvoidance>,
    params: SqpParams,
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "sqp_avoidance_node", "")?;
    let log = Rc::new(Log::new(node.logger()));
    let pool = futures::executor::LocalPool::new();
    let spawner = pool.spawner();

    let mut params = SqpParams::default();
    let mut flags = Flags {
        markers: true,
        ..Default::default()
    };
    load_params(
        &node,
        |name, v| set_param(&mut params, &mut flags, name, v),
        &defaults(&SqpParams::default()),
    )?;

    let state = Rc::new(RefCell::new(State {
        planner: Deferred::new(),
        params,
    }));

    // Every original subscription and publisher uses QoSProfile(depth=10).
    let qos = || QosProfile::default().keep_last(10).reliable().volatile();

    let evasion_pub = node.create_publisher::<OTWpntArray>("/planner/avoidance/otwpnts", qos())?;
    let merger_pub =
        node.create_publisher::<Float32MultiArray>("/planner/avoidance/merger", qos())?;
    let mrks_pub = node.create_publisher::<MarkerArray>("/planner/avoidance/markers_sqp", qos())?;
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
        "/car_state/odom_frenet",
        qos(),
        move |m: Odometry| {
            let odom = convert::odom_from(&m);
            s.borrow_mut()
                .planner
                .apply("odom_frenet", move |n| n.state_frenet_cb(&odom));
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/car_state/odom",
        qos(),
        move |m: Odometry| {
            let odom = convert::odom_from(&m);
            s.borrow_mut()
                .planner
                .apply("odom", move |n| n.state_cartesian_cb(&odom));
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
        "/global_waypoints_updated",
        qos(),
        move |m: WpntArray| {
            let wpnts = convert::wpnts_from(&m.wpnts);
            let l = l.clone();
            s.borrow_mut().planner.apply("updated", move |n| {
                l.check(
                    "rejected /global_waypoints_updated",
                    n.updated_wpnts_cb(&wpnts),
                )
            });
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/opponent_trajectory",
        qos(),
        move |m: OpponentTrajectory| {
            let traj = core_msgs::OpponentTrajectory {
                lap_count: m.lap_count,
                opp_is_on_trajectory: m.opp_is_on_trajectory,
                oppwpnts: m.oppwpnts.iter().map(convert::opp_wpnt_from).collect(),
            };
            s.borrow_mut()
                .planner
                .apply("opponent_trajectory", move |n| {
                    n.opponent_trajectory_cb(&traj)
                });
        },
    )?;
    let s = state.clone();
    on_msg(
        &mut node,
        &spawner,
        "/ot_section_check",
        qos(),
        move |m: BoolMsg| {
            s.borrow_mut()
                .planner
                .apply("ot_section_check", move |n| n.ot_sections_check_cb(m.data));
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
            match SqpAvoidance::new(st.params.clone(), &convert::wpnts_from(&m.wpnts)) {
                Ok(planner) => {
                    st.planner.install(planner);
                    built = true;
                    r2r::log_info!(&l.name, "[Spliner] initialized FrenetConverter object");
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
        let resized = next.avoidance_resolution != st.params.avoidance_resolution;
        st.params = next.clone();
        if let Some(n) = st.planner.get_mut() {
            n.params = next;
            // A warm start of the old length would fail every solve. The original raises here.
            if resized {
                n.reset_warm_start();
            }
        }
    })?;

    let (s, l) = (state, log);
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
            if show_markers && !msg.wpnts.is_empty() {
                let mut m = path_markers(&msg.wpnts, PATH_COLOR);
                for marker in &mut m.markers {
                    marker.header.stamp = convert::stamp_of(now);
                    marker.header.frame_id = "map".to_owned();
                }
                l.check("marker publish failed", mrks_pub.publish(&m));
            }
        }
        if let Some(m) = out.merger {
            let msg = Float32MultiArray {
                data: vec![m[0] as f32, m[1] as f32],
                ..Default::default()
            };
            l.check("publish failed", merger_pub.publish(&msg));
        }
        if out.clear_markers && show_markers {
            let clear = r2r::visualization_msgs::msg::Marker {
                action: markers::DELETEALL,
                header: r2r::std_msgs::msg::Header {
                    stamp: convert::stamp_of(now),
                    ..Default::default()
                },
                ..Default::default()
            };
            l.check(
                "marker publish failed",
                mrks_pub.publish(&MarkerArray {
                    markers: vec![clear],
                }),
            );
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

    spin(node, pool)
}
