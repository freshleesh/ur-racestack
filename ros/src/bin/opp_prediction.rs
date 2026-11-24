//! ROS 2 node for `opp_prediction.py` (launched as `opponent_propagation_predictor`): every 100 ms,
//! propagates the opponent along `/opponent_trajectory` or towards the centerline.
//!
//! The original's marker code calls `convert_frenet2globarr_service` once per predicted step. Here
//! the markers use a local converter, and `/opponent_prediction_markerarray` is one line.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::nav_msgs::msg::Odometry;
use r2r::std_msgs::msg::{Bool as BoolMsg, Header, String as StringMsg};
use r2r::std_srvs::srv::SetBool;
use r2r::ur_msgs::msg::{
    Obstacle as ObstacleMsg, ObstacleArray, OpponentTrajectory, PredictionArray, WpntArray,
};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_core::math::py_mod;
use unicorn_core::FrenetConverter;
use unicorn_nodes::prediction::{
    declare, number, obstacle_array_from, opp_traj_from, opp_traj_to, value_f64, Throttle,
};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, stamp_from, NodeResult};
use unicorn_prediction::opp_prediction::{OppTrajPredictor, Params, StepOutput};

const LOOP_RATE: f64 = 10.0;
const DELETE: i32 = 2;
const MARKER_COLOR: [f32; 4] = [0.63, 0.13, 0.94, 0.5];

struct State {
    predictor: OppTrajPredictor,
    /// What the original's startup waits for that `OppTrajPredictor::ready` does not check.
    global_seen: bool,
    scaled_seen: bool,
    obstacles_seen: bool,
    /// Markers only. `None` when markers are off or `/global_waypoints` has not arrived.
    converter: Option<FrenetConverter>,
    /// The original's `max_s_updated`, used to wrap marker positions.
    max_s_updated: f64,
}

fn read_params(yaml: &serde_yaml::Value) -> Result<Params, String> {
    Ok(Params {
        n_time_steps: number(yaml, "n_time_steps")? as i64,
        dt: number(yaml, "dt")?,
        save_distance_front: number(yaml, "save_distance_front")?,
        max_expire_counter: number(yaml, "max_expire_counter")? as i64,
        speed_offset: number(yaml, "speed_offset")?,
    })
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "opponent_propagation_predictor", "")?;
    let d = Params::default();
    declare(
        &node,
        "n_time_steps",
        ParameterValue::Integer(d.n_time_steps),
    );
    declare(&node, "dt", ParameterValue::Double(d.dt));
    declare(
        &node,
        "save_distance_front",
        ParameterValue::Double(d.save_distance_front),
    );
    declare(
        &node,
        "max_expire_counter",
        ParameterValue::Integer(d.max_expire_counter),
    );
    declare(&node, "speed_offset", ParameterValue::Integer(0));
    let yaml = params_to_yaml(&node);
    let params = read_params(&yaml)?;
    let markers_on = markers::enabled(&yaml);
    let logger = node.logger().to_owned();

    let obstacles_pub = node.create_publisher::<ObstacleArray>(
        "/opponent_prediction/obstacles",
        QosProfile::default(),
    )?;
    let pred_pub = node.create_publisher::<PredictionArray>(
        "/opponent_prediction/obstacles_pred",
        QosProfile::default(),
    )?;
    let force_pub = node.create_publisher::<BoolMsg>(
        "/opponent_prediction/force_trailing",
        QosProfile::default(),
    )?;
    let begin_pub =
        node.create_publisher::<Marker>("/opponent_predict/beginn", QosProfile::default())?;
    let end_pub =
        node.create_publisher::<Marker>("/opponent_predict/end", QosProfile::default())?;
    let line_pub = node.create_publisher::<MarkerArray>(
        "/opponent_prediction_markerarray",
        QosProfile::default(),
    )?;

    let traj_pub =
        node.create_publisher::<OpponentTrajectory>("/opponent_trajectory", QosProfile::default())?;
    let traj_marker_pub =
        node.create_publisher::<MarkerArray>("/opponent_traj_markerarray", QosProfile::default())?;

    let state = Rc::new(RefCell::new(State {
        predictor: OppTrajPredictor::new(params),
        global_seen: false,
        scaled_seen: false,
        obstacles_seen: false,
        converter: None,
        max_s_updated: 0.0,
    }));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // Runtime changes apply immediately, as with the original's parameter callback.
    let (handler, mut events) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    let (st, log) = (state.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some((name, value)) = events.next().await {
            let Some(v) = value_f64(&value) else {
                r2r::log_warn!(&log, "ignored non-numeric value for parameter {name}");
                continue;
            };
            let mut s = st.borrow_mut();
            let p = &mut s.predictor.params;
            match name.as_str() {
                "n_time_steps" => p.n_time_steps = v as i64,
                "dt" => p.dt = v,
                "save_distance_front" => p.save_distance_front = v,
                "max_expire_counter" => p.max_expire_counter = v as i64,
                "speed_offset" => p.speed_offset = v,
                _ => {}
            }
        }
    })?;

    let mut service =
        node.create_service::<SetBool::Service>("/init_opp_trajectory", QosProfile::default())?;
    let (st, log) = (state.clone(), logger.clone());
    let mut service_clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        while let Some(req) = service.next().await {
            let on = req.message.data;
            if on {
                r2r::log_info!(&log, "Received request: ON");
                let traj = st.borrow().predictor.init_opp_trajectory();
                let stamp = service_clock.get_now().unwrap_or(Duration::ZERO);
                let mut msg = opp_traj_to(&traj, stamp);
                // Unlike the GP nodes, the original sets only the stamp here.
                msg.header.frame_id.clear();
                if let Err(e) = traj_pub.publish(&msg) {
                    r2r::log_error!(&log, "publish failed: {e}");
                }
                if markers_on {
                    let points = traj.oppwpnts.iter().map(|w| [w.x_m, w.y_m]);
                    let line = markers::line("map", 0, 0.07, [1.0, 1.0, 0.0, 1.0], points);
                    let _ = traj_marker_pub.publish(&MarkerArray {
                        markers: vec![line],
                    });
                }
            } else {
                r2r::log_info!(&log, "Received request: OFF");
            }
            let response = SetBool::Response {
                success: true,
                message: if on {
                    "Feature turned ON"
                } else {
                    "Feature turned OFF"
                }
                .to_owned(),
            };
            if let Err(e) = req.respond(response) {
                r2r::log_error!(&log, "service response failed: {e}");
            }
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (st, log) = (state.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut s = st.borrow_mut();
            s.global_seen = true;
            if markers_on && s.converter.is_none() && m.wpnts.len() >= 2 {
                let xs: Vec<f64> = m.wpnts.iter().map(|w| w.x_m).collect();
                let ys: Vec<f64> = m.wpnts.iter().map(|w| w.y_m).collect();
                match FrenetConverter::new(&xs, &ys, None) {
                    Ok(conv) => s.converter = Some(conv),
                    Err(e) => {
                        r2r::log_warn!(&log, "no prediction markers, cannot convert waypoints: {e}")
                    }
                }
            }
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints_scaled", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while sub.next().await.is_some() {
            st.borrow_mut().scaled_seen = true;
        }
    })?;

    let mut sub =
        node.subscribe::<WpntArray>("/global_waypoints_updated", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut s = st.borrow_mut();
            s.predictor.on_wpnts_updated(&convert::wpnts_from(&m.wpnts));
            if m.wpnts.len() >= 2 {
                s.max_s_updated = m.wpnts[m.wpnts.len() - 2].s_m;
            }
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/centerline_waypoints", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            st.borrow_mut()
                .predictor
                .on_center_wpnts(&convert::wpnts_from(&m.wpnts));
        }
    })?;

    let mut sub =
        node.subscribe::<OpponentTrajectory>("/opponent_trajectory", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            st.borrow_mut()
                .predictor
                .on_opponent_trajectory(&opp_traj_from(&m));
        }
    })?;

    let mut sub = node.subscribe::<ObstacleArray>("/tracking/obstacles", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let mut s = st.borrow_mut();
            s.predictor.on_obstacles(&obstacle_array_from(&m));
            s.obstacles_seen = true;
        }
    })?;

    let mut sub = node.subscribe::<Odometry>("/car_state/odom_frenet", QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            st.borrow_mut()
                .predictor
                .on_odom_frenet(m.pose.pose.position.x);
        }
    })?;

    // The original stores this and never reads it. Kept so that the node's interface is unchanged.
    let mut sub = node.subscribe::<StringMsg>("/state_machine", QosProfile::default())?;
    spawner.spawn_local(async move { while sub.next().await.is_some() {} })?;

    let mut timer = node.create_wall_timer(Duration::from_secs_f64(1.0 / LOOP_RATE))?;
    let mut clock = Clock::create(ClockType::RosTime)?;
    spawner.spawn_local(async move {
        let mut out = StepOutput::default();
        let mut throttle = Throttle::default();
        let mut publish_failed = |e: r2r::Error| {
            if throttle.ready() {
                r2r::log_error!(&logger, "publish failed: {e}");
            }
        };
        while timer.tick().await.is_ok() {
            let mut s = state.borrow_mut();
            let s = &mut *s;
            if !(s.global_seen && s.scaled_seen && s.obstacles_seen && s.predictor.ready()) {
                continue;
            }
            s.predictor.step(&mut out);
            let stamp = clock.get_now().unwrap_or(Duration::ZERO);
            let header = Header {
                stamp: stamp_from(stamp),
                frame_id: "map".to_owned(),
            };

            if let Some(data) = out.force_trailing {
                force_pub
                    .publish(&BoolMsg { data })
                    .unwrap_or_else(&mut publish_failed);
            }
            let pred = PredictionArray {
                // An empty prediction is the original's default message, with an empty header.
                header: if out.prediction.predictions.is_empty() {
                    Header::default()
                } else {
                    header.clone()
                },
                id: out.prediction.id,
                dt: out.prediction.dt,
                predictions: out
                    .prediction
                    .predictions
                    .iter()
                    .map(convert::prediction_to)
                    .collect(),
            };
            if out.obstacles_published {
                let obstacles: Vec<ObstacleMsg> = convert::obstacles_to(&out.obstacles);
                obstacles_pub
                    .publish(&ObstacleArray {
                        header: header.clone(),
                        obstacles,
                    })
                    .unwrap_or_else(&mut publish_failed);
                pred_pub.publish(&pred).unwrap_or_else(&mut publish_failed);
                if let (Some(conv), Some(first), Some(last)) = (
                    s.converter.as_ref(),
                    out.obstacles.first(),
                    out.obstacles.last(),
                ) {
                    let max_s = s.max_s_updated;
                    let xy = |o: &unicorn_core::msgs::Obstacle| {
                        let (x, y) = conv.get_cartesian(py_mod(o.s_center, max_s), o.d_center);
                        [x, y]
                    };
                    let (a, b) = (xy(first), xy(last));
                    let mut begin =
                        markers::at("map", 0, markers::SPHERE, a[0], a[1], 0.4, MARKER_COLOR);
                    let mut end =
                        markers::at("map", 1, markers::SPHERE, b[0], b[1], 0.4, MARKER_COLOR);
                    begin.header = header.clone();
                    end.header = header.clone();
                    let _ = begin_pub.publish(&begin);
                    let _ = end_pub.publish(&end);
                    let line = markers::line(
                        "map",
                        0,
                        0.15,
                        [0.0, 1.0, 0.0, 0.8],
                        out.obstacles.iter().map(xy),
                    );
                    let _ = line_pub.publish(&MarkerArray {
                        markers: vec![line],
                    });
                }
            }
            pred_pub.publish(&pred).unwrap_or_else(&mut publish_failed);
            if out.delete_all {
                if markers_on {
                    for (id, publisher) in [(0, &begin_pub), (1, &end_pub)] {
                        let marker = Marker {
                            header: header.clone(),
                            id,
                            action: DELETE,
                            ..Default::default()
                        };
                        let _ = publisher.publish(&marker);
                    }
                }
                obstacles_pub
                    .publish(&ObstacleArray {
                        header,
                        obstacles: Vec::new(),
                    })
                    .unwrap_or_else(&mut publish_failed);
            }
        }
    })?;

    spin(node, pool)
}
