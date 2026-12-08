//! `ur_pit_adapter`: racestack's own messages (ur_msgs) → standard ROS 2 topics for ur-pit, which
//! reads standard messages only (ur-pit docs/DESIGN_V2.md §1.3). Read-only on the stack; Best-Effort
//! inputs; every output is cheap (paths and markers at their input rate, the raceline latched).
//!
//! | racestack | → ur-pit (standard) |
//! |---|---|
//! | `/global_waypoints` (WpntArray) | `/ur_pit/raceline` nav_msgs/Path, latched; `position.z` = target speed |
//! | `/behavior_strategy` (BehaviorStrategy) | `/ur_pit/state` std_msgs/String, `/ur_pit/local_path` Path |
//! | `/planner/avoidance/otwpnts`, `.../static_otwpnts`, `/planner/recovery/wpnts`, `/pitwall/ego_pred` | `/ur_pit/avoid_path`, `/ur_pit/static_avoid_path`, `/ur_pit/recovery_path`, `/ur_pit/ego_pred` Path |
//! | `/tracking/obstacles`, `/opponent_prediction/obstacles_pred` | `/ur_pit/obstacles` visualization_msgs/MarkerArray (ns `obstacles`, `prediction`) |
//! | `/lap_data` (LapData), `/pitwall/events` (String) | `/ur_pit/events` String JSON `{"kind","text","value"}` |
//! | `/car_state/odom_frenet` (Odometry, `position.y` = d) | integral of \|d\| dt per lap, in the lap event |
//! | `/pitwall/metrics` (String JSON `[[name, value], ...]`) | `/ur_pit/metrics` String JSON `{"car":"ego","values":{...}}` |
//!
//! `/car_state/odom`, `/opp_racecar/odom`, `/scan`, `/map`, `/vesc/*ackermann_cmd` are already
//! standard and are read by ur-pit directly.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::nav_msgs::msg::{Odometry, Path};
use r2r::std_msgs::msg::String as StringMsg;
use r2r::ur_msgs::msg::{BehaviorStrategy, LapData, OTWpntArray, ObstacleArray, PredictionArray, Wpnt, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use unicorn_nodes::node_util::on_msg;

fn q() -> QosProfile {
    QosProfile::default().best_effort().keep_last(1)
}

fn latched() -> QosProfile {
    QosProfile::default().reliable().transient_local().keep_last(1)
}

fn path(w: &[Wpnt], with_speed: bool) -> Path {
    let mut p = Path::default();
    p.header.frame_id = "map".into();
    p.poses = w
        .iter()
        .map(|x| {
            let mut ps = PoseStamped::default();
            ps.header.frame_id = "map".into();
            ps.pose.position.x = x.x_m;
            ps.pose.position.y = x.y_m;
            ps.pose.position.z = if with_speed { x.vx_mps } else { 0.0 };
            ps.pose.orientation.w = 1.0;
            ps
        })
        .collect();
    p
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "ur_pit_adapter", "")?;
    let pool = LocalPool::new();
    let sp = pool.spawner();

    let raceline = node.create_publisher::<Path>("/ur_pit/raceline", latched())?;
    let state = node.create_publisher::<StringMsg>("/ur_pit/state", QosProfile::default().keep_last(1))?;
    let events = Rc::new(node.create_publisher::<StringMsg>("/ur_pit/events", QosProfile::default().keep_last(20))?);
    let metrics = node.create_publisher::<StringMsg>("/ur_pit/metrics", QosProfile::default().keep_last(1))?;
    let obstacles = Rc::new(node.create_publisher::<MarkerArray>("/ur_pit/obstacles", QosProfile::default().keep_last(1))?);
    let mk = |node: &mut r2r::Node, t: &str| node.create_publisher::<Path>(t, QosProfile::default().keep_last(1));
    let local = mk(&mut node, "/ur_pit/local_path")?;

    // The raceline: republished only when it changes (it is latched downstream).
    let last_len = Rc::new(RefCell::new((0usize, f64::NAN)));
    on_msg::<WpntArray, _>(&mut node, &sp, "/global_waypoints", q(), move |m| {
        let key = (m.wpnts.len(), m.wpnts.last().map_or(f64::NAN, |w| w.s_m));
        let mut l = last_len.borrow_mut();
        if l.0 == key.0 && (l.1 == key.1 || (l.1.is_nan() && key.1.is_nan())) {
            return;
        }
        *l = key;
        let _ = raceline.publish(&path(&m.wpnts, true));
    })?;
    on_msg::<BehaviorStrategy, _>(&mut node, &sp, "/behavior_strategy", q(), move |m| {
        let _ = state.publish(&StringMsg { data: m.state.clone() });
        let _ = local.publish(&path(&m.local_wpnts, true));
    })?;
    for (inp, out) in [("/planner/avoidance/otwpnts", "/ur_pit/avoid_path"), ("/planner/avoidance/static_otwpnts", "/ur_pit/static_avoid_path")] {
        let p = mk(&mut node, out)?;
        on_msg::<OTWpntArray, _>(&mut node, &sp, inp, q(), move |m| {
            let _ = p.publish(&path(&m.wpnts, false));
        })?;
    }
    for (inp, out) in [("/planner/recovery/wpnts", "/ur_pit/recovery_path"), ("/pitwall/ego_pred", "/ur_pit/ego_pred")] {
        let p = mk(&mut node, out)?;
        on_msg::<WpntArray, _>(&mut node, &sp, inp, q(), move |m| {
            let _ = p.publish(&path(&m.wpnts, false));
        })?;
    }
    // Obstacles and predictions share one marker topic (two namespaces); each input replaces its own.
    let dets: Rc<RefCell<(Vec<Marker>, Vec<Marker>)>> = Rc::default();
    let publish_markers = {
        let (dets, obstacles) = (dets.clone(), obstacles.clone());
        move || {
            let d = dets.borrow();
            let _ = obstacles.publish(&MarkerArray { markers: d.0.iter().chain(d.1.iter()).cloned().collect() });
        }
    };
    {
        let (dets, pm) = (dets.clone(), publish_markers.clone());
        on_msg::<ObstacleArray, _>(&mut node, &sp, "/tracking/obstacles", q(), move |m| {
            dets.borrow_mut().0 = m
                .obstacles
                .iter()
                .enumerate()
                .map(|(i, o)| {
                    let mut k = Marker::default();
                    k.header.frame_id = "map".into();
                    k.ns = "obstacles".into();
                    k.id = i as i32;
                    k.type_ = 3; // CYLINDER
                    k.pose.position.x = o.x_m;
                    k.pose.position.y = o.y_m;
                    k.pose.orientation.w = 1.0;
                    k.scale.x = o.size.max(0.1);
                    k.scale.y = o.size.max(0.1);
                    k.scale.z = 0.2;
                    // Static obstacles grey, dynamic (cars) orange.
                    k.color = if o.is_static { r2r::std_msgs::msg::ColorRGBA { r: 0.6, g: 0.65, b: 0.75, a: 0.9 } } else { r2r::std_msgs::msg::ColorRGBA { r: 1.0, g: 0.62, b: 0.26, a: 0.95 } };
                    k
                })
                .collect();
            pm();
        })?;
    }
    {
        let (dets, pm) = (dets.clone(), publish_markers.clone());
        on_msg::<PredictionArray, _>(&mut node, &sp, "/opponent_prediction/obstacles_pred", q(), move |m| {
            let mut k = Marker::default();
            k.header.frame_id = "map".into();
            k.ns = "prediction".into();
            k.type_ = 8; // POINTS
            k.scale.x = 0.08;
            k.color = r2r::std_msgs::msg::ColorRGBA { r: 0.7, g: 0.42, b: 1.0, a: 0.9 };
            k.pose.orientation.w = 1.0;
            k.points = m.predictions.iter().map(|p| r2r::geometry_msgs::msg::Point { x: p.pred_x, y: p.pred_y, z: 0.0 }).collect();
            dets.borrow_mut().1 = if k.points.is_empty() { vec![] } else { vec![k] };
            pm();
        })?;
    }
    // integral of |d| over time since the last lap event (2026-12-08): /car_state/odom_frenet, trapezoids between
    // stamps; gaps > 0.5 s (no localization) add nothing. Read and reset at every /lap_data.
    let iae = Rc::new(RefCell::new((0.0f64, None::<(f64, f64)>)));
    {
        let iae = iae.clone();
        on_msg::<Odometry, _>(&mut node, &sp, "/car_state/odom_frenet", QosProfile::default().best_effort().keep_last(20), move |m| {
            let t = f64::from(m.header.stamp.sec) + f64::from(m.header.stamp.nanosec) * 1e-9;
            let d = m.pose.pose.position.y.abs();
            let mut st = iae.borrow_mut();
            if let Some((t0, d0)) = st.1 {
                let dt = t - t0;
                if dt > 0.0 && dt < 0.5 {
                    st.0 += 0.5 * (d + d0) * dt;
                }
            }
            st.1 = Some((t, d));
        })?;
    }
    {
        let ev = events.clone();
        let iae = iae.clone();
        on_msg::<LapData, _>(&mut node, &sp, "/lap_data", QosProfile::default().keep_last(10), move |m| {
            // lap error to the raceline (lap_analyser: mean and max |d| on /car_state/odom_frenet, metres) in the text:
            // the board's lap table reads it from there ("e avg <cm> cm · max <cm> cm · iae <cm s> cm·s"), the event
            // protocol has one value
            let (avg, max) = (m.average_lateral_error_to_global_waypoints, m.max_lateral_error_to_global_waypoints);
            let ie = std::mem::take(&mut iae.borrow_mut().0);
            let j = serde_json::json!({"kind": "lap",
                "text": format!("lap {} · e avg {:.1} cm · max {:.1} cm · iae {:.1} cm·s", m.lap_count, avg * 100.0, max * 100.0, ie * 100.0),
                "value": m.lap_time, "avg_err_m": avg, "max_err_m": max, "iae_m_s": ie});
            let _ = ev.publish(&StringMsg { data: j.to_string() });
        })?;
    }
    {
        let ev = events.clone();
        on_msg::<StringMsg, _>(&mut node, &sp, "/pitwall/events", QosProfile::default().keep_last(50), move |m| {
            let low = m.data.to_lowercase();
            let kind = if low.starts_with("safety filter") {
                "filter"
            } else if low.contains("collision") || low.contains("crash") {
                "collision"
            } else if low.contains("respawn") {
                "respawn"
            } else {
                "note"
            };
            let j = serde_json::json!({"kind": kind, "text": m.data});
            let _ = ev.publish(&StringMsg { data: j.to_string() });
        })?;
    }
    on_msg::<StringMsg, _>(&mut node, &sp, "/pitwall/metrics", QosProfile::default().keep_last(20), move |m| {
        if let Ok(v) = serde_json::from_str::<Vec<(String, f64)>>(&m.data) {
            let values: serde_json::Map<String, serde_json::Value> = v.into_iter().map(|(k, x)| (k, serde_json::json!(x))).collect();
            let _ = metrics.publish(&StringMsg { data: serde_json::json!({"car": "ego", "values": values}).to_string() });
        }
    })?;
    eprintln!("[ur_pit_adapter] racestack -> standard ROS 2 topics under /ur_pit/");
    unicorn_nodes::spin(node, pool)
}
