//! UNICORN Racing's A* local planner (team/crates/unicorn-astar) as a racestack planning block (nuc14, 2026-12-04).
//!
//! In : `/global_waypoints` (raceline with track width and speed), `/car_state/odom` (pose, speed), `/scan` (raw lidar,
//!      placed in the map with TF `map -> <scan frame>` at the scan's own time), TF.
//! Out: `/behavior_strategy` (BehaviorStrategy, `local_wpnts` = the plan from the car on, state `ASTAR` or
//!      `ASTAR_BLOCKED`), the topic racestack's state machine publishes, so its controllers and ff follow it; ur-pit
//!      draws it as the local path. `/astar/state` (String JSON: offset, blocked, points, timing) and `/astar/path` (nav_msgs/Path, z = planned speed)
//!      for monitoring; `/astar/costmap` (MarkerArray, map frame, every `costmap_every` plans): blocked cells red,
//!      cells near obstacles orange, the allowed band of the car's centre grey (ur-pit overlay, RViz).
//! Plans once per scan. Parameters: the fields of `unicorn_astar::Params` (same names), `scan_range_max`, topics.
//! Obstacles (2026-12-05): from the obstacle map (`input` = `obstacle_map`, default: `/obstacle_map/static` and
//! `/dynamic` are obstacles, `/obstacle_map/walls` walls); while those are missing or older than 0.5 s, from the raw
//! scan with the planner's own point memory (`input` = `scan` always does that).

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::{Pose, PoseStamped};
use r2r::nav_msgs::msg::{Odometry, Path};
use r2r::sensor_msgs::msg::{LaserScan, PointCloud2};
use r2r::std_msgs::msg::String as StringMsg;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::{BehaviorStrategy, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::{Clock, ClockType, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;
use unicorn_astar::{Params, Planner, PointMemory, Track};
use unicorn_core::msgs::BehaviorStrategy as CoreStrategy;
use unicorn_nodes::node_util::{bool_or, f64_or, i64_or, now, on_msg, str_or};
use unicorn_nodes::{convert, params_to_yaml, sensor_qos, spin, tf, yaw_from_quat, NodeResult};

struct State {
    track: Option<Track>,
    n_wpnts: usize,
    car: Option<(f64, f64, f64, f64)>, // x, y, yaw, speed
    seed_s: Option<f64>,
    tf: tf::Buffer,
    planner: Planner,
    memory: PointMemory,
    /// From the obstacle map: (time received, points) of static, dynamic, walls.
    clouds: [Option<(f64, Vec<(f64, f64)>)>; 3],
}

/// x, y of a PointCloud2 with float32 x and y fields.
fn xy_of(m: &PointCloud2) -> Vec<(f64, f64)> {
    let off = |n: &str| m.fields.iter().find(|f| f.name == n && f.datatype == 7).map(|f| f.offset as usize);
    let (Some(ox), Some(oy)) = (off("x"), off("y")) else { return Vec::new() };
    let f = |i: usize| f64::from(f32::from_le_bytes([m.data[i], m.data[i + 1], m.data[i + 2], m.data[i + 3]]));
    let step = m.point_step as usize;
    (0..m.width as usize * m.height as usize)
        .filter(|k| k * step + oy + 4 <= m.data.len())
        .map(|k| (f(k * step + ox), f(k * step + oy)))
        .collect()
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "astar_planner", "")?;
    let y = params_to_yaml(&node);
    let d = Params::default();
    let params = Params {
        ds: f64_or(&y, "ds", d.ds),
        dd: f64_or(&y, "dd", d.dd),
        horizon_min: f64_or(&y, "horizon_min", 30.0),
        horizon_max: f64_or(&y, "horizon_max", 30.0),
        horizon_time: f64_or(&y, "horizon_time", d.horizon_time),
        horizon_frac: f64_or(&y, "horizon_frac", 0.90),
        periodic: bool_or(&y, "periodic", true),
        entry_blend_m: f64_or(&y, "entry_blend_m", 4.0),
        half_width: f64_or(&y, "half_width", d.half_width),
        obstacle_margin: f64_or(&y, "obstacle_margin", d.obstacle_margin),
        tail_in: f64_or(&y, "tail_in", d.tail_in),
        tail_out: f64_or(&y, "tail_out", d.tail_out),
        tail_time_in: f64_or(&y, "tail_time_in", d.tail_time_in),
        tail_time_out: f64_or(&y, "tail_time_out", d.tail_time_out),
        wall_margin: f64_or(&y, "wall_margin", d.wall_margin),
        bound_extra: f64_or(&y, "bound_extra", 0.0),
        wall_ignore: f64_or(&y, "wall_ignore", d.wall_ignore),
        w_near_wall: f64_or(&y, "w_near_wall", d.w_near_wall),
        min_points: i64_or(&y, "min_points", d.min_points as i64).max(1) as usize,
        max_lateral_slope: f64_or(&y, "max_lateral_slope", d.max_lateral_slope),
        w_offset: f64_or(&y, "w_offset", d.w_offset),
        w_terminal: f64_or(&y, "w_terminal", d.w_terminal),
        w_lateral: f64_or(&y, "w_lateral", d.w_lateral),
        w_soft: f64_or(&y, "w_soft", d.w_soft),
        soft_sigma: f64_or(&y, "soft_sigma", d.soft_sigma),
        w_prev: f64_or(&y, "w_prev", d.w_prev),
        w_start: f64_or(&y, "w_start", d.w_start),
        w_offset_qp: f64_or(&y, "w_offset_qp", d.w_offset_qp),
        w_curv: f64_or(&y, "w_curv", d.w_curv),
        w_jerk: f64_or(&y, "w_jerk", d.w_jerk),
        w_prev_qp: f64_or(&y, "w_prev_qp", 0.1),
        curv_speed_ref: f64_or(&y, "curv_speed_ref", d.curv_speed_ref),
        near_tight: f64_or(&y, "near_tight", d.near_tight),
        no_cross: bool_or(&y, "no_cross", d.no_cross),
        real_curvature: bool_or(&y, "real_curvature", d.real_curvature),
        min_curvature: bool_or(&y, "min_curvature", true),
        w_kappa: f64_or(&y, "w_kappa", d.w_kappa),
        w_offset_mc: f64_or(&y, "w_offset_mc", 0.0),
        kappa_ref: bool_or(&y, "kappa_ref", true),
        ds_path_weight: bool_or(&y, "ds_path_weight", true),
        speed_profile: bool_or(&y, "speed_profile", true),
        a_acc: f64_or(&y, "a_acc", 3.0),
        v_max: f64_or(&y, "v_max", 6.5),
        heading_cone: f64_or(&y, "heading_cone", d.heading_cone),
        a_lat_max: f64_or(&y, "a_lat_max", d.a_lat_max),
        a_brake: f64_or(&y, "a_brake", d.a_brake),
        stop_margin: f64_or(&y, "stop_margin", d.stop_margin),
        behind: f64_or(&y, "behind", d.behind),
        kappa_span: i64_or(&y, "kappa_span", d.kappa_span as i64).max(1) as usize,
        kappa_max: f64_or(&y, "kappa_max", d.kappa_max),
        front: f64_or(&y, "front", d.front),
        // "1,0.5,0": the margin factors tried in turn when no path gets through
        margin_steps: {
            let v: Vec<f64> = str_or(&y, "margin_steps", "").split(',').filter_map(|x| x.trim().parse().ok()).collect();
            if v.is_empty() { d.margin_steps.clone() } else { v }
        },
    };
    let range_max = f64_or(&y, "scan_range_max", 8.0);
    let mem_margin = f64_or(&y, "memory_clear_margin", 0.15);
    let (odom_t, scan_t, wp_t, out_t) = (
        str_or(&y, "odom_topic", "/car_state/odom"),
        str_or(&y, "scan_topic", "/scan"),
        str_or(&y, "waypoints_topic", "/global_waypoints"),
        str_or(&y, "out_topic", "/behavior_strategy"),
    );
    let logger = node.logger().to_owned();
    r2r::log_info!(&logger, "astar_planner: {wp_t} + {odom_t} + {scan_t} -> {out_t}; {params:?}");

    let state = Rc::new(RefCell::new(State {
        track: None,
        n_wpnts: 0,
        car: None,
        seed_s: None,
        tf: tf::Buffer::default(),
        clouds: [None, None, None],
        memory: PointMemory::new(
            f64_or(&y, "memory_cell", 0.05),
            f64_or(&y, "memory_time", 30.0),
            i64_or(&y, "memory_min_hits", 2).max(1) as u32,
        ),
        planner: {
            let mut pl = Planner::new(params);
            pl.export_grid = true;
            pl
        },
    }));
    let out = node.create_publisher::<BehaviorStrategy>(&out_t, QosProfile::default().keep_last(1))?;
    let mon = node.create_publisher::<StringMsg>("/astar/state", QosProfile::default())?;
    let path_pub = node.create_publisher::<Path>("/astar/path", QosProfile::default().keep_last(1))?;
    let cost_pub = node.create_publisher::<MarkerArray>("/astar/costmap", QosProfile::default().keep_last(1))?;
    let costmap_every = i64_or(&y, "costmap_every", 4).max(1) as u64;
    let clock = Rc::new(RefCell::new(Clock::create(ClockType::RosTime)?));
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (s, lg) = (state.clone(), logger.clone());
    on_msg::<WpntArray, _>(&mut node, &spawner, &wp_t, QosProfile::default(), move |m| {   // the track module republishes at 0.5 Hz, volatile
        let mut st = s.borrow_mut();
        if m.wpnts.len() == st.n_wpnts && st.track.is_some() {
            return; // republished, unchanged
        }
        match Track::new(&convert::wpnts_from(&m.wpnts)) {
            Ok(t) => {
                r2r::log_info!(&lg, "raceline: {} points, {:.1} m", m.wpnts.len(), t.length());
                st.n_wpnts = m.wpnts.len();
                st.track = Some(t);
                st.seed_s = None;
                st.memory.clear();
            }
            Err(e) => r2r::log_error!(&lg, "raceline refused: {e}"),
        }
    })?;
    let s = state.clone();
    on_msg::<Odometry, _>(&mut node, &spawner, &odom_t, sensor_qos(), move |m| {
        let p = &m.pose.pose;
        s.borrow_mut().car = Some((p.position.x, p.position.y, yaw_from_quat(&p.orientation), m.twist.twist.linear.x));
    })?;
    let use_map = str_or(&y, "input", "obstacle_map") == "obstacle_map";
    if use_map {
        for (i, topic) in ["/obstacle_map/static", "/obstacle_map/dynamic", "/obstacle_map/walls"].into_iter().enumerate() {
            let (s, c) = (state.clone(), clock.clone());
            on_msg::<PointCloud2, _>(&mut node, &spawner, topic, QosProfile::default(), move |m| {
                let (t, _) = now(&mut c.borrow_mut());
                s.borrow_mut().clouds[i] = Some((t, xy_of(&m)));
            })?;
        }
    }
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf", tf::dynamic_qos(), move |m| s.borrow_mut().tf.add(&m.transforms, false))?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf_static", tf::static_qos(), move |m| s.borrow_mut().tf.add(&m.transforms, true))?;

    let (s, c, lg) = (state.clone(), clock.clone(), logger.clone());
    let mut n_plans: u64 = 0;
    on_msg::<LaserScan, _>(&mut node, &spawner, &scan_t, sensor_qos(), move |m| {
        let t0 = Instant::now();
        let mut st = s.borrow_mut();
        let st = &mut *st;
        let (Some(track), Some((cx, cy, yaw, v))) = (st.track.as_ref(), st.car) else { return };
        // the laser in the map at mid-scan (the latest TF if that time is not buffered yet)
        let t_scan = convert::stamp_secs(&m.header.stamp) + 0.5 * f64::from(m.scan_time.max(0.0));
        let Some(lp) = st.tf.lookup("map", &m.header.frame_id, Some(t_scan)).or_else(|| st.tf.lookup("map", &m.header.frame_id, None)) else {
            return;
        };
        let (car_s, car_d) = match st.seed_s {
            Some(seed) => track.frenet_seeded(cx, cy, seed),
            None => track.frenet(cx, cy),
        };
        st.seed_s = Some(car_s);
        // obstacles from the obstacle map (fresh), else from this scan with the planner's own memory
        let (t_chk, _) = now(&mut c.borrow_mut());
        let fresh = |k: usize| st.clouds[k].as_ref().is_some_and(|(t, _)| t_chk - t < 0.5);
        let from_map = use_map && fresh(0) && fresh(2);
        let (sn, cs) = lp[2].sin_cos();
        let rmax = f64::from(m.range_max).min(range_max);
        let mut pts = Vec::with_capacity(m.ranges.len() / 2);
        let mut mem_in = Vec::with_capacity(m.ranges.len() / 2);
        let mut n_obstacles = None;
        if from_map {
            let get = |k: usize| st.clouds[k].as_ref().map_or(&[][..], |(_, v)| &v[..]);
            for &(x, y) in get(0).iter().chain(get(1)) {
                pts.push(track.frenet(x, y));
            }
            n_obstacles = Some(pts.len());
            for &(x, y) in get(2) {
                pts.push(track.frenet(x, y));
            }
        }
        for (k, &r) in m.ranges.iter().enumerate().filter(|_| !from_map) {
            let r = f64::from(r);
            if !(r.is_finite() && r > f64::from(m.range_min).max(0.05) && r < rmax) {
                continue;
            }
            let a = f64::from(m.angle_min) + k as f64 * f64::from(m.angle_increment);
            let (bx, by) = (r * a.cos(), r * a.sin());
            let (x, y) = (lp[0] + cs * bx - sn * by, lp[1] + sn * bx + cs * by);
            // nearest raceline point over the whole line: seeding with the previous beam fails where the scan jumps to
            // another wall, and the seeded projection then puts far walls onto the raceline (phantom obstacles)
            let (ps, pd) = track.frenet(x, y);
            pts.push((ps, pd));
            mem_in.push((x, y, ps, pd));
        }
        if !from_map {
            // forget what this scan sees through (moved obstacles), then remember what it hit
            st.memory.clear_seen((lp[0], lp[1], lp[2]), f64::from(m.angle_min), f64::from(m.angle_increment), &m.ranges, rmax, mem_margin);
            for (x, y, ps, pd) in mem_in {
                st.memory.add(t_scan, x, y, ps, pd);
            }
            pts.extend(st.memory.remembered(t_scan));
        }
        let plan = st.planner.plan_split(track, car_s, car_d, Some(yaw), v, &pts, n_obstacles);
        let (t_now, _) = now(&mut c.borrow_mut());
        let strategy = CoreStrategy {
            local_wpnts: plan.wpnts.clone(),
            need_vel_planner: false,
            state: if plan.blocked_at.is_some() { "ASTAR_BLOCKED".into() } else { "ASTAR".into() },
            ..Default::default()
        };
        let _ = out.publish(&convert::behavior_to(&strategy, t_now));
        let mut path = Path::default();
        path.header.frame_id = "map".into();
        path.header.stamp = convert::stamp_of(t_now);
        path.poses = plan.wpnts.iter().map(|w| PoseStamped {
            header: path.header.clone(),
            pose: Pose {
                position: r2r::geometry_msgs::msg::Point { x: w.x_m, y: w.y_m, z: w.vx_mps },   // z = planned speed
                orientation: unicorn_nodes::quat_from_yaw(w.psi_rad),
            },
        }).collect();
        let _ = path_pub.publish(&path);
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        let _ = mon.publish(&StringMsg {
            data: format!(
                "{{\"s\":{car_s:.2},\"d\":{car_d:.3},\"v\":{v:.2},\"points\":{},\"blocked_cells\":{},\"max_offset\":{:.3},\"blocked_at\":{},\"expanded\":{},\"margin\":{:.2},\"input\":\"{}\",\"ms\":{ms:.2}}}",
                pts.len(),
                plan.blocked_cells,
                plan.max_offset,
                plan.blocked_at.map_or("null".to_string(), |b| format!("{b:.2}")),
                plan.expanded,
                plan.margin_scale,
                if from_map { "obstacle_map" } else { "scan" }
            ),
        });
        if n_plans % costmap_every == 0 {
            if let Some(g) = &plan.grid {
                let stamp = convert::stamp_of(t_now);
                let pt = |s: f64, d: f64| {
                    let (x, y) = track.cartesian(s, d);
                    r2r::geometry_msgs::msg::Point { x, y, z: 0.0 }
                };
                let color = |r: f32, gg: f32, b: f32, a: f32| r2r::std_msgs::msg::ColorRGBA { r, g: gg, b, a };
                let mk = |id: i32, kind: i32, points: Vec<r2r::geometry_msgs::msg::Point>, c: r2r::std_msgs::msg::ColorRGBA, sx: f64, sy: f64| {
                    let mut m = Marker::default();
                    m.header.frame_id = "map".into();
                    m.header.stamp = stamp.clone();
                    m.ns = "astar_costmap".into();
                    m.id = id;
                    m.type_ = kind;
                    m.action = 0;
                    m.pose.orientation.w = 1.0;
                    m.scale.x = sx;
                    m.scale.y = sy;
                    m.scale.z = 0.01;
                    m.color = c;
                    m.points = points;
                    m
                };
                let (ds, dd) = (st.planner.params.ds, st.planner.params.dd);
                let mut arr = MarkerArray::default();
                arr.markers.push(mk(0, 6, g.blocked.iter().map(|&(s, d)| pt(s, d)).collect(), color(1.0, 0.2, 0.25, 0.8), ds, dd));
                arr.markers.push(mk(1, 6, g.near.iter().map(|&(s, d, _)| pt(s, d)).collect(), color(1.0, 0.65, 0.1, 0.45), ds, dd));
                arr.markers.push(mk(2, 4, g.bounds.iter().map(|&(s, lo, _)| pt(s, lo)).collect(), color(0.6, 0.6, 0.6, 0.8), 0.02, 0.0));
                arr.markers.push(mk(3, 4, g.bounds.iter().map(|&(s, _, hi)| pt(s, hi)).collect(), color(0.6, 0.6, 0.6, 0.8), 0.02, 0.0));
                let _ = cost_pub.publish(&arr);
            }
        }
        n_plans += 1;
        if n_plans % 400 == 1 {
            r2r::log_info!(&lg, "plan {n_plans}: {} points, offset {:.2} m, {ms:.1} ms", pts.len(), plan.max_offset);
        }
    })?;
    spin(node, pool)
}
