//! UNICORN Racing's obstacle map (team/crates/unicorn-obsmap) as a perception block (nuc14, 2026-12-05, the user's
//! design): the detection owns the scan, the planners read its result.
//!
//! In : `/scan` (placed in the map with TF `map -> <scan frame>` at mid-scan), `/car_state/odom` (speed only),
//!      `/map` (OccupancyGrid: the walls; any
//!      localization block that publishes it), `/global_waypoints` (only for the Frenet fields of the obstacles), TF.
//! Out: `/obstacle_map/static` (PointCloud2, map frame): obstacle points, kept until the lidar sees through them,
//!      whether seen now or not; `/obstacle_map/dynamic`: points of obstacles that moved, only while seen;
//!      `/obstacle_map/walls`: this scan's points on the map's walls; `/obstacle_map/obstacles` (ur_msgs/ObstacleArray:
//!      one per connected group, is_static / is_visible, Frenet extent when the raceline is known, no velocity yet);
//!      `/obstacle_map/markers` (static red, dynamic blue; ur-pit overlay, RViz); `/obstacle_map/state` (JSON).
//! Parameters: the fields of `unicorn_obsmap::Params` (same names), `scan_topic`, `map_topic`, `waypoints_topic`.
//! Until `/map` arrives nothing is published (walls cannot be told from obstacles); once the raceline is known too,
//! points beyond the walls (not in the free space connected to the raceline) are ignored.

use futures::executor::LocalPool;
use r2r::geometry_msgs::msg::Point;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::sensor_msgs::msg::{LaserScan, PointCloud2, PointField};
use r2r::std_msgs::msg::{ColorRGBA, Header, String as StringMsg};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::ur_msgs::msg::{ObstacleArray, WpntArray};
use r2r::visualization_msgs::msg::{Marker, MarkerArray};
use r2r::QosProfile;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;
use unicorn_astar::Track;
use unicorn_core::msgs::Obstacle;
use unicorn_nodes::node_util::{f64_or, i64_or, on_msg, str_or};
use unicorn_nodes::{convert, latched_qos, params_to_yaml, sensor_qos, spin, tf, NodeResult};
use unicorn_obsmap::{ObstacleMap, Params, Scan, WallField};

struct State {
    map: ObstacleMap,
    walls: Option<WallField>,
    track: Option<Track>,
    /// The raceline's points: the seeds of the track region (points beyond the walls are ignored).
    line_xy: Vec<(f64, f64)>,
    n_wpnts: usize,
    /// The car's speed (odometry): the clearing cone widens by the scan's smear.
    speed: f64,
    tf: tf::Buffer,
    warned: bool,
}

fn cloud(points: &[(f64, f64)], stamp: &r2r::builtin_interfaces::msg::Time) -> PointCloud2 {
    const STEP: u32 = 12;
    let field = |name: &str, offset| PointField { name: name.into(), offset, datatype: 7, count: 1 };
    let mut data = Vec::with_capacity(points.len() * STEP as usize);
    for &(x, y) in points {
        data.extend_from_slice(&(x as f32).to_le_bytes());
        data.extend_from_slice(&(y as f32).to_le_bytes());
        data.extend_from_slice(&0f32.to_le_bytes());
    }
    PointCloud2 {
        header: Header { stamp: stamp.clone(), frame_id: "map".into() },
        height: 1,
        width: points.len() as u32,
        fields: vec![field("x", 0), field("y", 4), field("z", 8)],
        is_bigendian: false,
        point_step: STEP,
        row_step: STEP * points.len() as u32,
        data,
        is_dense: true,
    }
}

fn dots(id: i32, ns: &str, points: &[(f64, f64)], rgb: (f32, f32, f32), stamp: &r2r::builtin_interfaces::msg::Time) -> Marker {
    let mut m = Marker::default();
    m.header = Header { stamp: stamp.clone(), frame_id: "map".into() };
    (m.ns, m.id, m.type_, m.action) = (ns.into(), id, 8, 0); // POINTS, ADD
    m.pose.orientation.w = 1.0;
    (m.scale.x, m.scale.y) = (0.05, 0.05);
    m.color = ColorRGBA { r: rgb.0, g: rgb.1, b: rgb.2, a: 0.9 };
    m.points = points.iter().map(|&(x, y)| Point { x, y, z: 0.05 }).collect();
    m
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "obstacle_map", "")?;
    let y = params_to_yaml(&node);
    let d = Params::default();
    let params = Params {
        cell: f64_or(&y, "cell", d.cell),
        confirm_frames: i64_or(&y, "confirm_frames", i64::from(d.confirm_frames)).max(1) as u32,
        confirm_radius: f64_or(&y, "confirm_radius", d.confirm_radius),
        confirm_window: i64_or(&y, "confirm_window", i64::from(d.confirm_window)).clamp(1, 64) as u32,
        clear_frames: i64_or(&y, "clear_frames", i64::from(d.clear_frames)).max(1) as u32,
        pending_frames: i64_or(&y, "pending_frames", d.pending_frames as i64).max(1) as u64,
        dyn_keep: f64_or(&y, "dyn_keep", d.dyn_keep),
        dyn_join: f64_or(&y, "dyn_join", d.dyn_join),
        cluster_gap: f64_or(&y, "cluster_gap", d.cluster_gap),
        pos_sigma: f64_or(&y, "pos_sigma", d.pos_sigma),
        yaw_sigma: f64_or(&y, "yaw_sigma", d.yaw_sigma),
        range_sigma: f64_or(&y, "range_sigma", d.range_sigma),
        clear_range: f64_or(&y, "clear_range", d.clear_range),
        wall_margin: f64_or(&y, "wall_margin", d.wall_margin),
        graze: f64_or(&y, "graze_deg", d.graze.to_degrees()).to_radians(),
        free_range: f64_or(&y, "free_range", d.free_range),
        moved_min_cells: i64_or(&y, "moved_min_cells", d.moved_min_cells as i64).max(1) as usize,
        moved_fraction: f64_or(&y, "moved_fraction", d.moved_fraction),
        moved_window: f64_or(&y, "moved_window", d.moved_window),
        moved_range: f64_or(&y, "moved_range", d.moved_range),
        moved_min_hits: i64_or(&y, "moved_min_hits", i64::from(d.moved_min_hits)).max(1) as u32,
    };
    let range_min = f64_or(&y, "scan_range_min", 0.15);
    let range_max = f64_or(&y, "scan_range_max", 12.0); // the A* plans 12 m ahead
    let odom_t = str_or(&y, "odom_topic", "/car_state/odom");
    let (scan_t, map_t, wp_t) = (
        str_or(&y, "scan_topic", "/scan"),
        str_or(&y, "map_topic", "/map"),
        str_or(&y, "waypoints_topic", "/global_waypoints"),
    );
    let logger = node.logger().to_owned();
    r2r::log_info!(&logger, "obstacle_map: {scan_t} + {map_t} -> /obstacle_map/*; {params:?}");
    let state = Rc::new(RefCell::new(State { map: ObstacleMap::new(params), walls: None, track: None, line_xy: Vec::new(), n_wpnts: 0, speed: 0.0, tf: tf::Buffer::default(), warned: false }));

    let pub_static = node.create_publisher::<PointCloud2>("/obstacle_map/static", QosProfile::default().keep_last(1))?;
    let pub_dyn = node.create_publisher::<PointCloud2>("/obstacle_map/dynamic", QosProfile::default().keep_last(1))?;
    let pub_walls = node.create_publisher::<PointCloud2>("/obstacle_map/walls", QosProfile::default().keep_last(1))?;
    let pub_obs = node.create_publisher::<ObstacleArray>("/obstacle_map/obstacles", QosProfile::default().keep_last(1))?;
    let pub_mk = node.create_publisher::<MarkerArray>("/obstacle_map/markers", QosProfile::default().keep_last(1))?;
    let pub_state = node.create_publisher::<StringMsg>("/obstacle_map/state", QosProfile::default())?;
    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (s, lg) = (state.clone(), logger.clone());
    on_msg::<OccupancyGrid, _>(&mut node, &spawner, &map_t, latched_qos(), move |m| {
        let i = &m.info;
        let mut f = WallField::new(i.width as usize, i.height as usize, f64::from(i.resolution), i.origin.position.x, i.origin.position.y, &m.data);
        r2r::log_info!(&lg, "map: {} x {} at {:.3} m: walls ready", i.width, i.height, i.resolution);
        let mut st = s.borrow_mut();
        if !st.line_xy.is_empty() {
            f.set_track(&st.line_xy);
        }
        st.walls = Some(f);
        st.map.clear(); // obstacles were told apart with the old walls
    })?;
    let (s, lg) = (state.clone(), logger.clone());
    on_msg::<WpntArray, _>(&mut node, &spawner, &wp_t, QosProfile::default(), move |m| {
        let mut st = s.borrow_mut();
        if m.wpnts.len() == st.n_wpnts && st.track.is_some() {
            return;
        }
        match Track::new(&convert::wpnts_from(&m.wpnts)) {
            Ok(t) => {
                st.n_wpnts = m.wpnts.len();
                st.track = Some(t);
                st.line_xy = m.wpnts.iter().map(|w| (w.x_m, w.y_m)).collect();
                let seeds = st.line_xy.clone();
                if let Some(f) = st.walls.as_mut() {
                    f.set_track(&seeds);
                }
            }
            Err(e) => r2r::log_error!(&lg, "raceline refused: {e}"),
        }
    })?;
    let s = state.clone();
    on_msg::<Odometry, _>(&mut node, &spawner, &odom_t, sensor_qos(), move |m| s.borrow_mut().speed = m.twist.twist.linear.x)?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf", tf::dynamic_qos(), move |m| s.borrow_mut().tf.add(&m.transforms, false))?;
    let s = state.clone();
    on_msg::<TFMessage, _>(&mut node, &spawner, "/tf_static", tf::static_qos(), move |m| s.borrow_mut().tf.add(&m.transforms, true))?;

    let (s, lg) = (state.clone(), logger.clone());
    on_msg::<LaserScan, _>(&mut node, &spawner, &scan_t, sensor_qos(), move |m| {
        let t0 = Instant::now();
        let mut st = s.borrow_mut();
        let st = &mut *st;
        if st.walls.is_none() {
            if !st.warned {
                r2r::log_warn!(&lg, "waiting for {map_t}: no obstacles until the walls are known");
                st.warned = true;
            }
            return;
        }
        let t_scan = convert::stamp_secs(&m.header.stamp) + 0.5 * f64::from(m.scan_time.max(0.0));
        let Some(lp) = st.tf.lookup("map", &m.header.frame_id, Some(t_scan)).or_else(|| st.tf.lookup("map", &m.header.frame_id, None)) else {
            return;
        };
        let scan = Scan {
            t: t_scan,
            laser: (lp[0], lp[1], lp[2]),
            angle_min: f64::from(m.angle_min),
            angle_inc: f64::from(m.angle_increment),
            ranges: &m.ranges,
            range_min: f64::from(m.range_min).max(range_min),
            range_max: f64::from(m.range_max).min(range_max),
            speed: st.speed,
            scan_time: f64::from(m.scan_time.max(0.0)),
        };
        let walls = st.map.update(&scan, st.walls.as_ref());
        let (stat, dynamic) = (st.map.static_points(), st.map.dynamic_points());
        let clusters = st.map.clusters();
        let stamp = m.header.stamp.clone();
        let obstacles: Vec<Obstacle> = clusters
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let mut o = Obstacle { id: i as i32, x_m: c.cx, y_m: c.cy, size: 2.0 * c.radius, is_static: c.is_static, is_visible: c.is_visible, sector_id: -1, ..Default::default() };
                if let Some(track) = st.track.as_ref() {
                    let (sc, dc) = track.frenet(c.cx, c.cy);
                    let fr: Vec<(f64, f64)> = c.points.iter().map(|&(x, y)| track.frenet(x, y)).collect();
                    let du: Vec<f64> = fr.iter().map(|&(s, _)| track.ahead(s, sc)).collect();
                    let (u0, u1) = du.iter().fold((0.0f64, 0.0f64), |(a, b), &u| (a.min(u), b.max(u)));
                    o.s_center = sc;
                    o.d_center = dc;
                    o.s_start = track.wrap(sc + u0);
                    o.s_end = track.wrap(sc + u1);
                    o.d_right = fr.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                    o.d_left = fr.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                }
                o
            })
            .collect();
        pub_static.publish(&cloud(&stat, &stamp)).ok();
        pub_dyn.publish(&cloud(&dynamic, &stamp)).ok();
        pub_walls.publish(&cloud(&walls, &stamp)).ok();
        pub_obs
            .publish(&ObstacleArray { header: Header { stamp: stamp.clone(), frame_id: "map".into() }, obstacles: convert::obstacles_to(&obstacles) })
            .ok();
        pub_mk
            .publish(&MarkerArray { markers: vec![dots(0, "obstacle_map_static", &stat, (1.0, 0.15, 0.1), &stamp), dots(1, "obstacle_map_dynamic", &dynamic, (0.1, 0.5, 1.0), &stamp)] })
            .ok();
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        let json = format!(
            "{{\"static\":{},\"dynamic\":{},\"walls\":{},\"obstacles\":{},\"cells\":{},\"ms\":{ms:.2}}}",
            stat.len(),
            dynamic.len(),
            walls.len(),
            obstacles.len(),
            st.map.len()
        );
        pub_state.publish(&StringMsg { data: json }).ok();
    })?;

    spin(node, pool)
}
