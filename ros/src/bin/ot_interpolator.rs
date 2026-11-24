//! ROS 2 node for `unicorn_tools::overtaking_sector_tuner`. Replaces
//! `overtaking_sector_tuner/ot_interpolator.py`. Node name `ot_sector_tuner`, parameters from the
//! map's `ot_sectors.yaml`. A reinterpolation takes about 5 ms, so it runs in the timer callback.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::rcl_interfaces::msg::ParameterEvent;
use r2r::ur_msgs::msg::WpntArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;
use unicorn_core::Wpnt;
use unicorn_nodes::tools::{
    now_of, parameter_event, parameter_file_text, ros_clock, sector_markers, yaml_of, Throttle,
};
use unicorn_nodes::{convert, markers, params_to_yaml, spin, stamp_from, NodeResult};
use unicorn_tools::overtaking_sector_tuner::{OtParams, OvertakingInterpolator};

const NODE: &str = "ot_sector_tuner";

fn read_params(flat: &serde_yaml::Value) -> Result<OtParams, Box<dyn std::error::Error>> {
    Ok(OtParams::from_yaml(&parameter_file_text(flat, NODE)?)?)
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, NODE, "")?;
    let yaml = params_to_yaml(&node);
    let params = read_params(&yaml).map_err(|e| {
        format!("bad overtaking parameters (load ot_sectors.yaml with --params-file): {e}")
    })?;
    let draw = markers::enabled(&yaml);
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);
    let starts: Rc<RefCell<Vec<i64>>> = Rc::new(RefCell::new(
        params.sectors.iter().map(|s| s.start).collect(),
    ));
    let ot = Rc::new(RefCell::new(OvertakingInterpolator::new(params)));
    let og: Rc<RefCell<Option<Vec<Wpnt>>>> = Rc::new(RefCell::new(None));

    let ot_pub =
        node.create_publisher::<WpntArray>("/global_waypoints/overtaking", QosProfile::default())?;
    let line_pub = node.create_publisher::<MarkerArray>(
        "/global_waypoints/overtaking/markers",
        QosProfile::default(),
    )?;
    let sector_pub =
        node.create_publisher::<MarkerArray>("/ot_sector_markers", QosProfile::default())?;
    let event_pub = node
        .create_publisher::<ParameterEvent>("/parameter_events", QosProfile::parameter_events())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (handler, mut changes) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    let shared = node.params.clone();
    let (o, s, c, log) = (ot.clone(), starts.clone(), clock.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some((name, value)) = changes.next().await {
            let stamp = now_of(&c).map(stamp_from).unwrap_or_default();
            let _ = event_pub.publish(&parameter_event(&format!("/{NODE}"), &name, &value, stamp));
            let flat = match shared.lock() {
                Ok(p) => yaml_of(p.iter()),
                Err(_) => continue,
            };
            let raw = match read_params(&flat) {
                Ok(raw) => raw,
                Err(e) => {
                    r2r::log_error!(&log, "ignoring parameter change: {e}");
                    continue;
                }
            };
            let (save, path) = (raw.save_params, raw.save_yaml_path.clone());
            *s.borrow_mut() = raw.sectors.iter().map(|x| x.start).collect();
            let text = o.borrow_mut().on_params(raw);
            if save {
                match text {
                    Some(text) => {
                        let written = std::path::Path::new(&path)
                            .parent()
                            .map_or(Ok(()), std::fs::create_dir_all)
                            .and_then(|()| std::fs::write(&path, text));
                        match written {
                            Ok(()) => {
                                r2r::log_info!(&log, "Configuration saved to YAML file: {path}")
                            }
                            Err(e) => {
                                r2r::log_error!(&log, "Failed to save configuration to YAML: {e}")
                            }
                        }
                    }
                    None => r2r::log_warn!(&log, "No save_yaml_path configured; skipping save."),
                }
                if let Ok(mut p) = shared.lock() {
                    if let Some(entry) = p.get_mut("save_params") {
                        entry.value = ParameterValue::Bool(false);
                    }
                }
            }
        }
    })?;

    // Only `/speed_sector_tuner` is read here; this node's own changes arrive through the handler.
    let mut sub =
        node.subscribe::<ParameterEvent>("/parameter_events", QosProfile::parameter_events())?;
    let o = ot.clone();
    spawner.spawn_local(async move {
        while let Some(e) = sub.next().await {
            if e.node == "/speed_sector_tuner" {
                o.borrow_mut().on_speed_sector_params_changed();
            }
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (o, g) = (ot.clone(), og.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let w = convert::wpnts_from(&m.wpnts);
            *g.borrow_mut() = Some(w.clone());
            o.borrow_mut().on_global_waypoints(w);
        }
    })?;

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints_scaled", QosProfile::default())?;
    let (o, log) = (ot.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut throttle = Throttle::every(Duration::from_secs(1));
        while let Some(m) = sub.next().await {
            if let Err(e) = o.borrow_mut().on_scaled(convert::wpnts_from(&m.wpnts)) {
                if throttle.ready() {
                    r2r::log_error!(&log, "{e}");
                }
            }
        }
    })?;

    let mut sub =
        node.subscribe::<WpntArray>("/global_waypoints/shortest_path", QosProfile::default())?;
    let (o, log) = (ot.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut throttle = Throttle::every(Duration::from_secs(1));
        while let Some(m) = sub.next().await {
            if let Err(e) = o
                .borrow_mut()
                .on_shortest_path(convert::wpnts_from(&m.wpnts))
            {
                if throttle.ready() {
                    r2r::log_error!(&log, "{e}");
                }
            }
        }
    })?;

    let mut timer = node.create_timer(Duration::from_millis(500))?;
    let log = logger.clone();
    spawner.spawn_local(async move {
        let mut throttle = Throttle::every(Duration::from_secs(1));
        while timer.tick().await.is_ok() {
            let mut ot = ot.borrow_mut();
            match ot.step() {
                Ok(Some(w)) => {
                    let msg = WpntArray {
                        wpnts: convert::wpnts_to(w),
                        ..Default::default()
                    };
                    if let Err(e) = ot_pub.publish(&msg) {
                        r2r::log_error!(&log, "publish failed: {e}");
                    }
                    if draw {
                        // RViz only (`pitwall.rviz`): one line instead of a cylinder per point.
                        let line = markers::line(
                            "map",
                            0,
                            0.05,
                            [0.0, 0.0, 1.0, 1.0],
                            w.iter().map(|p| [p.x_m, p.y_m]),
                        );
                        let _ = line_pub.publish(&MarkerArray {
                            markers: vec![line],
                        });
                        if let Some(g) = og.borrow().as_deref() {
                            let stamp = now_of(&clock).map(stamp_from).unwrap_or_default();
                            let m = sector_markers(
                                g,
                                &starts.borrow(),
                                "Start Overtaking Sector",
                                [0.1, 0.1, 1.2, 1.0],
                                stamp,
                            );
                            let _ = sector_pub.publish(&m);
                        }
                    }
                }
                Ok(None) => {}
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&log, "interpolation failed: {e}");
                    }
                }
            }
        }
    })?;

    r2r::log_info!(
        &logger,
        "Waiting on first messages from global waypoints topics (og, scaled, and shortest path)."
    );
    spin(node, pool)
}
