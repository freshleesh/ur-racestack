//! ROS 2 node for `unicorn_tools::sector_tuner`. Replaces `sector_tuner/sector_tuner.py`.
//! Node name `speed_sector_tuner`, parameters from the map's `speed_scaling.yaml`.

use futures::{executor::LocalPool, task::LocalSpawnExt, StreamExt};
use r2r::rcl_interfaces::msg::ParameterEvent;
use r2r::std_msgs::msg::{Bool as BoolMsg, Header};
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
use unicorn_tools::sector_tuner::{SectorFixes, SectorParams, SectorTuner};

const NODE: &str = "speed_sector_tuner";

fn read_params(flat: &serde_yaml::Value) -> Result<SectorParams, Box<dyn std::error::Error>> {
    Ok(SectorParams::from_yaml(&parameter_file_text(flat, NODE)?)?)
}

/// The header `glb_wpnts_scaled` carries: that of the message it was last taken from.
#[derive(Default)]
struct Headers {
    og: Header,
    scaled: Option<Header>,
    update_map: bool,
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, NODE, "")?;
    let yaml = params_to_yaml(&node);
    let params = read_params(&yaml).map_err(|e| {
        format!("bad sector parameters (load speed_scaling.yaml with --params-file): {e}")
    })?;
    let draw = markers::enabled(&yaml);
    let logger = node.logger().to_owned();
    let clock = ros_clock(&mut node);
    let tuner = Rc::new(RefCell::new(SectorTuner::with_fixes(
        params,
        SectorFixes {
            fix_sector_compounding: yaml
                .get("fix_sector_compounding")
                .and_then(serde_yaml::Value::as_bool)
                .unwrap_or(false),
        },
    )));
    let headers = Rc::new(RefCell::new(Headers::default()));
    let latest: Rc<RefCell<Option<Vec<Wpnt>>>> = Rc::new(RefCell::new(None));

    let scaled_pub =
        node.create_publisher::<WpntArray>("/global_waypoints_scaled", QosProfile::default())?;
    // Created as in the original, which never publishes on it.
    let _sp_pub = node.create_publisher::<WpntArray>(
        "/global_waypoints_scaled/shortest_path",
        QosProfile::default(),
    )?;
    let marker_pub =
        node.create_publisher::<MarkerArray>("/sector_markers", QosProfile::default())?;
    let event_pub = node
        .create_publisher::<ParameterEvent>("/parameter_events", QosProfile::parameter_events())?;

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    let (handler, mut changes) = node.make_parameter_handler()?;
    spawner.spawn_local(handler)?;
    let shared = node.params.clone();
    let (t, c, log) = (tuner.clone(), clock.clone(), logger.clone());
    spawner.spawn_local(async move {
        while let Some((name, value)) = changes.next().await {
            let stamp = now_of(&c).map(stamp_from).unwrap_or_default();
            if let Err(e) =
                event_pub.publish(&parameter_event(&format!("/{NODE}"), &name, &value, stamp))
            {
                r2r::log_error!(&log, "publish failed: {e}");
            }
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
            let text = t.borrow_mut().on_params(raw);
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

    let mut sub = node.subscribe::<WpntArray>("/global_waypoints", QosProfile::default())?;
    let (t, h, l) = (tuner.clone(), headers.clone(), latest.clone());
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            let w = convert::wpnts_from(&m.wpnts);
            h.borrow_mut().og = m.header;
            *l.borrow_mut() = Some(w.clone());
            t.borrow_mut().on_global_waypoints(w);
        }
    })?;

    let mut sub =
        node.subscribe::<WpntArray>("/global_waypoints/shortest_path", QosProfile::default())?;
    let t = tuner.clone();
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            t.borrow_mut()
                .on_shortest_path(convert::wpnts_from(&m.wpnts));
        }
    })?;

    let mut sub = node.subscribe::<BoolMsg>("update_map", QosProfile::default())?;
    let (t, h) = (tuner.clone(), headers.clone());
    spawner.spawn_local(async move {
        while sub.next().await.is_some() {
            t.borrow_mut().on_update_map();
            h.borrow_mut().update_map = true;
        }
    })?;

    let mut timer = node.create_timer(Duration::from_millis(500))?;
    let (t, log) = (tuner.clone(), logger.clone());
    spawner.spawn_local(async move {
        let mut throttle = Throttle::every(Duration::from_secs(1));
        while timer.tick().await.is_ok() {
            let mut tuner = t.borrow_mut();
            match tuner.step() {
                Ok(Some(w)) => {
                    let mut h = headers.borrow_mut();
                    if h.scaled.is_none() || h.update_map {
                        h.scaled = Some(h.og.clone());
                        h.update_map = false;
                    }
                    let msg = WpntArray {
                        header: h.scaled.clone().unwrap_or_default(),
                        wpnts: convert::wpnts_to(w),
                    };
                    if let Err(e) = scaled_pub.publish(&msg) {
                        r2r::log_error!(&log, "publish failed: {e}");
                    }
                }
                Ok(None) => {}
                Err(e) => {
                    if throttle.ready() {
                        r2r::log_error!(&log, "scaling failed: {e}");
                    }
                }
            }
        }
    })?;

    if draw {
        let mut timer = node.create_timer(Duration::from_secs(1))?;
        spawner.spawn_local(async move {
            while timer.tick().await.is_ok() {
                let latest = latest.borrow();
                let Some(w) = latest.as_deref() else {
                    continue;
                };
                let starts: Vec<i64> = tuner
                    .borrow()
                    .params()
                    .sectors
                    .iter()
                    .map(|s| s.start)
                    .collect();
                let stamp = now_of(&clock).map(stamp_from).unwrap_or_default();
                let _ = marker_pub.publish(&sector_markers(
                    w,
                    &starts,
                    "Start Sector",
                    [0.2, 0.1, 0.1, 1.0],
                    stamp,
                ));
            }
        })?;
    }

    r2r::log_info!(&logger, "Waiting for global waypoints...");
    spin(node, pool)
}
