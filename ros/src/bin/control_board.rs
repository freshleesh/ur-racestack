//! UR Control Board on ROS 2: start and stop the stack's modules from a browser, with live
//! topic health, dependency warnings and the bridge bandwidth planner (pitwall/ur-control-board,
//! rules in pitwall/docs/CONTROL_BOARD.md).
//!
//! This node measures the real topics: every topic in the ROS graph is subscribed raw (only the
//! message size is read) and fed to the board; `std_msgs/String` topics also keep their last text.
//! Modules run in their own sessions with their output in log files, so the stack does not
//! depend on this node: closing the page, losing the network, or stopping or killing the board
//! leaves every module running. The board only publishes when an action button is pressed.
//!
//! Parameters:
//! - `manifest` (required): board manifest yaml, e.g. `$(find-pkg-share unicorn_nodes)/config/control_board/racestack_sim.yaml`
//! - `bind` (`127.0.0.1:7600`): listen address. Beyond loopback, commands need `token`.
//! - `token` (""): shared token for start/stop/actions.
//! - `vars` (""): manifest variable overrides, `map=f,fixes=recommended`.
//! - `autostart` (false): start the modules marked `autostart`.
//! - `watch_all` (true): measure every topic in the graph (false: only the manifest's topics).
//! - `bridge_file` (""): where the bridge selection is kept (json).
//! - `state_dir` (`/tmp/ur-control-board`): module logs and state files. Modules keep running
//!   when the board exits or crashes; a board started later adopts them from here.
//! - `stop_on_exit` (false): stop every module when the board exits.
//! - `autostart_only` (""): start just these modules (`pitwall,sim`), overriding `autostart` flags.
//! - `beacon` (7690): UDP port of the "here I am" broadcast that viewers use to find the car; 0 = off.
//! - `car_name` (host name): name in the beacon.

use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use futures::StreamExt;
use r2r::QosProfile;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::Ordering;
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};
use unicorn_nodes::node_util::{bool_or, str_or};
use unicorn_nodes::params_to_yaml;
use ur_control_board::manifest::{Manifest, PublishSpec};
use ur_control_board::topics::TopicTable;

fn main() {
    if let Err(e) = run() {
        eprintln!("[control_board] {e}");
        std::process::exit(1);
    }
}

fn qos_for(latched: bool) -> QosProfile {
    if latched {
        QosProfile::default().reliable().transient_local().keep_last(1)
    } else {
        // Best effort reads from reliable and best-effort publishers alike.
        QosProfile::sensor_data().keep_last(5)
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "control_board", "")?;
    let y = params_to_yaml(&node);
    let path = str_or(&y, "manifest", "");
    if path.is_empty() {
        return Err("parameter `manifest` is required".into());
    }
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{path}: {e}"))?;
    let vars: Vec<(String, String)> = str_or(&y, "vars", "")
        .split(',')
        .filter_map(|kv| kv.split_once('=').map(|(k, v)| (k.trim().to_string(), v.trim().to_string())))
        .collect();
    let manifest = Manifest::with_vars(&text, &vars).map_err(|e| format!("{path}: {e}"))?;
    let watch_all = bool_or(&y, "watch_all", true);
    let bridge_file = str_or(&y, "bridge_file", "");
    let opt = ur_control_board::Options {
        bind: str_or(&y, "bind", "127.0.0.1:7600"),
        token: str_or(&y, "token", ""),
        commands: None,
        bridge_file: if bridge_file.is_empty() { None } else { Some(bridge_file.into()) },
        autostart: bool_or(&y, "autostart", false),
        state_dir: str_or(&y, "state_dir", "/tmp/ur-control-board").into(),
        stop_on_exit: bool_or(&y, "stop_on_exit", false),
        autostart_only: {
            let v = str_or(&y, "autostart_only", "");
            if v.is_empty() { None } else { Some(v.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect()) }
        },
        beacon: match unicorn_nodes::node_util::i64_or(&y, "beacon", 7690) { 0 => None, p => Some(p as u16) },
        car_name: Some(str_or(&y, "car_name", "")).filter(|s| !s.is_empty()),
    };

    // Topics the manifest names, with the QoS they need.
    let mut wanted: BTreeMap<String, (String, bool)> = BTreeMap::new();
    for m in &manifest.modules {
        for p in &m.provides {
            wanted.insert(p.topic.clone(), (p.ty.clone(), p.latched));
        }
    }

    let topics = Arc::new(TopicTable::new());
    let stop = ur_control_board::server::install_signal_flag();
    let (act_tx, act_rx) = mpsc::channel::<PublishSpec>();
    let act_tx = Mutex::new(act_tx);
    let board_cell: Arc<Mutex<Option<Arc<ur_control_board::board::Board>>>> = Arc::new(Mutex::new(None));
    let cell = board_cell.clone();
    let srv = {
        let t = topics.clone();
        let s = stop.clone();
        std::thread::spawn(move || {
            let on_ready: Box<dyn FnOnce(Arc<ur_control_board::board::Board>, Arc<std::sync::atomic::AtomicBool>) + Send> =
                Box::new(move |b, _| {
                    b.set_action_sink(Box::new(move |spec: &PublishSpec| {
                        act_tx.lock().unwrap().send(spec.clone()).map_err(|e| e.to_string())
                    }));
                    *cell.lock().unwrap() = Some(b);
                });
            ur_control_board::run_with(manifest, t, opt, Some(s), Some(on_ready))
        })
    };

    let mut pool = LocalPool::new();
    let spawner = pool.spawner();
    let mut subscribed: BTreeSet<String> = BTreeSet::new();
    let mut failed: BTreeSet<String> = BTreeSet::new();
    let mut publishers: BTreeMap<String, r2r::PublisherUntyped> = BTreeMap::new();
    let mut last_scan = Instant::now() - Duration::from_secs(10);
    let own = ["/rosout", "/parameter_events"];

    while !stop.load(Ordering::Relaxed) {
        node.spin_once(Duration::from_millis(5));
        pool.run_until_stalled();

        // Actions: publish here, on the thread that owns the node.
        while let Ok(spec) = act_rx.try_recv() {
            if !publishers.contains_key(&spec.topic) {
                match node.create_publisher_untyped(&spec.topic, &spec.ty, QosProfile::default()) {
                    Ok(p) => {
                        publishers.insert(spec.topic.clone(), p);
                    }
                    Err(e) => {
                        if let Some(b) = board_cell.lock().unwrap().as_ref() {
                            b.event("error", format!("cannot publish {} ({}): {e}", spec.topic, spec.ty));
                        }
                        continue;
                    }
                }
            }
            if let Err(e) = publishers[&spec.topic].publish(spec.msg.clone()) {
                if let Some(b) = board_cell.lock().unwrap().as_ref() {
                    b.event("error", format!("publish {}: {e}", spec.topic));
                }
            }
        }

        // Discovery every 2 s: subscribe to topics we have not seen yet.
        if last_scan.elapsed() >= Duration::from_secs(2) {
            last_scan = Instant::now();
            let mut list: BTreeMap<String, (String, bool)> = wanted.clone();
            if watch_all {
                if let Ok(graph) = node.get_topic_names_and_types() {
                    for (name, types) in graph {
                        if own.contains(&name.as_str()) || list.contains_key(&name) {
                            continue;
                        }
                        if let Some(t) = types.first() {
                            list.insert(name, (t.clone(), false));
                        }
                    }
                }
            }
            for (name, (ty, latched)) in list {
                if subscribed.contains(&name) || failed.contains(&name) {
                    continue;
                }
                topics.declare(&name, &ty);
                let qos = qos_for(latched);
                let t = topics.clone();
                let n = name.clone();
                let ok = if ty == "std_msgs/msg/String" {
                    node.subscribe_untyped(&name, &ty, qos).map(|mut st| {
                        let _ = spawner.spawn_local(async move {
                            while let Some(Ok(v)) = st.next().await {
                                let s = v.get("data").and_then(|d| d.as_str()).unwrap_or("");
                                t.record(&n, s.len() + 8);
                                t.record_text(&n, s);
                            }
                        });
                    })
                } else {
                    node.subscribe_raw(&name, &ty, qos).map(|mut st| {
                        let _ = spawner.spawn_local(async move {
                            while let Some(bytes) = st.next().await {
                                t.record(&n, bytes.len());
                            }
                        });
                    })
                };
                match ok {
                    Ok(()) => {
                        subscribed.insert(name);
                    }
                    Err(e) => {
                        // Usually a message type r2r was not built with (IDL_PACKAGE_FILTER).
                        if let Some(b) = board_cell.lock().unwrap().as_ref() {
                            b.event("warn", format!("cannot measure {name} ({ty}): {e}"));
                        }
                        failed.insert(name);
                    }
                }
            }
        }
        if srv.is_finished() {
            break;
        }
    }
    stop.store(true, Ordering::Relaxed);
    match srv.join() {
        Ok(Err(e)) => Err(e.into()),
        _ => Ok(()),
    }
}
