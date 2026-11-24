//! ROS 2 node for `unicorn_globalplan::publisher`. Replaces `gb_optimizer/global_trajectory_publisher.py`:
//! same topics and volatile QoS, same 2 s timer. Launched as `global_republisher`.

use futures::{executor::LocalPool, task::LocalSpawnExt, Stream, StreamExt};
use r2r::std_msgs::msg::{Float32, String as StringMsg};
use r2r::ur_msgs::msg::WpntArray;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ParameterValue, QosProfile};
use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;
use std::time::Duration;
use unicorn_globalplan::output::{package_share_dir, waypoints_path, OutputError};
use unicorn_globalplan::publisher::GlobalRepublisher;
use unicorn_nodes::globalplan::{markers_to_msg, wpnts_to_msg};
use unicorn_nodes::{markers, params_to_yaml, spin, NodeResult};

type State = GlobalRepublisher<WpntArray, MarkerArray, StringMsg, Float32>;

/// Seeds the state from the map's JSON. A missing or bad file leaves it empty: the node still republishes
/// whatever arrives on its topics. The original logs a missing file as well, and raises on a bad one.
fn load(map_name: &str, logger: &str) -> State {
    if map_name.is_empty() {
        r2r::log_info!(
            logger,
            "global_trajectory_publisher did not find any map_name param"
        );
        return State::default();
    }
    r2r::log_info!(logger, "Reading parameters from {map_name}");
    let Some(share) = package_share_dir("stack_master") else {
        r2r::log_warn!(
            logger,
            "package stack_master not found in AMENT_PREFIX_PATH. Not publishing"
        );
        return State::default();
    };
    let path = waypoints_path(&share, map_name);
    match GlobalRepublisher::from_file(Path::new(&path)) {
        Ok(file) => file.into_messages(
            |w| wpnts_to_msg(&w),
            |m| markers_to_msg(&m),
            |s| StringMsg { data: s.data },
            |f| Float32 {
                data: f.data as f32,
            },
        ),
        Err(OutputError::Io(e)) if e.kind() == std::io::ErrorKind::NotFound => {
            r2r::log_warn!(logger, "{map_name} param not found. Not publishing");
            State::default()
        }
        Err(e) => {
            r2r::log_error!(
                logger,
                "cannot read {}: {e}. Not publishing",
                path.display()
            );
            State::default()
        }
    }
}

/// Runs `store` on every message of `sub`.
fn on_each<T: 'static>(
    spawner: &futures::executor::LocalSpawner,
    state: &Rc<RefCell<State>>,
    sub: impl Stream<Item = T> + Unpin + 'static,
    store: impl Fn(&mut State, T) + 'static,
) -> Result<(), futures::task::SpawnError> {
    let state = state.clone();
    let mut sub = sub;
    spawner.spawn_local(async move {
        while let Some(m) = sub.next().await {
            store(&mut state.borrow_mut(), m);
        }
    })
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "global_republisher_node", "")?;
    let yaml = params_to_yaml(&node);
    let with_markers = markers::enabled(&yaml);
    let logger = node.logger().to_owned();
    let map_name = yaml
        .get("map")
        .and_then(serde_yaml::Value::as_str)
        .unwrap_or("")
        .to_owned();

    let qos = QosProfile::default;
    let glb_wpnts_pub = node.create_publisher::<WpntArray>("global_waypoints", qos())?;
    let glb_markers_pub =
        node.create_publisher::<MarkerArray>("global_waypoints/markers", qos())?;
    let bounds_pub = node.create_publisher::<MarkerArray>("trackbounds/markers", qos())?;
    let sp_wpnts_pub =
        node.create_publisher::<WpntArray>("global_waypoints/shortest_path", qos())?;
    let sp_markers_pub =
        node.create_publisher::<MarkerArray>("global_waypoints/shortest_path/markers", qos())?;
    let cent_wpnts_pub = node.create_publisher::<WpntArray>("/centerline_waypoints", qos())?;
    let cent_markers_pub =
        node.create_publisher::<MarkerArray>("/centerline_waypoints/markers", qos())?;
    let map_info_pub = node.create_publisher::<StringMsg>("map_infos", qos())?;
    let lap_time_pub = node.create_publisher::<Float32>("estimated_lap_time", qos())?;
    let lattice_pub = node.create_publisher::<MarkerArray>("/lattice_viz", qos())?;

    let state = Rc::new(RefCell::new(load(&map_name, &logger)));

    let pool = LocalPool::new();
    let spawner = pool.spawner();

    // The original lets clients read `track_length` through the parameter services.
    let (param_handler, _param_events) = node.make_parameter_handler()?;
    spawner.spawn_local(param_handler)?;
    let params = node.params.clone();
    on_each(
        &spawner,
        &state,
        node.subscribe::<WpntArray>("/global_waypoints", qos())?,
        move |s, m: WpntArray| {
            let last_s = m.wpnts.last().map(|w| w.s_m);
            s.glb_wpnts_cb(m, last_s);
            if let (Some(v), Ok(mut p)) = (last_s, params.lock()) {
                p.insert(
                    "track_length".to_owned(),
                    r2r::Parameter::new(ParameterValue::Double(v)),
                );
            }
        },
    )?;
    on_each(
        &spawner,
        &state,
        node.subscribe::<MarkerArray>("/trackbounds/markers", qos())?,
        |s, m| {
            s.track_bounds = Some(m);
        },
    )?;
    on_each(
        &spawner,
        &state,
        node.subscribe::<WpntArray>("/global_waypoints/shortest_path", qos())?,
        |s, m| {
            s.glb_sp_wpnts = Some(m);
        },
    )?;
    on_each(
        &spawner,
        &state,
        node.subscribe::<WpntArray>("/centerline_waypoints", qos())?,
        |s, m| {
            s.centerline_wpnts = Some(m);
        },
    )?;
    on_each(
        &spawner,
        &state,
        node.subscribe::<StringMsg>("/map_infos", qos())?,
        |s, m| {
            s.map_infos = Some(m);
        },
    )?;
    on_each(
        &spawner,
        &state,
        node.subscribe::<Float32>("estimated_lap_time", qos())?,
        |s, m| {
            s.est_lap_time = Some(m);
        },
    )?;
    if with_markers {
        on_each(
            &spawner,
            &state,
            node.subscribe::<MarkerArray>("/global_waypoints/markers", qos())?,
            |s, m| {
                s.glb_markers = Some(m);
            },
        )?;
        on_each(
            &spawner,
            &state,
            node.subscribe::<MarkerArray>("/global_waypoints/shortest_path/markers", qos())?,
            |s, m| s.glb_sp_markers = Some(m),
        )?;
        on_each(
            &spawner,
            &state,
            node.subscribe::<MarkerArray>("/centerline_waypoints/markers", qos())?,
            |s, m| {
                s.centerline_markers = Some(m);
            },
        )?;
        on_each(
            &spawner,
            &state,
            node.subscribe::<MarkerArray>("/lattice_viz", qos())?,
            |s, m| {
                s.graph_lattice = Some(m);
            },
        )?;
    }

    let mut timer = node.create_wall_timer(Duration::from_secs_f64(State::PERIOD_S))?;
    let s = state.clone();
    spawner.spawn_local(async move {
        let mut errors = 0u64;
        while timer.tick().await.is_ok() {
            let state = s.borrow();
            let out = state.step(with_markers);
            let mut failed: Option<r2r::Error> = None;
            let mut check = |r: r2r::Result<()>| {
                if let Err(e) = r {
                    failed = Some(e);
                }
            };
            if let Some((w, m)) = out.global_waypoints {
                check(glb_wpnts_pub.publish(w));
                if let Some(m) = m {
                    check(glb_markers_pub.publish(m));
                }
            }
            if let Some((w, m)) = out.shortest_path {
                check(sp_wpnts_pub.publish(w));
                if let Some(m) = m {
                    check(sp_markers_pub.publish(m));
                }
            }
            if let Some((w, m)) = out.centerline {
                check(cent_wpnts_pub.publish(w));
                if let Some(m) = m {
                    check(cent_markers_pub.publish(m));
                }
            }
            if let Some(m) = out.track_bounds {
                check(bounds_pub.publish(m));
            }
            if let Some(m) = out.map_infos {
                check(map_info_pub.publish(m));
            }
            if let Some(m) = out.est_lap_time {
                check(lap_time_pub.publish(m));
            }
            if let Some(m) = out.lattice {
                check(lattice_pub.publish(m));
            }
            if let Some(e) = failed {
                errors += 1;
                r2r::log_error!(
                    "global_republisher",
                    "publish failed ({errors} ticks so far): {e}"
                );
            }
        }
    })?;

    spin(node, pool)
}
