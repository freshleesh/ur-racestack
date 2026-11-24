//! `zoo_driver`: runs a zoo / unicorn-next driver (`unicorn_zoo::Driver`) live in the ROS
//! sim, in place of the stack's perception + state machine + planners + controller.
//!
//! Uses only public API: `unicorn_next::build` (falling back to `unicorn_zoo::build_driver`),
//! then `Driver::reset` once and `act` / `plan` / `diagnostics` / `detections` /
//! `take_events` per tick, with the same inputs the bench gives it:
//!
//! | input | from |
//! |---|---|
//! | odometry | `/car_state/odom` |
//! | Frenet `s`, `d` | the refline's converter on the pose; `vs`, `vd` = odom `vx`, `vy` (as the bench) |
//! | scan | `/scan` (its own detector runs on it; `obstacles` stays empty as in the bench) |
//! | refline | the map's `global_waypoints.json` IQP raceline (as the bench's tracks) |
//! | vehicle | `SIM/dynamics.yaml`; prior map: the map yaml; `dt` 0.02 s; LiDAR 0.27 m ahead |
//! | steering state | the applied steering on `/vesc/ackermann_cmd` |
//!
//! Outputs: the command on `/vesc/high_level/ackermann_cmd` (where `controller_manager`
//! publishes, behind the same mux), and telemetry for UR Pitwall at 10 Hz: `/behavior_strategy`
//! (mode-only state, planned path), `/planner/recovery/wpnts` (filter backup),
//! `/opponent_prediction/obstacles_pred` (predicted opponent), `/pitwall/ego_pred` (planned
//! roll-out), `/tracking/obstacles_raw` (its detections; `tracking_merger` passes them on),
//! `/pitwall/events` (filter interventions etc.) and `/pitwall/metrics` (JSON metrics).
//!
//! Parameters: `driver` (spec, default `next`; also `next+delay_id=false`, see `expand_spec`), `map_dir`, `map_yaml`, `dynamics`,
//! `ctrl_hz` (50), `drive_topic`.

use futures::executor::LocalPool;
use r2r::ackermann_msgs::msg::AckermannDriveStamped;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::LaserScan as LaserScanMsg;
use r2r::std_msgs::msg::{Header, String as StringMsg};
use r2r::ur_msgs::msg::{BehaviorStrategy, ObstacleArray, Prediction, PredictionArray, WpntArray};
use r2r::QosProfile;
use serde_json::Value;
use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::Duration;
use unicorn_core::msgs::{LaserScan, Odom};
use unicorn_core::{GlobalWaypoints, Wpnt};
use unicorn_nodes::node_util::{f64_or, on_msg, on_timer, str_or};
use unicorn_nodes::{convert, params_to_yaml, sensor_qos, spin, NodeResult};
use unicorn_sim::{GridMap, VehicleParams};
use unicorn_zoo::{Driver, DriverSpec, FrenetState, Obs, RefLine, RegistryError, SlotCtx};

/// As unicorn-bench's `runner::build_all`, without the learned and full-stack crates.
fn build_all(spec: &DriverSpec) -> Result<(Driver, Value), RegistryError> {
    if let Some(r) = unicorn_next::build(spec, build_all) {
        return r;
    }
    unicorn_zoo::build_driver(spec)
}

/// Quote-free spec form for launch arguments: `next+delay_id=false+margin=0.2` becomes
/// `next:{"delay_id":false,"margin":0.2}` (values are JSON literals, else strings). Specs
/// without `+` pass through unchanged.
fn expand_spec(s: &str) -> String {
    let mut parts = s.split('+');
    let name = parts.next().unwrap_or("").to_string();
    let mut obj = serde_json::Map::new();
    for kv in parts {
        if let Some((k, v)) = kv.split_once('=') {
            let val =
                serde_json::from_str::<Value>(v).unwrap_or_else(|_| Value::String(v.to_string()));
            obj.insert(k.to_string(), val);
        }
    }
    if obj.is_empty() {
        name
    } else {
        format!("{name}:{}", Value::Object(obj))
    }
}

struct Inputs {
    odom: Option<Odom>,
    scan: Option<LaserScan>,
    steer: f64,
}

fn xy_wpnts(v: &[[f64; 2]]) -> Vec<r2r::ur_msgs::msg::Wpnt> {
    v.iter()
        .map(|p| {
            convert::wpnts_to(&[Wpnt {
                x_m: p[0],
                y_m: p[1],
                ..Default::default()
            }])
            .remove(0)
        })
        .collect()
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "zoo_driver", "")?;
    let y = params_to_yaml(&node);
    let spec_s = str_or(&y, "driver", "next");
    let map_dir = PathBuf::from(str_or(&y, "map_dir", ""));
    let map_yaml = str_or(&y, "map_yaml", "");
    let dynamics = str_or(&y, "dynamics", "");
    let ctrl_hz = f64_or(&y, "ctrl_hz", 50.0);
    let drive_topic = str_or(&y, "drive_topic", "/vesc/high_level/ackermann_cmd");
    let log = node.logger().to_string();

    let gw = GlobalWaypoints::load(map_dir.join("global_waypoints.json"))
        .map_err(|e| format!("{}: {e}", map_dir.join("global_waypoints.json").display()))?;
    let refline = RefLine::new(gw.iqp).map_err(|e| format!("refline: {e}"))?;
    let vehicle: VehicleParams = serde_yaml::from_str(
        &std::fs::read_to_string(&dynamics).map_err(|e| format!("{dynamics}: {e}"))?,
    )
    .map_err(|e| format!("{dynamics}: {e}"))?;
    let map = GridMap::load(&map_yaml, Some(".png")).map_err(|e| format!("{map_yaml}: {e}"))?;
    let spec_s = expand_spec(&spec_s);
    let spec = DriverSpec::parse(&spec_s).map_err(|e| format!("driver {spec_s:?}: {e}"))?;
    let (mut driver, echo) = build_all(&spec).map_err(|e| format!("driver {spec_s:?}: {e}"))?;
    let track_name = map_dir
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    driver.reset(&SlotCtx {
        vehicle: &vehicle,
        refline: &refline,
        track_name: &track_name,
        dt: 1.0 / ctrl_hz,
        seed: 0,
        laser_x: 0.27,
        prior_map: Some(&map),
        track_dir: Some(&map_dir),
    });
    r2r::log_info!(
        &log,
        "[zoo_driver] {} ({echo}) on {track_name}, refline {:.1} m, {ctrl_hz} Hz",
        driver.name(),
        refline.length
    );
    if let Some(e) = driver.diagnostics().error {
        r2r::log_error!(&log, "[zoo_driver] driver setup error: {e}");
    }

    let q = QosProfile::default;
    let drive_pub = node.create_publisher::<AckermannDriveStamped>(&drive_topic, q())?;
    let bs_pub = node.create_publisher::<BehaviorStrategy>("/behavior_strategy", q())?;
    let rec_pub = node.create_publisher::<WpntArray>("/planner/recovery/wpnts", q())?;
    let pred_pub =
        node.create_publisher::<PredictionArray>("/opponent_prediction/obstacles_pred", q())?;
    let roll_pub = node.create_publisher::<WpntArray>("/pitwall/ego_pred", q())?;
    let det_pub = node.create_publisher::<ObstacleArray>("/tracking/obstacles_raw", q())?;
    let ev_pub = node.create_publisher::<StringMsg>("/pitwall/events", q().keep_last(50))?;
    let met_pub = node.create_publisher::<StringMsg>("/pitwall/metrics", q().keep_last(20))?;

    let inp = Rc::new(RefCell::new(Inputs {
        odom: None,
        scan: None,
        steer: 0.0,
    }));
    let pool = LocalPool::new();
    let sp = pool.spawner();
    let i2 = inp.clone();
    on_msg::<Odometry, _>(&mut node, &sp, "/car_state/odom", q(), move |m| {
        i2.borrow_mut().odom = Some(convert::odom_from(&m))
    })?;
    let i2 = inp.clone();
    on_msg::<LaserScanMsg, _>(&mut node, &sp, "/scan", sensor_qos(), move |m| {
        i2.borrow_mut().scan = Some(convert::scan_from(&m))
    })?;
    let i2 = inp.clone();
    on_msg::<AckermannDriveStamped, _>(&mut node, &sp, "/vesc/ackermann_cmd", q(), move |m| {
        i2.borrow_mut().steer = f64::from(m.drive.steering_angle);
    })?;

    let clock = Rc::new(RefCell::new(r2r::Clock::create(r2r::ClockType::RosTime)?));
    let mut tick: u64 = 0;
    on_timer(
        &mut node,
        &sp,
        Duration::from_secs_f64(1.0 / ctrl_hz),
        move || {
            let now = clock
                .borrow_mut()
                .get_now()
                .map_or(0.0, |d| d.as_secs_f64());
            let inp = inp.borrow();
            let (Some(odom), Some(scan)) = (inp.odom.as_ref(), inp.scan.as_ref()) else {
                return;
            };
            let (s, d) = refline.conv.get_frenet(odom.x, odom.y);
            let obs = Obs {
                stamp: now,
                odom,
                frenet: Some(FrenetState {
                    s,
                    d,
                    vs: odom.vx,
                    vd: odom.vy,
                }),
                scan,
                refline: &refline,
                obstacles: &[],
                steer: inp.steer,
                truth: &[],
            };
            let cmd = driver.act(&obs);
            let header = Header {
                stamp: convert::stamp_of(now),
                frame_id: "base_link".into(),
            };
            let mut msg = AckermannDriveStamped {
                header: header.clone(),
                ..Default::default()
            };
            msg.drive.speed = cmd.speed as f32;
            msg.drive.steering_angle = cmd.steering_angle as f32;
            let _ = drive_pub.publish(&msg);

            for (kind, text) in driver.take_events() {
                let m = match kind.as_str() {
                    "metrics" => {
                        // The node's own timing alongside the driver's metrics: how old the scan
                        // and the odometry were when this tick's `act` ran (live-only effects the
                        // bench does not have).
                        let mut v: Vec<(String, f32)> =
                            serde_json::from_str(&text).unwrap_or_default();
                        v.push(("scan_age_s".into(), (now - scan.stamp) as f32));
                        v.push(("odom_age_s".into(), (now - odom.stamp) as f32));
                        let _ = met_pub.publish(&StringMsg {
                            data: serde_json::to_string(&v).unwrap_or(text),
                        });
                        continue;
                    }
                    "stats" => continue,
                    // Filter interventions arrive as "safety filter: …" (UR Pitwall kind `filter`).
                    _ => text,
                };
                let _ = ev_pub.publish(&StringMsg { data: m });
            }

            tick += 1;
            if !tick.is_multiple_of(5) {
                return;
            }
            let map_header = Header {
                stamp: convert::stamp_of(now),
                frame_id: "map".into(),
            };
            if let Some(plan) = driver.plan() {
                let b = plan.behaviour.as_ref();
                // Mode only: "label|SF 3" -> "label|SF", so the state never carries numbers.
                let state = b.map_or(String::new(), |b| {
                    b.state.split_whitespace().next().unwrap_or("").to_string()
                });
                let _ = bs_pub.publish(&BehaviorStrategy {
                    header: map_header.clone(),
                    local_wpnts: convert::wpnts_to(&plan.wpnts),
                    state,
                    ..Default::default()
                });
                let rec = b.map(|b| xy_wpnts(&b.recovery)).unwrap_or_default();
                let _ = rec_pub.publish(&WpntArray {
                    header: map_header.clone(),
                    wpnts: rec,
                });
                let preds = b
                    .map(|b| {
                        b.pred
                            .iter()
                            .map(|p| Prediction {
                                pred_x: p[0],
                                pred_y: p[1],
                                ..Default::default()
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                let _ = pred_pub.publish(&PredictionArray {
                    header: map_header.clone(),
                    id: 0,
                    dt: 0.0,
                    predictions: preds,
                });
            }
            let roll = xy_wpnts(&driver.diagnostics().predicted);
            let _ = roll_pub.publish(&WpntArray {
                header: map_header.clone(),
                wpnts: roll,
            });
            let _ = det_pub.publish(&ObstacleArray {
                header: map_header,
                obstacles: convert::obstacles_to(driver.detections()),
                ..Default::default()
            });
        },
    )?;
    spin(node, pool)
}
