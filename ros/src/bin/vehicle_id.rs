//! UNICORN Racing: vehicle model while driving (2026-12-08). The estimators of team/crates/unicorn-vehid (the `vehid`
//! bag tool) run on a sliding window of the live topics, so the car measures its own body slip (left / right /
//! offset), steering gain per speed and right/left, steering delay and achieved accelerations as it drives.
//!
//! In : `/car_state/odom` (pose), `/imu/data` (yaw rate), `/vesc/odom` (wheel speed), `/ff/debug` (ff's commands).
//! Out: `/vehid/estimate` (std_msgs/String JSON, every `period` s): the values with their ff_controller.yaml names,
//!      sample counts and what was applied.
//! Applies (param `apply`, default true; 2026-12-08, tested with taped tyres): ff_controller's `slip_per_ay`,
//! `slip_right` and `g_right`, through its set_parameters service. A value moves only when the last three estimates
//! agree (spread <= 0.003 for slip, <= 0.05 for g_right) and that turn direction had enough samples, by `apply_gain`
//! (0.3) of the way to their median per update, inside slip 0.005-0.06 and g_right 0.5-1.0. Not applied: the slip
//! offset (laser TF / toe, fixed), the steering delay (hardware), the gain table (ff learns its own multiplier).
//! Parameters: `window` [s] (default 60: about six laps of map_1207_1629), `period` [s] (default 5), `apply`,
//! `apply_gain`, `ff_node` (default /ff_controller).
//! Slip and accelerations come from the pose: only as good as the localization (see unicorn-vehid).

use futures::executor::LocalPool;
use futures::future::{select, Either};
use futures::task::LocalSpawnExt;
use futures::StreamExt;
use r2r::rcl_interfaces::msg::{Parameter, ParameterValue as PValue};
use r2r::rcl_interfaces::srv::{GetParameters, SetParameters};
use r2r::Client;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::Imu;
use r2r::std_msgs::msg::{Float64MultiArray, String as StringMsg};
use r2r::QosProfile;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use unicorn_nodes::node_util::{f64_or, on_msg, on_timer};
use unicorn_nodes::tools::delay;
use unicorn_nodes::{params_to_yaml, sensor_qos, spin, NodeResult};
use unicorn_vehid::{analyse, Series};

fn now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

fn yaw_of(q: &r2r::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

#[derive(Default)]
struct Buf {
    odom: VecDeque<[f64; 5]>,
    imu: VecDeque<[f64; 2]>,
    wheel: VecDeque<[f64; 2]>,
    ff: VecDeque<[f64; 11]>,
}

/// slip_per_ay, slip_right, g_right
const NAMES: [&str; 3] = ["slip_per_ay", "slip_right", "g_right"];
const LO: [f64; 3] = [0.005, 0.005, 0.5];
const HI: [f64; 3] = [0.06, 0.06, 1.0];
const TOL: [f64; 3] = [0.003, 0.003, 0.05];
const MIN_STEP: [f64; 3] = [0.0005, 0.0005, 0.005];

#[derive(Default)]
struct Apply {
    /// ff's current values (None until read)
    cur: Option<[f64; 3]>,
    /// last estimates, NaN where that one had too few samples
    hist: VecDeque<[f64; 3]>,
    busy: bool,
    applied: u32,
}

async fn timed<F: std::future::Future + Unpin>(f: F, secs: f64) -> Option<F::Output> {
    match select(f, Box::pin(delay(Duration::from_secs_f64(secs)))).await {
        Either::Left((r, _)) => Some(r),
        Either::Right(_) => None,
    }
}

async fn get_ff(get: &Client<GetParameters::Service>) -> Option<[f64; 3]> {
    timed(Box::pin(r2r::Node::is_available(get).ok()?), 2.0).await?.ok()?;
    let req = GetParameters::Request { names: NAMES.iter().map(ToString::to_string).collect() };
    let res = timed(Box::pin(get.request(&req).ok()?), 2.0).await?.ok()?;
    if res.values.len() != 3 || res.values.iter().any(|v| v.type_ != 3) {
        return None;
    }
    Some([res.values[0].double_value, res.values[1].double_value, res.values[2].double_value])
}

async fn set_ff(set: &Client<SetParameters::Service>, vals: &[(usize, f64)]) -> bool {
    let parameters = vals
        .iter()
        .map(|&(i, v)| Parameter { name: NAMES[i].into(), value: PValue { type_: 3, double_value: v, ..Default::default() } })
        .collect();
    let Ok(fut) = set.request(&SetParameters::Request { parameters }) else { return false };
    matches!(timed(Box::pin(fut), 2.0).await, Some(Ok(r)) if r.results.iter().all(|x| x.successful))
}

fn trim<T>(q: &mut VecDeque<T>, t_of: impl Fn(&T) -> f64, t_min: f64) {
    while q.front().is_some_and(|x| t_of(x) < t_min) {
        q.pop_front();
    }
}

fn main() -> NodeResult {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "vehicle_id", "")?;
    let y = params_to_yaml(&node);
    let window = f64_or(&y, "window", 60.0);
    let period = f64_or(&y, "period", 5.0);
    let apply = y.get("apply").and_then(serde_yaml::Value::as_bool).unwrap_or(true);
    let apply_on = Rc::new(Cell::new(apply));
    let gain = f64_or(&y, "apply_gain", 0.3).clamp(0.0, 1.0);
    let ff = y.get("ff_node").and_then(serde_yaml::Value::as_str).unwrap_or("/ff_controller").to_string();
    let logger = node.logger().to_string();
    let pool = LocalPool::new();
    let sp = pool.spawner();
    // live `apply` (ros2 param set /vehicle_id apply false): the node serves its parameters
    let (handler, mut changes) = node.make_parameter_handler()?;
    sp.spawn_local(handler)?;
    {
        let (on, lg) = (apply_on.clone(), logger.clone());
        sp.spawn_local(async move {
            while let Some((name, value)) = changes.next().await {
                if name == "apply" {
                    if let r2r::ParameterValue::Bool(b) = value {
                        on.set(b);
                        r2r::log_info!(&lg, "apply {b}");
                    }
                }
            }
        })?;
    }
    let buf = Rc::new(RefCell::new(Buf::default()));
    let qos = || QosProfile::default().keep_last(200);
    {
        let b = buf.clone();
        on_msg::<Odometry, _>(&mut node, &sp, "/car_state/odom", qos(), move |m| {
            let p = &m.pose.pose;
            b.borrow_mut().odom.push_back([now(), p.position.x, p.position.y, yaw_of(&p.orientation), m.twist.twist.linear.x]);
        })?;
    }
    {
        let b = buf.clone();
        on_msg::<Imu, _>(&mut node, &sp, "/imu/data", sensor_qos(), move |m| {
            b.borrow_mut().imu.push_back([now(), m.angular_velocity.z]);
        })?;
    }
    {
        let b = buf.clone();
        on_msg::<Odometry, _>(&mut node, &sp, "/vesc/odom", sensor_qos(), move |m| {
            b.borrow_mut().wheel.push_back([now(), m.twist.twist.linear.x]);
        })?;
    }
    {
        let b = buf.clone();
        on_msg::<Float64MultiArray, _>(&mut node, &sp, "/ff/debug", qos(), move |m| {
            if m.data.len() >= 10 {
                let mut r = [0.0; 11];
                r[0] = now();
                r[1..].copy_from_slice(&m.data[..10]);
                b.borrow_mut().ff.push_back(r);
            }
        })?;
    }
    let out = node.create_publisher::<StringMsg>("/vehid/estimate", QosProfile::default().keep_last(1))?;
    let get = Rc::new(node.create_client::<GetParameters::Service>(&format!("{ff}/get_parameters"), QosProfile::default())?);
    let set = Rc::new(node.create_client::<SetParameters::Service>(&format!("{ff}/set_parameters"), QosProfile::default())?);
    let st = Rc::new(RefCell::new(Apply::default()));
    r2r::log_info!(&logger, "vehicle_id: window {window} s, every {period} s, apply {apply} (gain {gain}) to {ff}");
    let b = buf.clone();
    let sp2 = sp.clone();
    let mut ticks = 0u64;
    on_timer(&mut node, &sp, Duration::from_secs_f64(period), move || {
        ticks += 1;
        // (re)read ff's values: at the start, after a failed write and every minute (ff may have been restarted)
        {
            let need = { let a = st.borrow(); !a.busy && (a.cur.is_none() || ticks % (60.0 / period).max(1.0) as u64 == 0) };
            if need {
                st.borrow_mut().busy = true;
                let (st, get) = (st.clone(), get.clone());
                let _ = sp2.spawn_local(async move {
                    let v = get_ff(&get).await;
                    let mut a = st.borrow_mut();
                    if v.is_some() {
                        a.cur = v;
                    }
                    a.busy = false;
                });
            }
        }
        let t_min = now() - window;
        let s = {
            let mut g = b.borrow_mut();
            trim(&mut g.odom, |x| x[0], t_min);
            trim(&mut g.imu, |x| x[0], t_min);
            trim(&mut g.wheel, |x| x[0], t_min);
            trim(&mut g.ff, |x| x[0], t_min);
            Series {
                odom: g.odom.iter().copied().collect(),
                imu: g.imu.iter().copied().collect(),
                wheel: g.wheel.iter().copied().collect(),
                ff: g.ff.iter().copied().collect(),
            }
        };
        if s.odom.len() < 500 {
            return;
        }
        let t0 = Instant::now();
        let r = analyse(&s);
        let moving = r.slip_n.0 + r.slip_n.1;
        if moving < 300.0 {
            return; // standing or crawling: nothing to learn, keep the last estimate on the topic
        }
        // ---- apply
        let est = [
            r.slip.filter(|_| r.slip_n.0 > 800.0).map_or(f64::NAN, |x| x.k_left),
            r.slip.filter(|_| r.slip_n.1 > 300.0).map_or(f64::NAN, |x| x.k_right),
            r.g_right.filter(|x| x.1 > 150).map_or(f64::NAN, |x| x.0),
        ];
        let mut plan: Vec<(usize, f64)> = vec![];
        let (cur, applied) = {
            let mut a = st.borrow_mut();
            a.hist.push_back(est);
            while a.hist.len() > 3 {
                a.hist.pop_front();
            }
            if let (true, Some(cur), false, 3) = (apply_on.get(), a.cur, a.busy, a.hist.len()) {
                for i in 0..3 {
                    let mut v: Vec<f64> = a.hist.iter().map(|h| h[i]).collect();
                    if v.iter().any(|x| !x.is_finite()) {
                        continue;
                    }
                    v.sort_by(f64::total_cmp);
                    if v[2] - v[0] > TOL[i] {
                        continue;
                    }
                    let new = (cur[i] + gain * (v[1] - cur[i])).clamp(LO[i], HI[i]);
                    if (new - cur[i]).abs() >= MIN_STEP[i] {
                        plan.push((i, new));
                    }
                }
            }
            (a.cur, a.applied)
        };
        if !plan.is_empty() {
            st.borrow_mut().busy = true;
            let (st, set, lg) = (st.clone(), set.clone(), logger.clone());
            let _ = sp2.spawn_local(async move {
                let ok = set_ff(&set, &plan).await;
                let mut a = st.borrow_mut();
                if ok {
                    if let Some(c) = a.cur.as_mut() {
                        for &(i, v) in &plan {
                            c[i] = v;
                        }
                    }
                    a.applied += 1;
                    let txt: Vec<String> = plan.iter().map(|&(i, v)| format!("{} {:.4}", NAMES[i], v)).collect();
                    r2r::log_info!(&lg, "applied to ff: {}", txt.join(", "));
                } else {
                    a.cur = None; // read again before the next write
                    r2r::log_warn!(&lg, "ff did not take the new values (not running?)");
                }
                a.busy = false;
            });
        }
        let j = serde_json::json!({
            "apply": apply_on.get(), "ff_now": cur.map(|c| serde_json::json!({"slip_per_ay": c[0], "slip_right": c[1], "g_right": c[2]})),
            "applied_updates": applied,
            "window_s": window, "driving_s": r.seconds,
            "slip_offset_deg": r.slip.map(|x| x.beta0.to_degrees()), "slip_per_ay": r.slip.map(|x| x.k_left),
            "slip_right": r.slip.map(|x| x.k_right), "slip_samples": [r.slip_n.0, r.slip_n.1],
            "g_table": r.g_left.iter().filter(|x| x.1 > 30).map(|&(v, n, g)| serde_json::json!({"v": v, "n": n, "g": g})).collect::<Vec<_>>(),
            "g_right": r.g_right.map(|x| x.0), "g_right_samples": r.g_right.map(|x| x.1),
            "steer_delay_s": r.delay.map(|x| x.0 + x.1),
            "accel_p99": r.accel.map(|x| x.0), "decel_p1": r.accel.map(|x| x.1),
            "wheel_over_true_accel": r.accel.map(|x| x.2),
            "compute_ms": t0.elapsed().as_secs_f64() * 1e3,
        });
        let _ = out.publish(&StringMsg { data: j.to_string() });
        if let Some(x) = r.slip {
            r2r::log_info!(&logger, "slip L {:.4} R {:.4} off {:+.2} deg | g_right {} | delay {} s",
                x.k_left, x.k_right, x.beta0.to_degrees(),
                r.g_right.map_or("-".into(), |g| format!("{:.2}", g.0)),
                r.delay.map_or("-".into(), |d| format!("{:.2}", d.0 + d.1)));
        }
    })?;
    spin(node, pool)
}
