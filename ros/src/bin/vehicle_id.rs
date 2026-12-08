//! UNICORN Racing: vehicle model while driving (2026-12-08). The estimators of team/crates/unicorn-vehid (the `vehid`
//! bag tool) run on a sliding window of the live topics, so the car measures its own body slip (left / right /
//! offset), steering gain per speed and right/left, steering delay and achieved accelerations as it drives.
//!
//! In : `/car_state/odom` (pose), `/imu/data` (yaw rate), `/vesc/odom` (wheel speed), `/ff/debug` (ff's commands).
//! Out: `/vehid/estimate` (std_msgs/String JSON, every `period` s): the values with their ff_controller.yaml names and
//!      sample counts. Nothing is written to the controller yet: compare, then set the values by hand
//!      (`ros2 param set /ff_controller slip_right ...`) until the estimates have proven stable.
//! Parameters: `window` [s] (default 60: about six laps of map_1207_1629), `period` [s] (default 5).
//! Slip and accelerations come from the pose: only as good as the localization (see unicorn-vehid).

use futures::executor::LocalPool;
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::Imu;
use r2r::std_msgs::msg::{Float64MultiArray, String as StringMsg};
use r2r::QosProfile;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use unicorn_nodes::node_util::{f64_or, on_msg, on_timer};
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
    let logger = node.logger().to_string();
    let pool = LocalPool::new();
    let sp = pool.spawner();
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
    let b = buf.clone();
    on_timer(&mut node, &sp, Duration::from_secs_f64(period), move || {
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
        let j = serde_json::json!({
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
