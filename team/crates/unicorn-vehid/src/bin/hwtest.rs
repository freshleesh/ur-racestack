//! Hardware comparison test (경동홀 2026-12-15): one bag -> the numbers of the test sheet.
//!
//!     cargo run --release -p unicorn-vehid --bin hwtest -- <bag> <what> [options]
//!
//! Cars without /imu/data (70.11) use the VESC IMU /vesc/sensors/imu, rotated by --imu-yaw <deg> (70.11: 90) unless
//! /tf_static has base_link -> vesc_imu_rot -> vesc_imu; cars without the arbiter (70.11) take the servo steps from
//! /vesc/sensors/servo_position_command and the throttle / brake phases from the speed command vs the wheel speed.
//!
//! what:
//!   rates    topic rates and jitter (lidar, IMU, pose, VESC, commands), scan stamp age
//!   (RC / manual driving: the steps are taken from the servo output in /vesc/arbiter/state, lateral from the IMU;
//!   no localization needed for steer, accel, lateral --imu, rates, health)
//!   steer    steering step delay: each step of the steering command (|step| >= --min-step 0.05 rad, command steady
//!            0.3 s before and 0.6 s after) -> dead time until the IMU yaw rate moves 10 % of its change, and the
//!            63 % time; also when the servo command (/vesc/commands/servo/position) followed. mean ± std
//!   accel    longitudinal: IMU a_x in base_link (50 ms mean) max / min, from the wheel speed too; current, voltage
//!   runs     each straight run (wheel speed > 0.3 m/s): peak a_x up / down, top speed, current plateau (VESC current
//!            limit), duty cycle (battery), RC throttle range, erpm
//!   lateral  circle runs: per 1 s window v (pose), yaw rate, a_y = v·r, R = v / r; per speed plateau of the command;
//!            the slip point = R grows more than --slip 15 % over the slowest plateau's R (--radius R to use instead)
//!   laps     lap times from /car_state/odom (start line where the car first drives), mean ± std (first lap left out)
//!   latency  command age: /vesc/ackermann_cmd log time minus the newest /scan stamp and /car_state/odom stamp; loop
//!            period of the command
//!   odom     straight runs (|yaw rate| < 0.05 rad/s, >= 3 m): wheel distance / pose distance
//!   health   battery voltage (start, min under load, end), motor current peaks, FET / motor temperature
//!   all      everything above

use std::path::Path;
use unicorn_vehid::bag::{self, Cdr};

#[derive(Default)]
struct D {
    // (log time, ...) in log-time order
    cmd: Vec<(f64, f64, f64)>,  // /vesc/ackermann_cmd: steering, speed
    hcmd: Vec<(f64, f64, f64)>, // /vesc/high_level/ackermann_cmd
    servo: Vec<(f64, f64)>,
    imu: Vec<(f64, [f64; 3], [f64; 3])>, // stamp-free: log time, angular velocity, linear acceleration (IMU frame)
    pose: Vec<(f64, f64, [f64; 3])>,     // log time, header stamp, x y yaw
    wheel: Vec<(f64, f64)>,
    core: Vec<(f64, [f64; 7])>, // temp_fet, temp_motor, current_motor, current_input, voltage_input, duty_cycle, erpm
    scan: Vec<(f64, f64)>,      // log time, header stamp
    arb: Vec<(f64, i16, f64)>,  // /vesc/arbiter/state: log time, mode (1 manual, 2 auto here), servo output (0..1)
    rc: Vec<(f64, f64, f64)>,   // /vesc/arbiter/state: log time, rc steer, rc throttle (-1..1)
    rates: std::collections::BTreeMap<String, Vec<f64>>,
    rot: Option<[[f64; 3]; 3]>, // base <- imu
    vimu: Vec<(f64, [f64; 3], [f64; 3])>, // /vesc/sensors/imu (used when there is no /imu/data)
    servo_cmd: Vec<(f64, f64)>,          // /vesc/sensors/servo_position_command (used when there is no arbiter)
    tf_vimu: [Option<[[f64; 3]; 3]>; 2], // base_link -> vesc_imu_rot, vesc_imu_rot -> vesc_imu
}

fn mm(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

fn quat_mat(q: [f64; 4]) -> [[f64; 3]; 3] {
    let [x, y, z, w] = q;
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

fn mv(r: &[[f64; 3]; 3], v: &[f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2])
}

fn read(bag_path: &Path) -> D {
    let mut d = D::default();
    let watch = ["/scan", "/imu/data", "/imu/data_raw", "/car_state/odom", "/vesc/odom", "/vesc/sensors/core", "/vesc/ackermann_cmd", "/vesc/high_level/ackermann_cmd", "/vesc/commands/servo/position", "/vesc/commands/motor/speed", "/tf_static", "/ff/debug", "/behavior_strategy", "/vesc/arbiter/state", "/vesc/sensors/imu", "/vesc/sensors/servo_position_command"];
    bag::for_each(bag_path, &watch, |tp, t, m| {
        d.rates.entry(tp.to_string()).or_default().push(t);
        let Some(mut c) = Cdr::new(m) else { return };
        let f32v = |c: &mut Cdr| c.take(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())));
        match tp {
            "/tf_static" => {
                let n = c.u32().unwrap_or(0);
                for _ in 0..n {
                    let (Some(_), Some(_), Some(p), Some(ch)) = (c.i32(), c.u32(), c.str(), c.str()) else { return };
                    let (Some(_), Some(q)) = (c.f64s(3), c.f64s(4)) else { return };
                    let r = quat_mat([q[0], q[1], q[2], q[3]]);
                    match (p.as_str(), ch.as_str()) {
                        ("base_link", "imu_link") => d.rot = Some(r),
                        ("base_link", "vesc_imu_rot") => d.tf_vimu[0] = Some(r),
                        ("vesc_imu_rot", "vesc_imu") => d.tf_vimu[1] = Some(r),
                        _ => {}
                    }
                }
            }
            "/scan" => {
                if let Some(s) = c.header() {
                    d.scan.push((t, s));
                }
            }
            "/imu/data" | "/vesc/sensors/imu" => {
                c.header();
                c.f64s(13);
                let (Some(w), _, Some(a)) = (c.f64s(3), c.f64s(9), c.f64s(3)) else { return };
                let v = (t, [w[0], w[1], w[2]], [a[0], a[1], a[2]]);
                if tp == "/imu/data" { d.imu.push(v) } else { d.vimu.push(v) }
            }
            "/vesc/sensors/servo_position_command" => {
                if let Some(v) = c.f64s(1) {
                    d.servo_cmd.push((t, v[0]));
                }
            }
            "/car_state/odom" | "/vesc/odom" => {
                let Some(st) = c.header() else { return };
                c.string();
                let Some(q) = c.f64s(7) else { return };
                c.f64s(36);
                let Some(tw) = c.f64s(1) else { return };
                if tp == "/vesc/odom" {
                    d.wheel.push((t, tw[0]));
                } else {
                    let yaw = (2.0 * (q[6] * q[5] + q[3] * q[4])).atan2(1.0 - 2.0 * (q[4] * q[4] + q[5] * q[5]));
                    d.pose.push((t, st, [q[0], q[1], yaw]));
                }
            }
            "/vesc/sensors/core" => {
                c.header();
                if let Some(v) = c.f64s(11) {
                    d.core.push((t, [v[0], v[1], v[2], v[3], v[8], v[6], v[7]]));
                }
            }
            "/vesc/ackermann_cmd" | "/vesc/high_level/ackermann_cmd" => {
                c.header();
                let (Some(st), _, Some(sp)) = (f32v(&mut c), f32v(&mut c), f32v(&mut c)) else { return };
                if tp == "/vesc/ackermann_cmd" {
                    d.cmd.push((t, st, sp));
                } else {
                    d.hcmd.push((t, st, sp));
                }
            }
            "/vesc/arbiter/state" => {
                c.layout();
                let n = c.u32().unwrap_or(0) as usize;
                let v: Vec<i16> = (0..n).filter_map(|_| c.i16()).collect();
                if v.len() >= 2 {
                    d.arb.push((t, v[0], f64::from(v[1]) / 1000.0));
                }
                if v.len() >= 4 {
                    d.rc.push((t, f64::from(v[2]) / 1000.0, f64::from(v[3]) / 1000.0));
                }
            }
            "/vesc/commands/servo/position" => {
                if let Some(v) = c.f64s(1) {
                    d.servo.push((t, v[0]));
                }
            }
            _ => {}
        }
    })
    .unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    for v in d.rates.values_mut() {
        v.sort_by(f64::total_cmp);
    }
    if d.imu.is_empty() && !d.vimu.is_empty() {
        d.imu = std::mem::take(&mut d.vimu);
        if let [Some(a), Some(b)] = d.tf_vimu {
            d.rot = Some(mm(&a, &b));
        }
    }
    if d.arb.is_empty() && !d.servo_cmd.is_empty() {
        d.arb = d.servo_cmd.iter().map(|&(t, v)| (t, 0, v)).collect();
    }
    // no RC channels: throttle / brake phases from the speed command against the wheel speed (VESC speed control)
    if d.rc.is_empty() && !d.cmd.is_empty() && !d.wheel.is_empty() {
        let w = &d.wheel;
        d.rc = d
            .cmd
            .iter()
            .map(|&(t, st, sp)| {
                let i = w.partition_point(|x| x.0 <= t);
                let v = if i == 0 { 0.0 } else { w[i - 1].1 };
                (t, st, ((sp - v) / 1.0).clamp(-1.0, 1.0))
            })
            .collect();
    }
    d
}

fn mean_std(v: &[f64]) -> (f64, f64) {
    let n = v.len() as f64;
    if v.is_empty() {
        return (f64::NAN, f64::NAN);
    }
    let m = v.iter().sum::<f64>() / n;
    let s = if v.len() > 1 { (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (n - 1.0)).sqrt() } else { 0.0 };
    (m, s)
}

fn pct(v: &[f64], q: f64) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s.get(((s.len().max(1) - 1) as f64 * q).round() as usize).copied().unwrap_or(f64::NAN)
}

/// Yaw rate about base z and a_x along base x, per IMU sample.
fn base_imu(d: &D) -> Vec<(f64, f64, f64)> {
    let r = d.rot.unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    d.imu.iter().map(|(t, w, a)| (*t, mv(&r, w)[2], mv(&r, a)[0])).collect()
}

fn rates(d: &D) {
    println!("== rates (log time)");
    for (tp, ts) in &d.rates {
        if ts.len() < 3 {
            println!("  {tp:36} {} msgs", ts.len());
            continue;
        }
        let dt: Vec<f64> = ts.windows(2).map(|w| w[1] - w[0]).collect();
        let hz = (ts.len() - 1) as f64 / (ts[ts.len() - 1] - ts[0]);
        println!("  {tp:36} {hz:7.1} Hz   interval p50 {:5.1} p99 {:6.1} max {:6.1} ms", 1e3 * pct(&dt, 0.5), 1e3 * pct(&dt, 0.99), 1e3 * pct(&dt, 1.0));
    }
    if !d.scan.is_empty() {
        let age: Vec<f64> = d.scan.iter().map(|(t, s)| t - s).collect();
        println!("  /scan stamp -> recorded: p50 {:.1} p99 {:.1} ms (same clock)", 1e3 * pct(&age, 0.5), 1e3 * pct(&age, 0.99));
    }
}

fn steer(d: &D, min_step: f64) {
    println!("== steering step delay");
    let cmd = if !d.cmd.is_empty() { &d.cmd } else { &d.hcmd };
    let imu = base_imu(d);
    if cmd.len() < 10 || imu.len() < 10 {
        println!("  no /vesc/ackermann_cmd or /imu/data");
        return;
    }
    let steady = |t0: f64, t1: f64, val: f64| cmd.iter().filter(|c| c.0 >= t0 && c.0 <= t1).all(|c| (c.1 - val).abs() < 0.01);
    let w_mean = |t0: f64, t1: f64| {
        let v: Vec<f64> = imu.iter().filter(|x| x.0 >= t0 && x.0 <= t1).map(|x| x.1).collect();
        mean_std(&v)
    };
    let (mut dead, mut t63, mut servo_lag) = (vec![], vec![], vec![]);
    let mut last_t = f64::NEG_INFINITY;
    for i in 1..cmd.len() {
        let (t, st, sp) = cmd[i];
        let prev = cmd[i - 1].1;
        if (st - prev).abs() < min_step || t - last_t < 0.9 {
            continue;
        }
        if !steady(t - 0.3, t - 1e-6, prev) || !steady(t, t + 0.6, st) {
            continue;
        }
        let (w0, s0) = w_mean(t - 0.3, t);
        let (wf, _) = w_mean(t + 0.4, t + 0.8);
        let dw = wf - w0;
        if dw.abs() < (3.0 * s0).max(0.05) {
            println!("  t {:7.2}: step {prev:+.2} -> {st:+.2} rad at {sp:.1} m/s: yaw rate barely changed ({dw:+.3} rad/s) - car standing?", t - d.cmd[0].0);
            continue;
        }
        let cross = |frac: f64| imu.iter().filter(|x| x.0 >= t && x.0 <= t + 0.8).find(|x| (x.1 - w0) / dw >= frac).map(|x| x.0 - t);
        let (Some(a), Some(b)) = (cross(0.1), cross(0.63)) else { continue };
        let sv = d.servo.iter().find(|s| s.0 >= t - 0.02 && d.servo.iter().any(|p| p.0 < s.0 && (s.1 - p.1).abs() > 0.01 && s.0 - p.0 < 0.1)).map(|s| s.0 - t);
        println!(
            "  t {:7.2}: steer {prev:+.2} -> {st:+.2} rad at {sp:.1} m/s: yaw rate {w0:+.2} -> {wf:+.2} rad/s, dead time {:.0} ms, 63 % at {:.0} ms{}",
            t - d.cmd[0].0,
            a * 1e3,
            b * 1e3,
            sv.map_or(String::new(), |s| format!(", servo cmd +{:.0} ms", s * 1e3))
        );
        dead.push(a * 1e3);
        t63.push(b * 1e3);
        if let Some(s) = sv {
            servo_lag.push(s * 1e3);
        }
        last_t = t;
    }
    let ((dm, ds), (tm, ts)) = (mean_std(&dead), mean_std(&t63));
    println!("  => {} steps: dead time {dm:.0} ± {ds:.0} ms, 63 % time {tm:.0} ± {ts:.0} ms (command -> IMU yaw rate)", dead.len());
    if !servo_lag.is_empty() {
        let (m, s) = mean_std(&servo_lag);
        println!("     of which command -> servo command {m:.0} ± {s:.0} ms (drive gate + ackermann_to_vesc)");
    }
}

/// Steering steps on the servo output the VESC reports (/vesc/arbiter/state): RC (manual) and scripted (auto) alike.
/// A step: the servo moves >= `min_step` within 60 ms, steady (±0.015) 0.3 s before and 0.6 s after. Time zero = the
/// first report of the move; the report's own USB latency is in the result (the same on both cars with the same VESC).
fn steer_servo(d: &D, min_step: f64) {
    println!("== steering step delay, from the servo output (/vesc/arbiter/state)");
    let imu = base_imu(d);
    let a = &d.arb;
    if a.len() < 10 || imu.len() < 10 {
        println!("  no /vesc/arbiter/state or /imu/data");
        return;
    }
    let speed_at = |t: f64| -> f64 {
        let i = d.wheel.partition_point(|x| x.0 <= t);
        if i == 0 { 0.0 } else { d.wheel[i - 1].1 }
    };
    let steady = |t0: f64, t1: f64| -> Option<f64> {
        let v: Vec<f64> = a.iter().filter(|x| x.0 >= t0 && x.0 <= t1).map(|x| x.2).collect();
        if v.len() < 3 {
            return None;
        }
        let (lo, hi) = (v.iter().copied().fold(f64::INFINITY, f64::min), v.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        (hi - lo <= 0.03).then(|| 0.5 * (lo + hi))
    };
    let w_mean = |t0: f64, t1: f64| {
        let v: Vec<f64> = imu.iter().filter(|x| x.0 >= t0 && x.0 <= t1).map(|x| x.1).collect();
        mean_std(&v)
    };
    let (mut dead, mut t63) = (vec![], vec![]);
    let mut next_ok = f64::NEG_INFINITY;
    let t_first = a[0].0;
    for i in 1..a.len() {
        let t = a[i].0;
        if t < next_ok || (a[i].2 - a[i - 1].2).abs() < 0.005 {
            continue;
        }
        // the move: from the last steady value before t to where it settles within 60 ms
        let Some(s0) = steady(t - 0.3, t - 1e-6) else { continue };
        let Some(j) = (i..a.len()).find(|&j| a[j].0 > t + 0.06) else { break };
        let Some(s1) = steady(a[j].0, a[j].0 + 0.6) else { continue };
        if (s1 - s0).abs() < min_step {
            continue;
        }
        next_ok = t + 0.9;
        let v = speed_at(t);
        let (w0, sd0) = w_mean(t - 0.3, t);
        let (wf, _) = w_mean(t + 0.4, t + 0.8);
        let dw = wf - w0;
        if dw.abs() < (3.0 * sd0).max(0.05) || v.abs() < 0.3 {
            println!("  t {:7.2}: servo {s0:.3} -> {s1:.3} at {v:.1} m/s: yaw rate barely changed ({dw:+.3} rad/s) - standing / too slow?", t - t_first);
            continue;
        }
        let cross = |frac: f64| imu.iter().filter(|x| x.0 >= t && x.0 <= t + 0.8).find(|x| (x.1 - w0) / dw >= frac).map(|x| x.0 - t);
        let (Some(da), Some(db)) = (cross(0.1), cross(0.63)) else { continue };
        let mode = a[i].1;
        println!(
            "  t {:7.2}: servo {s0:.3} -> {s1:.3} ({}) at {v:.1} m/s: yaw rate {w0:+.2} -> {wf:+.2} rad/s, dead time {:.0} ms, 63 % at {:.0} ms",
            t - t_first,
            match mode { 1 => "manual", 2 => "auto", 0 => "servo cmd", _ => "mode ?" },
            da * 1e3,
            db * 1e3
        );
        dead.push(da * 1e3);
        t63.push(db * 1e3);
    }
    let ((dm, ds), (tm, ts)) = (mean_std(&dead), mean_std(&t63));
    println!("  => {} steps: dead time {dm:.0} ± {ds:.0} ms, 63 % time {tm:.0} ± {ts:.0} ms (servo output report -> IMU yaw rate)", dead.len());
}

/// Lateral acceleration without the pose: IMU a_y (base_link) and yaw rate, wheel speed, per 1 s window of steady
/// steering (servo output ±0.015) while turning.
fn lateral_imu(d: &D) {
    println!("== lateral acceleration from the IMU (no localization needed)");
    let r = d.rot.unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let imu: Vec<(f64, f64, f64)> = d.imu.iter().map(|(t, w, a)| (*t, mv(&r, w)[2], mv(&r, a)[1])).collect();
    if imu.len() < 100 {
        println!("  no /imu/data");
        return;
    }
    let (t_start, t_end) = (imu[0].0, imu[imu.len() - 1].0);
    let mut rows = vec![];
    let mut t0 = t_start;
    while t0 + 1.0 <= t_end {
        let w: Vec<&(f64, f64, f64)> = imu.iter().filter(|x| x.0 >= t0 && x.0 < t0 + 1.0).collect();
        let (yr, yrs) = mean_std(&w.iter().map(|x| x.1).collect::<Vec<_>>());
        let (ay, _) = mean_std(&w.iter().map(|x| x.2).collect::<Vec<_>>());
        let v: Vec<f64> = d.wheel.iter().filter(|x| x.0 >= t0 && x.0 < t0 + 1.0).map(|x| x.1).collect();
        let sv: Vec<f64> = d.arb.iter().filter(|x| x.0 >= t0 && x.0 < t0 + 1.0).map(|x| x.2).collect();
        let steady_servo = sv.is_empty() || sv.iter().copied().fold(f64::NEG_INFINITY, f64::max) - sv.iter().copied().fold(f64::INFINITY, f64::min) <= 0.03;
        let (vw, _) = mean_std(&v);
        if yr.abs() > 0.3 && yrs < 0.25 * yr.abs() && steady_servo && vw > 0.3 {
            rows.push((t0 - t_start, vw, yr, ay, mean_std(&sv).0));
        }
        t0 += 0.5;
    }
    if rows.is_empty() {
        println!("  no steady turning window (yaw rate > 0.3 rad/s steady for 1 s, steady servo)");
        return;
    }
    for (t, v, yr, ay, sv) in &rows {
        println!("  t {t:6.1} s: servo {sv:.3}, wheel {v:.2} m/s, yaw rate {yr:+.2} rad/s, IMU a_y {ay:+.2} m/s^2 (wheel·r {:+.2})", v * yr);
    }
    let best = rows.iter().map(|r| r.3.abs()).fold(0.0, f64::max);
    println!("  => highest a_y held for 1 s (IMU): {best:.2} m/s^2. Sliding shows as a_y no longer rising while the speed");
    println!("     rises, and wheel·r above a_y (the wheels turn faster than the car moves).");
}

/// Straight-line runs (wheel speed above 0.3 m/s), one line each: peak acceleration / deceleration (IMU, 200 ms
/// mean), top speed, and what limited it: motor current flat at its peak (VESC current limit), duty cycle near 1
/// (battery voltage), the RC throttle at its end, the erpm.
fn runs(d: &D) {
    println!("== runs (wheel speed > 0.3 m/s)");
    let imu = base_imu(d);
    let ax2 = smooth(&imu.iter().map(|x| (x.0, x.2)).collect::<Vec<_>>(), 0.2);
    let w = &d.wheel;
    if w.is_empty() {
        println!("  no /vesc/odom");
        return;
    }
    let t0 = w[0].0;
    let mut segs: Vec<(f64, f64)> = vec![];
    let mut start: Option<f64> = None;
    for i in 0..w.len() {
        let moving = w[i].1.abs() > 0.3;
        match (moving, start) {
            (true, None) => start = Some(w[i].0),
            (false, Some(s0)) => {
                if w[i].0 - s0 > 0.5 {
                    segs.push((s0 - 0.3, w[i].0 + 0.5));
                }
                start = None;
            }
            _ => {}
        }
    }
    if let Some(s0) = start {
        segs.push((s0 - 0.3, w[w.len() - 1].0));
    }
    for (k, &(a, b)) in segs.iter().enumerate() {
        let inr = |t: f64| t >= a && t <= b;
        // phases: full throttle (RC > 0.9 or, without RC data, accelerating) / full brake while still rolling forward
        let rc_at = |t: f64| d.rc.iter().rev().find(|r| r.0 <= t).map(|r| r.2);
        let w_at = |t: f64| w.iter().rev().find(|x| x.0 <= t).map_or(0.0, |x| x.1);
        let in_acc = |t: f64| inr(t) && w_at(t) > -0.1 && rc_at(t).is_none_or(|r| r > 0.9);
        let in_brk = |t: f64| inr(t) && w_at(t) > 0.5 && rc_at(t).is_none_or(|r| r < -0.9);
        let acc: Vec<f64> = ax2.iter().filter(|x| in_acc(x.0)).map(|x| x.1).collect();
        let brk: Vec<f64> = ax2.iter().filter(|x| in_brk(x.0)).map(|x| x.1).collect();
        let axs: Vec<f64> = vec![acc.iter().copied().fold(f64::NEG_INFINITY, f64::max), brk.iter().copied().fold(f64::INFINITY, f64::min)];
        // mean over the phase from the wheel (slip shows as wheel > IMU) and the IMU
        let phase_mean = |f: &dyn Fn(f64) -> bool| {
            let ws: Vec<&(f64, f64)> = w.iter().filter(|x| f(x.0)).collect();
            let im: Vec<f64> = imu.iter().filter(|x| f(x.0)).map(|x| x.2).collect();
            let wm = if ws.len() > 2 { (ws[ws.len() - 1].1 - ws[0].1) / (ws[ws.len() - 1].0 - ws[0].0).max(1e-3) } else { f64::NAN };
            (wm, mean_std(&im).0, ws.first().map_or(0.0, |x| x.0), ws.last().map_or(0.0, |x| x.0))
        };
        let (wa, ia, a0, a1) = phase_mean(&in_acc);
        let (wb, ib, b0, b1) = phase_mean(&in_brk);
        let ibrk = d.core.iter().filter(|c| in_brk(c.0)).map(|c| c.1[2]).fold(f64::INFINITY, f64::min);
        let vmax = w.iter().filter(|x| inr(x.0)).map(|x| x.1).fold(f64::NEG_INFINITY, f64::max);
        let core: Vec<&(f64, [f64; 7])> = d.core.iter().filter(|c| inr(c.0)).collect();
        let cur: Vec<f64> = core.iter().map(|c| c.1[2]).collect();
        let (imax, imin) = (cur.iter().copied().fold(f64::NEG_INFINITY, f64::max), cur.iter().copied().fold(f64::INFINITY, f64::min));
        // time the current sat within 3 % of its peak: a plateau = a current limit
        let dtc = 0.02;
        let at_max = cur.iter().filter(|&&c| c > 0.97 * imax && imax > 5.0).count() as f64 * dtc;
        let at_min = cur.iter().filter(|&&c| c < 0.97 * imin && imin < -5.0).count() as f64 * dtc;
        let duty = core.iter().map(|c| c.1[5].abs()).fold(0.0, f64::max);
        let erpm = core.iter().map(|c| c.1[6].abs()).fold(0.0, f64::max);
        let vmin = core.iter().map(|c| c.1[4]).fold(f64::INFINITY, f64::min);
        let rc: Vec<&(f64, f64, f64)> = d.rc.iter().filter(|r| inr(r.0)).collect();
        let (thr_max, thr_min) = (rc.iter().map(|r| r.2).fold(f64::NEG_INFINITY, f64::max), rc.iter().map(|r| r.2).fold(f64::INFINITY, f64::min));
        let thr_full = rc.iter().filter(|r| r.2 > 0.95 * thr_max && thr_max > 0.1).count() as f64 * 0.02;
        let mode = d.arb.iter().find(|x| inr(x.0)).map_or(0, |x| x.1);
        if acc.len() > 5 || brk.len() > 5 {
            println!(
                "      full throttle {:.2} s: IMU a_x mean {ia:+.2}, wheel {wa:+.2} m/s^2 | full brake {:.2} s: IMU a_x mean {ib:+.2}, wheel {wb:+.2} m/s^2, brake current down to {ibrk:+.0} A",
                a1 - a0,
                b1 - b0
            );
        }
        println!(
            "  run {} ({:.1}-{:.1} s, {}): a_x max {:+.2} / min {:+.2} m/s^2 (200 ms, throttle / brake phases), top {vmax:.2} m/s | current {imax:+.0} A ({at_max:.2} s within 3 %) / {imin:+.0} A ({at_min:.2} s) | duty max {duty:.2}, erpm max {erpm:.0}, battery min {vmin:.2} V | RC throttle {thr_min:+.2}..{thr_max:+.2} ({thr_full:.2} s at its top)",
            k + 1,
            a - t0,
            b - t0,
            match mode { 1 => "manual", 2 => "auto", _ => "?" },
            axs[0],
            axs[1]
        );
    }
}

fn smooth(v: &[(f64, f64)], win: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(v.len());
    let mut j = 0;
    let mut sum = 0.0;
    for i in 0..v.len() {
        sum += v[i].1;
        while v[i].0 - v[j].0 > win {
            sum -= v[j].1;
            j += 1;
        }
        out.push((v[i].0, sum / (i - j + 1) as f64));
    }
    out
}

fn accel(d: &D) {
    println!("== longitudinal acceleration");
    let imu = base_imu(d);
    let ax: Vec<(f64, f64)> = smooth(&imu.iter().map(|x| (x.0, x.2)).collect::<Vec<_>>(), 0.05);
    if let (Some(mx), Some(mn)) = (ax.iter().max_by(|a, b| a.1.total_cmp(&b.1)), ax.iter().min_by(|a, b| a.1.total_cmp(&b.1))) {
        let t0 = imu[0].0;
        println!("  IMU a_x (base_link, 50 ms mean): max {:+.2} m/s^2 at {:.1} s, min {:+.2} m/s^2 at {:.1} s", mx.1, mx.0 - t0, mn.1, mn.0 - t0);
        let ax2 = smooth(&imu.iter().map(|x| (x.0, x.2)).collect::<Vec<_>>(), 0.2);
        let mx2 = ax2.iter().map(|x| x.1).fold(f64::NEG_INFINITY, f64::max);
        let mn2 = ax2.iter().map(|x| x.1).fold(f64::INFINITY, f64::min);
        println!("  IMU a_x (200 ms mean): max {mx2:+.2}, min {mn2:+.2} m/s^2");
    }
    if d.wheel.len() > 10 {
        let w = smooth(&d.wheel, 0.1);
        let acc: Vec<f64> = w.windows(5).map(|q| (q[4].1 - q[0].1) / (q[4].0 - q[0].0).max(1e-3)).collect();
        println!("  wheel speed derivative (100 ms mean): max {:+.2}, min {:+.2} m/s^2 (wheel spin / lock reads high)", acc.iter().copied().fold(f64::NEG_INFINITY, f64::max), acc.iter().copied().fold(f64::INFINITY, f64::min));
    }
    if d.pose.len() > 20 {
        // speed from the pose over 0.1 s, its derivative over 0.2 s
        let p = &d.pose;
        let k = 5;
        let v: Vec<(f64, f64)> = (k..p.len() - k).map(|i| (p[i].0, (p[i + k].2[0] - p[i - k].2[0]).hypot(p[i + k].2[1] - p[i - k].2[1]) / (p[i + k].0 - p[i - k].0).max(1e-3))).collect();
        let vs = smooth(&v, 0.1);
        let acc: Vec<f64> = (10..vs.len().saturating_sub(10)).map(|i| (vs[i + 10].1 - vs[i - 10].1) / (vs[i + 10].0 - vs[i - 10].0).max(1e-3)).collect();
        if !acc.is_empty() {
            println!("  pose speed derivative: max {:+.2}, min {:+.2} m/s^2; top speed {:.2} m/s", acc.iter().copied().fold(f64::NEG_INFINITY, f64::max), acc.iter().copied().fold(f64::INFINITY, f64::min), vs.iter().map(|x| x.1).fold(0.0, f64::max));
        }
    }
    health_short(d);
}

fn health_short(d: &D) {
    if d.core.is_empty() {
        return;
    }
    let cur: Vec<f64> = d.core.iter().map(|c| c.1[2]).collect();
    let vin: Vec<f64> = d.core.iter().map(|c| c.1[4]).collect();
    println!("  motor current max {:+.0} A, min {:+.0} A; battery {:.2} V start, {:.2} V min, {:.2} V end", cur.iter().copied().fold(f64::NEG_INFINITY, f64::max), cur.iter().copied().fold(f64::INFINITY, f64::min), vin[0], vin.iter().copied().fold(f64::INFINITY, f64::min), vin[vin.len() - 1]);
}

fn lateral(d: &D, radius: Option<f64>, slip: f64) {
    println!("== lateral acceleration (circle runs)");
    let imu = base_imu(d);
    let p = &d.pose;
    if p.len() < 50 || imu.is_empty() {
        println!("  no pose / IMU");
        return;
    }
    // 1 s windows
    let mut rows = vec![];
    let mut i0 = 0;
    while i0 < p.len() {
        let t0 = p[i0].0;
        let Some(i1) = (i0..p.len()).find(|&i| p[i].0 >= t0 + 1.0) else { break };
        let dist: f64 = (i0..i1).map(|i| (p[i + 1].2[0] - p[i].2[0]).hypot(p[i + 1].2[1] - p[i].2[1])).sum();
        let v = dist / (p[i1].0 - t0);
        let w: Vec<f64> = imu.iter().filter(|x| x.0 >= t0 && x.0 < p[i1].0).map(|x| x.1).collect();
        let (r, rs) = mean_std(&w);
        let c: Vec<f64> = d.cmd.iter().filter(|x| x.0 >= t0 && x.0 < p[i1].0).map(|x| x.2).collect();
        let st: Vec<f64> = d.cmd.iter().filter(|x| x.0 >= t0 && x.0 < p[i1].0).map(|x| x.1).collect();
        if v > 0.3 && r.abs() > 0.2 && rs < 0.25 * r.abs() {
            rows.push((t0 - p[0].0, v, r, v * r.abs(), v / r.abs(), mean_std(&c).0, mean_std(&st).0));
        }
        i0 = i1;
    }
    if rows.is_empty() {
        println!("  no steady turning window (v > 0.3 m/s, steady yaw rate)");
        return;
    }
    // plateaus: same commanded speed (0.1 m/s) and steering (0.01 rad)
    let mut plat: Vec<Vec<(f64, f64, f64, f64, f64, f64, f64)>> = vec![];
    for r in rows {
        match plat.last_mut() {
            Some(g) if (g[0].5 - r.5).abs() < 0.1 && (g[0].6 - r.6).abs() < 0.01 => g.push(r),
            _ => plat.push(vec![r]),
        }
    }
    let tight = |min_len: usize| plat.iter().filter(|g| g.len() >= min_len).map(|g| mean_std(&g.iter().map(|x| x.4).collect::<Vec<_>>()).0).fold(f64::INFINITY, f64::min);
    let r_ref = radius.unwrap_or_else(|| if tight(2).is_finite() { tight(2) } else { tight(1) });
    println!("  reference radius {r_ref:.2} m ({}); slip = R > {:.0} % of it", if radius.is_some() { "given" } else { "tightest steady plateau" }, 100.0 * (1.0 + slip));
    let mut best: Option<f64> = None;
    for g in &plat {
        let f = |k: usize| mean_std(&g.iter().map(|x| [x.0, x.1, x.2, x.3, x.4, x.5, x.6][k]).collect::<Vec<_>>()).0;
        let (v, r, ay, rr, vc, st) = (f(1), f(2), f(3), f(4), f(5), f(6));
        let slipping = rr > r_ref * (1.0 + slip);
        if !slipping {
            best = Some(best.map_or(ay, |b: f64| b.max(ay)));
        }
        println!(
            "  t {:6.1} s ({} s): cmd {vc:.2} m/s steer {st:+.3} | v {v:.2} m/s, yaw rate {r:+.2} rad/s, R {rr:.2} m, a_y {ay:.2} m/s^2{}",
            g[0].0,
            g.len(),
            if slipping { "  <- slipping" } else { "" }
        );
    }
    if let Some(b) = best {
        println!("  => highest a_y before slipping: {b:.2} m/s^2 (v r; v^2/R with R {r_ref:.2} m)");
    }
}

fn laps(d: &D) {
    println!("== laps (/car_state/odom)");
    let p = &d.pose;
    let Some(i0) = (1..p.len()).find(|&i| (p[i].2[0] - p[i - 1].2[0]).hypot(p[i].2[1] - p[i - 1].2[1]) / (p[i].0 - p[i - 1].0).max(1e-3) > 0.3) else {
        println!("  the car did not drive");
        return;
    };
    let (sx, sy, syaw) = (p[i0].2[0], p[i0].2[1], p[i0].2[2]);
    let (s, c) = syaw.sin_cos();
    let (mut len, mut t_lap, mut times) = (0.0, p[i0].0, vec![]);
    for i in i0 + 1..p.len() {
        let (a, b) = (p[i - 1].2, p[i].2);
        len += (b[0] - a[0]).hypot(b[1] - a[1]);
        let (a0, a1) = (c * (a[0] - sx) + s * (a[1] - sy), c * (b[0] - sx) + s * (b[1] - sy));
        let lat = -s * (b[0] - sx) + c * (b[1] - sy);
        let dyaw = ((b[2] - syaw + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI).abs();
        if len > 8.0 && a0 < 0.0 && a1 >= 0.0 && lat.abs() < 1.5 && dyaw < 0.8 {
            times.push((p[i].0 - t_lap, len));
            t_lap = p[i].0;
            len = 0.0;
        }
    }
    for (k, (t, l)) in times.iter().enumerate() {
        println!("  lap {}: {t:6.2} s  {l:5.1} m{}", k + 1, if k == 0 { "  (start lap, left out)" } else { "" });
    }
    if times.len() > 1 {
        let v: Vec<f64> = times[1..].iter().map(|x| x.0).collect();
        let (m, sd) = mean_std(&v);
        println!("  => {} laps: {m:.2} ± {sd:.2} s (best {:.2})", v.len(), v.iter().copied().fold(f64::INFINITY, f64::min));
    }
}

fn latency(d: &D) {
    println!("== command latency");
    if d.cmd.is_empty() {
        println!("  no /vesc/ackermann_cmd");
        return;
    }
    let newest = |v: &[(f64, f64)], t: f64| -> Option<f64> {
        let i = v.partition_point(|x| x.0 <= t);
        (i > 0).then(|| v[i - 1].1)
    };
    let scan: Vec<(f64, f64)> = d.scan.clone();
    let pose: Vec<(f64, f64)> = d.pose.iter().map(|x| (x.0, x.1)).collect();
    let moving: Vec<&(f64, f64, f64)> = d.cmd.iter().filter(|c| c.2.abs() > 0.3).collect();
    let a_scan: Vec<f64> = moving.iter().filter_map(|c| newest(&scan, c.0).map(|s| (c.0 - s) * 1e3)).collect();
    let a_pose: Vec<f64> = moving.iter().filter_map(|c| newest(&pose, c.0).map(|s| (c.0 - s) * 1e3)).collect();
    if !a_scan.is_empty() {
        println!("  while driving ({} commands): newest scan stamp is {:.0} ms old (p50, p95 {:.0}); newest pose stamp {:.0} ms (p95 {:.0})", moving.len(), pct(&a_scan, 0.5), pct(&a_scan, 0.95), pct(&a_pose, 0.5), pct(&a_pose, 0.95));
        println!("  (a scan's stamp is its first beam; the sweep itself takes ~25 ms of that)");
    }
    let dt: Vec<f64> = d.cmd.windows(2).map(|w| (w[1].0 - w[0].0) * 1e3).collect();
    println!("  command period p50 {:.1} p99 {:.1} max {:.1} ms", pct(&dt, 0.5), pct(&dt, 0.99), pct(&dt, 1.0));
    if !d.hcmd.is_empty() && !d.servo.is_empty() {
        let lag: Vec<f64> = d.cmd.iter().filter_map(|c| newest(&d.hcmd.iter().map(|h| (h.0, h.0)).collect::<Vec<_>>(), c.0).map(|h| (c.0 - h) * 1e3)).collect();
        println!("  high-level command -> gate output: p50 {:.1} ms", pct(&lag, 0.5));
    }
}

fn odom(d: &D) {
    println!("== wheel odometry on straights");
    let imu = base_imu(d);
    let p = &d.pose;
    if p.len() < 50 || d.wheel.is_empty() {
        println!("  no pose / wheel");
        return;
    }
    let w_at = |t: f64| -> f64 {
        let i = d.wheel.partition_point(|x| x.0 <= t);
        if i == 0 { d.wheel[0].1 } else { d.wheel[i - 1].1 }
    };
    let r_at = |t: f64| -> f64 {
        let i = imu.partition_point(|x| x.0 <= t);
        if i == 0 { 0.0 } else { imu[i - 1].1 }
    };
    let (mut segs, mut cur): (Vec<(f64, f64, f64)>, Option<(f64, f64, f64)>) = (vec![], None);
    for i in 1..p.len() {
        let dt = p[i].0 - p[i - 1].0;
        let straight = r_at(p[i].0).abs() < 0.05 && w_at(p[i].0) > 0.5;
        if straight {
            let dp = (p[i].2[0] - p[i - 1].2[0]).hypot(p[i].2[1] - p[i - 1].2[1]);
            let e = cur.get_or_insert((p[i].0, 0.0, 0.0));
            e.1 += dp;
            e.2 += w_at(p[i].0) * dt;
        } else if let Some(e) = cur.take() {
            if e.1 >= 3.0 {
                segs.push(e);
            }
        }
    }
    if let Some(e) = cur {
        if e.1 >= 3.0 {
            segs.push(e);
        }
    }
    // all driving (curves too; a rear-axle base_link moves at the wheel speed there as well)
    let (mut pd, mut wd) = (0.0, 0.0);
    for i in 1..p.len() {
        if w_at(p[i].0) > 0.5 {
            pd += (p[i].2[0] - p[i - 1].2[0]).hypot(p[i].2[1] - p[i - 1].2[1]);
            wd += w_at(p[i].0) * (p[i].0 - p[i - 1].0);
        }
    }
    if pd > 1.0 {
        println!("  all driving above 0.5 m/s: pose {pd:.1} m, wheel {wd:.1} m, wheel / pose {:.3}", wd / pd);
    }
    for s in &segs {
        println!("  t {:6.1} s: pose {:.2} m, wheel {:.2} m, wheel / pose {:.3}", s.0 - p[0].0, s.1, s.2, s.2 / s.1);
    }
    if !segs.is_empty() {
        let (pd, wd): (f64, f64) = segs.iter().fold((0.0, 0.0), |a, s| (a.0 + s.1, a.1 + s.2));
        println!("  => {} straights, {pd:.1} m: wheel / pose {:.3} (1.000 = speed_to_erpm_gain right)", segs.len(), wd / pd);
    }
}

fn health(d: &D) {
    println!("== battery / temperature");
    if d.core.is_empty() {
        println!("  no /vesc/sensors/core");
        return;
    }
    health_short(d);
    let tf: Vec<f64> = d.core.iter().map(|c| c.1[0]).collect();
    if tf.iter().chain(d.core.iter().map(|c| &c.1[1])).all(|&t| t == 0.0) {
        println!("  temperatures: not reported by this VESC (all 0)");
        return;
    }
    let tm: Vec<f64> = d.core.iter().map(|c| c.1[1]).collect();
    println!(
        "  FET {:.1} -> {:.1} °C (max {:.1}), motor {:.1} -> {:.1} °C (max {:.1}) over {:.0} s",
        tf[0],
        tf[tf.len() - 1],
        tf.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        tm[0],
        tm[tm.len() - 1],
        tm.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        d.core[d.core.len() - 1].0 - d.core[0].0
    );
    let rest: Vec<f64> = d.core.iter().filter(|c| c.1[2].abs() < 1.0).map(|c| c.1[4]).collect();
    if rest.len() > 10 {
        println!("  battery at rest (|I| < 1 A): first {:.2} V, last {:.2} V", rest[..5].iter().sum::<f64>() / 5.0, rest[rest.len() - 5..].iter().sum::<f64>() / 5.0);
    }
}

/// dump: per --dt slot from --from to --to [s from the first IMU sample]: IMU in its own frame (a_x a_y a_z, w_z, 
/// slot means), wheel speed, motor current, speed / steering command, servo.
fn dump(d: &D, from: f64, to: f64, dt: f64) {
    let Some(t0) = d.imu.first().map(|x| x.0) else { return };
    let last = |v: &[(f64, f64)], t: f64| v.iter().rev().find(|x| x.0 <= t).map_or(f64::NAN, |x| x.1);
    let cur: Vec<(f64, f64)> = d.core.iter().map(|c| (c.0, c.1[2])).collect();
    let csp: Vec<(f64, f64)> = d.cmd.iter().map(|c| (c.0, c.2)).collect();
    let srv: Vec<(f64, f64)> = d.arb.iter().map(|c| (c.0, c.2)).collect();
    println!("     t    imu_ax  imu_ay  imu_az   imu_wz | wheel  current  cmd_v  servo");
    let mut t = t0 + from;
    while t < (t0 + to).min(d.imu.last().unwrap().0) {
        let v: Vec<_> = d.imu.iter().filter(|x| x.0 >= t && x.0 < t + dt).collect();
        if !v.is_empty() {
            let n = v.len() as f64;
            let m = |f: &dyn Fn(&&(f64, [f64; 3], [f64; 3])) -> f64| v.iter().map(f).sum::<f64>() / n;
            println!("  {:6.2}  {:+6.2}  {:+6.2}  {:+6.2}  {:+6.2} | {:5.2}  {:+6.1}  {:5.2}  {:.3}", t - t0, m(&|x| x.2[0]), m(&|x| x.2[1]), m(&|x| x.2[2]), m(&|x| x.1[2]), last(&d.wheel, t + dt), last(&cur, t + dt), last(&csp, t + dt), last(&srv, t + dt));
        }
        t += dt;
    }
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 2 {
        eprintln!("usage: hwtest <bag> <rates|steer|accel|lateral|laps|latency|odom|health|all> [--min-step 0.05] [--min-servo 0.04] [--radius R] [--slip 0.15] [--imu] [--imu-yaw deg] [--erpm-gain 3200]");
        std::process::exit(2);
    }
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).and_then(|v| v.parse::<f64>().ok());
    let mut d = read(Path::new(&a[0]));
    if let Some(y) = get("--imu-yaw") {
        let (c, s) = (y.to_radians().cos(), y.to_radians().sin());
        d.rot = Some([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]);
    }
    // no /vesc/odom (70.11 runs vesc_to_odom only with its localization): wheel speed from the erpm
    if d.wheel.is_empty() && !d.core.is_empty() {
        let g = get("--erpm-gain").unwrap_or(3200.0);
        eprintln!("(no /vesc/odom: wheel speed = erpm / {g})");
        d.wheel = d.core.iter().map(|c| (c.0, c.1[6] / g)).collect();
        if d.rc.is_empty() && !d.cmd.is_empty() {
            let w = &d.wheel;
            d.rc = d.cmd.iter().map(|&(t, st, sp)| {
                let i = w.partition_point(|x| x.0 <= t);
                let v = if i == 0 { 0.0 } else { w[i - 1].1 };
                (t, st, (sp - v).clamp(-1.0, 1.0))
            }).collect();
        }
    }
    if d.rot.is_none() {
        eprintln!("(no base_link -> imu_link in /tf_static: IMU taken as base_link)");
    }
    let what = a[1].as_str();
    let all = what == "all";
    if what == "dump" {
        dump(&d, get("--from").unwrap_or(0.0), get("--to").unwrap_or(1e9), get("--dt").unwrap_or(0.05));
        return;
    }
    if all || what == "rates" {
        rates(&d);
    }
    if all || what == "steer" {
        if !d.cmd.iter().all(|c| c.1 == 0.0 && c.2 == 0.0) {
            steer(&d, get("--min-step").unwrap_or(0.05));
        }
        steer_servo(&d, get("--min-servo").unwrap_or(0.04));
    }
    if all || what == "accel" {
        accel(&d);
    }
    if all || what == "runs" {
        runs(&d);
    }
    if all || what == "lateral" {
        if d.pose.len() > 50 && !a.iter().any(|x| x == "--imu") {
            lateral(&d, get("--radius"), get("--slip").unwrap_or(0.15));
        }
        lateral_imu(&d);
    }
    if all || what == "laps" {
        laps(&d);
    }
    if all || what == "latency" {
        latency(&d);
    }
    if all || what == "odom" {
        odom(&d);
    }
    if all || what == "health" {
        health(&d);
    }
}
