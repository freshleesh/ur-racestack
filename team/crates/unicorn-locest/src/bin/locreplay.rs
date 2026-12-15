//! locest on a bag, as the node runs it (locest_ros/node.py): gyro bias from the still start, start from the
//! recorded /car_state/odom (the Python node's output) once the bias is known, prediction at every IMU sample
//! (/imu/data_raw rotated by base_link -> imu_link; LO speed in two-stage mode 1; motor-current wheel correction from
//! /vesc/sensors/core), scan updates when the IMU reaches the scan's last beam. Compares the pose with the recorded
//! /car_state/odom at the same IMU stamps.
//!
//!     cargo run --release -p unicorn-locest --bin locreplay -- <bag> <curves.npz> [--set name=value ...] [--csv out.csv]
//!         [--simple] (= est.two false, wheel_cur, sig_vk 0.1, gate0 0.6, gate_end 0.3: the launch file's `simple`)
//!         [--min-range 0.3] [--max-range 12] [--imu-topic /imu/data_raw] [--imu-frame imu_link]

use std::collections::{HashMap, VecDeque};
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;
use unicorn_locest::estimator::{Scan, Val};
use unicorn_locest::{CurveField, Estimator, Params};
use unicorn_vehid::bag::{self, Cdr};

enum Ev {
    Imu(f64, [f64; 3]),
    Odom(f64, f64),
    Core(f64),
    Scan(Scan),
    Ref(f64, [f64; 3]),
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 2 {
        eprintln!("usage: locreplay <bag> <curves.npz> [--set name=value ...] [--simple] [--csv out.csv]");
        std::process::exit(2);
    }
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let mut p = Params::default();
    // the launch file's settings
    p.min_range = get("--min-range").map_or(0.3, |v| v.parse().unwrap());
    p.max_range = get("--max-range").map_or(12.0, |v| v.parse().unwrap());
    p.min_inlier = 0.0;
    if a.iter().any(|x| x == "--simple") {
        for (k, v) in [("two", Val::B(false)), ("wheel_cur", Val::B(true)), ("sig_vk", Val::F(0.1)), ("gate0", Val::F(0.6)), ("gate_end", Val::F(0.3))] {
            p.set(k, v).unwrap();
        }
    }
    for (i, x) in a.iter().enumerate() {
        if x == "--set" {
            let (k, v) = a[i + 1].split_once('=').unwrap();
            let val = match v {
                "true" => Val::B(true),
                "false" => Val::B(false),
                _ => Val::F(v.parse().unwrap()),
            };
            p.set(k, val).unwrap();
        }
    }
    let t_load = Instant::now();
    let f = Arc::new(CurveField::load(Path::new(&a[1])).unwrap());
    if let Some(fp) = get("--probe") {
        // the field at fixed points (x0..x1 by y0..y1 every 7 mm) for comparing with curvefield.py
        let mut out = String::new();
        let mut y = -3.0;
        while y < 4.0 {
            let mut x = -3.0;
            while x < 15.0 {
                let (d, nx, ny) = f.query(x, y);
                if d.abs() < 0.5 {
                    out.push_str(&format!("{x:.4},{y:.4},{d:.6},{nx:.6},{ny:.6}\n"));
                }
                x += 0.0137;
            }
            y += 0.0137;
        }
        std::fs::write(fp, out).unwrap();
        return;
    }
    eprintln!("curves {:?} m, field {}x{} ({:.2} s)", f.lengths().iter().map(|l| (l * 10.0).round() / 10.0).collect::<Vec<_>>(), f.w, f.h, t_load.elapsed().as_secs_f64());
    // static TF
    // --imu-topic / --imu-frame (car11: /vesc/sensors/imu, vesc_imu)
    let imu_topic = get("--imu-topic").unwrap_or("/imu/data_raw".into());
    let imu_frame = get("--imu-frame").unwrap_or("imu_link".into());
    let (mut laser, mut rz) = (None, None);
    bag::for_each(Path::new(&a[0]), &["/tf_static"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let n = c.u32().unwrap_or(0);
        for _ in 0..n {
            let (Some(_), Some(_), Some(parent), Some(child)) = (c.i32(), c.u32(), c.str(), c.str()) else { return };
            let (Some(t), Some(q)) = (c.f64s(3), c.f64s(4)) else { return };
            if parent == "base_link" && (child == "laser" || child == "gl5_laser") {
                laser = Some([t[0], t[1], (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))]);
            }
            if parent == "base_link" && child == imu_frame.as_str() {
                let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
                rz = Some([2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)]);
            }
        }
    })
    .unwrap();
    let (laser, rz) = (laser.expect("no laser TF"), rz.expect("no base_link -> imu frame TF (--imu-frame)"));
    // --imu-flip: the gyro's z the other way round (checks an IMU mounted upside down / a wrong TF)
    let rz = if a.iter().any(|x| x == "--imu-flip") { rz.map(|v| -v) } else { rz };
    // --laser-flip: the scan mirrored (a lidar mounted upside down)
    let laser_flip = a.iter().any(|x| x == "--laser-flip");
    eprintln!("laser {laser:?}, imu z row {rz:?}");
    // the data in log-time order (values with header stamps, as the node)
    let mut evs: Vec<(f64, Ev)> = vec![];
    bag::for_each(Path::new(&a[0]), &["/scan", imu_topic.as_str(), "/vesc/odom", "/vesc/sensors/core", "/car_state/odom"], |tp, tl, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let Some(ts) = c.header() else { return };
        match tp {
            "/scan" => {
                let g = |c: &mut Cdr| c.take(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())));
                let (Some(amin), Some(_), Some(ainc), Some(tinc)) = (g(&mut c), g(&mut c), g(&mut c), g(&mut c)) else { return };
                for _ in 0..3 {
                    g(&mut c);
                }
                let n = c.u32().unwrap_or(0) as usize;
                let ranges: Vec<f32> = (0..n).filter_map(|_| c.take(4).map(|b| f32::from_le_bytes(b.try_into().unwrap()))).collect();
                let (amin, ainc) = if laser_flip { (-amin, -ainc) } else { (amin, ainc) };
                evs.push((tl, Ev::Scan(Scan { t0: ts, dt_beam: tinc, angle_min: amin, angle_inc: ainc, ranges })));
            }
            t if t == imu_topic => {
                c.f64s(13);
                if let Some(w) = c.f64s(3) {
                    evs.push((tl, Ev::Imu(ts, [w[0], w[1], w[2]])));
                }
            }
            "/vesc/sensors/core" => {
                if let Some(v) = c.f64s(3) {
                    evs.push((tl, Ev::Core(v[2])));
                }
            }
            _ => {
                c.string();
                let Some(q) = c.f64s(7) else { return };
                if tp == "/vesc/odom" {
                    c.f64s(36);
                    if let Some(v) = c.f64s(1) {
                        evs.push((tl, Ev::Odom(ts, v[0])));
                    }
                } else {
                    let yaw = (2.0 * (q[6] * q[5] + q[3] * q[4])).atan2(1.0 - 2.0 * (q[4] * q[4] + q[5] * q[5]));
                    evs.push((tl, Ev::Ref(ts, [q[0], q[1], yaw])));
                }
            }
        }
    })
    .unwrap();
    evs.sort_by(|x, y| x.0.total_cmp(&y.0));
    if let Some(fp) = get("--dump") {
        // the event sequence for the Python estimator: rows (kind 0 imu / 1 odom / 2 core / 3 scan / 4 ref, t, a, b, c)
        let (mut rows, mut meta, mut rng) = (vec![], vec![], vec![]);
        for (_, e) in &evs {
            match e {
                Ev::Imu(t, w) => rows.extend([0.0, *t, w[0], w[1], w[2]]),
                Ev::Odom(t, v) => rows.extend([1.0, *t, *v, 0.0, 0.0]),
                Ev::Core(i) => rows.extend([2.0, 0.0, *i, 0.0, 0.0]),
                Ev::Scan(sc) => {
                    rows.extend([3.0, sc.t0, (meta.len() / 5) as f64, 0.0, 0.0]);
                    meta.extend([sc.t0, sc.dt_beam, sc.angle_min, sc.angle_inc, sc.ranges.len() as f64]);
                    rng.extend(sc.ranges.iter().map(|&r| f64::from(r)));
                }
                Ev::Ref(t, x) => rows.extend([4.0, *t, x[0], x[1], x[2]]),
            }
        }
        let nr = rows.len() / 5;
        let nm = meta.len() / 5;
        let nrng = rng.len();
        unicorn_mapper::npz::write(
            Path::new(&fp),
            &[
                unicorn_mapper::npz::Arr { name: "rows", shape: vec![nr, 5], data: rows },
                unicorn_mapper::npz::Arr { name: "meta", shape: vec![nm, 5], data: meta },
                unicorn_mapper::npz::Arr { name: "ranges", shape: vec![nrng], data: rng },
                unicorn_mapper::npz::Arr { name: "laser", shape: vec![3], data: laser.to_vec() },
                unicorn_mapper::npz::Arr { name: "rz", shape: vec![3], data: rz.to_vec() },
            ],
        )
        .unwrap();
    }
    let refs: HashMap<i64, [f64; 3]> = evs.iter().filter_map(|e| if let Ev::Ref(t, x) = &e.1 { Some(((t * 1e6).round() as i64, *x)) } else { None }).collect();
    let first_ref: Vec<(f64, [f64; 3])> = evs.iter().filter_map(|e| if let Ev::Ref(t, x) = &e.1 { Some((*t, *x)) } else { None }).collect();
    let bias_s = 1.0;
    let mut odom: VecDeque<(f64, f64)> = VecDeque::new();
    let mut still: VecDeque<(f64, f64)> = VecDeque::new();
    let mut scans: VecDeque<Scan> = VecDeque::new();
    let (mut bias, mut i_motor, mut est): (Option<f64>, Option<f64>, Option<Estimator>) = (None, None, None);
    let v_at = |o: &VecDeque<(f64, f64)>, t: f64| -> f64 {
        if o.is_empty() {
            return 0.0;
        }
        let n = o.len();
        if t <= o[0].0 {
            return o[0].1;
        }
        if t >= o[n - 1].0 {
            return o[n - 1].1;
        }
        let i = o.partition_point(|x| x.0 <= t);
        let (p0, p1) = (o[i - 1], o[i]);
        p0.1 + (p1.1 - p0.1) * (t - p0.0) / (p1.0 - p0.0)
    };
    let (mut dpos, mut dyaw): (Vec<f64>, Vec<f64>) = (vec![], vec![]);
    let mut csv = String::from("t,x,y,yaw,ref_x,ref_y,ref_yaw\n");
    let (mut upd_time, mut n_upd) = (0.0f64, 0usize);
    let mut fits: Vec<f64> = vec![];
    let mut upd_moving: Vec<f64> = vec![];
    let mut t_start: Option<f64> = None;
    for (_, ev) in evs {
        match ev {
            Ev::Odom(t, v) => {
                odom.push_back((t, v));
                if odom.len() > 400 {
                    odom.pop_front();
                }
            }
            Ev::Core(i) => i_motor = Some(i),
            Ev::Ref(..) => {}
            Ev::Scan(s) => {
                scans.push_back(s);
                if scans.len() > 20 {
                    scans.pop_front();
                }
            }
            Ev::Imu(t, w3) => {
                let w = rz[0] * w3[0] + rz[1] * w3[1] + rz[2] * w3[2];
                let mut v = v_at(&odom, t);
                let Some(e) = est.as_mut() else {
                    if v.abs() < 0.02 {
                        still.push_back((t, w));
                        if still.len() > 2000 {
                            still.pop_front();
                        }
                        if still.back().unwrap().0 - still.front().unwrap().0 >= bias_s {
                            let mut ws: Vec<f64> = still.iter().filter(|q| q.0 > t - bias_s).map(|q| q.1).collect();
                            ws.sort_by(f64::total_cmp);
                            let m = ws.len();
                            bias = Some(if m % 2 == 1 { ws[m / 2] } else { 0.5 * (ws[m / 2 - 1] + ws[m / 2]) });
                        }
                    } else {
                        still.clear();
                    }
                    // start from the Python node's first pose after the bias (as init_from)
                    if let Some(b) = bias {
                        if let Some(&(tr, x0)) = first_ref.iter().find(|r| r.0 >= t) {
                            if tr - t < 0.05 {
                                let mut e = Estimator::new(f.clone(), laser, x0, p.clone());
                                e.b = b;
                                scans.clear();
                                est = Some(e);
                                t_start = Some(t);
                                eprintln!("started at {:.2} s from the recorded pose {x0:?}, gyro bias {:+.3} deg/s", t - first_ref[0].0, b.to_degrees());
                            }
                        }
                    }
                    continue;
                };
                if e.p.two && e.p.two_odo == 1 {
                    if let Some(ts) = e.twost.as_ref() {
                        v = ts.lo_speed();
                    }
                }
                e.predict(t, w, v, i_motor);
                while let Some(s) = scans.front() {
                    if s.t_ref(e.p.scan_dt) > t {
                        break;
                    }
                    let s = scans.pop_front().unwrap();
                    let c0 = Instant::now();
                    e.update(&s);
                    upd_time += c0.elapsed().as_secs_f64();
                    if v.abs() > 0.5 {
                        upd_moving.push(c0.elapsed().as_secs_f64() * 1e3);
                    }
                    if let Some(ts) = e.twost.as_ref() {
                        if ts.fit.is_finite() {
                            fits.push(ts.fit);
                        }
                    }
                    n_upd += 1;
                }
                if let Some(r) = refs.get(&((t * 1e6).round() as i64)) {
                    let x = e.x;
                    if t - t_start.unwrap() > 1.0 {
                        dpos.push((x[0] - r[0]).hypot(x[1] - r[1]));
                        dyaw.push(unicorn_locest::wrap(x[2] - r[2]).abs().to_degrees());
                    }
                    csv.push_str(&format!("{t:.6},{:.5},{:.5},{:.6},{:.5},{:.5},{:.6}\n", x[0], x[1], x[2], r[0], r[1], r[2]));
                }
            }
        }
    }
    let pct = |v: &mut Vec<f64>, q: f64| {
        v.sort_by(f64::total_cmp);
        v.get(((v.len() as f64 - 1.0) * q).round() as usize).copied().unwrap_or(f64::NAN)
    };
    let n = dpos.len();
    println!(
        "{n} poses vs the recorded /car_state/odom: position median {:.1} p95 {:.1} max {:.1} cm | yaw median {:.2} p95 {:.2} max {:.2} deg | {n_upd} scan updates, {:.2} ms each",
        100.0 * pct(&mut dpos, 0.5),
        100.0 * pct(&mut dpos, 0.95),
        100.0 * pct(&mut dpos, 1.0),
        pct(&mut dyaw, 0.5),
        pct(&mut dyaw, 0.95),
        pct(&mut dyaw, 1.0),
        1e3 * upd_time / n_upd.max(1) as f64
    );
    if !upd_moving.is_empty() {
        upd_moving.sort_by(f64::total_cmp);
        let n = upd_moving.len();
        println!("scan update while driving: median {:.2} p95 {:.2} max {:.1} ms ({n} scans)", upd_moving[n / 2], upd_moving[n * 95 / 100], upd_moving[n - 1]);
    }
    if !fits.is_empty() {
        let m = fits.iter().sum::<f64>() / fits.len() as f64;
        let low = fits.iter().filter(|&&f| f < 0.5).count();
        println!("map matches: mean fit (submap within 3 cm) {m:.3}, {low} of {} below 0.5", fits.len());
    }
    if let Some(pth) = get("--csv") {
        std::fs::write(pth, csv).unwrap();
    }
}
