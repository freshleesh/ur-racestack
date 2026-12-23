//! locest on a bag, through the same `Pipeline` the node runs: gyro bias from the still start, start from the
//! recorded /car_state/odom once the bias is known, prediction at every IMU sample (rotated by base_link -> imu_link),
//! scan updates when the IMU reaches the scan's last beam. Compares the pose with the recorded /car_state/odom at the
//! same IMU stamps.
//!
//!     cargo run --release -p unicorn-locest --bin locreplay -- <bag> <curves.npz> [--set name=value ...] [--csv out.csv]
//!         [--trace out.txt] (every pose after every IMU sample as f64 bits: two builds compared bit for bit)
//!         [--hint cmd | --hint-plan wp.csv] (speed hint for two_odo 3: /vesc/high_level/ackermann_cmd speed, or the
//!         planned speed of the nearest waypoint "x,y,v" to the recorded pose)
//!         [--kick t,dx,dy,dyaw_deg] (at t s after the start, move the estimate that far, car frame: recovery test)
//!         [--init-offset dx,dy,dyaw_deg] (start that far from the recorded pose, car frame)
//!         [--diag out.csv] (per scan: what pins the position along / across the car, see pipeline::ScanDiag)
//!         [--min-range 0.3] [--max-range 12] [--imu-topic /imu/data_raw] [--imu-frame imu_link]

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;
use unicorn_locest::deskew::Scan;
use unicorn_locest::{CurveField, Params, Pipeline, Val};
use unicorn_vehid::bag::{self, Cdr};

enum Ev {
    Imu(f64, [f64; 3], Option<[f64; 3]>),
    Hint(f64, f64),
    Odom(f64, f64),
    Core(f64),
    Scan(Scan),
    Ref(f64, [f64; 3]),
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 2 {
        eprintln!("usage: locreplay <bag> <curves.npz> [--set name=value ...] [--csv out.csv] [--trace out.txt]");
        std::process::exit(2);
    }
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let mut p = Params::default();
    // the launch file's settings
    p.scan.min_range = get("--min-range").map_or(0.3, |v| v.parse().unwrap());
    p.scan.max_range = get("--max-range").map_or(12.0, |v| v.parse().unwrap());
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
    let (mut laser, mut rz, mut rx) = (None, None, None);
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
                rx = Some([1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)]);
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
    let hint_cmd = get("--hint").is_some_and(|h| h == "cmd");
    let plan: Vec<[f64; 3]> = get("--hint-plan").map_or(vec![], |f| {
        std::fs::read_to_string(f).unwrap().lines().filter_map(|l| {
            let v: Vec<f64> = l.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            (v.len() == 3).then(|| [v[0], v[1], v[2]])
        }).collect()
    });
    let mut topics = vec!["/scan", imu_topic.as_str(), "/vesc/odom", "/vesc/sensors/core", "/car_state/odom"];
    if hint_cmd {
        topics.push("/vesc/high_level/ackermann_cmd");
    }
    bag::for_each(Path::new(&a[0]), &topics, |tp, tl, m| {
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
                    c.f64s(9);
                    let acc = c.f64s(3).map(|v| [v[0], v[1], v[2]]);
                    evs.push((tl, Ev::Imu(ts, [w[0], w[1], w[2]], acc)));
                }
            }
            "/vesc/high_level/ackermann_cmd" => {
                let g = |c: &mut Cdr| c.take(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())));
                if let (Some(_), Some(_), Some(v)) = (g(&mut c), g(&mut c), g(&mut c)) {
                    evs.push((tl, Ev::Hint(ts, v)));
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
                    if let Some(w) = plan.iter().min_by(|a, b| (a[0] - q[0]).hypot(a[1] - q[1]).total_cmp(&(b[0] - q[0]).hypot(b[1] - q[1]))) {
                        evs.push((tl, Ev::Hint(ts, w[2])));
                    }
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
                Ev::Imu(t, w, _) => rows.extend([0.0, *t, w[0], w[1], w[2]]),
                Ev::Hint(..) => {}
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
    let mut pl = Pipeline::new(f.clone(), p, 1.0);
    (pl.laser, pl.rz, pl.rx) = (Some(laser), Some(rz), rx);
    let (mut dpos, mut dyaw): (Vec<f64>, Vec<f64>) = (vec![], vec![]);
    let mut csv = String::from("t,x,y,yaw,ref_x,ref_y,ref_yaw\n");
    let (mut upd_time, mut n_upd) = (0.0f64, 0usize);
    let mut fits: Vec<f64> = vec![];
    let mut upd_moving: Vec<f64> = vec![];
    let mut t_start: Option<f64> = None;
    let kick: Option<Vec<f64>> = get("--kick").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect::<Vec<f64>>()).filter(|v| v.len() == 4);
    let mut kicked = false;
    // --trace: every pose after every IMU sample as raw f64 bits (bit-exact comparison of two builds)
    let trace_path = get("--trace");
    let mut trace = String::new();
    let diag_path = get("--diag");
    let mut diag = String::from("t,x,y,yaw,v,v_wheel,w,icp_along,icp_across,prior_along,prior_across,icp_used,match_along,match_across,match_used,dT_along,dT_across,fit,a,h\n");
    for (_, ev) in evs {
        match ev {
            Ev::Odom(t, v) => pl.on_wheel(t, v),
            Ev::Core(i) => pl.on_motor_current(i),
            Ev::Ref(..) => {}
            Ev::Scan(s) => pl.on_scan(s),
            Ev::Hint(t, v) => pl.on_speed_hint(t, v),
            Ev::Imu(t, w3, a3) => {
                if let (Some(ts0), Some(k)) = (t_start, kick.as_ref()) {
                    if !kicked && t - ts0 >= k[0] {
                        kicked = true;
                        if let Some(e) = pl.est.as_mut() {
                            let (s, c) = e.x[2].sin_cos();
                            let target = [e.x[0] + c * k[1] - s * k[2], e.x[1] + s * k[1] + c * k[2], e.x[2] + k[3].to_radians()];
                            let corr = unicorn_locest::compose(&target, &unicorn_locest::inverse(&e.x));
                            e.kick(&corr);
                            eprintln!("kick at {:.1} s: {:?}", k[0], &k[1..]);
                        }
                    }
                }
                let Some(st) = pl.on_imu(t, w3, a3) else {
                    // start from the recorded node's first pose after the bias (as init_from)
                    if let (None, Some(b)) = (pl.est.as_ref(), pl.bias) {
                        if let Some(&(tr, x0)) = first_ref.iter().find(|r| r.0 >= t) {
                            if tr - t < 0.05 {
                                // --init-offset dx,dy,dyaw_deg (in the car frame): a wrong initial pose on purpose
                                let off: Vec<f64> = get("--init-offset").map_or(vec![], |v| v.split(',').filter_map(|x| x.parse().ok()).collect());
                                let x0 = if off.len() == 3 {
                                    let (s, c) = x0[2].sin_cos();
                                    [x0[0] + c * off[0] - s * off[1], x0[1] + s * off[0] + c * off[1], x0[2] + off[2].to_radians()]
                                } else {
                                    x0
                                };
                                pl.start(x0).unwrap();
                                t_start = Some(t);
                                eprintln!("started at {:.2} s from the recorded pose {x0:?}, gyro bias {:+.3} deg/s", t - first_ref[0].0, b.to_degrees());
                            }
                        }
                    }
                    continue;
                };
                for u in st.updates.iter().filter(|_| diag_path.is_some()) {
                    if let Some(d) = u.diag {
                        diag.push_str(&format!(
                            "{t:.4},{:.4},{:.4},{:.5},{:.4},{:.4},{:.4},{:.5},{:.5},{:.5},{:.5},{},{:.5},{:.5},{},{:.5},{:.5},{:.3},{:.4},{:.4}\n",
                            st.x[0], st.x[1], st.x[2], st.v, pl.wheel_at(t), st.w, d.icp_along, d.icp_across, d.prior_along, d.prior_across, d.icp_used, d.match_along, d.match_across, d.match_used, d.dt_along, d.dt_across, u.fit, st.a, st.h
                        ));
                    }
                }
                for u in &st.updates {
                    upd_time += u.secs;
                    if st.v.abs() > 0.5 {
                        upd_moving.push(u.secs * 1e3);
                    }
                    if u.fit.is_finite() {
                        fits.push(u.fit);
                    }
                    n_upd += 1;
                }
                let (x, pm) = (st.x, st.pm);
                if trace_path.is_some() {
                    trace.push_str(&format!("{:016x} {:016x} {:016x} {:016x} {:016x} {:016x} {:016x}\n", t.to_bits(), x[0].to_bits(), x[1].to_bits(), x[2].to_bits(), pm[0][0].to_bits(), pm[1][1].to_bits(), pm[2][2].to_bits()));
                }
                if let Some(r) = refs.get(&((t * 1e6).round() as i64)) {
                    if t - t_start.unwrap() > 1.0 {
                        dpos.push((x[0] - r[0]).hypot(x[1] - r[1]));
                        dyaw.push(unicorn_locest::wrap(x[2] - r[2]).abs().to_degrees());
                    }
                    csv.push_str(&format!("{t:.6},{:.5},{:.5},{:.6},{:.5},{:.5},{:.6}\n", x[0], x[1], x[2], r[0], r[1], r[2]));
                }
            }
        }
    }
    if let Some(pth) = diag_path {
        std::fs::write(pth, diag).unwrap();
    }
    if let Some(pth) = trace_path {
        std::fs::write(pth, trace).unwrap();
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
