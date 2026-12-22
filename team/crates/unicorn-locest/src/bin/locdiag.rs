//! Localization diagnosis on a bag: the inputs and the output of locest side by side, as CSV files for plotting.
//!
//!     locdiag <bag> <curves.npz> <out dir> [--from 100 --to 115]   (seconds from the bag start; default all)
//!
//! Writes <out>/
//!   odom.csv   t,x,y,yaw,vx,vy,wz          /car_state/odom (locest's pose)
//!   wheel.csv  t,v,x,y,yaw                 /vesc/odom (wheel speed and the VESC's own wheel+servo dead reckoning)
//!   imu.csv    t,ax,ay,az,wx,wy,wz         /imu/data_raw in base_link (rotated by /tf_static base_link->imu_link)
//!   cmd.csv    t,speed,steer               /vesc/high_level/ackermann_cmd
//!   arb.csv    t,mode,servo,rc_steer,rc_thr  /vesc/arbiter/state
//!   scan.csv   t,n,n_valid,r_max,r_p50,r_p90,inl,med_d, then per 2 m bin b<k>_n (returns) and b<k>_in (inliers)
//!              inliers: |distance to the map curves| < 0.10 m with the beam placed by the recorded pose
//!              (interpolated at the scan stamp, no deskew), valid = 0.3..12 m.
//! Times are header stamps minus the bag's first log time.

use std::path::{Path, PathBuf};
use unicorn_locest::CurveField;
use unicorn_vehid::bag::{self, Cdr};

const NB: usize = 7; // 2 m bins, last = 12 m and more

fn f32s(c: &mut Cdr, n: usize) -> Option<Vec<f32>> {
    (0..n).map(|_| Some(f32::from_le_bytes(c.take(4)?.try_into().ok()?))).collect()
}

fn yaw_of(q: &[f64]) -> f64 {
    (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 3 {
        eprintln!("usage: locdiag <bag> <curves.npz> <out dir> [--from s --to s]");
        std::process::exit(2);
    }
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).and_then(|v| v.parse::<f64>().ok());
    let (from, to) = (get("--from").unwrap_or(f64::MIN), get("--to").unwrap_or(f64::MAX));
    let bagp = Path::new(&a[0]);
    let field = CurveField::load(Path::new(&a[1])).unwrap();
    let out = PathBuf::from(&a[2]);
    std::fs::create_dir_all(&out).unwrap();

    // static TF: laser pose and the imu rotation (base <- imu)
    let (mut laser, mut rimu) = ([0.0; 3], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let mut t_first = f64::MAX;
    bag::for_each(bagp, &["/tf_static"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let n = c.u32().unwrap_or(0);
        for _ in 0..n {
            let (Some(_), Some(_), Some(parent), Some(child)) = (c.i32(), c.u32(), c.str(), c.str()) else { return };
            let (Some(t), Some(q)) = (c.f64s(3), c.f64s(4)) else { return };
            if parent == "base_link" && (child == "laser" || child == "gl5_laser") {
                laser = [t[0], t[1], yaw_of(&q)];
            }
            if parent == "base_link" && child == "imu_link" {
                let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
                rimu = [
                    [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                    [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                    [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
                ];
            }
        }
    })
    .unwrap();
    let rot = |v: &[f64]| -> [f64; 3] { [0, 1, 2].map(|i| rimu[i][0] * v[0] + rimu[i][1] * v[1] + rimu[i][2] * v[2]) };

    let topics = ["/car_state/odom", "/vesc/odom", "/imu/data_raw", "/vesc/high_level/ackermann_cmd", "/vesc/arbiter/state", "/scan"];
    let mut odom: Vec<[f64; 7]> = vec![];
    let (mut wheel, mut imu, mut cmd, mut arb) = (String::new(), String::new(), String::new(), String::new());
    struct S {
        t: f64,
        amin: f64,
        ainc: f64,
        r: Vec<f32>,
    }
    let mut scans: Vec<S> = vec![];
    bag::for_each(bagp, &topics, |tp, tl, m| {
        t_first = t_first.min(tl);
        let Some(mut c) = Cdr::new(m) else { return };
        if tp == "/vesc/arbiter/state" {
            let Some(_) = c.layout() else { return };
            let n = c.u32().unwrap_or(0) as usize;
            let v: Vec<i16> = (0..n).filter_map(|_| c.i16()).collect();
            if v.len() >= 4 {
                arb.push_str(&format!("{:.4},{},{:.3},{:.3},{:.3}\n", tl, v[0], f64::from(v[1]) / 1e3, f64::from(v[2]) / 1e3, f64::from(v[3]) / 1e3));
            }
            return;
        }
        let Some(ts) = c.header() else { return };
        match tp {
            "/car_state/odom" | "/vesc/odom" => {
                c.string();
                let Some(p) = c.f64s(7) else { return };
                c.f64s(36);
                let Some(tw) = c.f64s(6) else { return };
                if tp == "/car_state/odom" {
                    odom.push([ts, p[0], p[1], yaw_of(&p[3..7]), tw[0], tw[1], tw[5]]);
                } else {
                    wheel.push_str(&format!("{ts:.4},{:.4},{:.4},{:.4},{:.4}\n", tw[0], p[0], p[1], yaw_of(&p[3..7])));
                }
            }
            "/imu/data_raw" => {
                c.f64s(13);
                let Some(w) = c.f64s(3) else { return };
                c.f64s(9);
                let Some(acc) = c.f64s(3) else { return };
                let (aa, ww) = (rot(&acc), rot(&w));
                imu.push_str(&format!("{ts:.4},{:.3},{:.3},{:.3},{:.4},{:.4},{:.4}\n", aa[0], aa[1], aa[2], ww[0], ww[1], ww[2]));
            }
            "/vesc/high_level/ackermann_cmd" => {
                if let Some(v) = f32s(&mut c, 3) {
                    cmd.push_str(&format!("{ts:.4},{:.3},{:.4}\n", v[2], v[0]));
                }
            }
            "/scan" => {
                let Some(h) = f32s(&mut c, 7) else { return };
                let n = c.u32().unwrap_or(0) as usize;
                let Some(r) = f32s(&mut c, n) else { return };
                scans.push(S { t: ts, amin: f64::from(h[0]), ainc: f64::from(h[2]), r });
            }
            _ => {}
        }
    })
    .unwrap();
    let t0 = t_first;
    let keep = |t: f64| t - t0 >= from && t - t0 <= to;
    let rel = |s: &str| -> String {
        s.lines()
            .filter_map(|l| {
                let (t, rest) = l.split_once(',')?;
                let t: f64 = t.parse().ok()?;
                keep(t).then(|| format!("{:.4},{rest}\n", t - t0))
            })
            .collect()
    };
    std::fs::write(out.join("wheel.csv"), format!("t,v,x,y,yaw\n{}", rel(&wheel))).unwrap();
    std::fs::write(out.join("imu.csv"), format!("t,ax,ay,az,wx,wy,wz\n{}", rel(&imu))).unwrap();
    std::fs::write(out.join("cmd.csv"), format!("t,speed,steer\n{}", rel(&cmd))).unwrap();
    std::fs::write(out.join("arb.csv"), format!("t,mode,servo,rc_steer,rc_thr\n{}", rel(&arb))).unwrap();
    odom.sort_by(|x, y| x[0].total_cmp(&y[0]));
    let mut s = String::from("t,x,y,yaw,vx,vy,wz\n");
    for o in odom.iter().filter(|o| keep(o[0])) {
        s.push_str(&format!("{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.4}\n", o[0] - t0, o[1], o[2], o[3], o[4], o[5], o[6]));
    }
    std::fs::write(out.join("odom.csv"), s).unwrap();

    // scans against the map at the recorded pose
    let pose_at = |t: f64| -> Option<[f64; 3]> {
        let i = odom.partition_point(|o| o[0] <= t);
        if i == 0 || i >= odom.len() {
            return None;
        }
        let (p, q) = (odom[i - 1], odom[i]);
        if q[0] - p[0] > 0.2 {
            return None;
        }
        let f = (t - p[0]) / (q[0] - p[0]);
        let mut dy = q[3] - p[3];
        dy = (dy + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI;
        Some([p[1] + f * (q[1] - p[1]), p[2] + f * (q[2] - p[2]), p[3] + f * dy])
    };
    let mut s = String::from("t,n,n_valid,r_max,r_p50,r_p90,inl,med_d");
    for k in 0..NB {
        s.push_str(&format!(",b{k}_n,b{k}_in"));
    }
    s.push('\n');
    let mut tot = [[0usize; 2]; NB];
    for sc in scans.iter().filter(|s| keep(s.t)) {
        let mut valid: Vec<f32> = sc.r.iter().copied().filter(|r| r.is_finite() && *r > 0.0).collect();
        let n = valid.len();
        valid.sort_by(f32::total_cmp);
        let q = |p: f64| if valid.is_empty() { 0.0 } else { valid[((valid.len() - 1) as f64 * p) as usize] };
        let Some(pose) = pose_at(sc.t) else { continue };
        let (lx, ly) = (pose[0] + pose[2].cos() * laser[0] - pose[2].sin() * laser[1], pose[1] + pose[2].sin() * laser[0] + pose[2].cos() * laser[1]);
        let ly_yaw = pose[2] + laser[2];
        let mut bins = [[0usize; 2]; NB];
        let mut ds: Vec<f64> = vec![];
        let mut nv = 0;
        for (i, &r) in sc.r.iter().enumerate() {
            if !(r.is_finite() && r > 0.3 && r < 12.0) {
                continue;
            }
            nv += 1;
            let r = f64::from(r);
            let a = ly_yaw + sc.amin + i as f64 * sc.ainc;
            let (d, _, _) = field.query(lx + r * a.cos(), ly + r * a.sin());
            let k = ((r / 2.0) as usize).min(NB - 1);
            bins[k][0] += 1;
            if d.abs() < 0.10 {
                bins[k][1] += 1;
            }
            ds.push(d.abs());
        }
        ds.sort_by(f64::total_cmp);
        let inl = bins.iter().map(|b| b[1]).sum::<usize>() as f64 / nv.max(1) as f64;
        s.push_str(&format!("{:.4},{},{},{:.2},{:.2},{:.2},{:.3},{:.3}", sc.t - t0, n, nv, q(1.0), q(0.5), q(0.9), inl, ds.get(ds.len() / 2).copied().unwrap_or(f64::NAN)));
        for (k, b) in bins.iter().enumerate() {
            s.push_str(&format!(",{},{}", b[0], b[1]));
            tot[k][0] += b[0];
            tot[k][1] += b[1];
        }
        s.push('\n');
    }
    std::fs::write(out.join("scan.csv"), s).unwrap();

    // detection vs the expected wall distance: ray-cast every 4th beam of every 5th scan into the map at the recorded
    // pose; per 1 m bin of the expected range and per incidence angle: hit (|r - expected| < 0.15), short (a return
    // more than 0.15 m before the wall), long (after it), none (no return / out of 0.3..25)
    const RB: usize = 14;
    let mut det = vec![[0usize; 4]; RB * 3];
    let mut short_r: Vec<Vec<f32>> = vec![vec![]; RB];
    let mut sect = [[[0usize; 2]; 6]; 6]; // beam-angle sector x (2..8 m) x (miss, hit), incidence < 70 deg
    for sc in scans.iter().filter(|s| keep(s.t)).step_by(5) {
        let Some(pose) = pose_at(sc.t) else { continue };
        let (lx, ly) = (pose[0] + pose[2].cos() * laser[0] - pose[2].sin() * laser[1], pose[1] + pose[2].sin() * laser[0] + pose[2].cos() * laser[1]);
        for (i, &r) in sc.r.iter().enumerate().step_by(4) {
            let a = pose[2] + laser[2] + sc.amin + i as f64 * sc.ainc;
            let (ca, sa) = (a.cos(), a.sin());
            // march to the first wall crossing
            let (mut s_, mut hit) = (0.3, None);
            while s_ < 14.0 {
                let (d, nx, ny) = field.query(lx + s_ * ca, ly + s_ * sa);
                if d.abs() < 0.02 {
                    hit = Some((s_, nx, ny));
                    break;
                }
                s_ += d.abs().clamp(0.01, 0.5) * 0.8;
            }
            let Some((e, nx, ny)) = hit else { continue };
            let inc = (ca * nx + sa * ny).abs().clamp(0.0, 1.0).acos().to_degrees(); // 0 = head on
            let ib = if inc < 45.0 { 0 } else if inc < 70.0 { 1 } else { 2 };
            let k = (e as usize).min(RB - 1);
            let r = f64::from(r);
            let c = if !(r.is_finite() && r > 0.3) {
                3
            } else if (r - e).abs() < 0.15 {
                0
            } else if r < e {
                1
            } else {
                2
            };
            if inc < 70.0 && (2..8).contains(&k) {
                let sct = (((sc.amin + i as f64 * sc.ainc).to_degrees() + 135.0) / 45.0).floor().clamp(0.0, 5.0) as usize;
                sect[sct][k - 2][usize::from(c == 0)] += 1;
            }
            if c == 1 && short_r[k].len() < 100_000 {
                short_r[k].push(r as f32);
            }
            det[k * 3 + ib][c] += 1;
        }
    }
    let mut s = String::from("exp_lo,incidence,hit,short,long,none\n");
    println!("\nexpected wall distance (ray-cast in the map) -> what the lidar returned (every 4th beam, every 5th scan)");
    println!(" wall at   incidence   beams    hit %  short %  long %  none %   short returns median r");
    for k in 0..RB {
        for ib in 0..3 {
            let d = det[k * 3 + ib];
            let n: usize = d.iter().sum();
            s.push_str(&format!("{k},{ib},{},{},{},{}\n", d[0], d[1], d[2], d[3]));
            if n < 30 {
                continue;
            }
            let mut sr = short_r[k].clone();
            sr.sort_by(f32::total_cmp);
            let med = if ib == 0 && !sr.is_empty() { format!("{:.2}", sr[sr.len() / 2]) } else { String::new() };
            let p = |x: usize| 100.0 * x as f64 / n as f64;
            println!(" {:2}-{:2} m   {:9}  {n:7}   {:5.1}   {:5.1}   {:5.1}   {:5.1}   {med}", k, k + 1, ["<45 deg", "45-70", ">70 deg"][ib], p(d[0]), p(d[1]), p(d[2]), p(d[3]));
        }
    }
    std::fs::write(out.join("detection.csv"), s).unwrap();
    println!("\nhit % by beam direction (laser frame, 0 = forward, + = left), incidence < 70 deg");
    println!(" sector         2-3 m   3-4 m   4-5 m   5-6 m   6-7 m   7-8 m");
    for (j, row) in sect.iter().enumerate() {
        let lo = -135 + 45 * j as i32;
        print!(" {lo:4}..{:4} deg", lo + 45);
        for c in row {
            let n = c[0] + c[1];
            if n < 20 {
                print!("      - ");
            } else {
                print!("  {:5.1}  ", 100.0 * c[1] as f64 / n as f64);
            }
        }
        println!();
    }
    println!("bag start {t0:.3}; {} scans, {} poses", scans.len(), odom.len());
    println!("returns 0.3-12 m per 2 m bin (all kept scans): count, inlier % (|d| < 0.10 m at the recorded pose)");
    for (k, b) in tot.iter().enumerate() {
        println!("  {:2}-{} m  {:9}  {:5.1} %", 2 * k, if k == NB - 1 { "  ".into() } else { format!("{:2}", 2 * k + 2) }, b[0], 100.0 * b[1] as f64 / b[0].max(1) as f64);
    }
}
