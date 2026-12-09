//! Offline map from a bag (Rust port of `python3 -m locest.mapper`):
//!
//!     cargo run --release -p unicorn-mapper -- <bag> -o <out.npz> [options]
//!
//! options: --imu-rpy r,p,y [rad] (instead of the bag's base_link->imu_link), --laser-yaw [rad], --min-range [m]
//! (LOCEST_SCAN_MINR), --mask lo:hi,... [deg, laser frame], --bias [deg/s] (MAPPER_BIAS), --bb-w (MAPPER_BB_W),
//! --anchor x,y,yaw (map frame = start pose, default origin), --set key=value (Params fields), --traj <file>.
//! Output npz: cells (N×2, cell centres), res, nodes (keyframe poses), scale; like cache/map_<name>.npz.

use std::path::{Path, PathBuf};
use std::time::Instant;
use unicorn_mapper::{npz, Mapper, Params, Scan};
use unicorn_vehid::bag::{self, Cdr};

fn quat_row2(q: [f64; 4]) -> [f64; 3] {
    // third row of the rotation matrix of (x, y, z, w): the base z axis in the sensor frame
    let [x, y, z, w] = q;
    [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)]
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let Some(bag_path) = a.first().filter(|x| !x.starts_with("--")) else {
        eprintln!("usage: mapper <bag> -o <out.npz> [options], see the source header");
        std::process::exit(2);
    };
    let out = PathBuf::from(get("-o").unwrap_or_else(|| "map.npz".into()));
    let mut p = Params::default();
    if let Some(v) = get("--min-range") {
        p.min_range = v.parse().unwrap();
    }
    if let Some(v) = get("--bias") {
        p.bias = Some(v.parse::<f64>().unwrap().to_radians());
    }
    if let Some(v) = get("--bb-w") {
        p.bb_w = v.parse().unwrap();
    }
    if let Some(v) = get("--mask") {
        p.mask_deg = v.split(',').map(|s| {
            let (lo, hi) = s.split_once(':').unwrap();
            (lo.parse().unwrap(), hi.parse().unwrap())
        }).collect();
    }
    if let Some(v) = get("--anchor") {
        let f: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        p.anchor = [f[0], f[1], f[2]];
    }
    for (i, x) in a.iter().enumerate() {
        if x == "--set" {
            let (k, v) = a[i + 1].split_once('=').expect("--set key=value");
            let f = || v.parse::<f64>().unwrap();
            match k {
                "kf_dist" => p.kf_dist = f(),
                "kf_yaw" => p.kf_yaw = f(),
                "submap_n" => p.submap_n = f() as usize,
                "loop_n" => p.loop_n = f() as usize,
                "loop_dist" => p.loop_dist = f(),
                "loop_dt" => p.loop_dt = f(),
                "loop_min_inl" => p.loop_min_inl = f(),
                "loop_every" => p.loop_every = f() as usize,
                "beam_step" => p.beam_step = f() as usize,
                "max_range" => p.max_range = f(),
                "res" => p.res = f(),
                "min_hits" => p.min_hits = f() as u32,
                "use_loops" => p.use_loops = v == "1" || v == "true",
                _ => panic!("unknown parameter {k}"),
            }
        }
    }
    let t_start = Instant::now();
    // pass 1: static TF (IMU rotation, laser pose)
    let mut imu_row: Option<[f64; 3]> = None;
    let mut laser: Option<[f64; 3]> = None;
    bag::for_each(Path::new(bag_path), &["/tf_static"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let n = c.u32().unwrap_or(0);
        for _ in 0..n {
            let (Some(_), Some(_), Some(parent), Some(child)) = (c.i32(), c.u32(), c.str(), c.str()) else { return };
            let (Some(t), Some(q)) = (c.f64s(3), c.f64s(4)) else { return };
            let q = [q[0], q[1], q[2], q[3]];
            if parent == "base_link" && child == "imu_link" {
                imu_row = Some(quat_row2(q));
            }
            if parent == "base_link" && (child == "laser" || child == "gl5_laser") {
                let yaw = (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
                laser = Some([t[0], t[1], yaw]);
            }
        }
    })
    .unwrap();
    if let Some(v) = get("--imu-rpy") {
        let f: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        let (r, pi) = (f[0], f[1]);
        imu_row = Some([-pi.sin(), pi.cos() * r.sin(), pi.cos() * r.cos()]);
    }
    let imu_row = imu_row.expect("no base_link -> imu_link in /tf_static (give --imu-rpy)");
    let mut laser = laser.expect("no base_link -> laser in /tf_static");
    if let Some(v) = get("--laser-yaw") {
        laser[2] = v.parse().unwrap();
    }
    p.laser = laser;
    eprintln!("laser {laser:?}, imu z row {imu_row:?}");
    let mut m = Mapper::new(p.clone());
    // pass 2: the data, in bag order (header stamps)
    let (mut n_scan, mut n_imu, mut n_odom) = (0usize, 0usize, 0usize);
    let (mut worst, mut busy) = (0.0f64, 0.0f64);
    bag::for_each(Path::new(bag_path), &["/scan", "/imu/data_raw", "/microstrain/imu/data_raw", "/vesc/odom"], |tp, _, msg| {
        let Some(mut c) = Cdr::new(msg) else { return };
        let Some(ts) = c.header() else { return };
        match tp {
            "/scan" => {
                let f = |c: &mut Cdr| c.take(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())));
                let (Some(amin), Some(_), Some(ainc), Some(tinc)) = (f(&mut c), f(&mut c), f(&mut c), f(&mut c)) else { return };
                for _ in 0..3 {
                    f(&mut c);
                }
                let n = c.u32().unwrap_or(0) as usize;
                let ranges: Vec<f32> = (0..n).filter_map(|_| c.take(4).map(|b| f32::from_le_bytes(b.try_into().unwrap()))).collect();
                n_scan += 1;
                let t = Instant::now();
                m.push_scan(Scan { t0: ts, dt_beam: tinc, angle_min: amin, angle_inc: ainc, ranges });
                let d = t.elapsed().as_secs_f64();
                worst = worst.max(d);
                busy += d;
            }
            "/vesc/odom" => {
                c.string();
                c.f64s(7);
                c.f64s(36);
                if let Some(v) = c.f64s(1) {
                    n_odom += 1;
                    m.push_odom(ts, v[0]);
                }
            }
            _ => {
                c.f64s(4 + 9);
                if let Some(w) = c.f64s(3) {
                    n_imu += 1;
                    m.push_imu(ts, imu_row[0] * w[0] + imu_row[1] * w[1] + imu_row[2] * w[2]);
                }
            }
        }
    })
    .unwrap();
    let t_read = t_start.elapsed().as_secs_f64();
    eprintln!("mapping work: {busy:.1} s in all, slowest scan step {:.0} ms", worst * 1e3);
    m.finish();
    let st = m.stats();
    let cells = m.render();
    let el = t_start.elapsed().as_secs_f64();
    eprintln!(
        "{n_scan} scans, {n_imu} imu, {n_odom} odom; keyframes {}  loops {}  wheel scale {:.4}  gyro bias {:+.3} deg/s  cost {:.0}  ({} optimizations)",
        st.keyframes, st.loops, st.scale, st.bias.to_degrees(), st.cost, st.optimizations
    );
    let nodes: Vec<f64> = m.nodes.iter().flat_map(|x| x.iter().copied()).collect();
    npz::write(
        &out,
        &[
            npz::Arr { name: "cells", shape: vec![cells.len(), 2], data: cells.iter().flat_map(|c| [c.0, c.1]).collect() },
            npz::Arr { name: "res", shape: vec![], data: vec![p.res] },
            npz::Arr { name: "nodes", shape: vec![m.nodes.len(), 3], data: nodes },
            npz::Arr { name: "scale", shape: vec![], data: vec![st.scale] },
            npz::Arr { name: "align", shape: vec![3], data: vec![0.0, 0.0, 0.0] },
        ],
    )
    .unwrap();
    if let Some(tf) = get("--traj") {
        let s: String = m.trajectory().iter().map(|(t, x)| format!("{t:.6} {:.4} {:.4} {:.5}\n", x[0], x[1], x[2])).collect();
        std::fs::write(tf, s).unwrap();
    }
    println!("MAP_DONE {}: cells {}  read {t_read:.1} s, total {el:.1} s", out.display(), cells.len());
}
