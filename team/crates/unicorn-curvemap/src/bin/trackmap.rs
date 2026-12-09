//! A bag -> the map locest drives on, in one go (Rust port of the map pipeline of tools/loc_data):
//! unicorn-mapper (cells + trajectory) -> curvemap extract -> refine on every 2nd scan placed with the mapper's poses
//! -> deloop -> <out>/locest/curves.npz, <out>/locest/map.npz (cells), <out>/grid/<name>.pgm/yaml (from the curves),
//! <out>/grid/trajectory.txt.
//!
//!     cargo run --release -p unicorn-curvemap --bin trackmap -- <bag> --out <map dir> [--name <name>]
//!         [mapper options: --imu-rpy r,p,y --laser-yaw --min-range --bias --bb-w --anchor x,y,yaw --mask lo:hi,...]
//!         [--min-len 2.0] [--band 0.15] [--min-hits 30] [--iters 3] [--from-cells <map.npz> --traj <trajectory.txt>]

use std::path::{Path, PathBuf};
use std::time::Instant;
use unicorn_curvemap::{curves_of, extract, io, refine};
use unicorn_mapper::{npz, Mapper, Params, Scan};
use unicorn_vehid::bag::{self, Cdr};

fn quat_row2(q: [f64; 4]) -> [f64; 3] {
    let [x, y, z, w] = q;
    [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)]
}

/// The mapper on a bag (same reading as unicorn-mapper's `mapper` bin).
fn run_mapper(bag_path: &str, a: &[String]) -> Mapper {
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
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
        p.mask_deg = v.split(',').filter_map(|s| s.split_once(':')).map(|(lo, hi)| (lo.parse().unwrap(), hi.parse().unwrap())).collect();
    }
    if let Some(v) = get("--anchor") {
        let f: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        p.anchor = [f[0], f[1], f[2]];
    }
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
                laser = Some([t[0], t[1], (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))]);
            }
        }
    })
    .unwrap();
    if let Some(v) = get("--imu-rpy") {
        let f: Vec<f64> = v.split(',').map(|x| x.parse().unwrap()).collect();
        imu_row = Some([-f[1].sin(), f[1].cos() * f[0].sin(), f[1].cos() * f[0].cos()]);
    }
    let imu_row = imu_row.expect("no base_link -> imu_link in /tf_static (give --imu-rpy)");
    let mut laser = laser.expect("no base_link -> laser in /tf_static");
    if let Some(v) = get("--laser-yaw") {
        laser[2] = v.parse().unwrap();
    }
    p.laser = laser;
    let mut m = Mapper::new(p);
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
                m.push_scan(Scan { t0: ts, dt_beam: tinc, angle_min: amin, angle_inc: ainc, ranges });
            }
            "/vesc/odom" => {
                c.string();
                c.f64s(7);
                c.f64s(36);
                if let Some(v) = c.f64s(1) {
                    m.push_odom(ts, v[0]);
                }
            }
            _ => {
                c.f64s(13);
                if let Some(w) = c.f64s(3) {
                    m.push_imu(ts, imu_row[0] * w[0] + imu_row[1] * w[1] + imu_row[2] * w[2]);
                }
            }
        }
    })
    .unwrap();
    m.finish();
    m
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let Some(bag_path) = a.first().filter(|x| !x.starts_with("--")).cloned() else {
        eprintln!("usage: trackmap <bag> --out <map dir> [options], see the source header");
        std::process::exit(2);
    };
    let out = PathBuf::from(get("--out").expect("--out <map dir>"));
    let name = get("--name").unwrap_or_else(|| out.file_name().map_or("map".into(), |n| n.to_string_lossy().to_string()));
    let mut ep = extract::Params::default();
    if let Some(v) = get("--min-len") {
        ep.min_len = v.parse().unwrap();
    }
    let mut rp = refine::Params::default();
    if let Some(v) = get("--band") {
        rp.band = v.parse().unwrap();
    }
    if let Some(v) = get("--min-hits") {
        rp.min_hits = v.parse().unwrap();
    }
    if let Some(v) = get("--iters") {
        rp.iters = v.parse().unwrap();
    }
    let t0 = Instant::now();
    let m = run_mapper(&bag_path, &a);
    let st = m.stats();
    let cells = m.render();
    let traj = m.trajectory();
    let mpts = m.placed_points(2);
    eprintln!(
        "mapper: {} keyframes, {} loops, wheel scale {:.4}, gyro bias {:+.3} deg/s, {} cells, {} scan points ({:.1} s)",
        st.keyframes,
        st.loops,
        st.scale,
        st.bias.to_degrees(),
        cells.len(),
        mpts.len(),
        t0.elapsed().as_secs_f64()
    );
    let tr: Vec<(f64, f64)> = traj.iter().step_by(20).map(|(_, x)| (x[0], x[1])).collect();
    if let Some(f) = get("--dump") {
        // inputs of the curve steps, for comparing with the Python tools
        npz::write(
            Path::new(&f),
            &[
                npz::Arr { name: "cells", shape: vec![cells.len(), 2], data: cells.iter().flat_map(|c| [c.0, c.1]).collect() },
                npz::Arr { name: "res", shape: vec![], data: vec![m.p.res] },
                npz::Arr { name: "traj", shape: vec![tr.len(), 2], data: tr.iter().flat_map(|c| [c.0, c.1]).collect() },
                npz::Arr { name: "mpts", shape: vec![mpts.len(), 4], data: mpts.iter().flat_map(|c| c.iter().copied()).collect() },
            ],
        )
        .unwrap();
    }
    let curves = curves_of(&cells, m.p.res, &tr, &mpts, &ep, &rp, &mut |s| eprintln!("{s}"));
    let loc = out.join("locest");
    std::fs::create_dir_all(&loc).unwrap();
    io::save_curves(&loc.join("curves.npz"), &curves).unwrap();
    let nodes: Vec<f64> = m.nodes.iter().flat_map(|x| x.iter().copied()).collect();
    npz::write(
        &loc.join("map.npz"),
        &[
            npz::Arr { name: "cells", shape: vec![cells.len(), 2], data: cells.iter().flat_map(|c| [c.0, c.1]).collect() },
            npz::Arr { name: "res", shape: vec![], data: vec![m.p.res] },
            npz::Arr { name: "nodes", shape: vec![m.nodes.len(), 3], data: nodes },
            npz::Arr { name: "scale", shape: vec![], data: vec![st.scale] },
        ],
    )
    .unwrap();
    let grid = out.join("grid");
    let (w, h, o) = io::write_grid(&grid, &name, &curves, 0.05).unwrap();
    let ts: String = traj.iter().map(|(t, x)| format!("{t:.6} {:.4} {:.4} {:.5}\n", x[0], x[1], x[2])).collect();
    std::fs::write(grid.join("trajectory.txt"), ts).unwrap();
    println!(
        "TRACKMAP_DONE {}: {} curves ({}), grid {w}x{h} at 0.05 m from ({:.2}, {:.2}), {:.1} s",
        out.display(),
        curves.len(),
        curves.iter().map(|c| format!("{:.1} m", c.len() as f64 * 0.01)).collect::<Vec<_>>().join(", "),
        o.0,
        o.1,
        t0.elapsed().as_secs_f64()
    );
}
