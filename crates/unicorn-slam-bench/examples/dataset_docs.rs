//! Exports small CSVs for the dataset documentation figures (xavis `data-index/`).
//! Reads only; never writes next to the inputs.
//!
//! Usage:
//!   dataset_docs pbstream <f.pbstream> <out_dir>
//!       nodes.csv  traj,node,t,gx,gy,gyaw,ga_yaw,lx,ly,lyaw,npts   (global/local pose as stored,
//!                  ga_yaw = yaw of the node's gravity alignment; world point = Embed(gx,gy,gyaw)
//!                  * ga^-1 * p, i.e. the 2D pose to place points with is gyaw - ga_yaw)
//!       points.csv node,x,y      filtered gravity-aligned point cloud of every node (node frame)
//!       odom.csv   t,x,y,yaw     wheel-odometry messages stored in the pbstream
//!       counts.json              number of SerializedData messages per kind
//!   dataset_docs usds <data.usds> <out_dir> [scan_every]
//!       truth.csv  t,x,y,yaw,v   (v from consecutive truth poses)
//!       odom.csv   t,x,y,yaw,v,w
//!       scanpts.csv scan,t,x,y   endpoints of every `scan_every`-th scan (default 4), every 4th
//!                  beam, placed at the true pose at the scan time (no per-beam unwarping)
//!       meta.json
//!
//! The pbstream messages are gzip members; this example has no gzip dependency, so each member
//! is decompressed with the system `gzip -dc`.

use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};
use unicorn_slam::geometry::Pose2;
use unicorn_slam::io::pbstream::{cartographer_time_to_unix, PbStream};
use unicorn_slam::io::protowire::{fields, push_repeated_varint};
use unicorn_slam_bench::dataset::{interpolate, Dataset};

type Res<T> = Result<T, Box<dyn std::error::Error>>;

const MAGIC: u64 = 0x7b1d1f7b5bf501db;

fn gunzip(b: &[u8]) -> Res<Vec<u8>> {
    let mut c = Command::new("gzip")
        .arg("-dc")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()?;
    let mut stdin = c.stdin.take().ok_or("no stdin")?;
    let input = b.to_vec();
    let w = std::thread::spawn(move || stdin.write_all(&input));
    let out = c.wait_with_output()?;
    w.join().map_err(|_| "writer panicked")??;
    if !out.status.success() {
        return Err("gzip failed".into());
    }
    Ok(out.stdout)
}

fn messages(bytes: &[u8]) -> Res<Vec<Vec<u8>>> {
    let rd = |p: usize| -> Res<u64> {
        Ok(u64::from_le_bytes(
            bytes.get(p..p + 8).ok_or("truncated")?.try_into()?,
        ))
    };
    if rd(0)? != MAGIC {
        return Err("bad magic".into());
    }
    let mut pos = 8;
    let mut out = Vec::new();
    while pos < bytes.len() {
        let n = rd(pos)? as usize;
        pos += 8;
        let end = pos.checked_add(n).ok_or("overflow")?;
        out.push(gunzip(bytes.get(pos..end).ok_or("truncated message")?)?);
        pos = end;
    }
    Ok(out)
}

/// (translation, quaternion x y z w) of a transform.proto.Rigid3d.
fn rigid3d(b: &[u8]) -> Res<([f64; 3], [f64; 4])> {
    let (mut t, mut q) = ([0.0; 3], [0.0, 0.0, 0.0, 1.0]);
    for f in fields(b) {
        let (n, v) = f?;
        match n {
            1 => {
                for g in fields(v.bytes()) {
                    let (k, w) = g?;
                    if (1..=3).contains(&k) {
                        t[k as usize - 1] = w.f64();
                    }
                }
            }
            2 => q = quat(v.bytes())?,
            _ => {}
        }
    }
    Ok((t, q))
}

fn quat(b: &[u8]) -> Res<[f64; 4]> {
    let mut q = [0.0, 0.0, 0.0, 1.0];
    for g in fields(b) {
        let (k, w) = g?;
        if (1..=4).contains(&k) {
            q[k as usize - 1] = w.f64();
        }
    }
    Ok(q)
}

fn yaw(q: [f64; 4]) -> f64 {
    let [x, y, z, w] = q;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

/// Decodes a sensor.proto.CompressedPointCloud (cartographer/sensor/compressed_point_cloud.cc:
/// 1 mm precision, 10 bits per coordinate inside 2^10-cell blocks).
fn compressed_cloud(b: &[u8]) -> Res<Vec<[f32; 3]>> {
    let (mut n, mut data) = (0usize, Vec::new());
    for f in fields(b) {
        let (k, v) = f?;
        match k {
            1 => n = v.i64() as usize,
            3 => push_repeated_varint(&v, &mut data)?,
            _ => {}
        }
    }
    let (mask, bits, prec) = ((1i64 << 10) - 1, 10, 1e-3f32);
    let (mut i, mut left_in_block, mut blk) = (0usize, 0i64, [0i64; 3]);
    let mut out = Vec::with_capacity(n);
    let get = |i: usize| -> Res<i64> { Ok(*data.get(i).ok_or("truncated cloud")? as i32 as i64) };
    while out.len() < n {
        if left_in_block == 0 {
            // Block header: number of points in the block, then the block's x, y, z.
            left_in_block = get(i)?;
            i += 1;
            for c in &mut blk {
                *c = get(i)? << bits;
                i += 1;
            }
        }
        let p = get(i)?;
        i += 1;
        left_in_block -= 1;
        out.push([
            (blk[0] + (p & mask)) as f32 * prec,
            (blk[1] + ((p >> bits) & mask)) as f32 * prec,
            (blk[2] + ((p >> (2 * bits)) & mask)) as f32 * prec,
        ]);
    }
    Ok(out)
}

fn pbstream(path: &Path, out: &Path) -> Res<()> {
    let s = PbStream::read(path)?;
    let bytes = std::fs::read(path)?;
    let msgs = messages(&bytes)?;
    let mut counts = std::collections::BTreeMap::<u32, usize>::new();
    // (traj, node) -> (ga_yaw, points)
    let mut node_data = std::collections::HashMap::new();
    let mut odom = String::from("t,x,y,yaw\n");
    for m in msgs.iter().skip(1) {
        for f in fields(m) {
            let (n, v) = f?;
            *counts.entry(n).or_default() += 1;
            match n {
                4 => {
                    let (mut id, mut ga, mut pts) = ((0i64, 0i64), 0.0, Vec::new());
                    for g in fields(v.bytes()) {
                        let (k, w) = g?;
                        match k {
                            1 => {
                                for h in fields(w.bytes()) {
                                    let (kk, ww) = h?;
                                    match kk {
                                        1 => id.0 = ww.i64(),
                                        2 => id.1 = ww.i64(),
                                        _ => {}
                                    }
                                }
                            }
                            5 => {
                                for h in fields(w.bytes()) {
                                    let (kk, ww) = h?;
                                    match kk {
                                        2 => ga = yaw(quat(ww.bytes())?),
                                        3 => pts = compressed_cloud(ww.bytes())?,
                                        _ => {}
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                    node_data.insert((id.0 as i32, id.1 as i32), (ga, pts));
                }
                7 => {
                    // OdometryData { trajectory_id = 1; sensor.OdometryData odometry_data = 2 }
                    for g in fields(v.bytes()) {
                        let (k, w) = g?;
                        if k == 2 {
                            let (mut t, mut p) = (0.0, ([0.0; 3], [0.0, 0.0, 0.0, 1.0]));
                            for h in fields(w.bytes()) {
                                let (kk, ww) = h?;
                                match kk {
                                    1 => t = cartographer_time_to_unix(ww.i64()),
                                    2 => p = rigid3d(ww.bytes())?,
                                    _ => {}
                                }
                            }
                            odom += &format!(
                                "{:.6},{:.5},{:.5},{:.6}\n",
                                t,
                                p.0[0],
                                p.0[1],
                                yaw(p.1)
                            );
                        }
                    }
                }
                _ => {}
            }
        }
    }
    std::fs::create_dir_all(out)?;
    let mut nodes = String::from("traj,node,t,gx,gy,gyaw,ga_yaw,lx,ly,lyaw,npts\n");
    let mut points = String::from("node,x,y\n");
    for n in &s.nodes {
        let (ga, pts) = node_data
            .get(&(n.trajectory_id, n.node_index))
            .cloned()
            .unwrap_or((0.0, Vec::new()));
        let l = n.local_pose.unwrap_or(Pose2::IDENTITY);
        nodes += &format!(
            "{},{},{:.6},{:.5},{:.5},{:.6},{:.6},{:.5},{:.5},{:.6},{}\n",
            n.trajectory_id,
            n.node_index,
            n.time,
            n.global_pose.x,
            n.global_pose.y,
            n.global_pose.theta,
            ga,
            l.x,
            l.y,
            l.theta,
            pts.len()
        );
        for p in &pts {
            points += &format!("{},{:.3},{:.3}\n", n.node_index, p[0], p[1]);
        }
    }
    std::fs::write(out.join("nodes.csv"), nodes)?;
    std::fs::write(out.join("points.csv"), points)?;
    std::fs::write(out.join("odom.csv"), odom)?;
    let names = [
        (1, "pose_graph"),
        (2, "trajectory_builder_options"),
        (3, "submap"),
        (4, "node"),
        (5, "trajectory_data"),
        (6, "imu_data"),
        (7, "odometry_data"),
        (8, "fixed_frame_pose_data"),
        (9, "landmark_data"),
    ];
    let c: serde_json::Map<String, serde_json::Value> = counts
        .iter()
        .map(|(k, v)| {
            let name = names
                .iter()
                .find(|x| x.0 == *k)
                .map(|x| x.1.to_string())
                .unwrap_or(format!("field_{k}"));
            (name, serde_json::json!(v))
        })
        .collect();
    let summary = serde_json::json!({
        "messages": msgs.len(),
        "counts": c,
        "nodes": s.nodes.len(),
        "submaps": s.submaps.len(),
        "constraints": s.num_constraints,
        "inter_constraints": s.num_inter_constraints,
        "format_version": s.format_version,
    });
    std::fs::write(out.join("counts.json"), serde_json::to_string_pretty(&summary)?)?;
    println!("{summary}");
    Ok(())
}

fn usds(path: &Path, out: &Path, every: usize) -> Res<()> {
    let d = Dataset::load(path)?;
    std::fs::create_dir_all(out)?;
    let mut tr = String::from("t,x,y,yaw,v\n");
    for (i, (t, p)) in d.truth.iter().enumerate() {
        let v = if i > 0 {
            let (t0, p0) = d.truth[i - 1];
            (p.x - p0.x).hypot(p.y - p0.y) / (t - t0).max(1e-9)
        } else {
            0.0
        };
        tr += &format!("{:.4},{:.4},{:.4},{:.5},{:.3}\n", t, p.x, p.y, p.theta, v);
    }
    std::fs::write(out.join("truth.csv"), tr)?;
    let mut od = String::from("t,x,y,yaw,v,w\n");
    for o in &d.odom {
        od += &format!(
            "{:.4},{:.4},{:.4},{:.5},{:.3},{:.4}\n",
            o.time, o.pose.x, o.pose.y, o.pose.theta, o.v, o.w
        );
    }
    std::fs::write(out.join("odom.csv"), od)?;
    let l2b = d.laser_to_base();
    let mut sp = String::from("scan,t,x,y\n");
    if !d.truth.is_empty() {
        for (k, s) in d.scans.iter().enumerate().step_by(every.max(1)) {
            let Some(b) = interpolate(&d.truth, s.time) else {
                continue;
            };
            let lp = b.compose(&l2b);
            for (i, &r) in s.ranges.iter().enumerate().step_by(4) {
                if !r.is_finite() || r as f64 >= d.meta.range_max || r < 0.05 {
                    continue;
                }
                let a = s.angle_min as f64 + i as f64 * s.angle_increment as f64;
                let w = lp.apply([r as f64 * a.cos(), r as f64 * a.sin()]);
                sp += &format!("{},{:.3},{:.3},{:.3}\n", k, s.time, w[0], w[1]);
            }
        }
    }
    std::fs::write(out.join("scanpts.csv"), sp)?;
    let meta = serde_json::json!({
        "meta": d.meta,
        "scans": d.scans.len(),
        "imu": d.imu.len(),
        "odom": d.odom.len(),
        "truth": d.truth.len(),
        "duration_s": d.truth.last().map(|x| x.0).or(d.scans.last().map(|s| s.time)),
        "first_scan_t": d.scans.first().map(|s| s.time),
        "beams": d.scans.first().map(|s| s.ranges.len()),
    });
    std::fs::write(out.join("meta.json"), serde_json::to_string_pretty(&meta)?)?;
    Ok(())
}

fn main() -> Res<()> {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(String::as_str) {
        Some("pbstream") if a.len() >= 4 => pbstream(Path::new(&a[2]), Path::new(&a[3])),
        Some("usds") if a.len() >= 4 => usds(
            Path::new(&a[2]),
            Path::new(&a[3]),
            a.get(4).and_then(|x| x.parse().ok()).unwrap_or(4),
        ),
        _ => Err("usage: dataset_docs pbstream <f.pbstream> <out_dir> | usds <data.usds> <out_dir> [scan_every]".into()),
    }
}
