//! When does the lidar see a point of the map? For each /scan: beams ending within `r` of (x, y) in the map frame
//! (laser at base_link + 0.27 m, yaw -0.00785, pose from /car_state/odom), the range, and whether /obstacle_map/static
//! had a point there.
//!
//!     cargo run --release -p unicorn-vehid --bin probe -- <bag> x y [r=0.08]

use std::path::Path;
use unicorn_vehid::bag::{self, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 3 {
        eprintln!("usage: probe <bag> x y [r]");
        std::process::exit(2);
    }
    let (px, py): (f64, f64) = (a[1].parse().unwrap(), a[2].parse().unwrap());
    let r: f64 = a.get(3).map_or(0.08, |v| v.parse().unwrap());
    let mut od: Vec<(f64, [f64; 3])> = vec![];
    let mut scans: Vec<(f64, f64, f64, Vec<f32>)> = vec![];
    let mut st: Vec<(f64, bool)> = vec![];
    bag::for_each(Path::new(&a[0]), &["/car_state/odom", "/scan", "/obstacle_map/static"], |tp, t, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        match tp {
            "/car_state/odom" => {
                c.header();
                c.string();
                if let Some(p) = c.f64s(7) {
                    let yaw = (2.0 * (p[6] * p[5] + p[3] * p[4])).atan2(1.0 - 2.0 * (p[4] * p[4] + p[5] * p[5]));
                    od.push((t, [p[0], p[1], yaw]));
                }
            }
            "/scan" => {
                let f = |c: &mut Cdr| c.take(4).map(|b| f32::from_le_bytes(b.try_into().unwrap()));
                c.header();
                let (Some(amin), _, Some(ainc)) = (f(&mut c), f(&mut c), f(&mut c)) else { return };
                for _ in 0..4 {
                    f(&mut c);
                }
                let n = c.u32().unwrap_or(0) as usize;
                let rs: Vec<f32> = (0..n).filter_map(|_| f(&mut c)).collect();
                scans.push((t, f64::from(amin), f64::from(ainc), rs));
            }
            _ => {
                // PointCloud2: any point within r?
                let cl = (|| {
                    c.i32()?;
                    c.u32()?;
                    c.string()?;
                    let (h, w) = (c.u32()?, c.u32()?);
                    let nf = c.u32()?;
                    let mut offs = (0, 4);
                    for _ in 0..nf {
                        let name = c.str()?;
                        let o = c.u32()? as usize;
                        c.u8()?;
                        c.u32()?;
                        if name == "x" {
                            offs.0 = o;
                        }
                        if name == "y" {
                            offs.1 = o;
                        }
                    }
                    c.u8()?;
                    let step = c.u32()? as usize;
                    c.u32()?;
                    let d = c.bytes()?;
                    let g = |i: usize| f64::from(f32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]]));
                    Some((0..(w * h) as usize).any(|k| (g(k * step + offs.0) - px).hypot(g(k * step + offs.1) - py) < r))
                })();
                st.push((t, cl.unwrap_or(false)));
            }
        }
    })
    .unwrap();
    od.sort_by(|a, b| a.0.total_cmp(&b.0));
    st.sort_by(|a, b| a.0.total_cmp(&b.0));
    let t0 = od[0].0;
    let mut last_print = -1.0;
    for (t, amin, ainc, rs) in &scans {
        let i = od.partition_point(|o| o.0 < *t).min(od.len() - 1);
        let [x, y, yaw] = od[i].1;
        let (lx, ly, lyaw) = (x + 0.27 * yaw.cos(), y + 0.27 * yaw.sin(), yaw - 0.00785);
        let dist = (px - lx).hypot(py - ly);
        if dist > 8.0 {
            continue;
        }
        let hits: Vec<f64> = rs
            .iter()
            .enumerate()
            .filter(|(_, r)| r.is_finite() && **r > 0.05)
            .filter_map(|(k, &rr)| {
                let a = lyaw + amin + ainc * k as f64;
                let (ex, ey) = (lx + f64::from(rr) * a.cos(), ly + f64::from(rr) * a.sin());
                ((ex - px).hypot(ey - py) < r).then_some(f64::from(rr))
            })
            .collect();
        // the beam towards the point: what does it hit?
        let bearing = (py - ly).atan2(px - lx) - lyaw;
        let bearing = (bearing + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        let k = ((bearing - amin) / ainc).round();
        let toward = if k >= 0.0 && (k as usize) < rs.len() { f64::from(rs[k as usize]) } else { f64::NAN };
        let si = st.partition_point(|s| s.0 < *t);
        let in_map = si > 0 && st[si - 1].1;
        if t - t0 - last_print > 0.1 || !hits.is_empty() {
            println!(
                "{:7.2} dist {dist:4.2} m  beam toward {toward:5.2} m  hits {}  {}",
                t - t0,
                hits.len(),
                if in_map { "IN MAP" } else { "" }
            );
            last_print = t - t0;
        }
    }
}
