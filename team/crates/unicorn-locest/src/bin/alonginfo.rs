//! Where the along-track information of each scan comes from: every beam placed in the map with locest's pose (from a
//! `locreplay --diag` CSV), matched to the curves (|d| < 10 cm, face seen from the front), and its share of the
//! information along the car's heading, (n·heading)², summed by beam direction (front / side / rear) and range.
//!
//!     alonginfo <bag> <curves.npz> <diag.csv> <out.csv>
//!
//! out.csv per scan: t, n (beams matched), along / across information (Σ (n·u)², Σ (n·v)²), then along information by
//! direction (front |a| < 45°, side, rear |a| > 135°) and by range (0-2, 2-4, 4-6, 6+ m), and the farthest matched beam
//! with |n·heading| > 0.5 (a surface facing along the track).

use std::path::Path;
use unicorn_locest::CurveField;
use unicorn_vehid::bag::{self, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 4 {
        eprintln!("usage: alonginfo <bag> <curves.npz> <diag.csv> <out.csv>");
        std::process::exit(2);
    }
    let f = CurveField::load(Path::new(&a[1])).unwrap();
    // poses (t, x, y, yaw) from the diag CSV
    let txt = std::fs::read_to_string(&a[2]).unwrap();
    let poses: Vec<[f64; 4]> = txt
        .lines()
        .skip(1)
        .filter_map(|l| {
            let v: Vec<f64> = l.split(',').take(4).filter_map(|x| x.parse().ok()).collect();
            (v.len() == 4).then(|| [v[0], v[1], v[2], v[3]])
        })
        .collect();
    let pose_at = |t: f64| -> Option<[f64; 3]> {
        let i = poses.partition_point(|p| p[0] < t);
        if i == 0 || i >= poses.len() || poses[i][0] - poses[i - 1][0] > 0.2 {
            return None;
        }
        let (p, q) = (poses[i - 1], poses[i]);
        let k = (t - p[0]) / (q[0] - p[0]);
        Some([p[1] + k * (q[1] - p[1]), p[2] + k * (q[2] - p[2]), p[3] + k * unicorn_locest::wrap(q[3] - p[3])])
    };
    let mut laser = None;
    bag::for_each(Path::new(&a[0]), &["/tf_static"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let n = c.u32().unwrap_or(0);
        for _ in 0..n {
            let (Some(_), Some(_), Some(parent), Some(child)) = (c.i32(), c.u32(), c.str(), c.str()) else { return };
            let (Some(t), Some(q)) = (c.f64s(3), c.f64s(4)) else { return };
            if parent == "base_link" && (child == "laser" || child == "gl5_laser") {
                laser = Some([t[0], t[1], (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))]);
            }
        }
    })
    .unwrap();
    let laser = laser.expect("no laser TF");
    let mut out = String::from("t,n,along,across,front,side,rear,r0_2,r2_4,r4_6,r6p,far_along\n");
    bag::for_each(Path::new(&a[0]), &["/scan"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let Some(ts) = c.header() else { return };
        let g = |c: &mut Cdr| c.take(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())));
        let (Some(amin), Some(_), Some(ainc), Some(tinc)) = (g(&mut c), g(&mut c), g(&mut c), g(&mut c)) else { return };
        for _ in 0..3 {
            g(&mut c);
        }
        let n = c.u32().unwrap_or(0) as usize;
        let ranges: Vec<f32> = (0..n).filter_map(|_| c.take(4).map(|b| f32::from_le_bytes(b.try_into().unwrap()))).collect();
        let t_ref = ts + tinc * n.saturating_sub(1) as f64;
        let Some(x) = pose_at(t_ref) else { return };
        let (s, co) = x[2].sin_cos();
        let (ox, oy) = (x[0] + co * laser[0] - s * laser[1], x[1] + s * laser[0] + co * laser[1]);
        let (mut cnt, mut al, mut ac, mut far) = (0usize, 0.0, 0.0, 0.0f64);
        let mut dir = [0.0; 3];
        let mut rb = [0.0; 4];
        for (i, &r) in ranges.iter().enumerate() {
            let r = f64::from(r);
            if !(r.is_finite() && r > 0.3 && r < 12.0) {
                continue;
            }
            let ac_ang = amin + ainc * i as f64 + laser[2]; // beam angle in base_link
            let (bx, by) = (laser[0] + r * ac_ang.cos(), laser[1] + r * ac_ang.sin());
            let (mx, my) = (x[0] + co * bx - s * by, x[1] + s * bx + co * by);
            let (d, nx, ny) = f.query(mx, my);
            let (ux, uy) = (ox - mx, oy - my);
            let cs = (nx * ux + ny * uy) / ux.hypot(uy).max(1e-6);
            if !(d.abs() < 0.10 && cs > -0.1) {
                continue;
            }
            cnt += 1;
            let na = nx * co + ny * s; // normal along the heading
            let nc = -nx * s + ny * co;
            al += na * na;
            ac += nc * nc;
            let deg = unicorn_locest::wrap(ac_ang).to_degrees().abs();
            dir[if deg < 45.0 { 0 } else if deg > 135.0 { 2 } else { 1 }] += na * na;
            rb[((r / 2.0) as usize).min(3)] += na * na;
            if na.abs() > 0.5 {
                far = far.max(r);
            }
        }
        out.push_str(&format!("{t_ref:.4},{cnt},{al:.3},{ac:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{far:.2}\n", dir[0], dir[1], dir[2], rb[0], rb[1], rb[2], rb[3]));
    })
    .unwrap();
    std::fs::write(&a[3], out).unwrap();
}
