//! Does the car follow the local (A*) path? For every /astar/path (map frame) at time t: the car's distance from that
//! path's polyline at t + 0.3 / 0.6 / 1.0 s, signed (+ = left of the path's direction), split by how far the plan
//! leaves the raceline (/astar/state max_offset). Prints the worst moments too.
//!
//!     cargo run --release -p unicorn-vehid --bin follow -- <bag>

use std::path::Path;
use unicorn_vehid::bag::{self, Cdr};

fn main() {
    let b = std::env::args().nth(1).expect("usage: follow <bag>");
    let mut od: Vec<(f64, [f64; 3])> = vec![];
    let mut plans: Vec<(f64, Vec<(f64, f64)>)> = vec![];
    let mut offs: Vec<(f64, f64, f64)> = vec![];
    bag::for_each(Path::new(&b), &["/car_state/odom", "/astar/path", "/astar/state"], |tp, t, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        match tp {
            "/car_state/odom" => {
                c.header();
                c.string();
                if let Some(p) = c.f64s(7) {
                    c.f64s(36);
                    let v = c.f64s(1).map_or(0.0, |x| x[0]);
                    od.push((t, [p[0], p[1], v]));
                }
            }
            "/astar/path" => {
                c.header();
                let n = c.u32().unwrap_or(0);
                let pts: Option<Vec<(f64, f64)>> = (0..n)
                    .map(|_| {
                        c.header()?;
                        let p = c.f64s(7)?;
                        Some((p[0], p[1]))
                    })
                    .collect();
                if let Some(p) = pts {
                    plans.push((t, p));
                }
            }
            _ => {
                if let Some(s) = c.str() {
                    let j: serde_json::Value = serde_json::from_str(&s).unwrap_or_default();
                    let g = |k: &str| j.get(k).and_then(serde_json::Value::as_f64).unwrap_or(f64::NAN);
                    offs.push((t, g("max_offset"), g("d")));
                }
            }
        }
    })
    .unwrap();
    od.sort_by(|a, b| a.0.total_cmp(&b.0));
    plans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let t0 = od[0].0;
    let at = |t: f64| od[od.partition_point(|o| o.0 < t).min(od.len() - 1)].1;
    let off_at = |t: f64| offs.get(offs.partition_point(|o| o.0 < t).min(offs.len().saturating_sub(1))).map_or(f64::NAN, |o| o.1);
    // signed distance of p from a polyline, and whether p projects inside it
    let dist = |pl: &[(f64, f64)], p: (f64, f64)| -> Option<f64> {
        let mut best: Option<(f64, f64)> = None;
        for w in pl.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let l2 = dx * dx + dy * dy;
            if l2 < 1e-9 {
                continue;
            }
            let u = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2;
            let uc = u.clamp(0.0, 1.0);
            let (qx, qy) = (a.0 + uc * dx, a.1 + uc * dy);
            let d = (p.0 - qx).hypot(p.1 - qy);
            let sign = if dx * (p.1 - a.1) - dy * (p.0 - a.0) >= 0.0 { 1.0 } else { -1.0 };
            if best.is_none_or(|bb| d < bb.0) {
                best = Some((d, sign * d));
            }
        }
        best.map(|b| b.1)
    };
    for dt in [0.3, 0.6, 1.0] {
        let mut groups: [(&str, Vec<f64>); 3] = [("on the line (plan off < 5 cm)", vec![]), ("avoiding (5-20 cm)", vec![]), ("avoiding (> 20 cm)", vec![])];
        let mut worst: Vec<(f64, f64, f64, f64)> = vec![];
        for (t, pl) in plans.iter().step_by(2) {
            if pl.len() < 3 || *t + dt > od.last().unwrap().0 {
                continue;
            }
            let [x, y, v] = at(t + dt);
            if v < 0.5 {
                continue;
            }
            let Some(e) = dist(pl, (x, y)) else { continue };
            let o = off_at(*t);
            let g = if o < 0.05 { 0 } else if o < 0.2 { 1 } else { 2 };
            groups[g].1.push(e);
            worst.push((e.abs(), *t - t0, v, o));
        }
        println!("car vs the plan made {dt} s earlier:");
        for (name, mut e) in groups {
            if e.is_empty() {
                continue;
            }
            let n = e.len();
            let mean = e.iter().sum::<f64>() / n as f64;
            e.iter_mut().for_each(|x| *x = x.abs());
            e.sort_by(f64::total_cmp);
            println!(
                "  {name:32} n {n:5}  mean (signed) {:+5.1} cm  median |e| {:4.1}  p90 {:4.1}  max {:4.1} cm",
                mean * 100.0,
                e[n / 2] * 100.0,
                e[n * 9 / 10] * 100.0,
                e[n - 1] * 100.0
            );
        }
        if dt == 0.6 {
            worst.sort_by(|a, b| b.0.total_cmp(&a.0));
            let mut shown: Vec<f64> = vec![];
            for w in worst {
                if shown.iter().any(|&s| (s - w.1).abs() < 1.0) {
                    continue;
                }
                println!("    worst: t {:6.1} s  |e| {:4.1} cm  v {:.1}  plan offset {:.2} m", w.1, w.0 * 100.0, w.2, w.3);
                shown.push(w.1);
                if shown.len() == 8 {
                    break;
                }
            }
        }
    }

    // plan changes: how far the plan made 0.3 s later lies from this one, 0.5-2.5 m ahead of the car (same place)
    println!("plan changes within 0.3 s (newer plan's points 0.5-2.5 m ahead vs the older plan):");
    let mut jumps: Vec<(f64, f64, f64)> = vec![];
    for (i, (t, pl)) in plans.iter().enumerate().step_by(2) {
        let j = plans.partition_point(|p| p.0 < t + 0.3);
        let Some((t2, pl2)) = plans.get(j) else { break };
        if pl.len() < 3 || pl2.len() < 3 || i == j {
            continue;
        }
        let [x, y, v] = at(*t2);
        if v < 0.5 {
            continue;
        }
        let m = pl2
            .iter()
            .filter(|q| {
                let r = (q.0 - x).hypot(q.1 - y);
                (0.5..2.5).contains(&r)
            })
            .filter_map(|q| dist(pl, *q))
            .map(f64::abs)
            .fold(0.0, f64::max);
        jumps.push((m, *t2 - t0, off_at(*t2)));
    }
    let mut js: Vec<f64> = jumps.iter().map(|j| j.0).collect();
    js.sort_by(f64::total_cmp);
    let n = js.len();
    println!("  n {n}  median {:.1} cm  p90 {:.1}  p99 {:.1}  max {:.1} cm; > 10 cm: {} ({:.1} %)", js[n / 2] * 100.0, js[n * 9 / 10] * 100.0, js[n * 99 / 100] * 100.0, js[n - 1] * 100.0, js.iter().filter(|&&x| x > 0.1).count(), 100.0 * js.iter().filter(|&&x| x > 0.1).count() as f64 / n as f64);
    jumps.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut shown: Vec<f64> = vec![];
    for jmp in jumps {
        if shown.iter().any(|&s| (s - jmp.1).abs() < 1.0) {
            continue;
        }
        println!("    jump: t {:6.1} s  {:4.1} cm  plan offset {:.2} m", jmp.1, jmp.0 * 100.0, jmp.2);
        shown.push(jmp.1);
        if shown.len() == 10 {
            break;
        }
    }
}
