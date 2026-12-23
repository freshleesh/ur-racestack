//! A local planner's plans (nav_msgs/Path, z = planned speed) against where the car went (/car_state/odom), and how
//! much consecutive plans differ. Independent of replanning: each plan is judged by itself.
//!
//!     planeval <bag> [--path /astar/path] [--odom /car_state/odom] [--horizons 0.3,0.5,1.0] [--csv out.csv]
//!
//! Prediction error at horizon h: the plan received at t says (planned speeds integrated from the point nearest the car
//! at t) where the car is at t + h; compared with the recorded pose at t + h, split along / across the plan.
//! Plan change: for each plan, the largest lateral distance of its first `--change-len` m (6) from the previous plan.
use std::path::PathBuf;
use unicorn_vehid::bag::{for_each, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let Some(bag) = a.first().map(PathBuf::from) else {
        eprintln!("usage: planeval <bag> [--path /astar/path] [--odom /car_state/odom] [--horizons 0.3,0.5,1.0] [--csv out.csv]");
        std::process::exit(2);
    };
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let path_t = get("--path").unwrap_or("/astar/path".into());
    let odom_t = get("--odom").unwrap_or("/car_state/odom".into());
    let hs: Vec<f64> = get("--horizons").unwrap_or("0.3,0.5,1.0".into()).split(',').filter_map(|v| v.parse().ok()).collect();
    let change_len: f64 = get("--change-len").and_then(|v| v.parse().ok()).unwrap_or(6.0);
    let mut plans: Vec<(f64, Vec<[f64; 3]>)> = vec![];
    let mut odom: Vec<(f64, f64, f64)> = vec![];
    for_each(&bag, &[path_t.as_str(), odom_t.as_str()], |tp, tl, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let Some(ts) = c.header() else { return };
        if tp == path_t {
            let Some(n) = c.u32() else { return };
            let mut pts = Vec::with_capacity(n as usize);
            for _ in 0..n {
                if c.header().is_none() {
                    return;
                }
                let Some(p) = c.f64s(7) else { return };
                pts.push([p[0], p[1], p[2]]);
            }
            let t = if ts > 1e9 { ts } else { tl };
            if pts.len() >= 2 {
                plans.push((t, pts));
            }
        } else {
            c.string();
            if let Some(p) = c.f64s(3) {
                odom.push((if ts > 1e9 { ts } else { tl }, p[0], p[1]));
            }
        }
    })
    .unwrap_or_else(|e| {
        eprintln!("error: {e}");
        std::process::exit(1);
    });
    odom.sort_by(|x, y| x.0.total_cmp(&y.0));
    let pose_at = |t: f64| -> Option<(f64, f64)> {
        let i = odom.partition_point(|o| o.0 < t);
        if i == 0 || i >= odom.len() || odom[i].0 - odom[i - 1].0 > 0.1 {
            return None;
        }
        let (p, q) = (odom[i - 1], odom[i]);
        let f = (t - p.0) / (q.0 - p.0);
        Some((p.1 + f * (q.1 - p.1), p.2 + f * (q.2 - p.2)))
    };
    // nearest point index on a polyline and the signed lateral offset (left +) / arc length there
    let project = |pts: &[[f64; 3]], x: f64, y: f64| -> (usize, f64) {
        let mut best = (0usize, f64::INFINITY, 0.0);
        for k in 0..pts.len() - 1 {
            let (a, b) = (pts[k], pts[k + 1]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = (dx * dx + dy * dy).max(1e-12);
            let u = (((x - a[0]) * dx + (y - a[1]) * dy) / l2).clamp(0.0, 1.0);
            let (px, py) = (a[0] + u * dx, a[1] + u * dy);
            let d = (x - px).hypot(y - py);
            if d < best.1 {
                let side = (dx * (y - a[1]) - dy * (x - a[0])).signum();
                best = (k, d, side * d);
            }
        }
        (best.0, best.2)
    };
    let mut csv = String::from("t,plan_change");
    for h in &hs {
        csv.push_str(&format!(",along_{h},across_{h}"));
    }
    csv.push('\n');
    let mut errs: Vec<(Vec<f64>, Vec<f64>)> = hs.iter().map(|_| (vec![], vec![])).collect();
    let mut changes = vec![];
    for (pi, (t, pts)) in plans.iter().enumerate() {
        let Some((cx, cy)) = pose_at(*t) else { continue };
        let (k0, _) = project(pts, cx, cy);
        // time along the plan from k0
        let mut tt = vec![0.0; pts.len()];
        for k in k0 + 1..pts.len() {
            let ds = (pts[k][0] - pts[k - 1][0]).hypot(pts[k][1] - pts[k - 1][1]);
            let v = 0.5 * (pts[k][2] + pts[k - 1][2]).max(0.3);
            tt[k] = tt[k - 1] + ds / v;
        }
        let mut row = format!("{t:.4}");
        // plan change vs the previous plan over the first change_len m from the car
        let mut ch = f64::NAN;
        if pi > 0 {
            let prev = &plans[pi - 1].1;
            let mut acc = 0.0;
            let mut mx: f64 = 0.0;
            for k in k0..pts.len() {
                if k > k0 {
                    acc += (pts[k][0] - pts[k - 1][0]).hypot(pts[k][1] - pts[k - 1][1]);
                }
                if acc > change_len {
                    break;
                }
                mx = mx.max(project(prev, pts[k][0], pts[k][1]).1.abs());
            }
            ch = mx;
            changes.push(mx);
        }
        row.push_str(&format!(",{ch:.4}"));
        for (hi, h) in hs.iter().enumerate() {
            let k = tt.partition_point(|&x| x < *h);
            let (mut a_e, mut c_e) = (f64::NAN, f64::NAN);
            if k > k0 && k < pts.len() {
                let f = (h - tt[k - 1]) / (tt[k] - tt[k - 1]).max(1e-9);
                let (px, py) = (pts[k - 1][0] + f * (pts[k][0] - pts[k - 1][0]), pts[k - 1][1] + f * (pts[k][1] - pts[k - 1][1]));
                if let Some((x, y)) = pose_at(t + h) {
                    let (dx, dy) = (pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]);
                    let l = dx.hypot(dy).max(1e-9);
                    let (ux, uy) = (dx / l, dy / l);
                    a_e = (x - px) * ux + (y - py) * uy;
                    c_e = -(x - px) * uy + (y - py) * ux;
                    errs[hi].0.push(a_e);
                    errs[hi].1.push(c_e);
                }
            }
            row.push_str(&format!(",{a_e:.4},{c_e:.4}"));
        }
        csv.push_str(&row);
        csv.push('\n');
    }
    let pct = |v: &mut Vec<f64>, q: f64| {
        v.sort_by(f64::total_cmp);
        v.get(((v.len() as f64 - 1.0) * q) as usize).copied().unwrap_or(f64::NAN)
    };
    println!("{} plans, {} odom", plans.len(), odom.len());
    for (hi, h) in hs.iter().enumerate() {
        let (mut al, mut ac) = (errs[hi].0.clone(), errs[hi].1.clone());
        let n = al.len();
        let mean_al = al.iter().sum::<f64>() / n.max(1) as f64;
        let mut aal: Vec<f64> = al.iter().map(|x| x.abs()).collect();
        let mut aac: Vec<f64> = ac.iter().map(|x| x.abs()).collect();
        println!(
            "horizon {h:.1} s (n {n}): along mean {:+.1} cm (+ = ahead of plan), |along| p50 {:.1} p95 {:.1} cm | |across| p50 {:.1} p95 {:.1} max {:.1} cm",
            100.0 * mean_al, 100.0 * pct(&mut aal, 0.5), 100.0 * pct(&mut aal, 0.95), 100.0 * pct(&mut aac, 0.5), 100.0 * pct(&mut aac, 0.95), 100.0 * pct(&mut aac, 1.0)
        );
        let _ = (&mut al, &mut ac);
    }
    let n = changes.len();
    println!(
        "plan change over the first {change_len} m vs the previous plan: p50 {:.1} p90 {:.1} p99 {:.1} max {:.1} cm; > 10 cm in {} of {n}",
        100.0 * pct(&mut changes.clone(), 0.5), 100.0 * pct(&mut changes.clone(), 0.9), 100.0 * pct(&mut changes.clone(), 0.99), 100.0 * pct(&mut changes.clone(), 1.0),
        changes.iter().filter(|&&c| c > 0.1).count()
    );
    if let Some(p) = get("--csv") {
        std::fs::write(p, csv).unwrap();
    }
}
