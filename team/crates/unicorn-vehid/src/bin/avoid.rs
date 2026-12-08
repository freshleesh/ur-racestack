//! Obstacle passes of an A* run: for every time the car passes close to an obstacle-map point, the clearance of the
//! car's body, the clearance the A* plan gave the same point, ff's tracking error, speed, and how far ahead the point
//! was first in the obstacle map.
//!
//!     cargo run --release -p unicorn-vehid --bin avoid -- <bag> [--sample]
//!
//! Body: base_link (rear axle) -0.125 .. +0.42 m, half width 0.143 m (nuc14, 545 x 286 mm).

use std::path::Path;
use unicorn_vehid::bag::{self, Cdr};

const REAR: f64 = 0.125;
const FRONT: f64 = 0.42;
const HALF: f64 = 0.143;

fn cloud(m: &[u8]) -> Option<(String, Vec<(f64, f64)>)> {
    let mut c = Cdr::new(m)?;
    c.i32()?;
    c.u32()?;
    let frame = c.str()?;
    let h = c.u32()?;
    let w = c.u32()?;
    let nf = c.u32()?;
    let (mut ox, mut oy) = (None, None);
    for _ in 0..nf {
        let name = c.str()?;
        let off = c.u32()?;
        let dt = c.u8()?;
        c.u32()?;
        if dt == 7 && name == "x" {
            ox = Some(off as usize);
        }
        if dt == 7 && name == "y" {
            oy = Some(off as usize);
        }
    }
    c.u8()?;
    let step = c.u32()? as usize;
    c.u32()?;
    let d = c.bytes()?;
    let (ox, oy) = (ox?, oy?);
    let f = |i: usize| f64::from(f32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]]));
    let pts = (0..(w * h) as usize).filter(|k| k * step + oy + 4 <= d.len()).map(|k| (f(k * step + ox), f(k * step + oy))).collect();
    Some((frame, pts))
}

fn string(m: &[u8]) -> Option<String> {
    Cdr::new(m)?.str()
}

fn odom(m: &[u8]) -> Option<[f64; 4]> {
    let mut c = Cdr::new(m)?;
    c.header()?;
    c.string()?;
    let p = c.f64s(7)?;
    c.f64s(36)?;
    let tw = c.f64s(6)?;
    let yaw = (2.0 * (p[6] * p[5] + p[3] * p[4])).atan2(1.0 - 2.0 * (p[4] * p[4] + p[5] * p[5]));
    Some([p[0], p[1], yaw, tw[0]])
}

fn path(m: &[u8]) -> Option<Vec<(f64, f64)>> {
    let mut c = Cdr::new(m)?;
    c.header()?;
    let n = c.u32()?;
    (0..n)
        .map(|_| {
            c.header()?;
            let p = c.f64s(7)?;
            Some((p[0], p[1]))
        })
        .collect()
}

fn f64_array(m: &[u8]) -> Option<Vec<f64>> {
    let mut c = Cdr::new(m)?;
    c.layout()?;
    let n = c.u32()? as usize;
    c.f64s(n)
}

/// Distance from a point (in the car frame) to the body rectangle; 0 inside.
fn body_dist(x: f64, y: f64) -> f64 {
    let dx = (x - FRONT).max(-REAR - x).max(0.0);
    let dy = (y.abs() - HALF).max(0.0);
    dx.hypot(dy)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let sample = args.iter().any(|a| a == "--sample");
    let dump = args.iter().position(|a| a == "--dump").and_then(|i| args.get(i + 1)).cloned();
    let Some(b) = args.iter().find(|a| !a.starts_with("--") && Some(*a) != dump.as_ref()) else {
        eprintln!("usage: avoid <bag> [--sample]");
        std::process::exit(2);
    };
    let mut od: Vec<(f64, [f64; 4])> = vec![];
    let mut st: Vec<(f64, Vec<(f64, f64)>)> = vec![];
    let mut plans: Vec<(f64, Vec<(f64, f64)>)> = vec![];
    let mut states: Vec<(f64, String)> = vec![];
    let mut ff: Vec<(f64, Vec<f64>)> = vec![];
    let mut frame = String::new();
    let mut dynp: Vec<(f64, Vec<(f64, f64)>)> = vec![];
    bag::for_each(Path::new(b), &["/car_state/odom", "/obstacle_map/static", "/obstacle_map/dynamic", "/astar/path", "/astar/state", "/ff/debug"], |tp, t, m| match tp {
        "/car_state/odom" => {
            if let Some(o) = odom(m) {
                od.push((t, o));
            }
        }
        "/obstacle_map/static" => {
            if let Some((f, p)) = cloud(m) {
                frame = f;
                st.push((t, p));
            }
        }
        "/obstacle_map/dynamic" => {
            if let Some((_, p)) = cloud(m) {
                dynp.push((t, p));
            }
        }
        "/astar/path" => {
            if let Some(p) = path(m) {
                plans.push((t, p));
            }
        }
        "/astar/state" => {
            if let Some(s) = string(m) {
                states.push((t, s));
            }
        }
        "/ff/debug" => {
            if let Some(v) = f64_array(m) {
                ff.push((t, v));
            }
        }
        _ => {}
    })
    .unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    for v in [&mut st, &mut plans] {
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    od.sort_by(|a, b| a.0.total_cmp(&b.0));
    println!("{} poses, {} obstacle clouds (frame {frame}), {} plans, {} states", od.len(), st.len(), plans.len(), states.len());
    if sample {
        for s in states.iter().step_by(states.len().max(5) / 5) {
            println!("  {:.1}: {}", s.0, s.1);
        }
    }
    let at = |v: &[(f64, [f64; 4])], t: f64| -> [f64; 4] {
        let i = v.partition_point(|r| r.0 < t).min(v.len() - 1);
        v[i].1
    };
    // per obstacle cloud: nearest point to the body
    struct Near {
        t: f64,
        clr: f64,
        p: (f64, f64),
        v: f64,
        lat: f64,
    }
    let mut near: Vec<Near> = vec![];
    for (t, pts) in &st {
        let [x, y, yaw, v] = at(&od, *t);
        let (c, s) = (yaw.cos(), yaw.sin());
        let mut best: Option<(f64, (f64, f64), f64)> = None;
        for &(px, py) in pts {
            let (dx, dy) = (px - x, py - y);
            let (lx, ly) = (c * dx + s * dy, -s * dx + c * dy);
            if lx < -1.0 || lx > 1.5 || ly.abs() > 1.0 {
                continue;
            }
            let d = body_dist(lx, ly);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, (px, py), ly));
            }
        }
        if let Some((d, p, ly)) = best {
            near.push(Near { t: *t, clr: d, p, v, lat: ly });
        }
    }
    // passes: local minima of clearance below 0.25 m, at least 0.5 s apart
    let mut passes: Vec<&Near> = vec![];
    let mut i = 0;
    while i < near.len() {
        if near[i].clr > 0.25 {
            i += 1;
            continue;
        }
        let mut j = i;
        let mut k = i;
        while j < near.len() && near[j].t - near[k].t < 0.5 && (near[j].clr <= 0.25 || near[j].t - near[i].t < 0.1) {
            if near[j].clr < near[k].clr {
                k = j;
            }
            j += 1;
        }
        passes.push(&near[k]);
        i = j.max(i + 1);
    }
    if let Some(dir) = &dump {
        use std::io::Write;
        std::fs::create_dir_all(dir).ok();
        let t0 = od.first().map_or(0.0, |o| o.0);
        let mut f = std::fs::File::create(format!("{dir}/traj.csv")).unwrap();
        writeln!(f, "t,x,y,yaw,v").ok();
        for (t, o) in &od {
            writeln!(f, "{:.3},{:.3},{:.3},{:.4},{:.3}", t - t0, o[0], o[1], o[2], o[3]).ok();
        }
        // obstacle cells (5 cm): first / last time in the map, car distance and speed at first sight
        for (name, src) in [("static", &st), ("dynamic", &dynp)] {
            let mut cells: std::collections::HashMap<(i64, i64), (f64, f64, f64, f64, f64, f64)> = Default::default();
            for (t, pts) in src.iter() {
                let [x, y, _, v] = at(&od, *t);
                for &(px, py) in pts {
                    let k = ((px / 0.05).round() as i64, (py / 0.05).round() as i64);
                    cells.entry(k).and_modify(|c| c.1 = *t).or_insert((*t, *t, (px - x).hypot(py - y), v, px, py));
                }
            }
            let mut f = std::fs::File::create(format!("{dir}/{name}.csv")).unwrap();
            writeln!(f, "x,y,t_first,t_last,dist_first,v_first").ok();
            for c in cells.values() {
                writeln!(f, "{:.3},{:.3},{:.2},{:.2},{:.2},{:.2}", c.4, c.5, c.0 - t0, c.1 - t0, c.2, c.3).ok();
            }
        }
        let mut f = std::fs::File::create(format!("{dir}/states.csv")).unwrap();
        writeln!(f, "t,d,margin,blocked_at,max_offset").ok();
        for (t, s) in &states {
            let j: serde_json::Value = serde_json::from_str(s).unwrap_or_default();
            let g = |k: &str| j.get(k).and_then(|v| v.as_f64()).map_or("nan".to_string(), |v| format!("{v:.3}"));
            writeln!(f, "{:.3},{},{},{},{}", t - t0, g("d"), g("margin"), g("blocked_at"), g("max_offset")).ok();
        }
        let mut f = std::fs::File::create(format!("{dir}/plans.csv")).unwrap();
        writeln!(f, "t,x,y").ok();
        for (t, pl) in plans.iter() {
            for q in pl {
                writeln!(f, "{:.3},{:.3},{:.3}", t - t0, q.0, q.1).ok();
            }
        }
    }
    println!("passes (closest body clearance < 25 cm):");
    println!("     t     v   body clr  side  | plan clr 1 s before | ff e   | first seen ahead   | state");
    let t0 = od.first().map_or(0.0, |o| o.0);
    for p in passes {
        // plan 1 s before: the planned centre line's distance to the point minus the half width
        let pi = plans.partition_point(|r| r.0 < p.t - 1.0).min(plans.len().saturating_sub(1));
        let plan_clr = plans.get(pi).map(|(_, pl)| pl.iter().map(|q| (q.0 - p.p.0).hypot(q.1 - p.p.1)).fold(f64::MAX, f64::min) - HALF);
        let fi = ff.partition_point(|r| r.0 < p.t).min(ff.len().saturating_sub(1));
        let e = ff.get(fi).map_or(f64::NAN, |r| r.1[0]);
        // first cloud with a point within 10 cm of this one, scanning back while it stays present
        let si = st.partition_point(|r| r.0 < p.t);
        let mut first = si.min(st.len() - 1);
        for k in (0..si).rev() {
            if st[k].1.iter().any(|q| (q.0 - p.p.0).hypot(q.1 - p.p.1) < 0.10) {
                first = k;
            } else {
                break;
            }
        }
        let [fx, fy, _, fv] = at(&od, st[first].0);
        let dist = (p.p.0 - fx).hypot(p.p.1 - fy);
        let sti = states.partition_point(|r| r.0 < p.t).min(states.len().saturating_sub(1));
        let s_txt: String = states.get(sti).map_or(String::new(), |s| s.1.chars().take(90).collect());
        println!(
            "  {:6.1} {:4.2}  {:5.1} cm  {:>5} | {:>8} cm | {:+5.1} cm | {:4.1} m at {:.1} m/s, {:.1} s before | {}",
            p.t - t0,
            p.v,
            p.clr * 100.0,
            if p.lat > 0.0 { "left" } else { "right" },
            plan_clr.map_or("-".into(), |c| format!("{:.1}", c * 100.0)),
            e * 100.0,
            dist,
            fv,
            p.t - st[first].0,
            s_txt
        );
    }
}
