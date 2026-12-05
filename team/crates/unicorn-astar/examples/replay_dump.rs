//! Debug: run the planner on frames dumped from a bag (JSON: wpnts = raceline, frames = [{x, y, yaw, v, pts: [[x, y]]}]).
//! Prints the path at 1, 2, 3 m and where the A* path or the corridor changed since the last frame.
//!     cargo run -p unicorn-astar --example replay_dump -- <dump.json>
use unicorn_astar::{Params, Planner, PointMemory, Track};
use std::io::Write;
use unicorn_obsmap::{ObstacleMap, Params as MapParams, Scan, WallField};

/// The map's walls from a map_server yaml + pgm (P5): dark = occupied, mid grey = unknown.
fn load_walls(yaml: &str) -> WallField {
    let y = std::fs::read_to_string(yaml).unwrap();
    let get = |k: &str| y.lines().find(|l| l.starts_with(k)).unwrap().split_once(':').unwrap().1.trim().to_string();
    let res: f64 = get("resolution").parse().unwrap();
    let o: Vec<f64> = get("origin").trim_matches(|c| c == '[' || c == ']').split(',').map(|v| v.trim().parse().unwrap()).collect();
    let img = std::path::Path::new(yaml).parent().unwrap().join(get("image"));
    let b = std::fs::read(img).unwrap();
    // header: P5, comments, width height, maxval, one whitespace, then the pixels
    let mut tok = Vec::new();
    let mut i = 2;
    while tok.len() < 3 {
        while b[i].is_ascii_whitespace() {
            i += 1;
        }
        if b[i] == b'#' {
            while b[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        let st = i;
        while !b[i].is_ascii_whitespace() {
            i += 1;
        }
        tok.push(std::str::from_utf8(&b[st..i]).unwrap().parse::<usize>().unwrap());
    }
    let (w, h) = (tok[0], tok[1]);
    let px = &b[i + 1..i + 1 + w * h];
    let mut data = vec![0i8; w * h];
    for r in 0..h {
        for c in 0..w {
            let occ = (255.0 - f64::from(px[r * w + c])) / 255.0;
            data[(h - 1 - r) * w + c] = if occ > 0.65 { 100 } else if occ < 0.196 { 0 } else { -1 };
        }
    }
    WallField::new(w, h, res, o[0], o[1], &data)
}
use unicorn_core::wpnt::Wpnt;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let wpnts: Vec<Wpnt> = serde_json::from_value(v["wpnts"].clone()).unwrap();
    let track = Track::new(&wpnts).unwrap();
    let mut prm = Params::default();
    // QP="w_offset,w_curv,w_jerk" overrides the smoothing weights (experiments)
    if let Ok(q) = std::env::var("QP") {
        let w: Vec<f64> = q.split(',').map(|x| x.parse().unwrap()).collect();
        (prm.w_offset_qp, prm.w_curv, prm.w_jerk) = (w[0], w[1], w[2]);
    }
    prm.real_curvature = std::env::var("REAL").is_ok();
    prm.min_curvature = std::env::var("MINCURV").is_ok();
    prm.kappa_ref = std::env::var("KZERO").is_err();
    if std::env::var("NO_CONE").is_ok() {
        prm.heading_cone = 0.0;
    }
    if let Ok(w) = std::env::var("WOFF_MC") {
        prm.w_offset_mc = w.parse().unwrap();
    }
    if std::env::var("NO_CROSS").is_ok() {
        prm.no_cross = true;
    }
    if let Ok(b) = std::env::var("BOUND_EXTRA") {
        prm.bound_extra = b.parse().unwrap();
    }
    let mut pl = Planner::new(prm);
    let mut seed = None;
    let mut ms_all: Vec<f64> = Vec::new();
    // frames with raw beams ("laser", "amin", "inc", "ranges") go through the node's point memory (MEM seconds, 0 = off)
    let mem_t: f64 = std::env::var("MEM").ok().map_or(30.0, |m| m.parse().unwrap());
    let mut mem = PointMemory::new(0.05, mem_t, 2);
    let mut all = std::env::var("DUMP_ALL").ok().map(|p| std::fs::File::create(p).unwrap());
    // OBSMAP=<map yaml>: obstacles from the obstacle map (as the obstacle_map node), walls from the map
    let walls_field = std::env::var("OBSMAP").ok().map(|p| {
        let mut f = load_walls(&p);
        f.set_track(&wpnts.iter().map(|w| (w.x_m, w.y_m)).collect::<Vec<_>>());
        f
    });
    let mut mp = MapParams::default();
    if let Ok(v) = std::env::var("YAW_DEG") {
        mp.yaw_sigma = v.parse::<f64>().unwrap().to_radians();
    }
    if let Ok(v) = std::env::var("MOVED_RANGE") {
        mp.moved_range = v.parse().unwrap();
    }
    if let Ok(c) = std::env::var("CLEAR_RANGE") {
        mp.clear_range = c.parse().unwrap();
    }
    let mut obsmap = ObstacleMap::new(mp);
    let mut map_out = std::env::var("DUMP_MAP").ok().map(|p| std::fs::File::create(p).unwrap());
    let mut last: Option<Vec<(f64, f64, f64)>> = None;
    for (n, f) in v["frames"].as_array().unwrap().iter().enumerate() {
        let (x, y, sp) = (f["x"].as_f64().unwrap(), f["y"].as_f64().unwrap(), f["v"].as_f64().unwrap());
        let yaw = if std::env::var("NO_HEADING").is_ok() { None } else { f["yaw"].as_f64() };
        let (cs, cd) = match seed { Some(s) => track.frenet_seeded(x, y, s), None => track.frenet(x, y) };
        seed = Some(cs);
        let xy: Vec<(f64, f64)> = f["pts"].as_array().unwrap().iter().map(|q| (q[0].as_f64().unwrap(), q[1].as_f64().unwrap())).collect();
        let mut pts: Vec<(f64, f64)> = xy.iter().map(|&(x, y)| track.frenet(x, y)).collect();
        if let (Some(l), Some(r)) = (f["laser"].as_array(), f["ranges"].as_array()) {
            let t = f["t"].as_f64().unwrap();
            if mem_t > 0.0 {
                let ranges: Vec<f32> = r.iter().map(|v| v.as_f64().unwrap() as f32).collect();
                let lp = (l[0].as_f64().unwrap(), l[1].as_f64().unwrap(), l[2].as_f64().unwrap());
                mem.clear_seen(lp, f["amin"].as_f64().unwrap(), f["inc"].as_f64().unwrap(), &ranges, 8.0, 0.15);
                for (&(x, y), &(ps, pd)) in xy.iter().zip(&pts) {
                    mem.add(t, x, y, ps, pd);
                }
                pts.extend(mem.remembered(t));
            }
        }
        let t_plan = std::time::Instant::now();
        let mut n_obst = None;
        if let (Some(wf), Some(l), Some(r)) = (walls_field.as_ref(), f["laser"].as_array(), f["ranges"].as_array()) {
            let ranges: Vec<f32> = r.iter().map(|v| v.as_f64().unwrap() as f32).collect();
            let scan = Scan {
                t: f["t"].as_f64().unwrap(),
                laser: (l[0].as_f64().unwrap(), l[1].as_f64().unwrap(), l[2].as_f64().unwrap()),
                angle_min: f["amin"].as_f64().unwrap(),
                angle_inc: f["inc"].as_f64().unwrap(),
                ranges: &ranges,
                range_min: 0.05,
                range_max: std::env::var("RANGE").ok().map_or(12.0, |v| v.parse().unwrap()),
                speed: sp,
                scan_time: 0.025,
            };
            let walls = obsmap.update(&scan, Some(wf));
            let (st, dy) = (obsmap.static_points(), obsmap.dynamic_points());
            pts = st.iter().chain(&dy).map(|&(x, y)| track.frenet(x, y)).collect();
            n_obst = Some(pts.len());
            pts.extend(walls.iter().map(|&(x, y)| track.frenet(x, y)));
            if let Some(file) = map_out.as_mut() {
                let j = |v: &[(f64, f64)]| v.iter().map(|p| format!("[{:.3},{:.3}]", p.0, p.1)).collect::<Vec<_>>().join(",");
                writeln!(file, "{{\"t\":{},\"static\":[{}],\"dynamic\":[{}],\"walls\":{}}}", scan.t, j(&st), j(&dy), walls.len()).unwrap();
            }
        }
        let plan = pl.plan_split(&track, cs, cd, yaw, sp, &pts, n_obst);
        ms_all.push(t_plan.elapsed().as_secs_f64() * 1e3);
        let at = |k: usize| plan.wpnts.get(k).map_or(f64::NAN, |w| w.d_m);
        let mut diff = String::new();
        if let Some(l) = &last {
            for (i, (c, p)) in plan.corridor.iter().zip(l).enumerate().take(40) {
                if (c.0 - p.0).abs() > 1e-6 || (c.1 - p.1).abs() > 1e-6 || (c.2 - p.2).abs() > 1e-6 {
                    diff += &format!(" [{i}: A* {:+.2}->{:+.2} lo {:+.2}->{:+.2} hi {:+.2}->{:+.2}]", p.0, c.0, p.1, c.1, p.2, c.2);
                }
            }
        }
        println!("frame {n:3} s {cs:.3} d {cd:+.4} | d@1,2,3 m {:+.3} {:+.3} {:+.3} |{}", at(10), at(20), at(30), if diff.len() > 400 { &diff[..400] } else { &diff });
        if let Ok(path) = std::env::var("DUMP_PATH") {
            let at_t = std::env::var("FRAME_T").ok().map(|v| v.parse::<f64>().unwrap());
            if at_t.map_or(n == 0, |tt| (f["t"].as_f64().unwrap_or(-1.0) - tt).abs() < 0.013) {
                let xy: Vec<String> = plan.wpnts.iter().map(|w| format!("[{:.4},{:.4},{:.4},{:.3}]", w.x_m, w.y_m, w.d_m, w.vx_mps)).collect();
                let cor: Vec<String> = plan.corridor.iter().map(|c| format!("[{:.3},{:.3},{:.3}]", c.0, c.1, c.2)).collect();
                std::fs::write(path, format!("{{\"path\":[{}],\"corridor\":[{}]}}", xy.join(","), cor.join(","))).unwrap();
            }
        }
        if let Some(file) = all.as_mut() {
            let p: Vec<String> = plan.wpnts.iter().map(|w| format!("[{:.3},{:.3},{:.3}]", w.x_m, w.y_m, w.d_m)).collect();
            writeln!(file, "{{\"t\":{},\"car\":[{x:.3},{y:.3},{cd:.3},{cs:.3}],\"path\":[{}]}}", f["t"].as_f64().unwrap_or(n as f64), p.join(",")).unwrap();
        }
        last = Some(plan.corridor.clone());
    }
    ms_all.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let q = |f: f64| ms_all[((ms_all.len() - 1) as f64 * f) as usize];
    eprintln!("plan ms: p50 {:.2} p90 {:.2} p99 {:.2} max {:.2} ({} plans)", q(0.5), q(0.9), q(0.99), q(1.0), ms_all.len());
}
