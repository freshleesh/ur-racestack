//! Replays the obstacle map (unicorn-obsmap) on a bag's /scan + /car_state/odom + /map, and follows one place:
//! per scan the cells near it (hits / misses), so one sees when and why an obstacle is (not) confirmed.
//!
//!     cargo run --release -p unicorn-vehid --bin obsreplay -- <bag> <raceline.csv> x y [key=value ...]
//!
//! keys: cell confirm_frames clear_frames pending_frames wall_margin; t0= t1= (print window, s from the start)

use std::path::Path;
use unicorn_obsmap::{ObstacleMap, Params, Scan, WallField};
use unicorn_vehid::bag::{self, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 4 {
        eprintln!("usage: obsreplay <bag> <raceline.csv> x y [key=value ...]");
        std::process::exit(2);
    }
    let (px, py): (f64, f64) = (a[2].parse().unwrap(), a[3].parse().unwrap());
    let mut p = Params::default();
    let (mut w0, mut w1) = (f64::NEG_INFINITY, f64::INFINITY);
    for kv in &a[4..] {
        let (k, v) = kv.split_once('=').expect("key=value");
        let f: f64 = v.parse().unwrap();
        match k {
            "cell" => p.cell = f,
            "confirm_frames" => p.confirm_frames = f as u32,
            "clear_frames" => p.clear_frames = f as u32,
            "pending_frames" => p.pending_frames = f as u64,
            "wall_margin" => p.wall_margin = f,
            "confirm_radius" => p.confirm_radius = f,
            "confirm_window" => p.confirm_window = f as u32,
            "t0" => w0 = f,
            "t1" => w1 = f,
            _ => panic!("unknown key {k}"),
        }
    }
    let line: Vec<(f64, f64)> = std::fs::read_to_string(&a[1])
        .unwrap()
        .lines()
        .skip(1)
        .filter_map(|l| {
            let v: Vec<f64> = l.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            (v.len() > 2).then(|| (v[1], v[2]))
        })
        .collect();
    // pass 1: poses and the map
    let mut od: Vec<(f64, [f64; 4])> = vec![];
    let mut walls: Option<WallField> = None;
    let mut map_geom: Option<(usize, usize, f64, f64, f64)> = None;
    bag::for_each(Path::new(&a[0]), &["/car_state/odom", "/map"], |tp, _t, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        if tp == "/map" {
            let r = (|| {
                c.header()?;
                c.i32()?;
                c.u32()?;
                let res = f64::from(f32::from_le_bytes(c.take(4)?.try_into().ok()?));
                let (w, h) = (c.u32()?, c.u32()?);
                let o = c.f64s(7)?;
                let d = c.bytes()?;
                let data: Vec<i8> = d.iter().map(|&b| b as i8).collect();
                println!("/map {w} x {h} at {res} m, origin {:.2} {:.2}", o[0], o[1]);
                map_geom = Some((w as usize, h as usize, res, o[0], o[1]));
                let mut occ = vec![];
                for j in 0..h as usize {
                    for i in 0..w as usize {
                        let v = data[j * w as usize + i];
                        let (cx, cy) = (o[0] + (i as f64 + 0.5) * res, o[1] + (j as f64 + 0.5) * res);
                        if (v < 0 || v >= 50) && (cx - px).hypot(cy - py) < 0.45 {
                            occ.push(format!("({cx:.2},{cy:.2})={v}"));
                        }
                    }
                }
                println!("map walls within 0.45 m of the probe: {}", occ.join(" "));
                Some(WallField::new(w as usize, h as usize, res, o[0], o[1], &data))
            })();
            if let Some(mut f) = r {
                f.set_track(&line);
                walls = Some(f);
            }
        } else {
            let sec = c.i32().unwrap_or(0);
            let ns = c.u32().unwrap_or(0);
            c.string();
            c.string();
            if let Some(q) = c.f64s(7) {
                let yaw = (2.0 * (q[6] * q[5] + q[3] * q[4])).atan2(1.0 - 2.0 * (q[4] * q[4] + q[5] * q[5]));
                c.f64s(36);
                let v = c.f64s(1).map_or(0.0, |x| x[0]);
                od.push((f64::from(sec) + f64::from(ns) * 1e-9, [q[0], q[1], yaw, v]));
            }
        }
    })
    .unwrap();
    od.sort_by(|a, b| a.0.total_cmp(&b.0));
    // OBS_MAP=<pgm>: walls from that image instead (same size and origin as the bag's /map)
    if let (Ok(pgm), Some(old)) = (std::env::var("OBS_MAP"), map_geom) {
        let b = std::fs::read(&pgm).unwrap();
        let (w, h, res, ox, oy) = old;
        let px_data = &b[b.len() - w * h..];
        // pgm rows top (max y) first; OccupancyGrid rows bottom first; 0 = occupied, 205 unknown, 254 free
        let mut data = vec![0i8; w * h];
        for j in 0..h {
            for i in 0..w {
                let v = px_data[(h - 1 - j) * w + i];
                data[j * w + i] = if v == 205 { -1 } else if v < 128 { 100 } else { 0 };
            }
        }
        let mut f = WallField::new(w, h, res, ox, oy, &data);
        f.set_track(&line);
        walls = Some(f);
        println!("walls from {pgm}");
    }
    let walls = walls.expect("no /map in the bag");
    for (dx, dy) in [(0.0, 0.0), (0.05, 0.0), (-0.05, 0.0), (0.0, 0.05), (0.0, -0.05), (0.1, 0.0), (-0.1, 0.0)] {
        println!("probe {:+.2},{:+.2}: wall dist {:.3} m, in track {}", dx, dy, walls.dist(px + dx, py + dy), walls.in_track(px + dx, py + dy));
    }
    let pose = |t: f64| -> [f64; 4] {
        let i = od.partition_point(|o| o.0 < t).clamp(1, od.len() - 1);
        let (a, b) = (od[i - 1], od[i]);
        let f = ((t - a.0) / (b.0 - a.0).max(1e-6)).clamp(0.0, 1.0);
        let dyaw = (b.1[2] - a.1[2] + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        [a.1[0] + f * (b.1[0] - a.1[0]), a.1[1] + f * (b.1[1] - a.1[1]), a.1[2] + f * dyaw, a.1[3]]
    };
    let t_start = od[0].0;
    let mut map = ObstacleMap::new(p.clone());
    let mut first_hit: Option<(f64, f64)> = None;
    let mut first_conf: Option<(f64, f64)> = None;
    let mut last_line = String::new();
    let mut stats: Vec<(f64, usize, usize)> = vec![];
    // static points within 0.5 m of the raceline: how long each (5 cm key) stays; short ones are phantoms
    let mut alive: std::collections::HashMap<(i64, i64), f64> = Default::default();
    let mut lifetimes: Vec<f64> = vec![];
    let near_line = |x: f64, y: f64| line.iter().any(|q| (q.0 - x).powi(2) + (q.1 - y).powi(2) < 0.25);
    bag::for_each(Path::new(&a[0]), &["/scan"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        let Some(ts) = c.header() else { return };
        let f = |c: &mut Cdr| c.take(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())));
        let (Some(amin), Some(_), Some(ainc), _, Some(st), Some(rmin), Some(rmax)) =
            (f(&mut c), f(&mut c), f(&mut c), f(&mut c), f(&mut c), f(&mut c), f(&mut c))
        else {
            return;
        };
        let n = c.u32().unwrap_or(0) as usize;
        let ranges: Vec<f32> = (0..n).filter_map(|_| c.take(4).map(|b| f32::from_le_bytes(b.try_into().unwrap()))).collect();
        let t = ts + 0.5 * st;
        let [x, y, yaw, v] = pose(t);
        let laser = (x + 0.27 * yaw.cos(), y + 0.27 * yaw.sin(), yaw - 0.00785);
        let scan = Scan { t, laser, angle_min: amin, angle_inc: ainc, ranges: &ranges, range_min: rmin.max(0.05), range_max: rmax.min(10.0), speed: v, scan_time: st };
        if std::env::var("OBS_BEAMS").is_ok() && t - t_start >= w0 && t - t_start <= w1 {
            for (k, &r) in ranges.iter().enumerate() {
                let r = f64::from(r);
                if !r.is_finite() {
                    continue;
                }
                let a = laser.2 + amin + k as f64 * ainc;
                let (bx, by) = (laser.0 + r * a.cos(), laser.1 + r * a.sin());
                if (bx - px).hypot(by - py) < 0.2 {
                    println!(
                        "   beam {k} r {r:.2} -> ({bx:.2},{by:.2}) wall dist {:.2} in track {} range ok {}",
                        walls.dist(bx, by),
                        walls.in_track(bx, by),
                        r > rmin.max(0.05) && r < rmax.min(10.0)
                    );
                }
            }
        }
        map.update(&scan, Some(&walls));
        let rel_t = t - t_start;
        {
            let now: std::collections::HashSet<(i64, i64)> =
                map.static_cells().into_iter().filter(|(_, q)| near_line(q.0, q.1)).map(|(k, _)| k).collect();
            for k in &now {
                alive.entry(*k).or_insert(rel_t);
            }
            let gone: Vec<(i64, i64)> = alive.keys().filter(|k| !now.contains(k)).copied().collect();
            for k in gone {
                lifetimes.push(rel_t - alive.remove(&k).unwrap());
            }
        }
        if (rel_t * 40.0).round() as i64 % 400 == 0 {
            let sp = map.static_points();
            stats.push((rel_t, sp.len(), sp.iter().filter(|q| walls.dist(q.0, q.1) < 0.35).count()));
        }
        let dist = (px - laser.0).hypot(py - laser.1);
        let cells = map.cells_near(px, py, 0.12);
        let rel = t - t_start;
        if !cells.is_empty() && first_hit.is_none() {
            first_hit = Some((rel, dist));
        }
        let conf = cells.iter().any(|c| c.2 >= p.confirm_frames && !c.4);
        if conf && first_conf.is_none() {
            first_conf = Some((rel, dist));
        }
        if rel >= w0 && rel <= w1 && dist < 8.0 {
            let mut cs: Vec<String> = cells.iter().map(|c| format!("{}h{}m{}", c.2, c.3, if c.4 { "D" } else { "" })).collect();
            cs.sort();
            let l = format!("{} cells [{}]", cs.len(), cs.join(" "));
            if l != last_line {
                println!("{rel:7.2} dist {dist:4.2} v {v:.1}  {l}");
                last_line = l;
            }
        }
    })
    .unwrap();
    let short = lifetimes.iter().filter(|&&l| l < 0.5).count();
    println!(
        "near-raceline static cells: {} came and went ({} lived < 0.5 s, {} < 0.1 s), {} still there",
        lifetimes.len(),
        short,
        lifetimes.iter().filter(|&&l| l < 0.1).count(),
        alive.len()
    );
    for (t, n, nw) in &stats {
        println!("  t {t:5.1}: {n} static points, {nw} near walls");
    }
    if let Ok(path) = std::env::var("OBS_DUMP") {
        use std::io::Write;
        let mut f = std::fs::File::create(path).unwrap();
        for (bx, by) in map.static_points() {
            writeln!(f, "{bx:.3},{by:.3},{:.3}", walls.dist(bx, by)).ok();
        }
    }
    let sp = map.static_points();
    let near_wall = sp.iter().filter(|q| walls.dist(q.0, q.1) < 0.35).count();
    println!("end: {} static points, {} of them within 0.35 m of a map wall", sp.len(), near_wall);
    println!("first cell near: {first_hit:?} (t, dist)   first confirmed: {first_conf:?}");
}
