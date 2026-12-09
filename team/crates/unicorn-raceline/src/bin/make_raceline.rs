//! Global raceline for a map folder (make_raceline.py) with unicorn-globalplan (the Rust port of gb_optimizer).
//!
//!     cargo run --release -p unicorn-raceline --bin make_raceline -- <map dir> --prepare   # 1. the mask to paint
//!     (paint <map>/raceline/track_mask.png: white = drivable track, black = everything else; or keep it)
//!     cargo run --release -p unicorn-raceline --bin make_raceline -- <map dir>             # 2. the raceline
//!         [--wall-gap 0.15] [--car-width 0.286] [--curvlim 1.1] [--opening 0] [--reverse] [--dilate 0.10]
//!         [--config <dir with racecar_f110.ini + veh_dyn_info>] [speed_profile options]
//!
//! Input : <map>/grid/<map>.pgm/.yaml (the 2D grid) and <map>/grid/trajectory.txt (t x y ...: start pose and direction).
//! Output: <map>/raceline/: track_mask.png/.yaml (--prepare; used as it is afterwards), global_waypoints.json
//!         (centerline, iqp = min curvature, sp = shortest path; racestack schema + start_pose), raceline_gb.csv (the
//!         optimizer's profile), raceline.csv (s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2,d_left,d_right with the
//!         speed profile of speed_profile.yaml), speed_profile.yaml.
//! One width margin: --wall-gap between the car body and the wall face; the optimizer's safety width is
//! car width + 2 · wall gap. The vehicle config defaults to team/tools/raceline/config (ggv, curvlim replaced).

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use unicorn_globalplan::planner::{GlobalPlanner, PlannerParams};
use unicorn_raceline::csvio::{self, Row};

fn arg(a: &[String], k: &str) -> Option<String> {
    a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned()
}

struct Grid {
    res: f64,
    origin: [f64; 2],
    w: usize,
    h: usize,
    /// occupied, row 0 = y origin
    occ: Vec<bool>,
}

fn read_grid(dir: &Path, name: &str) -> Result<Grid, String> {
    let yp = dir.join(format!("{name}.yaml"));
    let y = std::fs::read_to_string(&yp).map_err(|e| format!("{}: {e}", yp.display()))?;
    let get = |k: &str| y.lines().find(|l| l.trim_start().starts_with(k)).and_then(|l| l.split_once(':')).map(|x| x.1.trim().to_string());
    let res: f64 = get("resolution").ok_or("no resolution")?.parse().map_err(|_| "resolution")?;
    let o: Vec<f64> = get("origin").ok_or("no origin")?.trim_matches(|c| c == '[' || c == ']').split(',').filter_map(|v| v.trim().parse().ok()).collect();
    let negate = get("negate").is_some_and(|v| v == "1");
    let img = image::open(dir.join(get("image").ok_or("no image")?)).map_err(|e| e.to_string())?.into_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let mut occ = vec![false; w * h];
    for r in 0..h {
        for c in 0..w {
            let v = img.get_pixel(c as u32, (h - 1 - r) as u32)[0];
            occ[r * w + c] = if negate { v >= 128 } else { v < 128 };
        }
    }
    Ok(Grid { res, origin: [o[0], o[1]], w, h, occ })
}

/// scipy binary_dilation with the default cross, `it` times.
fn dilate(m: &[bool], w: usize, h: usize, it: usize) -> Vec<bool> {
    let mut cur = m.to_vec();
    for _ in 0..it {
        let mut nx = cur.clone();
        for r in 0..h {
            for c in 0..w {
                if cur[r * w + c] {
                    continue;
                }
                let any = (c > 0 && cur[r * w + c - 1]) || (c + 1 < w && cur[r * w + c + 1]) || (r > 0 && cur[(r - 1) * w + c]) || (r + 1 < h && cur[(r + 1) * w + c]);
                nx[r * w + c] = any;
            }
        }
        cur = nx;
    }
    cur
}

/// Flood fill from the driven path inside the dilated walls, grown back by the same amount (never into a wall).
/// (free, leaked)
fn track_mask(g: &Grid, seeds: &[(i64, i64)], dil: usize) -> (Vec<bool>, bool) {
    let (w, h) = (g.w, g.h);
    let wall = if dil > 0 { dilate(&g.occ, w, h, dil) } else { g.occ.clone() };
    let mut free = vec![false; w * h];
    let mut q = VecDeque::new();
    for &(r, c) in seeds {
        if r >= 0 && c >= 0 && (r as usize) < h && (c as usize) < w {
            let i = r as usize * w + c as usize;
            if !wall[i] && !free[i] {
                free[i] = true;
                q.push_back(i);
            }
        }
    }
    while let Some(i) = q.pop_front() {
        let (r, c) = (i / w, i % w);
        for j in [(r > 0).then(|| i - w), (r + 1 < h).then(|| i + w), (c > 0).then(|| i - 1), (c + 1 < w).then(|| i + 1)].into_iter().flatten() {
            if !wall[j] && !free[j] {
                free[j] = true;
                q.push_back(j);
            }
        }
    }
    let leaked = (0..w).any(|c| free[c] || free[(h - 1) * w + c]) || (0..h).any(|r| free[r * w] || free[r * w + w - 1]);
    if dil > 0 && !leaked {
        let grown = dilate(&free, w, h, dil);
        for i in 0..w * h {
            free[i] = grown[i] && !g.occ[i];
        }
    }
    (free, leaked)
}

fn save_mask(path: &Path, free: &[bool], w: usize, h: usize) -> Result<(), String> {
    let mut img = image::GrayImage::new(w as u32, h as u32);
    for r in 0..h {
        for c in 0..w {
            img.put_pixel(c as u32, (h - 1 - r) as u32, image::Luma([if free[r * w + c] { 255 } else { 0 }]));
        }
    }
    img.save(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn copy_dir(src: &Path, dst: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(dst)?;
    for e in std::fs::read_dir(src)? {
        let e = e?;
        let p = e.path();
        if p.is_dir() {
            copy_dir(&p, &dst.join(e.file_name()))?;
        } else {
            std::fs::copy(&p, dst.join(e.file_name()))?;
        }
    }
    Ok(())
}

fn run(a: &[String]) -> Result<(), String> {
    let map_dir = PathBuf::from(a.first().filter(|x| !x.starts_with("--")).ok_or("usage: make_raceline <map dir> [--prepare] [options]")?);
    let map = map_dir.file_name().ok_or("map dir")?.to_string_lossy().to_string();
    let f = |k: &str, d: f64| arg(a, k).map_or(Ok(d), |v| v.parse::<f64>().map_err(|e| format!("{k}: {e}")));
    let (wall_gap, car_width, curvlim, dilate_m) = (f("--wall-gap", 0.15)?, f("--car-width", 0.286)?, f("--curvlim", 1.1)?, f("--dilate", 0.10)?);
    let opening = f("--opening", 0.0)? as usize;
    let reverse = a.iter().any(|x| x == "--reverse");
    let gdir = map_dir.join("grid");
    let g = read_grid(&gdir, &map)?;
    let traj: Vec<(f64, f64)> = std::fs::read_to_string(gdir.join("trajectory.txt"))
        .map_err(|e| format!("trajectory.txt: {e}"))?
        .lines()
        .filter_map(|l| {
            let v: Vec<f64> = l.split_whitespace().filter_map(|x| x.parse().ok()).collect();
            (v.len() >= 3).then(|| (v[1], v[2]))
        })
        .collect();
    if traj.len() < 2 {
        return Err("trajectory.txt: fewer than 2 poses".into());
    }
    let rc: Vec<(i64, i64)> = traj.iter().map(|&(x, y)| (((y - g.origin[1]) / g.res) as i64, ((x - g.origin[0]) / g.res) as i64)).collect();
    let k = traj.iter().position(|p| (p.0 - traj[0].0).hypot(p.1 - traj[0].1) > 0.3).unwrap_or(0);
    let start = [traj[0].0, traj[0].1, (traj[k].1 - traj[0].1).atan2(traj[k].0 - traj[0].0)];
    let out = map_dir.join("raceline");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let mask_png = out.join("track_mask.png");
    if a.iter().any(|x| x == "--prepare") {
        if mask_png.exists() {
            return Err(format!("{} exists (maybe already painted) - move it away first to re-prepare", mask_png.display()));
        }
        let mut dil = (dilate_m / g.res).round().max(0.0) as usize;
        let (mut free, mut leaked) = track_mask(&g, &rc, dil);
        while leaked && dil < (0.3 / g.res) as usize {
            dil += 1;
            (free, leaked) = track_mask(&g, &rc, dil);
        }
        if leaked {
            println!("flood fill leaks out of the track: writing walls only (track white, paint the outside black)");
            free = g.occ.iter().map(|o| !o).collect();
        } else {
            println!("flood fill: {:.1} m^2 track, walls dilated {:.2} m", free.iter().filter(|&&b| b).count() as f64 * g.res * g.res, dil as f64 * g.res);
        }
        save_mask(&mask_png, &free, g.w, g.h)?;
        save_mask(&out.join("track_mask_base.png"), &free, g.w, g.h)?;
        std::fs::write(
            out.join("track_mask.yaml"),
            format!("free_thresh: 0.196\nimage: track_mask.png\nnegate: 0\noccupied_thresh: 0.65\norigin:\n- {}\n- {}\n- 0.0\nresolution: {}\n", g.origin[0], g.origin[1], g.res),
        )
        .map_err(|e| e.to_string())?;
        println!("paint {} ({}x{} px, {} m/px): white = track, black = rest", mask_png.display(), g.w, g.h, g.res);
        return Ok(());
    }
    if !mask_png.exists() {
        return Err(format!("no {}: run with --prepare first and paint it", mask_png.display()));
    }
    let m = image::open(&mask_png).map_err(|e| e.to_string())?.into_luma8();
    if (m.width() as usize, m.height() as usize) != (g.w, g.h) {
        return Err(format!("mask size {}x{} != grid {}x{} (do not crop / resize it)", m.width(), m.height(), g.w, g.h));
    }
    let track = m.pixels().filter(|p| p[0] >= 128).count() as f64 * g.res * g.res;
    println!("track mask: {track:.1} m^2 track, start ({:.2}, {:.2}, {:.0} deg)", start[0], start[1], start[2].to_degrees());
    // the vehicle config with our curvature limit
    let src_cfg = arg(a, "--config").map_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tools/raceline/config"), PathBuf::from);
    let cfg = out.join("_gb_config");
    if cfg.exists() {
        std::fs::remove_dir_all(&cfg).map_err(|e| e.to_string())?;
    }
    copy_dir(&src_cfg, &cfg).map_err(|e| format!("{}: {e}", src_cfg.display()))?;
    let ini = cfg.join("racecar_f110.ini");
    let txt = std::fs::read_to_string(&ini).map_err(|e| e.to_string())?;
    let i = txt.find("\"curvlim\":").ok_or("curvlim not found in racecar_f110.ini")?;
    let j = i + "\"curvlim\":".len();
    let end = j + txt[j..].find(|c: char| !(c.is_ascii_whitespace() || c.is_ascii_digit() || c == '.')).unwrap_or(0);
    std::fs::write(&ini, format!("{}\"curvlim\": {curvlim}{}", &txt[..i], &txt[end..])).map_err(|e| e.to_string())?;
    let safety = car_width + 2.0 * wall_gap;
    println!("wall gap {wall_gap:.2} m -> optimizer safety width {safety:.3} m, curvlim {curvlim}, opening {opening}");
    let params = PlannerParams {
        racecar_version: "CAR".into(),
        create_map: false,
        create_global_path: true,
        map: "track_mask".into(),
        map_dir: out.to_string_lossy().to_string(),
        reverse_mapping: reverse,
        safety_width: safety,
        safety_width_sp: safety,
        test_on_car: false,
        show_plots: false,
        opening,
        ..PlannerParams::default()
    };
    let mut gp = GlobalPlanner::new(params, &cfg, &out).map_err(|e| e.to_string())?;
    gp.initial_position = start;
    let cent_len: f64 = traj.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum();
    let t0 = std::time::Instant::now();
    let res = gp.compute_global_trajectory(cent_len).map_err(|e| format!("optimizer: {e}"))?;
    for w in &res.warnings {
        println!("{w}");
    }
    println!("{} ({:.1} s)", res.file.map_info_str.data.trim(), t0.elapsed().as_secs_f64());
    let gw = out.join("global_waypoints.json");
    res.file.write(&gw).map_err(|e| e.to_string())?;
    let mut j: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&gw).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    j["start_pose"] = serde_json::json!(start);
    std::fs::write(&gw, serde_json::to_string_pretty(&j).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let rows: Vec<Row> = res
        .file
        .global_traj_wpnts_iqp
        .wpnts
        .iter()
        .map(|w| Row { s: w.s_m, x: w.x_m, y: w.y_m, psi: w.psi_rad, kappa: w.kappa_radpm, vx: w.vx_mps, ax: w.ax_mps2, d_left: w.d_left, d_right: w.d_right })
        .collect();
    csvio::write(&out.join("raceline.csv"), &rows).map_err(|e| e.to_string())?;
    std::fs::copy(out.join("raceline.csv"), out.join("raceline_gb.csv")).map_err(|e| e.to_string())?;
    let kmax = rows.iter().map(|r| r.kappa.abs()).fold(0.0, f64::max);
    println!("{}: {} points, length {:.1} m, max |kappa| {kmax:.2}", out.join("raceline_gb.csv").display(), rows.len(), rows.last().map_or(0.0, |r| r.s));
    // the controller's speed profile, with the settings last used for this map
    unicorn_raceline::pipeline::run(&map_dir, a)
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if let Err(e) = run(&a) {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
