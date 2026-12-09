//! A racestack map folder from one of our map folders (to_racestack_map.py):
//!
//!     cargo run --release -p unicorn-raceline --bin to_racestack_map -- team/maps/<map> cars/nuc14/maps
//!
//! <out>/<map>/: <map>.yaml + <map>.pgm (our grid), global_waypoints.json (iqp rewritten from raceline/raceline.csv
//! first), speed_scaling.yaml / ot_sectors.yaml (two default sectors, only when missing), grid/ locest/ raceline/ copied.

use std::path::{Path, PathBuf};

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

fn run(src: &Path, out_root: &Path) -> Result<(), String> {
    let src = std::fs::canonicalize(src).map_err(|e| format!("{}: {e}", src.display()))?;
    let name = src.file_name().ok_or("map dir")?.to_string_lossy().to_string();
    let dst = out_root.join(&name);
    std::fs::create_dir_all(&dst).map_err(|e| e.to_string())?;
    let (np, _) = unicorn_raceline::sync::sync(&src.join("raceline"), None)?;
    println!("{}: iqp <- raceline.csv, {np} points", src.join("raceline/global_waypoints.json").display());
    for sub in ["grid", "locest", "raceline"] {
        if src.join(sub).is_dir() && src.join(sub) != dst.join(sub) {
            copy_dir(&src.join(sub), &dst.join(sub)).map_err(|e| e.to_string())?;
        }
    }
    let gy = std::fs::read_to_string(src.join("grid").join(format!("{name}.yaml"))).map_err(|e| e.to_string())?;
    let img = gy.lines().find(|l| l.starts_with("image:")).and_then(|l| l.split_once(':')).map(|x| x.1.trim().to_string()).ok_or("no image in the grid yaml")?;
    std::fs::copy(src.join("grid").join(&img), dst.join(format!("{name}.pgm"))).map_err(|e| e.to_string())?;
    let y2: Vec<String> = gy.lines().map(|l| if l.starts_with("image:") { format!("image: {name}.pgm") } else { l.to_string() }).collect();
    std::fs::write(dst.join(format!("{name}.yaml")), y2.join("\n") + "\n").map_err(|e| e.to_string())?;
    std::fs::copy(src.join("raceline/global_waypoints.json"), dst.join("global_waypoints.json")).map_err(|e| e.to_string())?;
    let j: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(dst.join("global_waypoints.json")).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let n = j["global_traj_wpnts_iqp"]["wpnts"].as_array().map_or(0, Vec::len);
    let h = n / 2;
    let sp = dst.join("speed_scaling.yaml");
    if !sp.exists() {
        std::fs::write(&sp, format!("speed_sector_tuner:\n  ros__parameters:\n    save_params: false\n    global_limit: 1.0\n    n_sectors: 2\n    Sector0: {{start: 0, end: {}, scaling: 1.0, only_FTG: false, no_FTG: false}}\n    Sector1: {{start: {h}, end: {}, scaling: 1.0, only_FTG: false, no_FTG: false}}\n", h - 1, n - 1)).map_err(|e| e.to_string())?;
    }
    let ot = dst.join("ot_sectors.yaml");
    if !ot.exists() {
        std::fs::write(&ot, format!("ot_sector_tuner:\n  ros__parameters:\n    save_params: false\n    n_sectors: 2\n    yeet_factor: 1.25\n    spline_len: 30\n    ot_sector_begin: 0.5\n    Overtaking_sector0: {{start: 0, end: {}, ot_flag: false}}\n    Overtaking_sector1: {{start: {h}, end: {}, ot_flag: false}}\n", h - 1, n - 1)).map_err(|e| e.to_string())?;
    }
    let mut files: Vec<String> = std::fs::read_dir(&dst).map_err(|e| e.to_string())?.flatten().map(|e| e.file_name().to_string_lossy().to_string()).collect();
    files.sort();
    println!("{}: {n} raceline points, files {files:?}", dst.display());
    Ok(())
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() != 2 {
        eprintln!("usage: to_racestack_map <our map dir> <output root>");
        std::process::exit(2);
    }
    if let Err(e) = run(&PathBuf::from(&a[0]), &PathBuf::from(&a[1])) {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
