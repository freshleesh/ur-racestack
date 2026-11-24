//! Writes default `speed_scaling.yaml` and `ot_sectors.yaml` for a generated map, shaped
//! like map f's shipped files: two speed sectors at scaling 1.0 and two overtaking sectors
//! with `ot_flag: false`, split at half the raceline. `end` of the last sector is the
//! raceline's waypoint count, as in map f (778).
//!
//! `cargo run --release -p unicorn-zoo-stack --example default_sectors -- <global_waypoints.json> <out_dir>`

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() != 3 {
        eprintln!("usage: default_sectors <global_waypoints.json> <out_dir>");
        std::process::exit(2);
    }
    let g = unicorn_core::GlobalWaypoints::load(&a[1]).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    let n = g.iqp.len();
    let half = n / 2;
    let speed = format!(
        "speed_sector_tuner:\n  ros__parameters:\n    save_params: false\n    global_limit: 1.0\n    n_sectors: 2\n    Sector0:\n      start: 0\n      end: {}\n      scaling: 1.0\n      only_FTG: false\n      no_FTG: false\n    Sector1:\n      start: {half}\n      end: {n}\n      scaling: 1.0\n      only_FTG: false\n      no_FTG: false\n",
        half - 1
    );
    let ot = format!(
        "ot_sector_tuner:\n  ros__parameters:\n    save_params: false\n    n_sectors: 2\n    yeet_factor: 1.25\n    spline_len: 30\n    ot_sector_begin: 0.5\n    Overtaking_sector0:\n      start: 0\n      end: {}\n      ot_flag: false\n    Overtaking_sector1:\n      start: {half}\n      end: {n}\n      ot_flag: false\n",
        half - 1
    );
    let dir = std::path::Path::new(&a[2]);
    for (name, text) in [("speed_scaling.yaml", speed), ("ot_sectors.yaml", ot)] {
        if let Err(e) = std::fs::write(dir.join(name), text) {
            eprintln!("{name}: {e}");
            std::process::exit(1);
        }
    }
    println!("{n} waypoints; sectors split at {half}");
}
