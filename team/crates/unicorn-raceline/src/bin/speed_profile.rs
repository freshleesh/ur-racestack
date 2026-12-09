//! Speed profile for a raceline (speed_profile.py): rewrites vx_mps / ax_mps2 of <map>/raceline/raceline.csv from
//! raceline_gb.csv (the optimizer's line; copied from raceline.csv on the first run), writes speed_profile.yaml and
//! syncs global_waypoints.json.
//!
//!     cargo run --release -p unicorn-raceline --bin speed_profile -- <map dir> [--a-y 4.0 --a-acc 3.0 ...] [--out <dir>]
//!
//! Settings: speed_profile.py's defaults, then <map>/raceline/speed_profile.yaml (the ones last used), then the
//! options (names as speed_profile.py: --a-y --a-acc --a-dec --v-max --width-cap --narrow-width --v-narrow
//! --narrow-pad --half-width --wall-inflation --err-per-mps --v-proven --tight-kappa --v-tight --steer-margin
//! --steer-left --steer-right --understeer-d --a-max --c-right --wheelbase). --defaults: ignore the yaml.

use std::path::PathBuf;
use unicorn_raceline::pipeline::run;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let Some(map_dir) = a.first().filter(|x| !x.starts_with("--")).map(PathBuf::from) else {
        eprintln!("usage: speed_profile <map dir> [--a-y 4.0 ...] [--out dir] [--defaults]");
        std::process::exit(2);
    };
    if let Err(e) = run(&map_dir, &a[1..]) {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

