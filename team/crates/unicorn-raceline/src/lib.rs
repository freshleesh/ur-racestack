//! Raceline tools of UNICORN Racing: Rust port of team/tools/raceline (make_raceline.py, speed_profile.py,
//! wpnts_from_csv.py, to_racestack_map.py), 2026-12-09. The min-curvature optimization itself is
//! unicorn-globalplan (the Rust port of gb_optimizer).

pub mod csvio;
pub mod pipeline;
pub mod settings;
pub mod speed;
pub mod sync;
