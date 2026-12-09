# Rust replacements of the Python tools (2026-12-09)

The goal is all of our code in Rust. These are ported and checked against the Python on bags; use them, and port a
Python tool instead of extending it. Build: `cargo build --release -p <crate>` in the repo root (binaries in
`target/release/`); ROS nodes: `docker/run.sh bash -c "cd ros && cargo build --release --bin <node>"` (car: then link
`ros/.install/lib/unicorn_nodes/<node>` to `ros/target/release/<node>`).

| Python | Rust | Checked |
|---|---|---|
| `loc_data/locest/mapper.py` | `unicorn-mapper`: `mapper <bag> -o map.npz` | 12-07 / 12-08 bags: same map quality (2.5 vs 2.6 cm to the curves), 9-13 s per bag instead of ~10 min |
| (none: live mapping) | node `lidar_mapper` (ur-pit tools: Live mapping) | replay = offline result; saves a locest map folder on stop |
| `loc_data/curvemap/extract.py`, `refine.py`, `deloop.py`, `grid_from_curves.py` | `unicorn-curvemap`: `trackmap <bag> --out <map dir>` (mapper + curves + grid) | same inputs: curves 0.37 cm median apart |
| `ros/unicorn_control` (ff_core.py, ff_controller.py) | `unicorn-ff` + node `ff_controller` (ur-pit control/ff; Python kept as ff_py) | ff_core.py on the same inputs: 1e-9; replay laps as the car |
| `ros/locest_ros` (node.py, estimator, curve_est, twostage, lo, curvefield, laps) | `unicorn-locest` + node `locest_node` (ur-pit localization/locest; Python kept as locest_py) | simple mode 0.02 cm from the Python; two-stage same map fit, replay vs the car p95 6.4 cm (= Python's own live vs offline) |
| `loc_data` replay scripts | `unicorn-locest`: `locreplay <bag> <curves.npz>` | |
| `raceline/make_raceline.py`, `speed_profile.py`, `wpnts_from_csv.py`, `to_racestack_map.py` | `unicorn-raceline`: `make_raceline`, `speed_profile`, `to_racestack_map` | same line to 0.00 cm, speed profile byte-identical |
| bag analysis (one-off scripts) | `unicorn-vehid`: `vehid`, `laps`, `follow`, `avoid`, `probe`, `obsreplay`; `unicorn-ff`: `ffreplay` | |

Not ported (Python-only options, refused by the Rust code): locest `est.fg`, `two_refine`, `two_scale`, `two_piece`,
`two_odo` 2/3. Still Python: `tools/calib`, `tools/ctrl_id`, `tools/control`, the plotting / video tools, the vendored
`raceline/gb_optimizer` (no longer called; delete with the Python raceline tools once the Rust ones are used on the car).

Map pipeline after a mapping run, all Rust:

    target/release/trackmap <bag> --out cars/nuc14/maps/<name>      # or the live mapper's saved folder
    target/release/make_raceline cars/nuc14/maps/<name> --prepare   # mask (paint it if needed)
    target/release/make_raceline cars/nuc14/maps/<name>             # raceline + speed profile
