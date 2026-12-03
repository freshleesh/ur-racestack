<!-- ur-header:start -->
<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-dark.png">
    <img src="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-light.png" alt="UNICORN Racing" width="150">
  </picture>
</p>

<h1 align="center">racestack</h1>

<p align="center"><b>UNICORN Racing's 1/10 autonomous racing stack, in Rust</b></p>

<p align="center">
  <img alt="license: MIT" src="https://img.shields.io/badge/license-MIT-2ED47A?style=flat-square">
  <img alt="Rust: stable" src="https://img.shields.io/badge/Rust-stable-B7410E?style=flat-square&logo=rust&logoColor=white">
  <img alt="ROS 2: Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white">
  <img alt="tests: 522" src="https://img.shields.io/badge/tests-522-FFD166?style=flat-square">
  <img alt="lap (map f): 18.5 s" src="https://img.shields.io/badge/lap%20(map%20f)-18.5%20s-FF5C6C?style=flat-square">
</p>

<p align="center"><b>English</b> · <a href="README.ko.md">한국어</a></p>

<p align="center"><sub><b>racestack</b> · <a href="https://github.com/unicorn-racing/ur-pit">ur-pit</a> · <a href="https://github.com/unicorn-racing/lidar2d-slam">lidar2d-slam</a> · <a href="https://github.com/unicorn-racing/sim">sim</a> · <a href="https://github.com/unicorn-racing/sim-assets">sim-assets</a> · <a href="https://github.com/unicorn-racing/sim2real">sim2real</a> · <a href="https://github.com/unicorn-racing/docs">docs</a></sub></p>

<p align="center">
  <img src="docs/img/race.gif" alt="racestack overtaking on the built-in simulator, seen in UR Pitwall" width="100%">
</p>

<p align="center"><sub>built-in simulator, map <code>f</code>: localization, planner, overtaking and the state machine, replayed in UR Pitwall</sub></p>

<table>
<tr>
<td width="33%" valign="top">

**🏎️ Same topics, less CPU**<br>
Drop-in for the lab's ROS 2 stack: same topics and config files, the Python/C++ nodes rewritten in Rust. Whole-stack CPU 452-485 % → 44-47 % (<code>docs/IMPROVEMENTS_ko.md</code>).

</td>
<td width="33%" valign="top">

**🧩 Crates first**<br>
Planning, control, localization, perception and prediction are plain Cargo crates; ROS 2 is a thin layer on top.

</td>
<td width="33%" valign="top">

**🛡️ Fail-closed**<br>
A drive gate between the controller and the motor: no deadman, stale inputs or no pad → zero command.

</td>
</tr>
</table>

<!-- ur-header:end -->


UNICORN Racing's 1/10 autonomous racing stack, ported to Rust. It replaces the nodes of the lab stack
[`HMCL-UNIST/unicorn-racing-stack`](https://github.com/HMCL-UNIST/unicorn-racing-stack) (ROS 2, Python/C++) with the same topics
and the same config files. The algorithms are Cargo crates that do not depend on ROS (`crates/`); the ROS 2 nodes (`ros/`) are a thin layer on top.

## Repository layout

| Path | Contents |
|---|---|
| `crates/` | Algorithm crates (Cargo workspace). See the table below |
| `crates/unicorn-slam/` | submodule [`lidar2d-slam`](https://github.com/unicorn-racing/lidar2d-slam): 2D LiDAR SLAM and localization (port of Cartographer 2D) |
| `pitwall/` | submodule [`ur-pit`](https://github.com/unicorn-racing/ur-pit): the race viewer UR Pitwall and the telemetry protocol (its own Cargo workspace) |
| `ros/` | ROS 2 Jazzy nodes (r2r), launch files, build scripts. Built inside Docker |
| `docker/` | Build and run image `unicorn-rust:jazzy` (ROS 2 Jazzy + Rust) |
| `baseline/` | Fixtures and generator scripts that check the output matches the original stack |
| `zoo/` | Algorithm zoo (several controllers and planners behind the same slot) |
| `docs/` | Node list (`NODES.md`), porting log (`PORTING.md`), fixes (`FIXES.md`) |

| Crate | Contents |
|---|---|
| `unicorn-core` | Shared math, splines, waypoints, Frenet transforms |
| `unicorn-sim` | F1TENTH simulator (single-track dynamics, 2D LiDAR, collisions) |
| `unicorn-pf` | Particle filter localization |
| `unicorn-perception` | LiDAR obstacle detection, opponent tracking |
| `unicorn-prediction` | Opponent trajectory prediction (GP) |
| `unicorn-globalplan` | Raceline (`global_waypoints.json`) from a map |
| `unicorn-planner`, `unicorn-overtake` | Local planning, overtaking |
| `unicorn-state-machine`, `unicorn-control` | State machine, L1/pure pursuit controller |
| `unicorn-next` | Next-generation driver (speed profile, a single planner, safety filter) |
| `unicorn-safety` | Fail-closed gate between commands and actuators |
| `unicorn-virtual`, `unicorn-stack`, `unicorn-bench`, `unicorn-zoo*`, `unicorn-tools` | Simulator bridge, integration, benchmarks, tools |

## Install and run

### With an agent

Paste this into a coding agent (Claude Code, Codex, Gemini CLI, …):

```text
Clone https://github.com/unicorn-racing/racestack and read its README.md.
Set it up on this machine following "Install and run → By hand":
clone the original stack next to it, build the crates and the ROS 2 nodes in Docker.
Check it with the 60-second built-in simulator run on map f (ros/run_scenario.py)
and report lap_times_s from scenario.json.
Ask before using sudo.
```

The agent clones both repositories into the same parent folder, builds the crates, the Docker image and the ROS 2 nodes, then runs the built-in simulator for 60 seconds.
Afterwards, check that the folder layout matches the one in "By hand" below and that `lap_times_s` in `scenario.json` is about 18.5 s on map `f`.

### By hand

#### Get the code

**Put the original stack next to it.** Maps, configs (`stack_master`) and some message packages are read from the original stack. Name the folder `unicorn-rs`.
The scripts assume `/work/unicorn-rs` and `/work/unicorn-racing-stack`.

```bash
mkdir -p ~/unicorn_rust_project && cd ~/unicorn_rust_project
git clone --recurse-submodules -b v0.1.0-beta https://github.com/unicorn-racing/racestack.git unicorn-rs
git clone https://github.com/HMCL-UNIST/unicorn-racing-stack.git
git -C unicorn-racing-stack checkout 8ce1ea5     # commit of the original stack that v0.1.0-beta was checked against
```

Both folders must be **real folders** (not symlinks), because `docker/run.sh` mounts their parent folder as `/work` in the container.

```
unicorn_rust_project/
├── unicorn-rs/               ← this repository
└── unicorn-racing-stack/     ← original stack (maps, stack_master configs, messages)
```

#### Build

Algorithm crates (host, Rust stable):

```bash
cd unicorn-rs
cargo build --release
cargo test --workspace        # slow in debug (about 20 min including compilation, 16 jobs on 32 cores)
```

Some tests read configs and maps from the original stack (`../unicorn-racing-stack`). Without the folder layout above, they fail at compile time.

Known failures (v0.1.0-beta, 4 of 522 tests):

| Test | Reason |
|---|---|
| `unicorn-next` `behaviour`: `lattice_passes_a_slow_car_on_a_wide_straight`, `lattice_stops_when_the_corridor_is_blocked` | Integer overflow check in debug builds (`src/world.rs:320`) |
| `unicorn-planner` `golden_planner::nothing_panics_on_bad_input` | Integer overflow check in debug builds (`src/recovery.rs:232`) |
| `unicorn-planner` `golden_planner::local_yaml_loads_the_values_the_launch_uses` | Reads a sibling folder `../creating_autonomous_car` that is not in the repository |

ROS 2 nodes (Docker; no ROS needed on the host):

```bash
docker build -t unicorn-rust:jazzy docker/
docker/run.sh ros/install.sh  # message packages, node build, ament prefix in ros/.install
# SLAM node (slam_node): built separately into target/slam-ros/prefix. Used by race_sim_slam.launch.xml and the Isaac SLAM run
docker/run.sh env CARGO_TARGET_DIR=/work/unicorn-rs/target/slam-ros bash ros/slam_install.sh
```

Environment variables of `docker/run.sh`: `UR_IMAGE` (image name, default `unicorn-rust:jazzy`), `CARGO_BUILD_JOBS` (build parallelism, passed to the container if set), `ROS_DOMAIN_ID` (default 77).

#### Run

One race on the built-in simulator (headless, 60 seconds):

```bash
docker/run.sh python3 ros/run_scenario.py --duration 60 --out /work/unicorn-rs/scenario.json --args map:=f
```

Results are printed on screen and written to `scenario.json` (`lap_times_s`, topic rates, CPU). On map `f` a lap takes about 18.5 s.
`docker/run.sh` mounts the folder above (`unicorn_rust_project/`) as `/work` in the container, so give result paths as `/work/...`.

To watch in RViz or UR Pitwall: `ros/view_race.sh --help`.
To run on the Isaac Sim simulator: part 2 of the TUTORIAL in [`unicorn-racing/sim`](https://github.com/unicorn-racing/sim).

## License

The code in this repository is MIT (`LICENSE`). Submodules follow their own licenses: `crates/unicorn-slam` (lidar2d-slam) is Apache-2.0 because it contains code ported from Cartographer; `pitwall` is MIT (fonts under SIL OFL).
