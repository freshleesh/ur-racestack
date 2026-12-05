# team/ — UNICORN Racing's own code on racestack

Moved here from [freshleesh/unicorn-racing-2027](https://github.com/freshleesh/unicorn-racing-2027) on 2026-12-04, with
the history of each folder (git subtree). That repository keeps the old stack (its own bringup, vendored drivers, RViz
panels) and other branches; new work on these folders happens here.

| Folder | What | Was |
|---|---|---|
| `ros/locest_ros` | locest: 2D localization on the curve map + lidar-odometry submap; obstacle_node | `src/slam/locest_ros` |
| `ros/unicorn_control` | ff_controller: path tracker on the map's raceline | `src/unicorn_control` |
| `tools/raceline` | raceline and speed profile from a map; `to_racestack_map.py` (one map folder for both stacks) | `tools/raceline` |
| `tools/calib` | sensor mount calibration | `tools/calib` |
| `tools/control` | ff bag analysis, steering system identification | `tools/control` |
| `tools/ctrl_id` | tyre / steering models, the ff simulator | `laptop/ctrl_id` |
| `tools/loc_data` | offline localization research (replays, curve maps, figures) | `laptop/loc_data` |
| `tools/sim` | the old laptop simulator | `laptop/sim` |
| `crates/unicorn-astar` | A* local planner on the raceline's Frenet frame (node `ros/src/bin/astar_planner.rs`, see below) | new (2026-12-04) |
| `maps` | our map folders (grid, locest curves, raceline) | `maps` |
| `config/sensors_tf.yaml` | our stack's sensor mounts with their calibration history | `src/unicorn_bringup/config` |

## On the car

`ros/` is built into the car image's overlay by `cars/nuc14/build_ours.sh` (build and install trees in
`~/racestack/ur27/`), and ur-pit runs it as the "ours" blocks of the Localization and Controller slots
(`cars/nuc14/ur-pit.yaml`). Both blocks use racestack's topics (`/car_state/odom`, `/vesc/high_level/ackermann_cmd`),
so they swap with racestack's SLAM and L1.

A map is made for racestack with

```bash
python3 team/tools/raceline/to_racestack_map.py team/maps/<map> cars/nuc14/maps
```

The tools find maps and configs relative to this folder (`UNICORN_TEAM` overrides it; they used `~/unicorn_ws` before).

## A* local planner (`crates/unicorn-astar`, node `astar_planner`)

Follows the raceline and steps around what the lidar sees. The search grid runs ahead of the car in the raceline's
Frenet frame (`s` along, `d` across, 0.10 x 0.04 m, 12 m ahead); the cost is the lateral offset from the
raceline (plus smoothness, a pull back onto the line at the horizon end, closeness to obstacles and to the last plan),
so with a free track the path is the raceline, with its curvature and speed. Raw lidar points inside the track are
inflated as a teardrop (round at the point, tails narrowing along `s`: `tail_in` towards the car, `tail_out` past it,
at least speed x `tail_time_in` / `tail_time_out`), so the path leaves and rejoins the line gradually. Only a hard core
of the car's half width + `obstacle_margin` (0.02 m) is blocked; outside it a Gaussian cost (`w_soft` 4, `soft_sigma`
0.08 m) keeps the car's body ~13 cm from an obstacle when there is room and lets it squeeze through a gap a little wider
than the car. Points inside the car's own footprint are ignored. Wall points (within `wall_ignore` of the raceline's
track width) are inflated as circles with a weaker soft cost (`w_near_wall`); the raceline's track width + `bound_extra`
(1.0 m: the lidar's walls are the real limit) bounds the band. Nothing getting through, the margins go to 0 (`margin_steps` 1, 0: the car's half width alone); still blocked,
the path brakes to a stop before the block. Where the path is slower than the raceline (an avoidance bend's `a_lat_max`,
a block) it brakes towards it at `a_brake`.

The A* path only decides the side of each obstacle; the sent path is the smoothest `d(s)` in the corridor of free
cells around it (a small QP: offset `w_offset_qp`, curvature `w_curv` x max(1, (v / `curv_speed_ref`)^2), jerk
`w_jerk`, last plan `w_prev_qp`; the corridor keeps the soft clearance where there is room, `near_tight`), from the car
to the raceline's own position, heading and curvature at the end. It looks 12 m ahead (`horizon_min` = `horizon_max`,
at most 45 % of the lap). At 4 m/s a 0.36 m step around an obstacle on the line starts 4.4 m before it and is back
4.2 m after, with 0.16 1/m extra curvature; about 1 ms per plan.

Lidar points are remembered in 5 cm map cells for `memory_time` (30 s, longer than a lap) once seen in
`memory_min_hits` (2) scans, and forgotten as soon as a beam of a later scan reaches `memory_clear_margin` (0.15 m)
past them (a moved obstacle, a person that left). So an obstacle hidden behind another one on this lap is still known
from the last lap (bag_1796389426: the second obstacle on the straight, hidden by the first, made the path pass the
first on the wrong side and swing across in an S), and one beside or behind the car still shapes the way back.

Open question (2026-12-05): moving obstacles. The memory forgets a moved obstacle as soon as a beam sees through
its old place, but the planner has no idea where a moving one will be (no tracking, no prediction): an opponent is
avoided where it was seen, not where it will be.

Since 2026-12-05 the smoothing is minimum-curvature style (`min_curvature`, `kappa_ref`): the path's real curvature is
held to the raceline's at the same s ((k - kr)^2, linearised, 3 QP rounds) with only a weak pull to the line
(`w_offset_mc` 0.02). On a straight (kr = 0) any straight line costs nothing, so a car beside the line stays there and
rejoins as the next corner comes up; in a corner it takes a wide arc and meets the raceline tangentially; on a free
track it is the raceline (within 3 cm). bag_1796389426 replay: 2.4 ms p50, 6.6 ms max per plan (laptop).

Output: `/behavior_strategy` (`local_wpnts`, state `ASTAR` / `ASTAR_BLOCKED`) as racestack's planners, `/astar/state`
(JSON), `/astar/path` (nav_msgs/Path). ff_controller follows it with `path_topic:=/behavior_strategy`.
On bag rec_1202_2102 (moved walls): 2 ms per scan (1300 points), blocked 0.1 % of plans.

```bash
cargo test -p unicorn-astar
cargo run --release -p unicorn-astar --example replay_dump -- <dump.json>   # frames dumped from a bag
```
