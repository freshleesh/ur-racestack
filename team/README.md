# team/ — UNICORN Racing's own code on racestack

Moved here from [freshleesh/unicorn-racing-2027](https://github.com/freshleesh/unicorn-racing-2027) on 2026-12-04, with
the history of each folder (git subtree). That repository keeps the old stack (its own bringup, vendored drivers, RViz
panels) and other branches; new work on these folders happens here.

| Folder | What | Was |
|---|---|---|
| `ros/locest_ros` | locest: 2D localization on the curve map + lidar-odometry submap; obstacle_node | `src/slam/locest_ros` |
| `ros/unicorn_control` | ff_controller: path tracker on the map's raceline | `src/unicorn_control` |
| `tools/raceline` | raceline and speed profile from a map; `raceline.csv` is the raceline, `global_waypoints.json` (iqp) follows it (`wpnts_from_csv.py`); `to_racestack_map.py` (one map folder for both stacks) | `tools/raceline` |
| `tools/calib` | sensor mount calibration | `tools/calib` |
| `tools/control` | ff bag analysis, steering system identification | `tools/control` |
| `tools/ctrl_id` | tyre / steering models, the ff simulator | `laptop/ctrl_id` |
| `tools/loc_data` | offline localization research (replays, curve maps, figures) | `laptop/loc_data` |
| `tools/sim` | the old laptop simulator | `laptop/sim` |
| `crates/unicorn-astar` | A* local planner on the raceline's Frenet frame (node `ros/src/bin/astar_planner.rs`, see below) | new (2026-12-04) |
| `crates/unicorn-obsmap` | persistent obstacle map from the lidar (node `ros/src/bin/obstacle_map.rs`, see below) | new (2026-12-05) |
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
(0.25 m) bounds the band. Nothing getting through, the margins go to 0 (`margin_steps` 1, 0: the car's half width alone); still blocked,
the path brakes to a stop before the block. Where the path is slower than the raceline (an avoidance bend's `a_lat_max`,
a block) it brakes towards it at `a_brake`.

The A* path only decides the side of each obstacle; the sent path is the smoothest `d(s)` in the corridor of free
cells around it (a small QP: offset `w_offset_qp`, curvature `w_curv` x max(1, (v / `curv_speed_ref`)^2), jerk
`w_jerk`, last plan `w_prev_qp`; the corridor keeps the soft clearance where there is room, `near_tight`), from the car
to the raceline's own position, heading and curvature at the end. It looks 12 m ahead (`horizon_min` = `horizon_max`,
at most 45 % of the lap). At 4 m/s a 0.36 m step around an obstacle on the line starts 4.4 m before it and is back
4.2 m after, with 0.16 1/m extra curvature; about 1 ms per plan.

The obstacles come from the obstacle map (below; `input` = `obstacle_map`, its static and dynamic points are
obstacles, its wall points walls); while it is missing, from the raw scan. In that fallback lidar points are
remembered in 5 cm map cells for `memory_time` (30 s, longer than a lap) once seen in
`memory_min_hits` (2) scans, and forgotten as soon as a beam of a later scan reaches `memory_clear_margin` (0.15 m)
past them (a moved obstacle, a person that left). So an obstacle hidden behind another one on this lap is still known
from the last lap (bag_1796389426: the second obstacle on the straight, hidden by the first, made the path pass the
first on the wrong side and swing across in an S), and one beside or behind the car still shapes the way back.

Open question (2026-12-05): moving obstacles. The memory forgets a moved obstacle as soon as a beam sees through
its old place, but the planner has no idea where a moving one will be (no tracking, no prediction): an opponent is
avoided where it was seen, not where it will be.

The minimum-curvature smoothing (`min_curvature`, holding the path's curvature to the raceline's) and `no_cross` are
kept as options, off by default (2026-12-05: the user chose the simpler d^2 + d'' smoothing; the S-shapes seen before
came from the start funnel, fixed by `heading_cone`, not from the cost).

Output: `/behavior_strategy` (`local_wpnts`, state `ASTAR` / `ASTAR_BLOCKED`) as racestack's planners, `/astar/state`
(JSON), `/astar/path` (nav_msgs/Path). ff_controller follows it with `path_topic:=/behavior_strategy`.
On bag rec_1202_2102 (moved walls): 2 ms per scan (1300 points), blocked 0.1 % of plans.

```bash
cargo test -p unicorn-astar
cargo run --release -p unicorn-astar --example replay_dump -- <dump.json>   # frames dumped from a bag
```

## Obstacle map (`crates/unicorn-obsmap`, node `obstacle_map`)

The detection owns the scan (2026-12-05, the user's design); the planners read its result.

- Every scan point that is not a wall goes into a 5 cm grid in the map frame. The grid is only an index: each cell
  keeps its real point, so the output has the lidar's precision.
- Walls are the map's occupied cells (`/map`, from whichever localization block runs): a point within `wall_margin`
  (0.25 m) of one is a wall. Points outside the track (the free space connected to the raceline) are ignored: the room
  beyond the walls, seen through gaps, flickered between static and dynamic.
- A cell hit in `confirm_frames` (3) scans is an obstacle; one that does not get there is dropped after
  `pending_frames` (10).
- An obstacle stays, seen or not (behind the car, hidden by another one), until the lidar sees through it: every beam
  of a cone around it reaches past it, in `clear_frames` (3) scans. The cone is the cell plus the pose error
  (`pos_sigma`, `yaw_sigma`) plus the scan's smear at the car's speed, so beams grazing an edge do not clear it; beyond
  `clear_range` (12 m, as far as the A* plans; was 6 m, so a removed obstacle stayed in the plan until the car was
  within 6 m) nothing is cleared. Beams running along an obstacle's surface within `graze` (20 deg) are no evidence.
- New obstacles are static at once. When at least `moved_min_cells` (3) and `moved_fraction` (25 %) of an obstacle are
  seen through within `moved_window` (0.3 s), from within `moved_range` (6 m; farther, pose noise flagged a static
  board as moved from 8.5 m, bag_1796386713), it moved: the rest of it becomes dynamic, so do new cells next to it, and
  dynamic cells are not kept (gone `dyn_keep`, 0.2 s, after the last hit). One or two edge cells cleared by pose error
  are not a move (a static box on the straight turned dynamic and was forgotten after the pass before this rule).
- Out: `/obstacle_map/static`, `/dynamic`, `/walls` (PointCloud2, map frame), `/obstacle_map/obstacles`
  (ur_msgs/ObstacleArray: connected groups with is_static / is_visible and their Frenet extent, no velocity),
  `/obstacle_map/markers` (ur-pit overlay), `/obstacle_map/state`.
- Open question: where a dynamic obstacle will be (tracking, prediction); the map only says where it is.

Replays of bag_1796389426 / 1796387629 / 1796386713 (`cargo run --release -p unicorn-astar --example replay_dump` with
`OBSMAP=cars/nuc14/maps/<map>/<map>.yaml`): the boxes at s 4 and 18 and the board at s 22 are kept through the whole
pass, no false dynamic frames, A* 3.1-3.4 ms p50 per plan including the map. A new obstacle reaches the planner 3
scans (75 ms) after it is first seen.

Simulation (`cargo run --release -p unicorn-obsmap --example sim_scenarios -- <map yaml> <global_waypoints.json>`):
racestack's lidar simulator on our map, a GL-5-like scan (1501 beams, 270 deg, 40 Hz, 1 cm noise) with 2 cm / 0.2 deg
pose noise, nine scenarios. 2026-12-05: static obstacles kept 100 % of the time (also while hidden, also with 4 cm /
0.5 deg pose noise), never flagged dynamic; a box removed in view is gone 0.05 s later from 6.4 m, one removed out of
view as soon as there is a line of sight to it again (2.6 m round the corner); a placed box is in the map 3 scans
after it is visible; an overtaken car, one stopping and going and one crossing the straight are dynamic 54 / 70 / 48 %
of the frames they move in (the rest: before the first move is seen), with ghosts at most 7 points for 12 frames.

Ground truth and the planner in the loop (2026-12-05, `sim_scenarios`; `CLOSED=1` lets the A* planner on the obstacle
map drive the car with pure pursuit and bicycle kinematics; `team/tools/sim_render.py` makes GIFs of the frames).
Frames in view, after the 3-scan confirmation, all nine scenarios:
- static obstacles: labelled static 97-99 %, dynamic 0 % (1204 frames closed loop), missing 1-3 % (edges).
- moving obstacles: labelled dynamic 51 % closed loop / 63 % open loop; the rest static or missing, mostly before the
  first move is seen and on an object crossing the line of sight (0 % dynamic in the closed loop).
- stopped (moved before): kept dynamic 65-100 %.
- closed loop: no obstacle hit in 8 scenarios; the crossing object hits the car from the side (no prediction yet);
  map + plan 1.2-1.8 ms p50, under 3.5 ms max.
