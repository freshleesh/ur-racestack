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
