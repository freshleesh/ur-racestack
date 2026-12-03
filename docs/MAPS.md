# Track maps

[한국어](MAPS.ko.md)

A car keeps its maps in one folder, `cars/<car>/maps/` (`UR_MAPS_DIR` in the container; without it the nodes
read `stack/stack_master/maps/`). One folder per track:

| File | Made by | Used by |
|---|---|---|
| `<name>.pbstream` | SLAM (Save SLAM map as) | SLAM localization |
| `<name>.pgm`, `<name>.yaml` | SLAM | the map shown in ur-pit, map resolution and origin |
| `<name>.png` | Clean map + raceline (the cleaned map) | raceline, obstacle filter |
| `global_waypoints.json` | Clean map + raceline | track, planning, control |
| `speed_scaling.yaml`, `ot_sectors.yaml` | Clean map + raceline (defaults: two sectors), then tuned | track, planning |

## At the track (ur-pit)

1. CONTROL BOARD: 2D lidar, VESC, IMU, TF, gamepad, drive gate on; `slam_mode` = `mapping`; 2D SLAM on.
2. Drive one or two slow laps with the gamepad. RACE shows the map growing.
3. TUNE & MAPS > Map tools > **Save SLAM map as** `<name>` (letters, digits, - _).
4. **Clean map + raceline** on `<name>`. It prints the lap time and warnings. "Problem not solvable": lower the
   safety width (narrow tracks: 0.5 m). "N infield holes" other than 1: the map is not one closed loop (a gap in
   a wall, a missed part of the track): drive the missing part again and save again.
5. TUNE & MAPS: map = `<name>`; vars `slam_mode` = `localization`; Apply (restarts SLAM and the track).
   The choice is kept across reboots (`state_file`).
6. RACE: check the raceline lies on the track; set the start pose with Initial Pose if SLAM has not found itself.
7. Tune speed sectors in ROS > Params (`/speed_sector_tuner`, the car stopped), or with the speed cap while driving.

## By hand (no ur-pit)

```bash
ros2 param set /slam_node map_output /work/unicorn-rs/cars/unicorn3/maps/hall/hall
ros2 service call /slam/write_map std_srvs/srv/Trigger
ros/.install/lib/unicorn_nodes/unicorn-maketrack --maps cars/unicorn3/maps --map hall --safety 0.8
```

`unicorn-maketrack --help` lists the cleaning options. Tested on a recorded run of unicorn3 (2026-12-01, 120 s):
40 submaps, one infield, raceline at safety 0.5 m (1.0 and 0.8 m do not fit: the track is 0.5-1.5 m wide),
estimated lap 7.9 s; the whole stack followed it on the replayed run (lateral error p50 0.25 m).
