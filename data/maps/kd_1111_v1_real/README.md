# kd_1111_v1_real: 2D map of the kd_1111_v1 room (real car, 2026-11-11)

This is an occupancy grid of the real indoor room in which the Learning_based_io runs were recorded.
It is for evaluating 2D lidar localization (Rust SLAM, AMCL, Cartographer) and IMU odometry on those
runs. It is in the frame of the dataset's ground truth (GT), the GLIM map frame.

It is **not** the dataset's `track/kd_1111_v1/kd_1111_v1.png`. That file is a virtual track for the
planner: the driven path plus 1 m on each side. The room has no physical track boundaries.

## Files

| file | content |
|---|---|
| `kd_1111_v1_real.png` | map_server trinary image, 8-bit grey: 0 occupied, 254 free, 205 unknown. 556 x 618 px, 27.80 x 30.90 m. 7,715 occupied, 201,089 free, 134,804 unknown |
| `kd_1111_v1_real.yaml` | `resolution: 0.05`, `origin: [-4.35, -10.40, 0]`, `mode: trinary`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.196` |
| `README.md` | this file |

`unicorn-rs/data` had no map folder before; it held only `lap_analyzer_*.txt`. This folder uses the same
`<name>/<name>.png + .yaml` layout as `zoo/cache/stack_maps/`. Two loaders read it:

- `unicorn-pf`, `OccupancyGrid::from_map_yaml`.
- `unicorn-slam`, `io::rosmap::load_ros_map`. It rejects a non-zero origin yaw, and this map's origin yaw is 0.

Figures, every number below and the run notes are in
`/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-14-real-room-map/`, with `numbers.json`
and `run.md`.

## Frame, and how to pair the map with the GT

- **Map frame.** This is the GLIM map frame of `/glim_ros/odom_corrected` (`gt` in the converted npz).
  The 2D map is that frame's xy plane. The yaml origin is the lower-left corner of the image.
- **Vehicle frame V.** This is the MicroStrain IMU frame rotated 180 deg about z: x forward, y left,
  origin at the IMU, as in the dataset spec. `T_map_V(t) = T_map_imu(t) * Rz(pi)`.
- **Laser.** `T_V_laser` has translation (0.0462, 0.0458, 0.091) m and yaw -1.936 deg; roll and pitch
  are taken as 0. So `T_map_laser(t) = T_map_imu(t) * Rz(pi) * T_V_laser`. In the IMU frame directly,
  the laser is at (-0.0462, -0.0458, 0.091) m with yaw 178.06 deg.
- **2D pose of the laser.** x and y come from `T_map_laser`. Yaw is atan2(R10, R00) of its rotation,
  the heading of the laser x axis in the map xy plane.
- **Scan time.** Beam i of a scan with header stamp t_h was measured at
  **t_h + tau + i * time_increment**, with **tau = -28.2 ms** on the GT header clock.
  time_increment is 17.36 us, so beam 1080 comes 18.75 ms after beam 0. In other words, the header
  stamp is about 28 ms after the first beam. A localizer that does not deskew should be compared with
  the GT at the middle of the scan, t_h - 18.8 ms.
- **base_link.** A stack that keeps `base_link_to_laser = (0.270, 0, 0.127)` with no rotation has its
  base_link 0.270 m behind the laser along the laser x axis:
  `T_map_base = T_map_laser * T(-0.270, 0, -0.127)`. This is not the base_link of `/car_state/odom`;
  the car derived that one from the IMU pose.

## How it was built

The script is `/home/js/unicorn_rust_project/scripts/build_real_room_map.py`, with stages `calib`,
`map`, `pcd`, `eval`, `figs` and `report`. It reads two inputs:

- `/home/js/imu_odometry/data/real/1111/raw/<run>.npz`: scans at 40 Hz with 1081 beams, and `gt` at 10 Hz.
- The 3D prior map `track/kd_1111_v1/kd_1111_v1.pcd`.

The bags were not needed.

1. **Poses.** `gt` is used at its header times: a cubic spline for position and a rotation spline for
   attitude. Points are transformed with the full 3D pose and then projected onto the map xy plane,
   because the GLIM frame is tilted (see "Things to know").
2. **Deskew.** Every beam gets the pose at its own time. On two fast runs, letting the beam time
   increase with beam index gave a lower cost than no deskew or the reverse order.
3. **Extrinsic and time offset** (dx, dy, dyaw, tau), from the self-consistency of each run's own scans:
   - Input: keyframes every 5 cm or 1 deg, every 4th beam, ranges up to 20 m, without the floor band
     (below).
   - Matching: 8 s time chunks alternate between two groups. Each point is matched to the nearest
     point of the other group, never to scans taken within 2 s of it.
   - Cost: mean Geman-McClure loss of these distances, with scale 5 cm and cap 0.5 m.
   - Search: a 5 ms grid over tau, then Nelder-Mead with one restart.
   - Every run was fitted on its own. The final values are the joint fit over the slow runs. A slow run
     is left out of the joint fit when its share of unmatched points is over 3x the slow-run median;
     this left out slow_slick_2, where something moved about 3.5 m ahead of the car for most of the run.
4. **Occupancy.**
   - Rays: every beam with a return within 30 m, from the mapping runs' keyframes, is traced by exact
     cell traversal. The end cell gets a hit and the cells before it get a pass.
   - Occupied: at least 5 hits, a hit ratio hits/(hits+passes) of at least 0.10, and at least 2 hits in
     at least 2 mapping runs.
   - Free: passed through and not occupied. Unknown: never observed.
   - Beams without a return were not used.
   - Free cells that the driven area reaches only through gaps narrower than about 0.3 m (rays through
     panel joints and under doors) were set to unknown: 10,863 cells.
   - Why a ratio of 0.10: 0.25 left the far edges of the table rows and parts of the wall faces free.
     The held-out grip p90 outside the floor band was then 18.5 cm instead of 4.4 cm. A ratio of 0.10
     adds no phantom cells in the open floor. The floor returns in front of the walls stay below 0.1.
5. **Runs.**
   - Mapping: slow_1, slow_normal_1, slow_slick_1, fast_normal_1, fast_slick_1 and very_fast_normal_1.
     This is the `_1` run of each grip pair (dataset spec: |beta| 99 % <= 15 deg).
   - Everything else is held out, including the other run of each pair.
   - Spins and donuts were left out. Each would add only 1.9–3.4 % more known cells, mostly at the edges
     of what the track runs see (a held-out grip run adds 1.6–2.5 %). They would add 2–3x more occupied
     cells than a grip run, and their scans fit the map worse (below).

## Extrinsic and time offset

The laser in V, the IMU frame rotated 180 deg (x forward, y left, origin at the IMU):

| | dx [cm] | dy [cm] | dyaw [deg] | tau [ms] |
|---|---|---|---|---|
| **joint fit, 5 slow runs (used)** | **4.62** | **4.58** | **-1.936** | **-28.18** |
| curvature 1-sigma of the joint fit (statistical only) | 0.06 | 0.05 | 0.006 | 0.10 |
| per run, slow (6): median ± sd [min, max] | 4.22 ± 0.49 [3.72, 4.93] | 4.49 ± 0.77 [2.94, 5.00] | -1.96 ± 0.04 [-2.02, -1.93] | -28.19 ± 0.48 [-28.94, -27.56] |
| per run, other grip (6) | 4.57 ± 1.26 [2.78, 6.05] | 4.32 ± 0.53 [3.98, 5.44] | -1.94 ± 0.10 [-2.13, -1.86] | -27.90 ± 0.48 [-28.39, -27.25] |
| per run, other track runs (13) | 4.18 ± 0.71 [3.29, 5.71] | 5.08 ± 0.52 [4.27, 6.04] | -1.94 ± 0.08 [-2.09, -1.82] | -27.94 ± 0.79 [-29.39, -26.93] |
| per run, spin and donut (13) | 3.95 ± 0.54 [3.20, 4.89] | 4.71 ± 0.39 [4.39, 5.52] | -1.93 ± 0.07 [-2.06, -1.81] | -28.06 ± 0.26 [-28.45, -27.56] |
| per run, all 40 | 4.13 ± 0.75 [2.78, 6.05] | 4.71 ± 0.57 [2.94, 6.04] | -1.94 ± 0.09 [-2.13, -1.66] | -28.03 ± 0.54 [-29.39, -26.93] |
| nominal (base_link_to_laser, IMU 0.266 ahead / 0.033 right) | 0.4 | 3.3 | 0 | – |

- **tau** checked two more ways. With the extrinsic fixed, the per-run fits give -27.98 ± 0.61 ms. Fit
  against the finished map, they give -27.97 ± 0.51 ms. launch_1 and launch_2 sit 1.1–2.2 ms below
  the median in all three fits. Every other run is within ±1.2 ms of it.
- **Speed check.** The median residual is 2.1–2.4 cm in every speed bin up to 8.5 m/s, in every run.
  A wrong time offset or wrong deskew would make it grow with speed.
- **dx is the weakest parameter** (spread 0.75 cm). Most laser points fall on walls that run roughly
  parallel to the direction of travel, and a shift along the heading slides points along those walls.
  dyaw and tau are well determined.
- **Against the nominal values.** The estimate is about 4 cm further forward than the nominal laser
  offset and about 1.3 cm further left. The car's own LI-Init chain gives (1.6, 4.1) cm, and it also
  predicts a yaw of -1.16 deg for a laser aligned with base_link.
- **dz = 0.091 m.** This is the laser height above the IMU. It is only used for the pcd slice: it is
  the slice height that best matched the 2D map.

## Agreement with the 3D prior map

The pcd was sliced ±5 cm about a plane parallel to the laser-origin plane. That plane is tilted
1.6 deg in the GLIM frame, so the slice follows it rather than a level plane.

- **Slice height.** The best agreement is 6 cm above the nominal laser plane: laser 9.1 cm above the
  IMU, 19.1 cm above the pcd floor. That is consistent with base_link_to_laser z = 0.127 m plus about
  5 cm of axle height. At that height:
  - 80 % of the slice points in the observed area have an occupied cell within 10 cm (precision).
  - 68 % of the occupied cells have a slice point within 10 cm (recall).
  - At the nominal height the F1 score is 0.58 instead of 0.73.
- **Occupied cell to slice.** Median 5.9 cm, p90 32 cm. Slice to occupied cell, in the observed area:
  median 3.0 cm, p90 23 cm.
- **Matched structure only.** 89 % of the occupied cells have a slice point within 30 cm. For those,
  the median is 5.1 cm, the p90 20 cm, and 49 % lie within 5 cm. The remaining 11 % are things the pcd
  does not have at that height: the furniture grid in the lower-left alcove (around (0, -7)), the right
  end of the table rows (around (14, 13.7)), and movable objects left of the track (around (1.5, 0.8)).
- **Rigid offset.** A 2D ICP of the map onto the slice gives (+2.6, -1.2) cm and -0.07 deg. This
  offset is the mean GT shift of the mapping runs (next section). It also explains why the
  matched-structure median is 5 cm rather than 2–3 cm.
- **The slice is approximate.** A level slice through the same mean height matches about as well
  (recall 0.71). The laser beams are not one plane relative to the room: they dip toward the floor
  (see "Things to know"), so no single slice is the laser's view.

## Residuals on runs not used for the map

The residual is the 2D distance from every scan point to the nearest occupied cell centre. Scans are
taken at 10 Hz, using all beams with a return within 30 m. At 5 cm resolution, a point lying exactly on
a wall is still about 2 cm from the nearest cell centre, so about 2 cm is the floor.

| runs | all points: median / p90 | outside the floor band: median / p90 | > 20 cm | floor band share |
|---|---|---|---|---|
| held-out grip (6) | 2.3 cm / 2.9 m | **2.1 / 4.4 cm** | 3.9 % | 16 % |
| other track runs (13: fast, grip_low, overshoot, launch) | 2.3 cm / 2.4 m | **2.2 / 6.7 cm** | 5.3 % | 18 % |
| spin and donut (13) | 2.4 cm / 4.2 m | **2.2 / 9.1 cm** | 6.3 % | 15 % |
| damaged (2) | 2.6 cm / 5.8 m | 2.2 / 14.1 cm | 8.4 % | 23 % |
| mapping runs, for reference (6) | 2.3 cm / 2.9 m | 2.1 / 4.1 cm | 3.8 % | 17 % |

Per held-out grip run, outside the floor band (median / p90):

- slow_2: 2.12 / 3.6 cm
- slow_normal_2: 2.12 / 3.5 cm
- slow_slick_2: 2.11 / 3.4 cm
- fast_slick_2: 2.20 / 4.8 cm
- fast_normal_2: 2.16 / 6.2 cm
- very_fast_normal_2: 2.20 / 9.3 cm

Every held-out run has a median of 2.1–2.4 cm. The p90 depends on where in the room a run drives, not
on its speed:

- launch runs: 6–14 cm
- donut_normal_1 and donut_normal_2: 32 and 39 cm

`numbers.json` has every run, with its residuals by speed.

**Where the map and the scans disagree** (`fig_residuals.png`, right):

1. **The floor.** About 16 % of all points are floor returns 3–5 m ahead of the car (the "floor band",
   below). This is why the all-points p90 is metres. Other floor returns lie 0.2–0.5 m in front of the
   long walls and the top wall: beams to the rear left, at 12–20 m, reach the floor just before the far
   wall. They make the bands along the walls in the figure and the bump at 25–30 cm in the histogram.
   Body roll adds more: when roll exceeds 2 deg, 19 % of the points outside the band are off the map,
   against 4–5 % below 1 deg. That is why donut_normal (lateral acceleration near 1 g, roll p90
   2.9 deg) is worst.
2. **The cluttered area left of the track**, x -1 to 3, y -4 to 3. Things there change between runs:
   - Objects present in only some runs: one at (0.69, -1.77) in 6 runs from 16:15 to 17:33, and smaller
     ones around (0.2–2.1, -2.6 to -0.8).
   - Map cells that other runs saw through: (-0.5, 0.9) in 24 runs, (0.7, -2.2) in 17 runs, (1.4, -1.1)
     in 11 runs.
   - These look like chairs, bags or people, not changes to the room.
3. **The table rows** at the top, y 12.5 to 15.5. Beams pass between and under them, so their outline
   depends on the viewpoint. 73 cells around (14.5, 13.4) were seen through in 8 runs.
4. **Moving objects.** In slow_slick_2 something stayed about 3.5 m ahead of the car (bearing ±40 deg)
   for most of the run. Single people show up as short trails in the open floor.
5. **No-return beams and openings.**
   - 99.9 % of the beams with no return have a mapped wall in their path, at a median 16 m. They point
     at the table rows, the upper right wall and the bottom wall, so they are a range or reflectivity
     limit, not glass.
   - Rays do pass through the wall line in several places: these are the free cells outside the room
     that were set to unknown. Openings and glass cannot be told apart from the 2D scans.
6. **No change to the room itself** between 15:13 and 17:36. Walls, pillars and table rows are the same
   in all 40 runs.

## Things to know

- **The GT shifts by up to about 8 cm between runs.** A 2D ICP of each run's scans onto the 3D prior
  map gives a shift along the long walls' normal, (0.97, -0.26) in map xy:
  - +7.6 cm at 15:13, falling steadily to +1.4 cm at 17:12, about 3 cm per hour;
  - a step to between -0.2 and -1.0 cm between 17:12 and 17:18, holding to 17:36
    (`fig_gt_offset_vs_time.png`).
  - Early runs put the left long wall about 6 cm outside the pcd wall and the right long wall about
    8 cm inside it. Both move east over the session by the same amount at every observation range,
    while the bottom wall stays fixed. So this is a translation of the GT, not a range error of the
    laser.
  - The per-run extrinsic and tau show no trend, so the laser mount did not move.
  - Within one run, about 0.5 mm per minute.
  - Against this map, the per-run offset runs from -3.9 to +2.8 cm in x and -1.4 to +0.5 cm in y. The
    map averages its six runs, which span about 5 cm of this drift, so its walls are 1–2 cells thick.
  - A localizer that matches scans to this map will therefore differ from the GT by this per-run
    offset even when it is perfect. `numbers.json` (`rigid_offset_per_run`) gives each run's offset
    against the map and against the pcd, so it can be removed or treated as a GT error floor of a few
    centimetres. The cause is not known; GLIM localization drifting against its prior map is the
    likely one.
- **The GLIM map frame is tilted.** The GT trajectory (IMU height), the laser origins and the pcd floor
  all lie on one plane: dz/dx = -21 mm/m and dz/dy = -18 mm/m, a 1.6 deg tilt. GT z therefore runs from
  -0.50 m to -0.05 m around the track on a flat floor. The static accelerometer puts gravity 1.15 deg
  off the map z axis. Anything that uses GT z or slices the pcd must follow the plane, not a level z.
  For the 2D map the effect is below 1 cm.
- **The Hokuyo sees the floor.**
  - Ahead and to the left, the beams reach the floor 3–4.5 m out. Between bearings 0 and +75 deg,
    almost every return at 3–5 m is floor.
  - The floor band (bearing -45 to +90 deg, range < 5 m) holds 15–22 % of the points of every run. It
    was left out of the calibration and is reported separately above.
  - Beams to the rear left graze the floor just before the far walls. Body roll in hard turns adds more
    floor returns.
  - None of these are in the map; the counting model leaves them free.
  - For localization, mask the band or set a forward minimum range of about 5 m, and keep an outlier
    term (AMCL `z_rand`).
  - The scan plane dips about 1–3 deg toward the front left. Height and tilt cannot be separated from
    the floor returns, because the first floor contact comes from the lower edge of the beam.
- **The scan stamps are late.** The header is about 28 ms after the first beam and about 9 ms after the
  last one. That fits a stamp taken on reception. The bag record time is 0.3 ms earlier than the header
  stamp.

## Reproduce

```
cd /home/js/unicorn_rust_project/scripts
PYTHONDONTWRITEBYTECODE=1 /home/js/miniforge3/envs/hmclab62/bin/python build_real_room_map.py \
    --stage all --work <scratch folder> --nproc 14
```

With the default paths it writes the map to this folder, and the figures and `numbers.json` to the
results folder above. The `--work` folder keeps intermediate files: per-run counts, the pcd slice and
JSON files. The calibration stage takes about 15 min on 14 processes, and the other stages about 2 min.
