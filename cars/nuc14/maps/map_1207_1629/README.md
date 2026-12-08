# map_1207_1629 (nuc14, new track, 2026-12-07)
Bag: mapping_control_test_1207_1629 (car: cars/nuc14/runs/bags/, laptop: ~/bags/2026_12/), 210 s, ~4 laps, 118 m, max 0.7 m/s.
IMU remounted flat that day (base_link -> imu_link yaw 180 deg, see cars/nuc14/sensors/tf.launch.xml); the bag's TF was the
old sideways mount, so the mapper ran with LOCEST_IMU_RPY=0,0,0.

- locest/map.npz  2D cell map (2.5 cm), locest.mapper n1207m (GL-5 + MicroStrain yaw rate + wheel, map frame = start pose):
                  LOCEST_BAGS=~/bags/2026_12 LOCEST_IMU_RPY=0,0,0 LOCEST_SCAN_MINR=0.3 python3 -m locest.mapper n1207m
                  --bag mapping_control_test_1207_1629 --ref none   (tools/loc_data). 422 keyframes, 486 loop closures,
                  wheel scale 0.997 (speed_to_erpm_gain 4675 still right). Laps agree: the cells of each third of the run
                  lie within one cell of the other two (p95 2.5 cm). No car-body sectors blanked (none blocked any more).
- locest/curves.npz  track boundaries for locest (2 closed curves, outer 55.9 m and the centre island 33.8 m):
                  curvemap/extract.py n1207m on the mapper trajectory, two specks (< 2 m holes) dropped, refine.py
                  (3 iters, residual med 0.9 cm, cover 100 / 93 %) on every 2nd scan placed with the mapper poses,
                  deloop.py. Not made from the hand-edited grid.
- grid/           0.05 m pgm from the cells, hand-edited in GIMP (stray bits around the centre island removed; one 1-cell
                  speck in the right U-turn at (14.6, -2.7) removed: 20 hits in 4 laps). Unedited: grid/map_1207_1629_orig.pgm.
                  grid/trajectory.txt = mapper trajectory (still start trimmed).
- raceline/       make_raceline.py defaults (mask = flood fill, walls dilated 0.10 m; gb_optimizer safety width 0.30,
                  curvlim 1.1; run on nuc14's ~/unicorn_ws env, the laptop has no skimage / tph): 36.6 m, max |kappa| 0.81
                  (car reaches ~0.85), centre >= 0.28 m from the locest curves (p5 0.36).
                  Speed: speed_profile.py --a-y 4.0 --a-acc 4.5 --a-dec 4.5 --v-max 6.5 --steer-left 0.38 --steer-right 0.38
                  --c-right 1.0 --steer-margin 0.94 -> v 2.22..6.50, est lap 10.2 s (= map_1127_1959 speed stage 3, driven
                  on 11-27). Only ~8 m of the top straight is straight: the limit is a_acc / a_dec, not v_max (v_max 8 ->
                  7.66 m/s and only 0.06 s). First version 3.5 / 3.0 / 5.5 (11.1 s) was replaced the same day.
                  Narrowest: between the bottom wall bump and the centre island, (4.1, -0.2), ~8 cm each side of the car,
                  capped at v_narrow 2.5 m/s (s 28.7-31.6).
                  raceline/global_waypoints.json (iqp) is written from raceline.csv (tools/raceline/wpnts_from_csv.py,
                  called by speed_profile.py and to_racestack_map.py): ff reads the csv, the A* planner the json, same
                  line and speed. gb_optimizer's own profile stays in raceline_gb.csv.

## 2026-12-08: locest/curves.npz redone on today's track (old one kept as locest/curves_1207.npz)
The 12-07 map was distorted from the start; the track had not changed. Maps built (locest.mapper, aligned to the car's
pose) from yesterday's driving bags ff_1 and bag_1796634346 (12-07 17:50-18:10) lie 4-6 cm (median) from the new curves
and 9-10 cm from the old ones; only the mapping bag mapping_control_test_1207_1629 gives the old shape (outer walls med
7.8 / p90 23 cm off as well, so not a moved island). Cause (confirmed 12-08): the mapper's gyro-bias variable. The still
start gave -0.207 deg/s; the graph moved it to -0.180 (its prior is +-1.1 deg/s, the solver stops after 50 evaluations).
At 0.68 m/s a lap took 52 s, so 0.027 deg/s is 1.4 deg of heading per lap, the same every lap, which the loop closures
cannot remove: the upper corridor came out 15-20 cm off. Same bag with the bias held at -0.207 (MAPPER_BIAS=-0.207
MAPPER_BB_W=1e5): trajectory vs a localization on the new curves 13.1 -> 5.4 cm median (lat p95 22 -> 6 cm), graph cost
237 -> 69, map 8.6 -> 4.6 cm from the new curves. Not the laser yaw (0.86 -> 0 changed nothing). A few barriers did move
~10 cm between 12-07 16:29 and 12-08 (island's lower lobe, bottom-right wall, island tip: same-spot scans compared
directly); the rest of the track is the same. With the old curves
the simple localizer bent its heading to fit them (heading minus gyro repeated per place, lap-to-lap corr 0.91, up to
1.4 deg) and the two-stage submap could not fit at all (p90 29 cm, max 52 cm). New curves:
- mapper n1208s on bag_1796698616 (ff 0.3x, 2 laps, < 2 m/s; current TF, no LOCEST_IMU_RPY), frame rigidly fitted to the
  simple pose on the old map (`--ref`), wheel scale 1.006 (speed_to_erpm_gain 4675 right).
- the old curves refit to those scans: curvemap/refine.py --band 0.35 --min-hits 10 --iters 4, deloop.py; the island
  tip (12.6-13.1, -1.0..-0.24, a curled barrier end) drawn by hand along the hits.
- Replay, scan residual p90 / max: simple 1.0-2.0 / 1.5-4.0 cm, two-stage (7 m) 2.4-2.6 / 3.9-4.6 cm on bag_1796695975,
  bag_1796698616, bag_1796699646; on yesterday's ff2 two-stage 3.1 / 5.2 cm (simple 7.8 cm: the island has moved).
  Heading minus gyro (high-passed) rms on bag_1796699646: old simple 1.09, new simple 0.43, new two-stage 0.20 deg.
- grid/, raceline/ and locest/map.npz unchanged. The raceline keeps >= 0.30 m to the new curves (walls 0-0.24 m
  farther than before).

## 2026-12-08: speed profile a_acc 3.0 / a_dec 3.5 (was 4.5 / 4.5), new steering values
The car could not do 4.5: on bag_1796695975 / bag_1796699646 (true speed from the pose) acceleration tops out at
+2.7..2.9 m/s^2 with the wheels spinning 18-21 % (35 A), braking at -3.3..-3.9 with the wheels 13-16 % slow; the speed
lagged the plan by 0.4 m/s both ways. speed_profile.py --a-y 4.0 --a-acc 3.0 --a-dec 3.5 --v-max 6.5 --steer-left 0.45
--steer-right 0.55 --c-right 0.83 --wheelbase 0.325 --steer-margin 0.94 -> est lap 10.55 s (driven laps were 10.9 s).

## 2026-12-08: narrow-section cap v_narrow 2.5 -> 3.5 m/s
The 2.5 m/s cap (s 28.7-31.6 and 35.6-0.1, plus 0.5 m pads: ~27 % of the lap) held corners that allow 3.7-5.9 m/s and
cost ~1.4 s a lap. At 2.5-2.9 m/s there the lateral error was <= 5-7 cm every lap on bag_1796699646 / bag_1796701107
(23 cm once, the first lap after the start); centre to the 12-08 curves >= 0.30 m (body gap ~15 cm). Same settings as
above plus --v-narrow 3.5 -> est lap 9.71 s. Next steps if clean: 4.0 (9.44 s), no cap (9.18 s).

Same day, the user's choice: no narrow cap at all (--narrow-width 0) -> est lap 9.18 s. Watch the narrowest spot
(s ~30, body gap ~15 cm) on the first laps; 3.5 m/s (9.71 s) is the fallback.

## 2026-12-08 evening: wall grid redrawn from the 12-08 curves
grid/map_1207_1629.pgm (published as /map; the obstacle map's walls) was still the 12-07 grid of the bent first map:
walls up to ~0.3 m off. With obstacle_map's wall_margin 0.25 a box 0.54 m from the real wall was 0.27 m from a grid
wall, so it counted as wall until the car was 1.0 m from it at 4 m/s (bag_1796723451, lidar saw it from 6.4 m), and
~2700 wall points were static obstacles. New grid: `team/tools/loc_data/curvemap/grid_from_curves.py <map dir> <out.pgm>`
(between the two curves free, the curves occupied, the rest unknown = wall; same size and origin). Replay of that bag:
the box confirmed 3.7 m ahead, 65 static points at the end (the real boxes). Old grid kept as grid/map_1207_1629_1207.pgm;
the top-level map_1207_1629.pgm is the new one too. The hand edits of the old grid are not needed (curves only).
