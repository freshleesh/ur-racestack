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
