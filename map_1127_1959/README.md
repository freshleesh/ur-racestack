# map_1127_1959 (nuc14, new track, 2026-11-27)
Bag: ~/bags/mapping/rec_1127_1959 (65 s, 2 laps, max 0.9 m/s by the old speed gain = ~1.4 m/s real).
- locest/map.npz  2D cell map, locest.mapper n1127m (GL-5 + MicroStrain yaw rate + wheel; no GLIM, map frame = start pose).
                  GL-5 beams -86..-68 and 74..94 deg and < 0.3 m left out (something on the car blocks them).
                  IMU remounted (pitch 90): imu_link rpy (1.5728, 0.0051, 3.1416). Wheel scale 1.539 -> speed_to_erpm_gain 4675.
- grid/  (and glim/, same image, input of tools/raceline)  0.05 m pgm from the cells, hand-edited in GIMP (orig in laptop paint/).
         glim/ holds no GLIM data: only the grid copy and .work/dump/traj_lidar.txt (locest trajectory) for make_raceline.py.
- raceline/  track mask = flood fill with walls dilated 0.10 m; gb_optimizer safety width 0.3, curvlim 1.1; speed profile a_y 4 / acc 3 / dec 3.
             24.8 m, v 2.13-5.58 m/s, est lap 9.2 s. Raceline center >= 0.30 m from the GIMP walls.
- raceline_rejected_sw02_nodilate/  first try (no dilation, safety 0.2): passes 3-4 cm from the stub tip - do not use.

## 2026-11-27 21:00 safe raceline (current raceline/raceline.csv)
Goal: test line following without hitting walls (slow is fine). 50/50 blend of the min-curvature line
(gb_optimizer, mask dilated 0.10 m, safety width 0.55 = largest feasible) and the smoothed track centerline.
Clearance centre->cell walls min 0.34 / p5 0.41 / median 0.59 m (was 0.13 / 0.18 / 0.43). Length 26.0 m, CCW.
|kappa| > 0.97 (steering limit 0.31 rad) only on 0.5 m of the top U-turn (left), 0.67 m from the wall there.
Speed: speed_profile.py a_y 3.0, acc 2.0, dec 2.0, v_max 4.0 -> v 1.64..4.00, lap ~9.8 s.
raceline_gb.csv = this geometry (speed_profile.py reads it); gb outputs kept as raceline_gb_iqp_sw055.csv / raceline_iqp_sw055.csv.
Other tries: ../raceline_sw03_d10, ../raceline_try_sw0.4..0.55.

## 2026-11-27 21:30 curvature-limited raceline (current)
rec_1127_2115 (ff on the 50/50 blend line): car ran 20-28 cm wide in the left turns, steering at its 0.31 limit 22-49 %
of the time at the U-turns; servo refit gain -1.05, centre 0.285. The car can only reach ~kappa 0.85 (servo left end 0.01).
Now: gb_optimizer min curvature with curvlim 0.7, safety width 0.55 (raceline_try_cl0.7_sw0.55) -> max |kappa| 0.70,
clearance to cells min 0.26 / median 0.47 m. Speed a_y 3.0, acc/dec 2.0, v_max 4.0. Blend line kept as raceline_safe_blend05/.

## 2026-11-27 21:50 speed stage 1
rec_1127_2138 (GL-5 x 0.13 / yaw +0.015, slip_per_ay 0.0127): |e| p95 15 cm, mean -1.3 cm, corners ~0.
speed_profile a_y 3.5, acc 3.0, dec 3.0, v_max 5.5 -> v 2.24..5.24, lap ~8.7 s. Previous profile: raceline_ay30_acc20_v40.csv.

## 2026-11-27 22:00 speed stage 2
rec_1127_2146 (ff_preview 0.15): |e| p95 13.6 cm. Stage 2: a_y 4.0, acc/dec 3.5, v_max 6.0, and |kappa| >= 0.6 (the two U-turns,
steering at its lock there) held at 2.24 m/s (new speed_profile.py --tight-kappa/--v-tight). Stage 1 kept as raceline_stage1_ay35.csv.

## 2026-11-27 22:10 speed stage 3
rec_1127_2203 (new g_table + g_right 0.82): laps 8.62-8.68 s, |e| p95 14.9 cm, a_y p95 4.45 (grip). Curvature < 0.7 does not fit
the track (curvlim 0.6/0.55 infeasible). Stage 3: a_y 4.0, acc/dec 4.5, v_max 6.5, U-turns 2.4 m/s (steering lock ~2.45):
planned 8.06 s (stage 2 8.40). Stage 2 kept as raceline_stage2_ay40.csv.
- 22:15 U-turns back to 2.24 m/s (2.4 was bad), acc/dec 4.5 and v_max 6.5 kept. Stage 3 with 2.4: raceline_stage3_ut24.csv
- 22:20 GIMP edit2 (outer wall at bottom right thinned, specks outside removed) -> grid/ and glim/; track mask unchanged (0 cells), raceline identical. Previous grid: grid/map_1127_1959_edit1.pgm, previous raceline dir: raceline_before_edit2/
- 22:30 locest/map.npz: cells inside the GIMP-erased wall (bottom-right thick wall back side, specks) removed: 11594 -> 10720 (n1127m_e2). rec_1127_2207 offline: inliers up everywhere, bottom straight pose -9 cm in x (was sliding onto the far side). Old: locest/map_n1127m_before_edit2.npz
