# curvemap: track boundaries as two closed curves (2026-11-28)

Pipeline (laptop, offline; `conda activate unicorn`, LOCEST_BAGS=~/bags/2026_11):
1. `replay.py <bag>`: causal locest replay with the cell map (start = car's /locest/odometry), logs pred vs final pose + points
2. `extract.py`: free track region of the cell map (5 cm gaps closed) -> its boundary = the wall faces seen from the track -> periodic spline
3. `refine.py <in> <run> <out>`: move each curve sample to the median of the scan hits (normal offset, beam from the track side)
4. `curvefield.py`: 1 cm signed distance (+ toward the track) and normal grid;  `curve_est.py`: matching with signed residual,
   back-face check (cos > -0.1), incidence weight, gate 30 cm -> 10 cm over the GN iterations
5. `compare.py <bag> <runs...>`: wall spread of the accumulated scans, corrections, jitter, pose difference

Results (map out/ref3.npz, fit on 2207, 3 refit/relocalize rounds):
- prediction error (pred vs matched, 2207): per point |d| of final inliers p99.9 5.8 cm, max 11 cm -> gate 30 -> 10 cm
- init curves (innermost free-cell edge) were 6 cm too far into the track; the steps on the left straight were stray cells
- accumulated wall spread p50/p90: cells 1.18/2.2-2.3 cm -> curve 0.93/1.34-1.39 cm (2207, held-out 2203, 2150)
- lateral agrees within 2 cm; difference up to 14-20 cm is LONGITUDINAL on the left straight: wheel speed reads ~7 % high
  there (both maps correct ~-40 cm per pass), longitudinal is weakly observable on that straight; the curve map catches up
  at the top U-turn. Not resolved without ground truth.
- update time ~2 ms per scan (same as cells)

## 2026-11-28 on the car (locest_curve profile, maps/map_1127_1959/locest/curves.npz = out/ref3b.npz)
- rec_1128_1350 (curve map, same raceline / ff config as rec_1127_2216 on the cell map), full laps without the start lap:
  laps 8.43 s vs 8.49 s, |e| mean 6.3 vs 6.5 cm, p95 12.5 vs 11.8, max 13.9 vs 14.6, bias -2.0 vs -3.0 cm,
  lap-to-lap repeatability 0.85 vs 0.94 cm rms, steering at the limit 3.0 vs 3.4 %. The +-12 cm error pattern along s is
  the same in both runs (controller, not localization).
- car live locest vs offline curve replay of 1350: p95 1.4 cm (the car runs what was tested). Wall spread 1350: cells 1.04/1.73,
  curve 0.88/1.39 cm (p50/p90).
- map change on 11-28: bottom outer wall x -0.1..1.3 (y -0.8) is up to 20 cm (mean 13) further INTO the track than on 11-27,
  also x 2.2..2.8 +5 cm; island unchanged. The curve matcher rejects those points (gate 10 cm), localization unaffected.
