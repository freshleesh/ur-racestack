# ctrl_id: steering plant identification for the ff controller (2026-11-28)

Data: 5 ff runs (rec_1127_2150/2203/2207/2216, rec_1128_1350), servo command actually sent -> MicroStrain yaw rate.
`plantdata.py` builds the arrays (cache in loc_data/cache), `delayfit.py` fits the actuator timing, `kf_us.py` is the
online EKF (c_left, c_right, K) run causally on the bags.

Results
- Steering timing: delay 0.04 s + first-order lag 0.02 s (R^2 0.93 over all runs; 0.90-0.95 per run). The config still
  assumes 0.14 s (learn_delay) and previews 0.15 s (ff_preview): the car reacts much faster than assumed (new VESC /
  servo, 2026-11-27). Fits the observed early turn-in.
- EKF converges in ~20 s. right/left steering ratio 0.73-0.86 (config g_right 0.82). c and K drift together inside a run
  (correlated: most data is mid speed).
- The measured gain r / geometric is NOT a clean function of speed: per speed bin it goes 0.93 (2.5 m/s), 0.70 (3),
  0.64 (3.5), 0.70 (4), 0.62 (5), 0.85 (5.6). Low-a_y bins (corner entry / exit) show 0.26-0.66: the quasi-static
  model misses the yaw transient. One understeer K predicts yaw rate as well as the 7-point table + g_right
  (rms 0.16-0.21 rad/s both), not better.
- Next: a dynamic yaw model (linear bicycle, cornering stiffness front / rear) instead of a static gain.

## Dynamic bicycle model (bicycle.py, 2026-11-28)
Fit on 2150/2203/2207/2216, test on 1350 (cf, cr, yaw inertia, CG position, servo delay, right-turn scale):
cf 61, cr 55, k2 0.037, lf 0.05 (at the bound: not physical), T 0.023 s, c_right 0.79, understeer K 0.011.
Yaw-rate prediction rms on the test run: car table + g_right 0.194, one fitted understeer K 0.214, bicycle 0.214 rad/s.
-> the yaw transient is NOT what the static models miss; the dynamic model adds nothing.
Residual split (2216 / 1350): ~0.11-0.12 rad/s is chassis vibration above 5 Hz (in the IMU yaw rate itself, irrelevant
for control); below 1 Hz the car table is left with 0.093 / 0.096, one K with 0.122 / 0.129 (yaw rate rms 1.15):
the speed table shape carries real information that one understeer constant does not.
Right / left steering ratio is consistently ~0.79 (all fits), close to the configured g_right 0.82.

## 2026-11-30: timing fix, tyre model comparison (tiremodel.py)
- FIX: the IMU stamps alternate 6 / 12 ms (mean 10 ms); everything used 'median dt' = 12 ms. plantdata now resamples to a
  uniform 100 Hz grid (cache *_plant2.npz). Re-measured timing: delay 0.03 s + lag 0.02 s (R^2 0.936), unchanged in
  practice (ff_preview 0.06 stays).
- Wheel vs ground speed (locest curve-map replay poses): steady 1.00, accelerating +5..8 %, braking -2 %.
- Inverse steering model, wheel-angle error on the test run (1350), ground speed:
  car speed table 18.3 mrad | free speed table 18.5 | understeer constant 22.0-22.3 | + tyre limit a_max 21.4 |
  + friction circle (a_x) 21.0 | + load transfer 20.9 | free a_y table 21.1 | steering map + D 20.5.
  -> a_x effects are negligible; the speed table's extra ~3 mrad is corner-specific (its values are not monotonic in v),
  not tyre physics: it will not carry to another track.
- Rear slip from ground velocity: beta(base_link) = lr kappa - D_r a_y with lr 0.01-0.02 m (base_link ~ rear axle) and
  D_r = 0.025-0.028 rad per m/s^2 on all 5 runs (config slip_per_ay 0.0127 was measured differently on 11-27).
- Fitted compact set: c_right ~0.77, understeer D = D_f - D_r ~0.0065 with a_max ~6-7 m/s^2 (or 0.0096 linear), D_r ~0.026.

## 2026-11-30: steering limit in the speed profile (steerlimit.py, tools/raceline/speed_profile.py --steer-margin)
- U-turns (all left): model feed-forward demand at 2.21 m/s = 0.258 rad = 94 % of the 0.275 limit -> servo at the limit
  3-9 % of the time (2150/2203/2216/1350); 2207 at 2.36 m/s = 97-99 % -> 30 %. Margin 0.94 = what the car drove cleanly.
- speed_profile.py --steer-margin 0.94 (no --tight-kappa): U-turn apex 2.20 m/s (hand cap 2.24), but faster where
  |kappa| is 0.6-0.7, est lap 8.15 s vs 8.18 s; 0.96 -> 2.29 m/s, 8.07 s; 0.92 -> 2.08, 8.26 s. Not installed on the car.

## 2026-11-30: closed-loop simulator (sim.py)
Identified car (steering delay 0.03 + lag 0.02, c_right 0.778, understeer D 0.0065 / a_max 6.2, rear slip D_r 0.026,
speed = 1st-order 0.20 s of the command delayed 0.06 s, decel <= 4.0, wheel spin / lock in the speed reading) driven by
the car's own ff_core.py at 50 Hz with locest-like pose noise.
Validation with the 11-27/28 config (ff_preview 0.15, learn_delay 0.14) against rec_1127_2216 / rec_1128_1350:
lap 8.35 vs 8.49 / 8.43 s, |e| mean 5.8 vs 6.5 / 6.3, p95 12.2 vs 11.8 / 12.5 cm; mean e(s) profile correlation 0.76 /
0.77, rms difference 4.3 / 4.8 cm (the error waves appear ~0.5-1 m earlier and smaller around s 8-14 m).
Sim comparison (3 seeds): preview 0.15: lap 8.35, |e| 5.8 / p95 11.9 | 0.06 (on the car now): 8.44, 7.1 / 11.3 |
0.10: 8.40, 6.0 / 10.1 (lowest p95 and max) | 0.03: 8.48, 8.3 / 14.2 | 0.06 + slip_per_ay 0.026: 8.30, 5.3 / 12.6,
bias 0. -> the curvature preview needs more than the actuator delay (yaw build-up): ~0.10 s in the sim.
Speed profile x preview (sim, 3 seeds; learn_delay 0.06):
  hand cap 2.24 (car now): 0.15 -> lap 8.35, p95 11.1 / max 11.7 | 0.10 -> 8.40, 10.1 / 11.1 | 0.06 -> 8.44, 11.3 / 12.5
  model --steer-margin 0.94: 0.15 -> 8.31, 10.8 / 11.6 | 0.10 -> 8.36, 9.8 / 10.3 | 0.06 -> 8.41, 11.4 / 12.6
  model --steer-margin 0.96: 0.15 -> 8.27, 13.3 / 14.2 | 0.10 -> 8.32, 12.5 / 13.1 | 0.06 -> 8.36, 12.6 / 13.6
  -> candidate for the next drive: model profile 0.94 + ff_preview 0.10 (best tracking, ~0.04 s faster than hand + 0.10).
