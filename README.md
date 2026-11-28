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
