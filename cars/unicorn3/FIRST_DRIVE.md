# unicorn3: first drive on a new stack or a new track

[한국어](FIRST_DRIVE.ko.md)

Two people: one drives the gamepad (deadman), one watches ur-pit with E-STOP. Gate caps in TUNE & MAPS vars:
`max_auto_speed` 1.0, `joy_max_speed` 1.5 (m/s) until the end of step 3.

## 1. On the stand (wheels off the ground, ~15 min)

| Check | How | Pass |
|---|---|---|
| Battery | header BAT | above 14.8 V (4S) |
| Sensors | CONTROL BOARD: 2D lidar (slot: GL-5), VESC, IMU, TF, gamepad, drive gate | all running; /scan 40 Hz (GL-5 as declared in ur-pit.yaml; not yet measured on unicorn3), /imu/data ~200 Hz, /vesc/sensors/core 50 Hz |
| Gate holds without the pad | gate on, gamepad off | wheels still, /drive_gate/state says stopped |
| Manual | hold the human button (LB), stick | wheels turn the right way; steering left = stick left |
| Deadman | release LB while the wheels turn | stop within 0.5 s |
| Autodrive needs the button | controller on, auto button (RB) not held | wheels still |
| Autodrive cap | hold RB with the controller and 2D SLAM (localization) on (any track) | wheel speed never above `max_auto_speed` |
| Localization lost | stop 2D SLAM while RB is held | stop within 0.2 s; /drive_gate/state says SensorsStale (also when /scan stops) |
| E-STOP | ur-pit E-STOP while turning | stop at once; modules that drive are off |
| Link loss | turn the laptop WiFi off while RB is held | stop within 0.5 s (the pad keeps the deadman; ur-pit is not in the loop) |
| VESC timeout (once per car) | gate off. Export the VESC config first (VESC Tool, USB) to `cars/unicorn3/vesc/` and commit it. Set App > General > Timeout to 500 ms, write, export again. Then `bench_test.py timeout` in the container | last command → wheel stopped below 1.0 s (was 1.29 s; spin-down adds to the 0.5 s); then redo Link loss |
| Bench buttons | CONTROL BOARD actions Wheels 0.5 m/s, Steer left/right | as named |

## 2. Map the track (floor, gamepad only)

`slam_mode` mapping, 2D SLAM on, one or two slow laps; Map tools > Save SLAM map as; Clean map + raceline
(docs/MAPS.md); `map` = the new one, `slam_mode` localization; Apply.

## 3. First autonomous laps

TUNE & MAPS > Preset `first_drive` > Load (speed cap 0.3). RACE: the car on the raceline. Hold RB for one lap.
Then raise the speed cap step by step (it may change while driving), and the gate's `max_auto_speed` between runs.
Lock tuning and save a preset when it is good.
