# nuc14

UNICORN Racing's nuc14 car on ur-pit v2, adapted from [`cars/unicorn3`](../unicorn3/README.md) (2026-12-04).
`bin/ur` picks this profile by hostname (`nuc14`). Everything runs in the car image `unicorn-car:jazzy`, plus a small
overlay of our own packages (`build_ours.sh`).

| | nuc14 | unicorn3 |
|---|---|---|
| 2D lidar | SOSLAB GL-5 only (10.110.1.2, PC 10.110.1.3), `laser` at x 0.27 m | GL-5 or Hokuyo |
| 3D lidar | none | Livox Mid-360 |
| IMU | MicroStrain `…153089` at the GL-5's position, mounted sideways and backwards (see `sensors/tf.launch.xml`) | MicroStrain, z up |
| VESC | 60_MK6_HP, firmware 6.06 with the **ELRS arbiter app** (unicorn-racing/vesc-elrs-arbiter), 4S | stock firmware |
| Manual driving / deadman | ELRS radio into the VESC, switch MANUAL / ESTOP / AUTO | Xbox pad, RB held |

## Blocks you can swap (CONTROL BOARD)

Two slots hold the stock racestack block and our own block side by side; Start on a block switches to it (the board
stops the other one first). Both blocks of a slot read and write the same topics, so the rest of the stack does not
care which one runs.

| Slot | Stock (racestack) | Ours (unicorn-racing-2027) | Output |
|---|---|---|---|
| Localization | 2D SLAM (`slam_node`) | locest (curve map + lidar-odometry submap) | `/car_state/odom`, TF `map -> base_link`, `/map` |
| Controller | L1 (`controller_manager`, follows `/behavior_strategy`) | ff_controller (follows `/behavior_strategy` when a planner runs, else the raceline); MPPI (raceline + obstacle map, ignores `/behavior_strategy`) | `/vesc/high_level/ackermann_cmd` |
| Planning | state machine + spliners | A* local planner ([team/README.md](../../team/README.md)) | `/behavior_strategy` |

Our blocks are `team/ros/` of this repository ([team/README.md](../../team/README.md)); `cars/nuc14/build_ours.sh`
builds them (and `overlay/`) once after a pull, and `ur_pit.sh` sources the result.

The MPPI block is not in this repository: it is `src/unicorn-mppi` of unicorn-racing-2027, branch `mppi-stack`, read from
the car's checkout `~/unicorn_2027` (`UNICORN_2027` overrides), mounted read-only at `/unicorn_2027`. `build_ours.sh`
builds it and `ur_pit.sh` mounts it, so after a pull of either repository: `build_ours.sh`, then `ur_pit.sh up`.
Its test procedure is in that repository's `src/unicorn-mppi/README.md`.

## Drive gate and the ELRS arbiter

The gate runs with `auto_engage:=arbiter`: the joystick is ignored, autodrive passes only while the VESC's arbiter
reports AUTO on `/vesc/arbiter/state` (`[mode, servo, rc_steer, rc_throttle]` x1000; mode 0 stop, 1 manual, 2 auto).
The arbiter reports AUTO only with the switch on AUTO **and** fresh commands from the computer, which the gate sends
at 50 Hz (zeros while stopped). MANUAL, ESTOP, a lost radio or a silent VESC: the gate sends zeros, and in MANUAL /
ESTOP the VESC ignores the computer anyway. `max_auto_speed` starts at 1.0 m/s.

`overlay/vesc_driver` is unicorn-racing/vesc (branch `unicorn`, 7bc3957) plus three changes:

1. a packet of an unknown type is skipped as one frame (the arbiter's 50 Hz custom app data otherwise floods the log
   with "Out-of-sync" errors);
2. the arbiter's state is published on `/vesc/arbiter/state`;
3. the serial reader stops first on shutdown (the arbiter keeps streaming while the node is torn down).

## Maps

`maps/<map>/raceline/raceline.csv` is THE raceline (2026-12-07): `global_waypoints.json` (iqp) is rewritten from it by
`team/tools/raceline/wpnts_from_csv.py`, which `speed_profile.py` and `to_racestack_map.py` call; do not edit the json by hand.
`maps/<map>/` serves both stacks: racestack's files (`<map>.yaml/.pgm`, `global_waypoints.json`, sector files) and
ours (`locest/curves.npz`, `raceline/raceline.csv`, `grid/`). Made from a `team/maps/` folder with `team/tools/raceline/to_racestack_map.py`.

## Files

| File | |
|---|---|
| `ur_pit.sh`, `ur-pit.yaml` | board and module manifest |
| `build_ours.sh`, `overlay/` | our packages in the car image (and the MPPI block from `~/unicorn_2027`) |
| `sensors/` | GL-5, IMU, VESC (this car's gains on top of `stack_master/config/CAR`), static TFs |
| `slam.launch.xml` | racestack SLAM (as unicorn3, `odom_speed_scale` 1.0) |
| `cyclonedds-local.xml` | DDS on loopback only |

## Known limits

- racestack SLAM is not tuned for this car (IMU mount, no map made with it yet); locest is the default.
- ff_controller follows the raceline only; it does not read `/behavior_strategy` (no overtaking).
- Our stack's obstacle detection is not a block yet (racestack's perception publishes `/tracking/obstacles`).
- Our own stack (`unicorn-racing-2027`: unicorn-manager, unicorn-bridge) is still installed on the car; only one of
  the two may own the VESC, the IMU and the GL-5 at a time.
