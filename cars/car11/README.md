# car11 (192.168.70.11)

The 12-15 comparison car (a colleague's research car) running our stack for a drive test. The car keeps its own
native stack (ROS 2 Jazzy in conda, `~/unicorn_ws`, its ur-pit 7b3643f in `~/ur-pit`, board :7600 / bridge :7400,
ROS_DOMAIN_ID 78); ours runs next to it in the car image, nothing of the native stack is changed by this profile.

| | car11 | nuc14 |
|---|---|---|
| 2D lidar | Hokuyo UST, 192.168.0.10 (PC 192.168.0.100, enp86s0), `laser` x 0.27 z 0.11 | SOSLAB GL-5 |
| IMU | the VESC's (`/vesc/sensors/imu`, frame `vesc_imu` = base_link: x forward, z up from the 12-15 bags; the native tf's yaw +90 is wrong). A Lord MicroStrain is plugged in (ttyACM1) but its mount is unknown: not used | MicroStrain |
| VESC | 60_MK6_HP, stock firmware 6.5, no arbiter | 6.06 + ELRS arbiter |
| Manual / deadman | laptop Xbox pad -> `/joy` (`laptop_joy.sh`), drive gate LB held = manual, RB press toggles autodrive | ELRS radio |
| Steering | servo 0.56 + 1.2135 x rad, +-0.27 rad (servo 0.232..0.888) | -0.72, 0.463 |
| speed_to_erpm | 3520 (native 3200 read 1.10x the pose; with nuc14's tyres wheel / pose 1.001, bag_1797335412) | 4675 |
| wheelbase | 0.33 | 0.325 |

## Run

```bash
# on the car, once: build (ROS nodes, ur-pit) - see "Install" below; then
cars/car11/ur_pit.sh password      # optional: own password; without it the native board's (~/.config/ur-pit/password) is used
# before every start: stop the native stack's VESC, localization and joystick modules (board :7600):
# only one stack may own the VESC, the Hokuyo and the pad.
cars/car11/ur_pit.sh up            # board http://192.168.70.11:7610/ (not started at power-on)
# on the laptop
cars/car11/laptop_joy.sh           # Xbox pad -> /joy on domain 11
cars/car11/ur_pit.sh down          # when done; then the native stack can take the hardware back
```

Maps are `cars/nuc14/maps` (symlink `maps`), so `map_1215_1631` (12-15 track) is the default.
ff_controller runs with this car's wheelbase and steering limits (`g_right` 1.0, +-0.27 rad); the rest of its
tuning (speed-dependent gain, preview) is nuc14's.

## Install (12-15)

- image: `unicorn-rust:jazzy` from the laptop (`docker save | docker load`), `unicorn-car:jazzy` built on the car
  from `docker/Dockerfile.car-hokuyo` (no Livox / SOSLAB / ELRS drivers: the full file's PCL download stalled at
  ~300 KB/s on this WiFi).
- repository: copied to `~/racestack/unicorn-rs` (rsync of the laptop tree, no build outputs); ROS nodes built on
  the car: `docker/run.sh bash -c "cd ros && cargo build --release --bins"`.
- ur-pit: `pitwall/ros/build.sh` with racestack's messages (see cars/unicorn3/README.md) -> `~/racestack/urpit-bin`
  (+ `ros/target/release/ur_pit_adapter`), web `pitwall/web/dist` -> `~/racestack/urpit-web`.

## Not checked yet

- Hokuyo stamp offset (unicorn3's -28 ms used), laser yaw, wheel speed with the new tyres.
- locest on a Hokuyo (map_1215_1631 was made with nuc14's GL-5: the walls are the same, the sensor is not).
