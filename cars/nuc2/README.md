# nuc2 (192.168.70.12)

nuc2 running our stack (branch nuc14) in the car image, set up 2026-12-22 from the car11 profile. Its native ROS 2 Jazzy
workspace (`~/unicorn_ws`, `unicorn-manager.service`, off) stays; only one of the two may own the VESC and the Hokuyo.

| | nuc2 | nuc14 |
|---|---|---|
| 2D lidar | Hokuyo UST, 192.168.0.15 (PC 192.168.0.10, enp86s0), `laser` x 0.27 z 0.14 yaw -0.0164 | SOSLAB GL-5 |
| IMU | the VESC's (`/vesc/sensors/imu`, frame `vesc_imu`: roll 0.1238 pitch 0.0483 from gravity, yaw from nuc4, not measured) | MicroStrain |
| VESC | by-id `usb-STMicroelectronics_ChibiOS_RT_Virtual_COM_Port_304-if00`; servo 0.438 - 1.2135 x rad; erpm 4213 | |
| Manual | laptop Xbox pad -> `/joy` (`cars/nuc2/laptop_joy.sh`), drive gate LB = manual, RB toggles autodrive | ELRS radio |
| Board / bridge / domain | :7600 / :7400 / 12 | :7600 / :7400 / 1 |

## Setup

```bash
# once, on nuc2, with sudo: Docker + static IP 192.168.70.12 (the WiFi reconnects)
sudo bash ~/racestack/unicorn-rs/cars/nuc2/setup_root.sh
# then (log in again for the docker group): images, ROS nodes, ur-pit binaries -> as cars/car11/README.md "Install"
cars/nuc2/ur_pit.sh password
cars/nuc2/ur_pit.sh up            # http://192.168.70.12:7600/
# laptop
cars/nuc2/laptop_joy.sh
```

## Not checked yet

- VESC IMU orientation (car11's turned out identity), Hokuyo stamp offset, steering limits, wheel speed (erpm 4213
  from the class stack), locest on the Hokuyo.
