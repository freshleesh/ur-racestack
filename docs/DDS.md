# DDS: CycloneDDS, loopback only (decided 2026-12-03)

racestack uses **CycloneDDS** (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, the default of `docker/Dockerfile` and every
launcher), and on the car **only over loopback** (`cars/<car>/cyclonedds-local.xml`): no ROS traffic on the WiFi;
laptops see the car through ur-pit.

**Shared memory (iceoryx): off.** Turn it on when large messages get several subscribers on the car (a camera, a 3D
cloud read by more than one node): CycloneDDS's own iceoryx support (`<SharedMemory><Enable>true`) plus an `iox-roudi`
daemon with memory pools sized for the messages (example: agent kit `bench/cyclonedds-shm.xml`, `bench/roudi.toml`).

**Fast DDS: not used.**

Evidence (all measured; ROS 2 Jazzy, synthetic drivers and subscribers, details and limits in the agent kit):

| Finding | Where |
|---|---|
| 60-100 ROS processes: Fast DDS p99 85-385 ms, up to 9.3 cores; CycloneDDS (loopback) all connected, 2-5 cores | `skills/dds-benchmark` (2026-11-28) |
| 40 Hz 2D scan: every transport 40 Hz, p50 0.04-0.08 ms, with or without shared memory | `skills/dds-benchmark/results/2026-12-03-sensors` §1 |
| Large messages, best effort: Fast DDS lost frames (720p image 28-29 of 30 Hz, 4.2 MB cloud 9.2 of 10); CycloneDDS delivered the full rate in 39 of 40 groups | same, §1 |
| Reliable: Fast DDS p99 10-14 ms on images and clouds; CycloneDDS under 5 ms (one 57 ms case on UDP) | same, §1 |
| Fast DDS `LARGE_DATA` (TCP between hosts): one laptop on a bad link blocked the car's driver, 40 → 19 Hz, SLAM 16 Hz | same, §2 |
| iceoryx with 3 subscribers: image 3.46 → 2.18 ms, driver `publish()` 1.3-3.9 → 0.27 ms; with 1 subscriber UDP was faster (1.30 vs 1.81 ms) | same, §1 |

History: an earlier car saw its 40 Hz lidar below 40 Hz on Fast DDS, fixed by switching to CycloneDDS; the cause
was not analysed then and was not reproduced exactly in the benchmark (closest: Fast DDS + a laptop over TCP).
