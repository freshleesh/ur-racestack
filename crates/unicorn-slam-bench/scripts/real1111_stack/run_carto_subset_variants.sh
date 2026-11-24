#!/usr/bin/env bash
# Cartographer sensitivity checks on a 10-run subset (single-run map map1, real time, 4 cores), after the
# full passes: the IMU mount of static_transforms.yaml (+90 deg), the floor band masked (map and runs), and
# (diagnostic, not the car) the scan stamps corrected by the measured 28.18 ms.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$ROOT"
[ -f crates/unicorn-slam-bench/scripts/paths.local.env ] && set -a && . crates/unicorn-slam-bench/scripts/paths.local.env && set +a
S=crates/unicorn-slam-bench/scripts/real1111_stack
PY=${PY:-python3}
D=data/real_1111/phase2_stack
RUNS="slow_2 fast_2 very_fast_normal_2 overshoot_2 launch_2 launch_slick_2 spin_normal_1 spin_slick_1 donut_normal_2 donut_slick_1"
L="taskset -c 28-31 nice -n 19 $PY -B"
# runner with --scan_time_offset (new options default to the old behaviour)
docker run --rm --name p2-carto-build --cpus 4 --cpuset-cpus 28-31 --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD/$S/carto_runner:/src:ro" -v "$PWD/$D/carto_build:/build" unicorn-slam-baseline:jazzy \
  bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && nice -n 19 cmake --build /build -j 4' > "$D/carto/build_v3.log" 2>&1
$L $S/carto_map.py --name map1mask --rate 1 --runs slow_1 --floor-mask 1 > "$D/carto/map1mask.driver.log" 2>&1
$L $S/carto_loc.py --map map1 --variant carto-map1-imu90 --imu-yaw-deg 90 --runs $RUNS > "$D/carto/loc_carto-map1-imu90.driver.log" 2>&1
$L $S/carto_loc.py --map map1mask --variant carto-map1-mask --floor-mask 1 --runs $RUNS > "$D/carto/loc_carto-map1-mask.driver.log" 2>&1
$L $S/carto_loc.py --map map1 --variant carto-map1-stampfix --scan-time-offset -0.02818 --runs $RUNS > "$D/carto/loc_carto-map1-stampfix.driver.log" 2>&1
echo subset-done
