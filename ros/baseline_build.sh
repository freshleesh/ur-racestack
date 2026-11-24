#!/usr/bin/env bash
# Builds the ORIGINAL stack from a private copy, so nothing is written to the checkout.
# Run inside the unicorn-baseline:jazzy image.
set -eo pipefail
WS=/work/unicorn-rs/ros/baseline_ws
SRC=/work/unicorn-racing-stack
mkdir -p "$WS/src"
for d in controller perception planner prediction race_utils stack_master state_machine sensor/vesc/vesc_msgs; do
  mkdir -p "$WS/src/$(dirname "$d")"
  rsync -a --delete --exclude .git "$SRC/$d/" "$WS/src/$d/" 2>/dev/null || cp -r "$SRC/$d" "$WS/src/$(dirname "$d")/"
done
cd "$WS"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-skip-regex 'cartographer.*' --packages-up-to \
  stack_master f1tenth_gym_ros virtual_perception controller perception state_machine spliner recovery_spliner \
  lane_change_planner sqp_planner gp_traj_predictor gb_optimizer frenet_conversion_server frenet_odom_republisher \
  sector_tuner overtaking_sector_tuner lap_analyser --event-handlers console_direct- 2>&1 | grep -vE "^(Starting|---|Finished <<<)" | tail -30
RL=$WS/src/race_utils/raycaster/range_libc
PY=python3
EXT=$($PY -c "import sysconfig;print(sysconfig.get_config_var('EXT_SUFFIX'))")
INC=$($PY -c "import sysconfig;print(sysconfig.get_paths()['include'])")
g++ -O3 -ffast-math -fno-math-errno -w -std=c++17 -fPIC -shared -fvisibility=hidden -I"$RL" -I"$RL/pywrapper" -I"$INC" \
  $(python3 -m pybind11 --includes 2>/dev/null) "$RL/pywrapper/range_libc_pybind.cpp" "$RL/vendor/lodepng/lodepng.cpp" -o "$RL/pywrapper/range_libc$EXT"
echo built
