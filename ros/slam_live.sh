#!/usr/bin/env bash
# Live closed loop in the sim: unicorn-next (zoo_driver) drives on the pose from slam_node
# (localization:=slam) or on the simulator's truth (localization:=truth). Records the
# run_scenario.py summary plus live localization error and slam_node latency.
# Usage: ros/slam_live.sh <slam|truth> <duration_s> <out_dir> [extra launch args...]
# Container ur-slam-live-*, ROS domain 63 (not shared with other sessions' runs).
set -euo pipefail
cd "$(dirname "$0")/.."
LOC=$1; DUR=$2; OUT=$(realpath -m "$3"); shift 3
mkdir -p "$OUT"
PROJECT=$(cd .. && pwd)
docker run --rm --name "ur-slam-live-$$" --init --network host --ipc host --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e UR_SLAM_ODOM_SCALE="${UR_SLAM_ODOM_SCALE:-}" ${NEXT_DUMP_LINE:+-e NEXT_DUMP_LINE=/out/next_line.csv} -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=63 -e ROS_LOG_DIR=/tmp/roslog \
  -e CARGO_HOME=/work/unicorn-rs/ros/.cargo-home -e CARGO_TARGET_DIR=/work/unicorn-rs/target/slam-ros \
  -v "$PROJECT:/work" -v "$OUT:/out" -w /work/unicorn-rs unicorn-rust:jazzy bash -c '
    source /opt/ros/jazzy/setup.bash; source ros/.msgs/install/setup.bash
    [ -x target/slam-ros/prefix/lib/unicorn_slam_nodes/slam_node ] || bash ros/slam_install.sh
    export AMENT_PREFIX_PATH=/work/unicorn-rs/target/slam-ros/prefix:/work/unicorn-rs/ros/.install:$AMENT_PREFIX_PATH
    python3 ros/slam_live_monitor.py /out/live.json '"$DUR"' > /out/monitor.log 2>&1 &
    python3 ros/slam_odom_noise.py '"${SEED:-1}"' > /out/odom_noise.log 2>&1 &
    if [ "'"${BAG:-0}"'" = 1 ]; then
      setsid ros2 bag record -s mcap --storage-preset-profile none -o /out/bag /scan /slam/wheel_odom /vesc/odom /car_state/odom /slam/odom /tracked_pose/cov /tf /tf_static /slam/latency_ms /behavior_strategy /vesc/ackermann_cmd /vesc/high_level/ackermann_cmd /tracking/obstacles /pitwall/events /car_state/odom_frenet > /out/bag.log 2>&1 &
      BAGPID=$!
    fi
    python3 ros/run_scenario.py --launch "unicorn_slam_nodes race_sim_slam.launch.xml" --duration '"$DUR"' \
      --out /out/scenario.json --log /out/launch.log --args localization:='"$LOC"' slam_odom_topic:=/slam/wheel_odom use_zoo_driver:=true zoo_driver:=next mux:=simple_mux_node '"$*"'
    if [ -n "${BAGPID:-}" ]; then kill -TERM $BAGPID; wait $BAGPID || true; fi'
python3 -c "import json;d=json.load(open('$OUT/live.json'));print(json.dumps(d))" 2>/dev/null || true
