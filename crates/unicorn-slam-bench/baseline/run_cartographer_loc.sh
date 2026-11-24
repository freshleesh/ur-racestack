#!/usr/bin/env bash
# Cartographer C++ pure localization, live (cartographer_node, stack localization_2d.lua,
# frozen map), bag played at 1x with /clock, initial pose through /start_trajectory as
# set_initial_pose_node does. Records /tracked_pose.
# Usage: run_cartographer_loc.sh <data.usds> <map.pbstream> <x,y,theta initial base pose in map> <out_dir> [cpus]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
DATA=$(realpath "$1"); MAP=$(realpath "$2"); INIT=$3; OUT=$(realpath -m "$4"); CPUS=${5:-4}
STACK=${STACK:-$HERE/../../../../unicorn-racing-stack}
mkdir -p "$OUT/cfg"
cp "$STACK/stack_master/config/mapping_2d.lua" "$STACK/stack_master/config/localization_2d.lua" "$OUT/cfg/"
cp "$HERE/cartographer/"*.lua "$OUT/cfg/"
NAME=ur-slam-cartoloc-$(basename "$OUT")-$$
docker run --rm --name "$NAME" --cpus "$CPUS" -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=$((64 + $$ % 30)) \
  -e ROS_LOCALHOST_ONLY=1 -e INIT="$INIT" -e CONFIG="${CONFIG:-bench_localization.lua}" \
  -v "$DATA:/data/in.usds:ro" -v "$MAP:/data/map.pbstream:ro" -v "$OUT:/out" -v "$HERE:/bench:ro" unicorn-slam-baseline:jazzy bash -c '
  set -e; . /opt/ros/jazzy/setup.sh; . /ws/install/setup.sh
  rm -rf /out/bag; python3 /bench/usds_to_bag.py /data/in.usds /out/bag > /out/bag.json
  OFF=$(python3 -c "import json;print(json.load(open(\"/out/bag.json\"))[\"time_offset\"])")
  cp -n /ws/install/cartographer_ros/share/cartographer_ros/configuration_files/*.lua /out/cfg/ 2>/dev/null || true
  cp -n /ws/install/cartographer/share/cartographer/configuration_files/*.lua /out/cfg/ 2>/dev/null || true
  read LX LY LT <<< $(python3 -c "import json,struct;b=open(\"/data/in.usds\",\"rb\").read();n=struct.unpack_from(\"<I\",b,8)[0];m=json.loads(b[12:12+n]);print(*m[\"laser_to_base\"])")
  ros2 run tf2_ros static_transform_publisher --x $LX --y $LY --yaw $LT --frame-id base_link --child-frame-id laser --ros-args -p use_sim_time:=true > /out/tf.log 2>&1 &
  TF=$!
  ros2 run cartographer_ros cartographer_node -configuration_directory /out/cfg -configuration_basename $CONFIG \
     -load_state_filename /data/map.pbstream -load_frozen_state=true -start_trajectory_with_default_topics=false \
     --ros-args -p use_sim_time:=true > /out/node.log 2>&1 &
  NODE=$!
  python3 /bench/tracked_pose_recorder.py /out/tracked.csv $OFF > /out/rec.log 2>&1 &
  REC=$!
  for i in $(seq 1 60); do ros2 service list 2>/dev/null | grep -q /start_trajectory && break; sleep 0.5; done
  IFS=, read X Y T <<< "$INIT"
  QZ=$(python3 -c "import math;print(math.sin($T/2))"); QW=$(python3 -c "import math;print(math.cos($T/2))")
  ros2 service call /start_trajectory cartographer_ros_msgs/srv/StartTrajectory "{configuration_directory: /out/cfg, configuration_basename: $CONFIG, use_initial_pose: true, initial_pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: $QZ, w: $QW}}, relative_to_trajectory_id: 0}" > /out/start.log 2>&1
  S=$(date +%s.%N)
  ros2 bag play /out/bag --clock 200 --delay 3 --topics /scan /imu /odom > /out/play.log 2>&1
  E=$(date +%s.%N)
  sleep 1; kill $REC $NODE $TF 2>/dev/null || true; wait 2>/dev/null || true
  CPU=$(cat /proc/$NODE/stat 2>/dev/null | cut -d" " -f14-15 || true)
  python3 -c "import json;print(json.dumps({\"play_wall_s\": $E-$S}))" > /out/timing.json'
wc -l "$OUT/tracked.csv"
