#!/usr/bin/env bash
# slam_toolbox (apt, jazzy) sync mapping on a .usds dataset, bag played at 1x with /clock.
# Its packaged mapper_params_online_sync.yaml with only the frame/topic names changed
# (base_frame base_link). Records its online map->base_link trajectory at every scan.
# ST_SED: extra sed expressions for variants, e.g. the "racing" variant in eval_st.sh.
# Usage: run_slam_toolbox.sh <data.usds> <out_dir> [cpus]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
DATA=$(realpath "$1"); OUT=$(realpath -m "$2"); CPUS=${3:-4}
mkdir -p "$OUT"
docker run --rm --name "ur-slam-st-$(basename "$OUT")-$$" --cpus "$CPUS" -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ROS_DOMAIN_ID=$((64 + $$ % 30)) -e ROS_LOCALHOST_ONLY=1 -e ST_SED="${ST_SED:-}" \
  -v "$DATA:/data/in.usds:ro" -v "$OUT:/out" -v "$HERE:/bench:ro" unicorn-slam-baseline:jazzy bash -c '
  set -e; . /opt/ros/jazzy/setup.sh
  rm -rf /out/bag; python3 /bench/usds_to_bag.py /data/in.usds /out/bag > /out/bag.json
  OFF=$(python3 -c "import json;print(json.load(open(\"/out/bag.json\"))[\"time_offset\"])")
  read LX LY LT TI N <<< $(python3 -c "
import json,struct;b=open(\"/data/in.usds\",\"rb\").read();n=struct.unpack_from(\"<I\",b,8)[0];m=json.loads(b[12:12+n]);p=12+n+8
t,amin,ainc,tinc,nb=struct.unpack_from(\"<dfffI\",b,p);print(*m[\"laser_to_base\"],tinc,nb)")
  SCAN_DT=$(python3 -c "print($TI*($N-1))")
  sed -e "s/base_frame: base_footprint/base_frame: base_link/" -e "${ST_SED:-s/^//}" /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_sync.yaml > /out/st.yaml
  ros2 run tf2_ros static_transform_publisher --x $LX --y $LY --yaw $LT --frame-id base_link --child-frame-id laser --ros-args -p use_sim_time:=true > /out/tf.log 2>&1 &
  P1=$!
  python3 /bench/odom_tf_and_pose_recorder.py /out/traj.csv $OFF $SCAN_DT > /out/rec.log 2>&1 &
  P2=$!
  ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file /out/st.yaml -p use_sim_time:=true > /out/st.log 2>&1 &
  P3=$!
  sleep 3
  # Jazzy slam_toolbox is a lifecycle node (its launch files configure and activate it).
  for i in $(seq 1 20); do ros2 lifecycle set /slam_toolbox configure >> /out/lc.log 2>&1 && break; sleep 1; done
  ros2 lifecycle set /slam_toolbox activate >> /out/lc.log 2>&1 || true
  sleep 1
  S=$(date +%s.%N)
  ros2 bag play /out/bag --clock 200 --delay 2 --topics /scan /odom > /out/play.log 2>&1
  E=$(date +%s.%N)
  sleep 2; kill $P1 $P2 $P3 2>/dev/null || true; wait 2>/dev/null || true
  python3 -c "import json;print(json.dumps({\"play_wall_s\": $E-$S}))" > /out/timing.json'
wc -l "$OUT/traj.csv"
