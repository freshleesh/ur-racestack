#!/usr/bin/env bash
# kiss_replay_laptop.sh <bag> <out_prefix> : KISS-3D on map_1121_1425 (laptop build), domain 77, real time.
# Writes <out_prefix>.log (STAT lines) and <out_prefix>_poses.npy [stamp, x, y, z, yaw]: scan-rate CORRECTED poses only
# (imu_rate_odom false), so the IMU-rate prediction snaps of the live output are not in the ground truth.
# Optional 3rd arg "x y yaw" = start pose when the bag has no /kiss_loc/odometry.

BAG="$1"; OUT="$2"; START="${3:-}"
L="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
source $L/unicorn_laptop.sh >/dev/null 2>&1; set -u
export ROS_DOMAIN_ID=${DOMAIN:-77} ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=${OMP_THREADS:-4}
NODE=$L/car_mirror/install/kiss_icp_localization/lib/kiss_icp_localization/localization_node
CFG=$L/car_mirror/src/unicorn_slam/config/kiss_localization.yaml
MAP=${KISS_MAP:-$L/car_mirror/maps/map_1121_1425/glim/map_1121_1425.pcd}
if [ -n "$START" ]; then read X Y YAW <<< "$START"; else
read X Y YAW < <(python3 - "$BAG" <<'PY'
import sys, math, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/kiss_loc/odometry']))
p = None
if r.has_next():
    p = deserialize_message(r.read_next()[1], Odometry).pose.pose
if p is None: print(0, 0, 0)
else: print(p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
PY
)
fi
$NODE --ros-args -r __node:=kiss_icp_localization --params-file $CFG -p map_pcd_3d:=$MAP -p print_stats:=true ${KISS_EXTRA:-} \
  -p use_initial_pose_topic:=false -p imu_rate_odom:=false -p "initial_pose:=[$X, $Y, 0.0, 0.0, 0.0, $YAW]" > "$OUT.log" 2>&1 &
KP=$!
sleep 4
python3 $L/loc_data/pose_rec.py "${OUT}_poses.npy" > "$OUT.rec.log" 2>&1 &
RP=$!
sleep 1
ros2 bag play "$BAG" --topics /livox/lidar /livox/imu /vesc/odom /tf_static > "$OUT.play.log" 2>&1
sleep 2
kill -INT $RP; sleep 2; kill -INT $KP; sleep 2; kill -KILL $KP $RP 2>/dev/null; wait 2>/dev/null
echo "REPLAY_DONE $(basename $BAG) stats=$(grep -c 'STAT t=' $OUT.log) $(cat $OUT.rec.log)"
