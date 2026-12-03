#!/usr/bin/env bash
# NUC car (unicorn3) camera recorder: OAK-D Pro + ZED 2 published into the car's ROS 2 graph (domain 1, loopback DDS),
# and one ros2 bag (mcap, zstd) of every topic: car sensors (lidar, IMU, VESC, ...) and both cameras together.
# Does not touch the car stack container (ur-pit-car) or the car image. Runs from this folder of the repo checkout on
# the car (cars/unicorn3/cameras); the DDS file and the car's message packages are taken from the same checkout.
#
#   cams.sh build              build the image ur-cams:jazzy (once)
#   cams.sh start              start the camera publishers (container ur-cams)
#   cams.sh status             rates of the camera and car sensor topics
#   cams.sh rec [name]         start recording every topic -> ~/cam_bags/<date-time>_<name>/
#   cams.sh stoprec            stop the recording (the bag is closed cleanly)
#   cams.sh stop               stop the camera publishers
# Options by environment: OAK_ARGS (e.g. "--mono 800 --ir 0"), ZED_ARGS (e.g. "--res HD1080 --fps 30").
set -euo pipefail
D=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$D/../../.." && pwd)   # repo root
BAGS=${BAGS:-$HOME/cam_bags}
CYC=${CYC:-$R/cars/unicorn3/cyclonedds-local.xml}
# the car's message packages (vesc_msgs, livox, ur_msgs, ...) so the recorder can subscribe to every car topic
ROSENV="source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash; [ -f /work/unicorn-rs/ros/.msgs/install/setup.bash ] && source /work/unicorn-rs/ros/.msgs/install/setup.bash"
MSGS=${MSGS:-$R/ros/.msgs}   # built by ros/build.sh
dx() { docker exec ur-cams bash -c "$ROSENV; $*"; }
case "${1:-}" in
build) docker build -t ur-cams:jazzy "$D" ;;
start)
  mkdir -p "$BAGS"
  docker rm -f ur-cams >/dev/null 2>&1 || true
  docker run -d --name ur-cams --restart no --network host --ipc host --privileged --memory 8g \
    -v /dev:/dev -v /run/udev:/run/udev:ro -v "$D":/cams -v "$BAGS":/bags -v "$CYC":/cyc.xml:ro -v "$MSGS":/work/unicorn-rs/ros/.msgs:ro \
    -e ROS_DOMAIN_ID=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///cyc.xml \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET -e ROS_LOG_DIR=/tmp/roslog \
    -e OAK_ARGS="${OAK_ARGS:-}" -e ZED_ARGS="${ZED_ARGS:-}" ur-cams:jazzy bash /cams/run_pubs.sh >/dev/null
  echo "started; logs: $D/logs/{oak,zed}.log" ;;
status)
  dx 'for t in /oak/rgb/image_raw/compressed /oak/left/image_rect /oak/right/image_rect /oak/depth/image_raw /oak/imu \
      /zed2/left/image_raw/compressed /zed2/right/image_raw/compressed /zed2/imu /zed2/mag /zed2/pressure \
      /livox/lidar /livox/imu /scan /hokuyo/scan /imu/data /vesc/odom /vesc/sensors/core /vesc/sensors/imu_vesc /joy; do
      (r=$(timeout 6 ros2 topic hz $t 2>/dev/null | grep -m1 average | grep -oE "[0-9.]+"); printf "%-34s %s\n" $t "${r:-NONE}") &
    done; wait' | sort
  df -h "$BAGS" | tail -1 ;;
rec)
  N=$(date +%Y%m%d-%H%M%S)${2:+_$2}
  dx "mkdir -p /bags/$N.meta; cp /cams/SN26876361.conf /cams/oak_calibration.json /bags/$N.meta/ 2>/dev/null; \
      ros2 topic list > /bags/$N.meta/topics_at_start.txt; \
      nohup ros2 bag record -a -s mcap --storage-preset-profile zstd_fast -o /bags/$N > /bags/$N.meta/record.log 2>&1 &"
  echo "recording -> $BAGS/$N (meta: $BAGS/$N.meta)" ;;
stoprec)   # SIGTERM: a recorder started in the background ignores SIGINT
  docker exec ur-cams pkill -TERM -f "ros2 bag record" || true
  for _ in $(seq 1 60); do docker exec ur-cams pgrep -f "ros2 bag record" >/dev/null || break; sleep 1; done
  B=$(ls -1td "$BAGS"/*/ | head -1); ls "$B"; du -sh "$B" ;;
stop) docker stop ur-cams >/dev/null && echo stopped ;;
*) sed -n 2,14p "$0"; exit 2 ;;
esac
