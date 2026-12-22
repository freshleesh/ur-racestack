#!/usr/bin/env bash
# See the lidar in the board without localization: publishes a fixed pose (the car at the origin, 50 Hz, current
# stamps) on /car_state/odom, so the board draws /scan around the car in base_link. Ctrl+C stops it.
# Needs the board's TF and Hokuyo modules on. Do NOT drive with it running: everything that reads
# /car_state/odom (controllers, planners) would believe the car stands at the origin. Stop it before localization.
#   on the laptop:  ssh -t unicorn-nuc2 '~/racestack/unicorn-rs/cars/nuc2/scan_view.sh'
set -euo pipefail
C=${CONTAINER:-ur-pit-nuc2}
exec docker exec -it "$C" bash -lc 'source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-12} RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///work/unicorn-rs/cars/nuc2/cyclonedds.xml
  echo "fixed pose on /car_state/odom (Ctrl+C to stop)"
  exec ros2 topic pub -r 50 /car_state/odom nav_msgs/msg/Odometry "{header: {stamp: now, frame_id: map}, child_frame_id: base_link, pose: {pose: {orientation: {w: 1.0}}}}" >/dev/null'
