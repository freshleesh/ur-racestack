#!/usr/bin/env bash
# Builds ur_msgs (and the other message packages) with colcon, then the Rust nodes against it. Run inside docker/run.sh.
set -eo pipefail
cd /work/unicorn-rs/ros
# Message packages as "name path" (all in ros/msgs). Adding a line rebuilds what is missing.
MSG_PACKAGES="
ur_msgs ros/msgs/ur_msgs
frenet_conversion_msgs ros/msgs/frenet_conversion_msgs
cartographer_ros_msgs ros/msgs/cartographer_ros_msgs
vesc_msgs ros/msgs/vesc_msgs
"
mkdir -p .msgs/src
NEED_BUILD=0
while read -r name path; do
  [ -z "$name" ] && continue
  src="/work/unicorn-rs/$path"
  ln -sfn "$src" ".msgs/src/$name"
  [ -d ".msgs/install/$name" ] || NEED_BUILD=1
done <<< "$MSG_PACKAGES"
if [ "$NEED_BUILD" = 1 ]; then
  (cd .msgs && colcon build --symlink-install --event-handlers console_direct- 2>&1 | tail -3)
fi
source .msgs/install/setup.bash
export IDL_PACKAGE_FILTER="std_msgs;geometry_msgs;nav_msgs;sensor_msgs;ackermann_msgs;ur_msgs;builtin_interfaces;visualization_msgs;tf2_msgs;rcl_interfaces;action_msgs;unique_identifier_msgs;lifecycle_msgs;service_msgs;type_description_interfaces;std_srvs;diagnostic_msgs;frenet_conversion_msgs;cartographer_ros_msgs;vesc_msgs"
cargo build --release "$@"
