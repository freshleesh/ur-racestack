#!/usr/bin/env bash
# Builds slam_node into target/slam-ros and lays out a private ament prefix
# target/slam-ros/prefix (package unicorn_slam_nodes with slam_node and race_sim_slam.launch.xml),
# leaving the shared ros/.install untouched. Run inside unicorn-rust:jazzy (see ros/slam_live.sh).
set -eo pipefail
cd /work/unicorn-rs/ros
source .msgs/install/setup.bash
export IDL_PACKAGE_FILTER="std_msgs;geometry_msgs;nav_msgs;sensor_msgs;ackermann_msgs;ur_msgs;builtin_interfaces;visualization_msgs;tf2_msgs;rcl_interfaces;action_msgs;unique_identifier_msgs;lifecycle_msgs;service_msgs;type_description_interfaces;std_srvs;frenet_conversion_msgs;cartographer_ros_msgs;vesc_msgs;diagnostic_msgs"
cargo build --release -j "${JOBS:-4}" --bin slam_node 2>&1 | grep -E "^(error|warning)|Finished" -A4
P=$CARGO_TARGET_DIR/prefix
rm -rf "$P"; mkdir -p "$P/lib/unicorn_slam_nodes" "$P/share/unicorn_slam_nodes/launch" "$P/share/ament_index/resource_index/packages"
ln -s "$CARGO_TARGET_DIR/release/slam_node" "$P/lib/unicorn_slam_nodes/slam_node"
cp launch/race_sim_slam.launch.xml "$P/share/unicorn_slam_nodes/launch/"
echo '<package format="3"><name>unicorn_slam_nodes</name><version>0.1.0</version><description>unicorn-slam ROS 2 nodes</description><maintainer email="none@none.invalid">none</maintainer><license>Apache-2.0</license></package>' > "$P/share/unicorn_slam_nodes/package.xml"
touch "$P/share/ament_index/resource_index/packages/unicorn_slam_nodes"
echo "installed into $P"
