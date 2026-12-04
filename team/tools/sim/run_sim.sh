#!/usr/bin/env bash
# Laptop-only simulator: mock car + the REAL (patched) ackermann_to_vesc / vesc_to_odom
# + the REAL unicorn_manager (yaml saving). Loopback-only ROS domain 66.
#   team/tools/sim/run_sim.sh            (Ctrl-C stops everything)
# Then, in another terminal:  source team/tools/sim/sim_env.sh && rviz2 -d team/tools/sim/sim.rviz
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$D/sim_env.sh"
I="$D/../ros_deps/install/lib/vesc_ackermann"
R="$D/runtime"
mkdir -p "$R" /tmp/unicorn_sim_maps /tmp/unicorn_sim_bags
cp "$D/vesc_sim.yaml" "$R/vesc.yaml"           # fresh every start (saves go here)
printf '/**:\n  ros__parameters:\n    max_steering_left: 0.31\n    max_steering_right: 0.31\n' > "$R/cmd_gate.yaml"
sed "s|SIM_RUNTIME|$R|g" "$D/manager_sim.yaml" > "$R/manager.yaml"
trap 'kill 0' EXIT INT TERM
"$I/ackermann_to_vesc_node" --ros-args -r __ns:=/vesc -r __node:=ackermann_to_vesc_node --params-file "$R/vesc.yaml" &
"$I/vesc_to_odom_node" --ros-args -r __ns:=/vesc -r __node:=vesc_to_odom_node --params-file "$R/vesc.yaml" &
python3 "$D/mock_car.py" &
python3 "$D/../car_patches/unicorn_manager.py" --ros-args -p config:="$R/manager.yaml" &
wait
