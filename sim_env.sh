#!/usr/bin/env bash
# Source (do not execute): laptop env + isolated loopback ROS domain for the simulator.
_SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$_SIM_DIR/../unicorn_laptop.sh" >/dev/null
export ROS_DOMAIN_ID=66
export CYCLONEDDS_URI="file://$_SIM_DIR/cyclonedds_local.xml"
echo "[unicorn sim] ROS_DOMAIN_ID=66, loopback only"
