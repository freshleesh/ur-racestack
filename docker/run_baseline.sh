#!/usr/bin/env bash
# Like run.sh, but in the original stack's image and workspace.
set -euo pipefail
PROJECT="$(cd "$(dirname "$0")/../.." && pwd)"
exec docker run --rm --init --network host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}" -e ROS_LOG_DIR=/tmp/roslog \
  -e PYTHONPATH=/work/unicorn-rs/ros/baseline_ws/src/race_utils/unicorn_gym/f1tenth_gym/gym:/work/unicorn-rs/ros/baseline_ws/src/race_utils/raycaster:/work/unicorn-rs/ros/baseline_ws/src/race_utils/raycaster/range_libc/pywrapper \
  -v "$PROJECT:/work" -w /work/unicorn-rs \
  unicorn-baseline:jazzy bash -c 'source /opt/ros/jazzy/setup.bash; WS=/work/unicorn-rs/ros/baseline_ws; [ -f $WS/install/setup.bash ] && source $WS/install/setup.bash; exec "$@"' -- "$@"
