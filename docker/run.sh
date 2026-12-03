#!/usr/bin/env bash
# Runs a command inside the ROS 2 image with this repository mounted at /work/unicorn-rs, as the host user.
# Usage: docker/run.sh <command...>     e.g. docker/run.sh ros/build.sh
# Env: UR_IMAGE (default unicorn-rust:jazzy), CARGO_BUILD_JOBS (passed through when set), ROS_DOMAIN_ID, RMW_IMPLEMENTATION.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
exec docker run --rm --init --network host --ipc host \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e CARGO_HOME=/work/unicorn-rs/ros/.cargo-home \
  -e CARGO_TARGET_DIR=/work/unicorn-rs/ros/target \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}" -e ROS_LOG_DIR=/tmp/roslog -e CARGO_BUILD_JOBS -e CARGO_NET_OFFLINE \
  -v "$REPO:/work/unicorn-rs" -w /work/unicorn-rs \
  "${UR_IMAGE:-unicorn-rust:jazzy}" bash -c 'source /opt/ros/jazzy/setup.bash; [ -f /work/unicorn-rs/ros/.msgs/install/setup.bash ] && source /work/unicorn-rs/ros/.msgs/install/setup.bash; export AMENT_PREFIX_PATH=/work/unicorn-rs/ros/.install:$AMENT_PREFIX_PATH; exec "$@"' -- "$@"
