#!/usr/bin/env bash
# nuc14: build UNICORN Racing's own ROS 2 packages inside the car image, so ur-pit runs them like racestack's nodes:
#   - team/ros: locest_ros, unicorn_control (UNICORN Racing's localization and controller, from unicorn-racing-2027)
#   - overlay/vesc_driver: unicorn-racing/vesc (branch unicorn, 7bc3957) + (1) unknown packets skipped as one frame (the
#     ELRS arbiter's custom app data, 50 Hz, otherwise floods the log with out-of-sync errors), (2) the arbiter state
#     published on /vesc/arbiter/state for the drive gate (auto_engage arbiter), (3) the serial reader stopped first on
#     shutdown. It shadows the image's vesc_driver because ur_pit.sh sources this install after /opt/unicorn_drivers. Sources: ~/racestack/ur27/src (copied from unicorn-racing-2027);
# Build and install trees stay outside the repository: ~/racestack/ur27/{build,install}, sourced by cars/nuc14/ur_pit.sh
# (container path /work/ur27/install).
#   cars/nuc14/build_ours.sh            (on the car)
set -euo pipefail
W=$(cd "$(dirname "$0")/../../.." && pwd)           # the folder that contains unicorn-rs/ (mounted as /work)
mkdir -p "$W/ur27"
rm -rf "$W/ur27/src" "$W/ur27/build/vesc_driver" "$W/ur27/build/locest_ros" "$W/ur27/build/unicorn_control"   # old copies / caches of other source dirs
set +e
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$W:/work" -w /work/ur27 unicorn-car:jazzy bash -c '
  set -o pipefail
  source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
  colcon build --symlink-install --event-handlers console_direct- --base-paths /work/unicorn-rs/team/ros /work/unicorn-rs/cars/nuc14/overlay --build-base build --install-base install 2>&1 | tail -5'
rc=$?
[ $rc = 0 ] && echo "built: $W/ur27/install" || echo "build FAILED (colcon exit $rc)"
exit $rc
