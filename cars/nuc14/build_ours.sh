#!/usr/bin/env bash
# nuc14: build UNICORN Racing's own ROS 2 packages inside the car image, so ur-pit runs them like racestack's nodes:
#   - locest_ros, unicorn_control from unicorn-racing-2027 (copied to ~/racestack/ur27/src)
#   - overlay/vesc_driver: unicorn-racing/vesc (branch unicorn, 7bc3957) + (1) unknown packets skipped as one frame (the
#     ELRS arbiter's custom app data, 50 Hz, otherwise floods the log with out-of-sync errors), (2) the arbiter state
#     published on /vesc/arbiter/state for the drive gate (auto_engage arbiter), (3) the serial reader stopped first on
#     shutdown. It shadows the image's vesc_driver because ur_pit.sh sources this install after /opt/unicorn_drivers. Sources: ~/racestack/ur27/src (copied from unicorn-racing-2027);
# result: ~/racestack/ur27/install, sourced by cars/nuc14/ur_pit.sh (container path /work/ur27/install).
#   cars/nuc14/build_ours.sh            (on the car)
set -euo pipefail
W=$(cd "$(dirname "$0")/../../.." && pwd)           # the folder that contains unicorn-rs/ (mounted as /work)
mkdir -p "$W/ur27/src"
[ -d "$W/ur27/src/locest_ros" ] || echo "note: no $W/ur27/src/locest_ros: copy unicorn-racing-2027/src/{slam/locest_ros,unicorn_control} there for locest / ff"
rm -rf "$W/ur27/src/vesc_driver" "$W/ur27/build/vesc_driver"   # older copies / a CMake cache of another source dir
set +e
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$W:/work" -w /work/ur27 unicorn-car:jazzy bash -c '
  set -o pipefail
  source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
  colcon build --symlink-install --event-handlers console_direct- --base-paths src /work/unicorn-rs/cars/nuc14/overlay --build-base build --install-base install 2>&1 | tail -5'
rc=$?
[ $rc = 0 ] && echo "built: $W/ur27/install" || echo "build FAILED (colcon exit $rc)"
exit $rc
