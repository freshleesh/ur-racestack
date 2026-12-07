#!/usr/bin/env bash
# nuc14: build UNICORN Racing's own ROS 2 packages inside the car image, so ur-pit runs them like racestack's nodes:
#   - team/ros: locest_ros, unicorn_control (UNICORN Racing's localization and controller, from unicorn-racing-2027)
#   - overlay/vesc_driver: unicorn-racing/vesc (branch unicorn, 7bc3957) + (1) unknown packets skipped as one frame (the
#     ELRS arbiter's custom app data, 50 Hz, otherwise floods the log with out-of-sync errors), (2) the arbiter state
#     published on /vesc/arbiter/state for the drive gate (auto_engage arbiter), (3) the serial reader stopped first on
#     shutdown. It shadows the image's vesc_driver because ur_pit.sh sources this install after /opt/unicorn_drivers. Sources: ~/racestack/ur27/src (copied from unicorn-racing-2027);
# Build and install trees stay outside the repository: ~/racestack/ur27/{build,install}, sourced by cars/nuc14/ur_pit.sh
# (container path /work/ur27/install).
#   - unicorn-racing-2027 mppi-stack (the MPPI Controller block): $UNICORN_2027 (default ~/unicorn_2027), mounted
#     read-only at /unicorn_2027; skipped when that checkout has no src/unicorn-mppi
#   cars/nuc14/build_ours.sh            (on the car)
set -euo pipefail
W=$(cd "$(dirname "$0")/../../.." && pwd)           # the folder that contains unicorn-rs/ (mounted as /work)
mkdir -p "$W/ur27"
rm -rf "$W/ur27/src" "$W/ur27/build/vesc_driver" "$W/ur27/build/locest_ros" "$W/ur27/build/unicorn_control"   # old copies / caches of other source dirs
U=${UNICORN_2027:-$HOME/unicorn_2027}
OURS=()
if [ -d "$U/src/unicorn-mppi" ]; then
  OURS=(-v "$U:/unicorn_2027:ro")
else
  echo "no $U/src/unicorn-mppi: building without the MPPI block"
fi
set +e
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$W:/work" "${OURS[@]}" -w /work/ur27 unicorn-car:jazzy bash -c '
  set -o pipefail
  source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
  colcon build --symlink-install --event-handlers console_direct- --base-paths /work/unicorn-rs/team/ros /work/unicorn-rs/cars/nuc14/overlay --build-base build --install-base install 2>&1 | tail -5 || exit 1
  [ -d /unicorn_2027/src/unicorn-mppi ] || exit 0
  # ur_msgs (the obstacle adapter) comes from ros/build.sh
  source /work/unicorn-rs/ros/.msgs/install/setup.bash || { echo "no ros/.msgs/install: build racestack first"; exit 1; }
  colcon build --symlink-install --event-handlers console_direct- --base-paths /unicorn_2027/src/unicorn-mppi --packages-up-to unicorn_mppi --build-base build --install-base install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF 2>&1 | tail -15'
rc=$?
[ $rc = 0 ] && echo "built: $W/ur27/install" || echo "build FAILED (colcon exit $rc)"
exit $rc
