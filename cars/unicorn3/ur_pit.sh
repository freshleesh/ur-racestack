#!/usr/bin/env bash
# unicorn3 on ur-pit v2: the real-car board (web viewer :7600, telemetry :7401) in the car image.
#   cars/unicorn3/ur_pit.sh up    TOKEN    start now (sensors/stack wait for a click; bridge autostarts)
#   cars/unicorn3/ur_pit.sh boot  TOKEN    same, and again at every power-on (restart unless-stopped)
#   cars/unicorn3/ur_pit.sh down           stop the board and every module, remove the container
# Env: UR_PIT_BIN (folder with ur_pit_board, ur_pit_bridge, ur_pit_adapter built with racestack's
#      messages, default ~/ur-pit/bin), UR_PIT_WEB (web/dist, default ~/ur-pit/web), ROS_DOMAIN_ID (1),
#      UR_PIT_PORT (7600).
set -euo pipefail
cd "$(dirname "$0")/../.."
CMD=${1:?up | boot | down}
C=ur-pit-car
if [ "$CMD" = down ]; then
  docker exec "$C" bash -c 'pkill -INT -x ur_pit_board; sleep 1
    for f in /tmp/ur-control-board/*.json; do pg=$(sed -nE "s/.*\"pgid\":([0-9]+).*/\1/p" "$f"); [ -n "$pg" ] && kill -INT -- -$pg 2>/dev/null; done; sleep 3' 2>/dev/null || true
  docker rm -f "$C" >/dev/null 2>&1 || true
  echo "ur-pit down"; exit 0
fi
TOKEN=${2:?token}
BIN=$(realpath "${UR_PIT_BIN:-$HOME/ur-pit/bin}"); WEB=$(realpath "${UR_PIT_WEB:-$HOME/ur-pit/web}")
STACK=$(cd .. && pwd)                 # contains unicorn-rs/ and unicorn-racing-stack/
GROUPS_ADD=()
for g in input dialout; do gid=$(getent group "$g" | cut -d: -f3); [ -n "$gid" ] && GROUPS_ADD+=(--group-add "$gid"); done
RESTART=(); [ "$CMD" = boot ] && RESTART=(--restart unless-stopped)
CFG=/work/unicorn-rs/cars/unicorn3/ur-pit.yaml
docker rm -f "$C" >/dev/null 2>&1 || true
docker run -d --name "$C" "${RESTART[@]}" --init --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v /dev:/dev --device-cgroup-rule='c 166:* rmw' --device-cgroup-rule='c 13:* rmw' -v /run/udev:/run/udev:ro "${GROUPS_ADD[@]}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///work/unicorn-rs/cars/unicorn3/cyclonedds-local.xml -e ROS_LOG_DIR=/tmp/roslog \
  -e UR_PIT_WEB_DIR=/urpit-web -v "$STACK:/work" -v "$BIN:/urpit-bin:ro" -v "$WEB:/urpit-web:ro" -w /work/unicorn-rs \
  unicorn-car:jazzy bash -c "source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
    source ros/.msgs/install/setup.bash
    export AMENT_PREFIX_PATH=/work/unicorn-rs/target/slam-ros/prefix:/work/unicorn-rs/ros/.install:\$AMENT_PREFIX_PATH
    exec /urpit-bin/ur_pit_board --ros-args -p config:=$CFG -p bind:=0.0.0.0:${UR_PIT_PORT:-7600} -p token:=$TOKEN -p autostart:=true \
      -p state_dir:=/tmp/ur-control-board -p car_name:=$(hostname) -p vars:=ur_pit_bin=/urpit-bin,config=$CFG,token=$TOKEN" >/dev/null
echo "ur-pit on $(hostname): http://$(hostname).local:${UR_PIT_PORT:-7600}/?token=<token>  (bridge :7401)"
