#!/usr/bin/env bash
# unicorn3 on ur-pit v2: the real-car board (web viewer :7600, telemetry :7401) in the car image.
#   cars/unicorn3/ur_pit.sh password        set the car's password (asked twice; kept in ~/.config/ur-pit/password, 0600)
#   cars/unicorn3/ur_pit.sh up              start now and at every power-on (Docker restart unless-stopped);
#                                           sensors/stack wait for a click in the Control Board, the bridge starts
#   cars/unicorn3/ur_pit.sh down            stop the board and every module; stays off after a reboot too
#   (boot = up, kept for old notes)
# Laptops open http://<car>:7600/ and log in with the password (it never crosses the WiFi: the browser
# answers a one-time challenge). Without a password file the board refuses commands from other machines.
# Env: UR_PIT_BIN (folder with ur_pit_board, ur_pit_bridge, ur_pit_adapter built with racestack's
#      messages, default ~/ur-pit/bin), UR_PIT_WEB (web/dist, default ~/ur-pit/web), ROS_DOMAIN_ID (1),
#      UR_PIT_PORT (7600), UR_PIT_PASSWORD_FILE (~/.config/ur-pit/password).
set -euo pipefail
cd "$(dirname "$0")/../.."
CMD=${1:?password | up | down}
[ "$CMD" = boot ] && CMD=up
C=ur-pit-car
PWFILE=${UR_PIT_PASSWORD_FILE:-$HOME/.config/ur-pit/password}
if [ "$CMD" = password ]; then
  read -rsp "new password for $(hostname) (8+ characters): " a; echo
  read -rsp "again: " b; echo
  [ "$a" = "$b" ] || { echo "the two differ; nothing changed"; exit 1; }
  [ ${#a} -ge 8 ] || { echo "too short; nothing changed"; exit 1; }
  mkdir -p "$(dirname "$PWFILE")"; (umask 077; printf '%s\n' "$a" > "$PWFILE"); chmod 600 "$PWFILE"
  echo "saved to $PWFILE. A running board uses it from the next login, no restart; everyone logged in is logged out."; exit 0
fi
if [ "$CMD" = down ]; then
  docker exec "$C" bash -c 'pkill -INT -x ur_pit_board; sleep 1
    for f in /tmp/ur-control-board/*.json; do pg=$(sed -nE "s/.*\"pgid\":([0-9]+).*/\1/p" "$f"); [ -n "$pg" ] && kill -INT -- -$pg 2>/dev/null; done; sleep 3' 2>/dev/null || true
  docker rm -f "$C" >/dev/null 2>&1 || true
  echo "ur-pit down"; exit 0
fi
[ -s "$PWFILE" ] || { echo "no password yet: run '$0 password' first"; exit 1; }
# The old shared token is replaced by the password; an unguessable one keeps the bridge's token path closed.
TOKEN=$(head -c 16 /dev/urandom | od -An -tx1 | tr -d ' \n')
BIN=$(realpath "${UR_PIT_BIN:-$HOME/ur-pit/bin}"); WEB=$(realpath "${UR_PIT_WEB:-$HOME/ur-pit/web}")
STACK=$(cd .. && pwd)                 # contains unicorn-rs/ and unicorn-racing-stack/
GROUPS_ADD=()
for g in input dialout; do gid=$(getent group "$g" | cut -d: -f3); [ -n "$gid" ] && GROUPS_ADD+=(--group-add "$gid"); done
RESTART=(--restart unless-stopped)    # the rule: ur-pit is on whenever the car is, until 'down'
PORT=${UR_PIT_PORT:-7600}
other=$(docker ps --format '{{.Names}}' | grep -v "^$C\$" | while read -r n; do
  docker inspect -f '{{.Config.Cmd}}' "$n" | grep -q "0.0.0.0:$PORT\b" && echo "$n"; done || true)
[ -z "$other" ] || { echo "port $PORT is used by container '$other' (old board?): stop it first (docker rm -f $other)"; exit 1; }
CFG=/work/unicorn-rs/cars/unicorn3/ur-pit.yaml
docker rm -f "$C" >/dev/null 2>&1 || true
docker run -d --name "$C" "${RESTART[@]}" --init --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v /dev:/dev --device-cgroup-rule='c 166:* rmw' --device-cgroup-rule='c 13:* rmw' -v /run/udev:/run/udev:ro "${GROUPS_ADD[@]}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///work/unicorn-rs/cars/unicorn3/cyclonedds-local.xml -e ROS_LOG_DIR=/tmp/roslog \
  -e UR_PIT_WEB_DIR=/urpit-web -v "$STACK:/work" -v "$BIN:/urpit-bin:ro" -v "$WEB:/urpit-web:ro" \
  -v "$(dirname "$(realpath "$PWFILE")"):/urpit-secret:ro" -e UR_PIT_PASSWORD_FILE="/urpit-secret/$(basename "$PWFILE")" -w /work/unicorn-rs \
  unicorn-car:jazzy bash -c "source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
    source ros/.msgs/install/setup.bash
    export AMENT_PREFIX_PATH=/work/unicorn-rs/target/slam-ros/prefix:/work/unicorn-rs/ros/.install:\$AMENT_PREFIX_PATH
    exec /urpit-bin/ur_pit_board --ros-args -p config:=$CFG -p bind:=0.0.0.0:$PORT -p token:=$TOKEN -p autostart:=true \
      -p state_dir:=/tmp/ur-control-board -p car_name:=$(hostname) -p vars:=ur_pit_bin=/urpit-bin,config=$CFG,token=$TOKEN" >/dev/null
echo "ur-pit on $(hostname): http://$(hostname).local:$PORT/  (log in with the car's password; bridge :7401)"
