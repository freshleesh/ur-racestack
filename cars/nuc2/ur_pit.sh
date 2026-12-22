#!/usr/bin/env bash
# nuc2 (192.168.70.12) on ur-pit v2: our stack in the car image (unicorn-car:jazzy). Board :7600, bridge :7400, ROS_DOMAIN_ID 12.
# nuc2 keeps its native ROS install (~/unicorn_ws, unicorn-manager.service, off): only one may own the VESC / Hokuyo.
#   cars/nuc2/ur_pit.sh password        set the board password (asked twice; ~/.config/ur-pit/password, 0600)
#   cars/nuc2/ur_pit.sh up              start (restarts at boot until `down`)
#   cars/nuc2/ur_pit.sh down            stop the board and every module
# Laptops open http://192.168.70.12:7600/ ; the pad: cars/nuc2/laptop_joy.sh on the laptop.
# Env: UR_PIT_BIN (~/racestack/urpit-bin), UR_PIT_WEB (~/racestack/urpit-web), ROS_DOMAIN_ID (12), UR_PIT_PORT (7600).
set -euo pipefail
cd "$(dirname "$0")/../.."
CMD=${1:?password | up | down}
[ "$CMD" = boot ] && CMD=up
C=ur-pit-nuc2
PWFILE=${UR_PIT_PASSWORD_FILE:-$HOME/.config/ur-pit/password}
# password: ~/.config/ur-pit/password
[ -n "${UR_PIT_PASSWORD_FILE:-}" ] || [ -s "$PWFILE" ] || [ "$CMD" = password ] || { [ -s "$HOME/.config/ur-pit/password" ] && PWFILE=$HOME/.config/ur-pit/password; }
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
BIN=$(realpath "${UR_PIT_BIN:-$HOME/racestack/urpit-bin}"); WEB=$(realpath "${UR_PIT_WEB:-$HOME/racestack/urpit-web}")
STACK=$(cd .. && pwd)                 # the folder that contains unicorn-rs/ (mounted as /work)
GROUPS_ADD=()
for g in input dialout; do gid=$(getent group "$g" | cut -d: -f3); [ -n "$gid" ] && GROUPS_ADD+=(--group-add "$gid"); done
# nuc2: plain HTTP only (no Caddy).
RESTART=(--restart unless-stopped)    # nuc2: our stack is the only one: back after a reboot
PORT=${UR_PIT_PORT:-7600}
other=$(docker ps --format '{{.Names}}' | grep -v "^$C\$" | while read -r n; do
  docker inspect -f '{{.Config.Cmd}}' "$n" | grep -q "0.0.0.0:$PORT\b" && echo "$n"; done || true)
[ -z "$other" ] || { echo "port $PORT is used by container '$other' (old board?): stop it first (docker rm -f $other)"; exit 1; }
CFG=/work/unicorn-rs/cars/nuc2/ur-pit.yaml
# our MPPI block reads its vehicle files from the unicorn-racing-2027 checkout (see build_ours.sh)
U=${UNICORN_2027:-$HOME/unicorn_2027}
OURS=()
[ -d "$U/src/unicorn-mppi" ] && OURS=(-v "$U:/unicorn_2027:ro" -e UNICORN_WS=/unicorn_2027)
docker rm -f "$C" >/dev/null 2>&1 || true
docker run -d --name "$C" "${RESTART[@]}" --init --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v /dev:/dev --device-cgroup-rule='c 166:* rmw' --device-cgroup-rule='c 13:* rmw' -v /run/udev:/run/udev:ro "${GROUPS_ADD[@]}" "${OURS[@]}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-12}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///work/unicorn-rs/cars/nuc2/cyclonedds.xml -e ROS_LOG_DIR=/tmp/roslog \
  -e UR_PIT_WEB_DIR=/urpit-web -v "$STACK:/work" -v "$BIN:/urpit-bin:ro" -v "$WEB:/urpit-web:ro" \
  -e UR_PIT_TERMINAL=1 -e UR_MAPS_DIR=/work/unicorn-rs/cars/nuc2/maps \
  -v "$(dirname "$(realpath "$PWFILE")"):/urpit-secret:ro" -e UR_PIT_PASSWORD_FILE="/urpit-secret/$(basename "$PWFILE")" -w /work/unicorn-rs \
  unicorn-car:jazzy bash -c "source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
    source ros/.msgs/install/setup.bash
    export AMENT_PREFIX_PATH=/work/unicorn-rs/target/slam-ros/prefix:/work/unicorn-rs/ros/.install:\$AMENT_PREFIX_PATH
    exec /urpit-bin/ur_pit_board --ros-args -p config:=$CFG -p bind:=0.0.0.0:$PORT -p token:=$TOKEN -p autostart:=true \
      -p state_dir:=/tmp/ur-control-board -p car_name:=$(hostname) -p vars:=ur_pit_bin=/urpit-bin,config=$CFG,token=$TOKEN" >/dev/null
echo "ur-pit (nuc2) on http://$(hostname -I | cut -d' ' -f1):$PORT/ ; laptop joystick: cars/nuc2/laptop_joy.sh"
