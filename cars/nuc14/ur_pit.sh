#!/usr/bin/env bash
# nuc14 on ur-pit v2: the real-car board (web viewer :7600, telemetry :7401) in the car image.
#   cars/nuc14/ur_pit.sh password        set the car's password (asked twice; kept in ~/.config/ur-pit/password, 0600)
#   cars/nuc14/ur_pit.sh up              start now and at every power-on (Docker restart unless-stopped);
#                                           sensors/stack wait for a click in the Control Board, the bridge starts
#   cars/nuc14/ur_pit.sh down            stop the board and every module; stays off after a reboot too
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
STACK=$(cd .. && pwd)                 # the folder that contains unicorn-rs/ (mounted as /work)
GROUPS_ADD=()
for g in input dialout; do gid=$(getent group "$g" | cut -d: -f3); [ -n "$gid" ] && GROUPS_ADD+=(--group-add "$gid"); done
# HTTPS (Caddy in the container): https://<car>/ with a CA of this car, kept in $CADDY_DIR so laptops trust it once.
# The board (7600) and the bridge (7401) stay on plain HTTP/WebSocket behind it; Caddy adds X-UR-HTTPS for the board.
CADDY_DIR=${UR_PIT_CADDY_DIR:-$HOME/.local/share/ur-pit/caddy}; mkdir -p "$CADDY_DIR/data"
NAMES="$(hostname).local $(hostname) $(hostname -I | tr ' ' '\n' | grep -v -E '^(172\.(1[7-9]|2[0-9]|3[01])\.|$)' | tr '\n' ' ')127.0.0.1"
cat > "$CADDY_DIR/Caddyfile" <<CADDY
{
	admin off
	storage file_system /urpit-caddy/data
	skip_install_trust
	local_certs
	auto_https disable_redirects
}
$(echo $NAMES | sed 's/ /, /g') {
	tls internal
	reverse_proxy /telemetry* 127.0.0.1:7401
	reverse_proxy 127.0.0.1:${UR_PIT_PORT:-7600} {
		header_up X-UR-HTTPS 1
	}
}
CADDY
RESTART=(--restart unless-stopped)    # the rule: ur-pit is on whenever the car is, until 'down'
PORT=${UR_PIT_PORT:-7600}
other=$(docker ps --format '{{.Names}}' | grep -v "^$C\$" | while read -r n; do
  docker inspect -f '{{.Config.Cmd}}' "$n" | grep -q "0.0.0.0:$PORT\b" && echo "$n"; done || true)
[ -z "$other" ] || { echo "port $PORT is used by container '$other' (old board?): stop it first (docker rm -f $other)"; exit 1; }
CFG=/work/unicorn-rs/cars/nuc14/ur-pit.yaml
# our MPPI block reads its vehicle files from the unicorn-racing-2027 checkout (see build_ours.sh)
U=${UNICORN_2027:-$HOME/unicorn_2027}
OURS=()
[ -d "$U/src/unicorn-mppi" ] && OURS=(-v "$U:/unicorn_2027:ro" -e UNICORN_WS=/unicorn_2027)
docker rm -f "$C" >/dev/null 2>&1 || true
docker run -d --name "$C" "${RESTART[@]}" --init --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v /dev:/dev --device-cgroup-rule='c 166:* rmw' --device-cgroup-rule='c 13:* rmw' -v /run/udev:/run/udev:ro "${GROUPS_ADD[@]}" "${OURS[@]}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///work/unicorn-rs/cars/nuc14/cyclonedds-local.xml -e ROS_LOG_DIR=/tmp/roslog \
  -e UR_PIT_WEB_DIR=/urpit-web -v "$STACK:/work" -v "$BIN:/urpit-bin:ro" -v "$WEB:/urpit-web:ro" -v "$CADDY_DIR:/urpit-caddy" \
  -e UR_PIT_HTTPS_PORT=443 -e UR_PIT_CA_CERT=/urpit-caddy/data/pki/authorities/local/root.crt -e UR_PIT_TERMINAL=1 -e UR_MAPS_DIR=/work/unicorn-rs/cars/nuc14/maps \
  -v "$(dirname "$(realpath "$PWFILE")"):/urpit-secret:ro" -e UR_PIT_PASSWORD_FILE="/urpit-secret/$(basename "$PWFILE")" -w /work/unicorn-rs \
  unicorn-car:jazzy bash -c "source /opt/ros/jazzy/setup.bash; source /opt/unicorn_drivers/install/setup.bash
    source ros/.msgs/install/setup.bash
    [ -f /work/ur27/install/setup.bash ] && source /work/ur27/install/setup.bash   # nuc14: our locest_ros, unicorn_control (build_ours.sh)
    export AMENT_PREFIX_PATH=/work/unicorn-rs/target/slam-ros/prefix:/work/unicorn-rs/ros/.install:\$AMENT_PREFIX_PATH
    (while true; do XDG_CONFIG_HOME=/tmp XDG_DATA_HOME=/urpit-caddy/data caddy run --config /urpit-caddy/Caddyfile --adapter caddyfile >> /tmp/caddy.log 2>&1; sleep 3; done) &
    exec /urpit-bin/ur_pit_board --ros-args -p config:=$CFG -p bind:=0.0.0.0:$PORT -p token:=$TOKEN -p autostart:=true \
      -p state_dir:=/tmp/ur-control-board -p car_name:=$(hostname) -p vars:=ur_pit_bin=/urpit-bin,config=$CFG,token=$TOKEN" >/dev/null
echo "ur-pit on $(hostname): https://$(hostname).local/  (first time on a laptop: install http://$(hostname).local:$PORT/ca.crt; plain http://$(hostname).local:$PORT/ still works)"
