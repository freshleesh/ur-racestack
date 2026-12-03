#!/usr/bin/env bash
# UR Control Board: start and stop racestack's modules from a browser (pitwall/docs/CONTROL_BOARD.md).
#
# Usage: ros/control_board.sh [manifest] [--bind ADDR] [--token T] [--var k=v]... [--no-autostart]
#        ros/control_board.sh --status      the stack container and its modules
#        ros/control_board.sh --down        stop every module and remove the stack container
#        ros/control_board.sh [manifest] --boot [--autostart-only LIST] [--bind ..] [--token ..]
#                     the car's power-on setup: the container restarts with Docker at every boot and runs
#                     the board (restarted if it dies); only LIST (e.g. pitwall) is started, the driving
#                     stack waits for a command from Pitwall. Undo with --down.
#   manifest     racestack_sim (default: built-in sim, SLAM localization) | racestack_sim_truth
#                (built-in sim, ground-truth pose) | a path to a manifest yaml
#   --bind       listen address (default 127.0.0.1:7600). From a laptop: an SSH tunnel
#                (ssh -L 7600:localhost:7600 <car>), or 0.0.0.0:7600 together with --token
#   --token      shared token for start/stop/actions (required for commands beyond loopback)
#   --var k=v    manifest variables, e.g. --var map=f --var fixes=recommended
#   --no-autostart  open the board without starting the autostart modules
#   --autostart-only LIST   start only these modules (comma list), e.g. pitwall
# Env: ROS_DOMAIN_ID (default 79), UR_IMAGE (default unicorn-rust:jazzy), UR_DOCKER_EXTRA (more docker args), ROS_AUTOMATIC_DISCOVERY_RANGE
# (LOCALHOST on a car whose stack and board share the computer: keeps DDS traffic off the WiFi).
#
# The stack does not depend on the board. The modules run in a long-lived container
# (ur-cb-stack-<domain>), in their own sessions, with their output in log files. The board is a
# guest in that container: closing the page, losing the network, Ctrl-C here, or killing the board
# leaves every module running. Starting the board again adopts them. Only --down stops the stack.
set -euo pipefail
cd "$(dirname "$0")/.."
PROJECT="$(cd .. && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-79}"
C="ur-cb-stack-$ROS_DOMAIN_ID"
IMAGE="${UR_IMAGE:-unicorn-rust:jazzy}"
STATE=/tmp/ur-control-board
MAN=racestack_sim; BIND=127.0.0.1:7600; TOKEN=""; VARS=""; AUTO=true; CMD=board; ONLY=""; BOOT=0
while [ $# -gt 0 ]; do
  case "$1" in
    --bind) BIND="$2"; shift ;;
    --token) TOKEN="$2"; shift ;;
    --var) VARS="${VARS:+$VARS,}$2"; shift ;;
    --no-autostart) AUTO=false ;;
    --autostart-only) ONLY="$2"; shift ;;
    --boot) BOOT=1 ;;
    --status) CMD=status ;;
    --down) CMD=down ;;
    -h|--help) sed -n '2,21p' "$0"; exit 0 ;;
    *) MAN="$1" ;;
  esac
  shift
done
running() { [ "$(docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null)" = true ]; }
# Process groups of the modules, from the board's state files.
GROUPS_SH="for f in $STATE/*.json; do [ -f \"\$f\" ] || continue; sed -E 's/.*\"pgid\":([0-9]+).*/\\1/' \"\$f\"; done"

case "$CMD" in
  status)
    running || { echo "no stack container ($C)"; exit 0; }
    echo "stack container $C: running (restart policy: $(docker inspect -f '{{.HostConfig.RestartPolicy.Name}}' "$C"))"
    docker exec "$C" bash -c "pgrep -x control_board >/dev/null && echo '  board: running' || echo '  board: not running'
      for f in $STATE/*.json; do [ -f \"\$f\" ] || continue; pg=\$(sed -E 's/.*\"pgid\":([0-9]+).*/\\1/' \"\$f\")
        kill -0 -- -\$pg 2>/dev/null && st=running || st=gone; echo \"  \$(basename \"\$f\" .json): \$st (process group \$pg)\"; done"
    exit 0 ;;
  down)
    running || { echo "no stack container ($C)"; exit 0; }
    echo "[control_board] stopping the modules in $C"
    docker exec "$C" bash -c "pkill -INT -x control_board 2>/dev/null; sleep 1
      for pg in \$($GROUPS_SH); do kill -INT -- -\$pg 2>/dev/null; done
      for i in \$(seq 1 60); do alive=0; for pg in \$($GROUPS_SH); do kill -0 -- -\$pg 2>/dev/null && alive=1; done
        [ \$alive = 0 ] && break; sleep 0.2; done" || true
    docker rm -f "$C" >/dev/null
    echo "[control_board] stack container removed"
    exit 0 ;;
esac

case "$MAN" in
  /*) MPATH="$MAN" ;;   # absolute: must be visible in the container (mount it with UR_DOCKER_EXTRA)
  */*|*.yaml) MPATH="/work/unicorn-rs/$MAN" ;;
  *) MPATH="/work/unicorn-rs/ros/.install/share/unicorn_nodes/config/control_board/$MAN.yaml" ;;
esac
# The installed node is a link to a path inside the container; check the link itself.
[ -L ros/.install/lib/unicorn_nodes/control_board ] || { echo "control_board is not built: docker/run.sh ros/install.sh"; exit 1; }

EXTRA="-p car_name:=$(hostname)"
[ -n "$TOKEN" ] && EXTRA="$EXTRA -p token:=$TOKEN"
[ -n "$ONLY" ] && EXTRA="$EXTRA -p autostart_only:=$ONLY"
[ -n "$VARS" ] && EXTRA="$EXTRA -p vars:=$VARS"
BOARD_CMD="exec /work/unicorn-rs/ros/.install/lib/unicorn_nodes/control_board --ros-args \
    -p manifest:=$MPATH -p bind:=$BIND -p autostart:=$AUTO -p state_dir:=$STATE $EXTRA"
ENV_SETUP="source /opt/ros/jazzy/setup.bash; source ros/.msgs/install/setup.bash
  [ -f /opt/unicorn_drivers/install/setup.bash ] && source /opt/unicorn_drivers/install/setup.bash   # car image drivers
  export AMENT_PREFIX_PATH=/work/unicorn-rs/target/slam-ros/prefix:/work/unicorn-rs/ros/.install:\$AMENT_PREFIX_PATH"
DOCKER_ARGS=(--init --network host --ipc host --user "$(id -u):$(id -g)"
  -e HOME=/tmp -e CARGO_HOME=/work/unicorn-rs/ros/.cargo-home
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" -e ROS_DOMAIN_ID
  -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
  -e ROS_LOG_DIR=/tmp/roslog -v "$PROJECT:/work" -w /work/unicorn-rs)
# Extra docker arguments, e.g. a car's own ROS environment and devices:
#   UR_DOCKER_EXTRA="-v $HOME/miniforge3:$HOME/miniforge3 --device /dev/ttyACM1 -e CYCLONEDDS_URI=file://..."
eval "_EXTRA=(${UR_DOCKER_EXTRA:-})"   # shell quoting is kept: "--device-cgroup-rule=c 166:* rmw"
DOCKER_ARGS+=("${_EXTRA[@]}")

if [ "$BOOT" = 1 ]; then
  # Power-on setup: Docker starts this container at boot (unless-stopped); its main process keeps a
  # board running. A board that dies is restarted; the modules it started keep running and are adopted.
  docker rm -f "$C" >/dev/null 2>&1 || true
  docker run -d --name "$C" --restart unless-stopped "${DOCKER_ARGS[@]}" "$IMAGE" bash -c "$ENV_SETUP
    while true; do ( ${BOARD_CMD#exec } ); echo '[control_board] board exited; restarting in 3 s'; sleep 3; done" >/dev/null
  echo "[control_board] boot setup done: $C starts with Docker at every power-on (manifest $MAN, autostart ${ONLY:-manifest flags})"
  echo "[control_board] board http://${BIND/0.0.0.0/<this-host>}  ·  undo: ros/control_board.sh --down"
  exit 0
fi

if ! running; then
  docker rm -f "$C" >/dev/null 2>&1 || true
  echo "[control_board] starting the stack container $C (it stays until --down)"
  docker run -d --name "$C" "${DOCKER_ARGS[@]}" "$IMAGE" sleep infinity >/dev/null
fi
if docker exec "$C" pgrep -x control_board >/dev/null; then
  echo "[control_board] a board is already running in $C; open it in the browser, or stop it first"; exit 1
fi

echo "[control_board] http://${BIND/0.0.0.0/<this-host>}  (domain $ROS_DOMAIN_ID, manifest $MAN)"
echo "[control_board] Ctrl-C leaves the board; the stack keeps running (ros/control_board.sh --down stops it)"
BOARD="$ENV_SETUP
  $BOARD_CMD"
if [ -t 0 ] && [ -t 1 ]; then
  exec docker exec -it "$C" bash -c "$BOARD"     # Ctrl-C reaches the board through the terminal
fi
# Without a terminal, docker exec does not pass signals on: forward them ourselves.
docker exec "$C" bash -c "$BOARD" &
PID=$!
trap 'docker exec "$C" pkill -INT -x control_board 2>/dev/null || true' INT TERM
while kill -0 "$PID" 2>/dev/null; do wait "$PID" || true; done
