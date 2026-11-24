#!/usr/bin/env bash
# Watch the Rust stack race: RViz2 and/or UR Pitwall.
#
# Starts the Rust stack (race_sim.launch.xml, engaged by run_scenario.py) in unicorn-rust:jazzy.
# RViz2 runs with the original stack's pitwall.rviz in unicorn-baseline:jazzy (the only image with
# RViz2). With --pitwall, the stack also runs pitwall_bridge (TCP server on 0.0.0.0:7400, records
# the stream on the "car" side to /tmp/claude-view/pitwall_car.urtel) and UR Pitwall
# (pitwall/ur-pitwall) runs natively on the host and connects to it. Host networking throughout.
#
# Usage: ros/view_race.sh [scenario] [duration_s] [--pitwall] [--no-rviz] [--commands]
#                         [--record FILE] [--no-viewer]
#   scenario: timetrial (default) | opponent (0.7) | overtake (0.5) | pass05 | pass06 | fixes
#   duration: default 600 for timetrial, 180 for the opponent scenarios. A pass needs time:
#             the stack observes the opponent for about a lap first, and at 0.6 the pass comes
#             in lap 3, about 95 s into the run (plus 20 s startup).
#   --pitwall   launch pitwall_bridge and the UR Pitwall window
#   --no-rviz   do not start RViz (then the script waits for the run or the pitwall window)
#   --commands  allow the guarded initial-pose command (token $PITWALL_TOKEN, default
#               "unicorn-demo"); the viewer gets the same token
#   --record F  headless: record the pitwall stream to F (.urtel) instead of a window
#   --no-viewer start the bridge but no viewer (connect from another machine: --connect <ip>)
#   --respawn   demo only: respawn the ego on the raceline after a wall crash (sim param
#               respawn_after_wall_crash; benchmarks keep the original stuck-at-the-wall)
#   --demo      = --pitwall --commands --no-rviz --respawn, default duration 3600 s
#   --driver D  stack (default) | next | next+delay_id=false | any zoo driver: runs ros zoo_driver with that
#               driver instead of the stack's perception, state machine, planners, controller
# Env: PITWALL_ARGS extra viewer options (e.g. --follow), PITWALL_HOST address the viewer
#      connects to (default 127.0.0.1; use the LAN IP to test "by IP").
# Stop with Ctrl-C (or SIGTERM to this script); every container and viewer started here is
# removed. Closing the viewer window does not stop the race; restart it with
#   target/unicorn-zoo/release/ur-pitwall --connect 127.0.0.1:7400 --token unicorn-demo
set -euo pipefail
cd "$(dirname "$0")/.."
SCEN=timetrial; DUR=""; PITWALL=0; RVIZ=1; RECORD=""; COMMANDS=0; VIEWER=1; RESPAWN=0; DEMO=0; DRIVER=stack
POS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --pitwall) PITWALL=1 ;;
    --no-rviz) RVIZ=0 ;;
    --record) RECORD="$2"; PITWALL=1; shift ;;
    --commands) COMMANDS=1; PITWALL=1 ;;
    --no-viewer) VIEWER=0; PITWALL=1 ;;
    --respawn) RESPAWN=1 ;;
    --driver) DRIVER="$2"; shift ;;
    --demo) PITWALL=1; COMMANDS=1; RVIZ=0; RESPAWN=1; DEMO=1 ;;
    -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
    *) POS+=("$1") ;;
  esac
  shift
done
[ ${#POS[@]} -ge 1 ] && SCEN="${POS[0]}"
[ ${#POS[@]} -ge 2 ] && DUR="${POS[1]}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}"   # separate from benchmarks (77)
PROJECT="$(cd .. && pwd)"
OUT=/tmp/claude-view; mkdir -p "$OUT"

opp() { echo "--startup 20 --spawn-s 25 --opp-mode manual --opp-scale $1 --map f_ot"; }
[ "$DEMO" = 1 ] && : "${DUR:=3600}"
case "$SCEN" in
  timetrial) LARGS=(map:=f mux:=simple_mux_node); SARGS=(); : "${DUR:=600}" ;;
  opponent)  LARGS=(map:=f_ot mux:=simple_mux_node); read -ra SARGS <<< "$(opp 0.7)"; : "${DUR:=180}" ;;
  overtake|pass05) LARGS=(map:=f_ot mux:=simple_mux_node); read -ra SARGS <<< "$(opp 0.5)"; : "${DUR:=180}" ;;
  pass06)    LARGS=(map:=f_ot mux:=simple_mux_node); read -ra SARGS <<< "$(opp 0.6)"; : "${DUR:=180}" ;;
  fixes)     LARGS=(map:=f_ot mux:=simple_mux_node fixes:=recommended); read -ra SARGS <<< "$(opp 0.7)"; : "${DUR:=180}" ;;
  *) echo "unknown scenario $SCEN"; exit 2 ;;
esac
TOKEN="${PITWALL_TOKEN:-unicorn-demo}"
[ "$RESPAWN" = 1 ] && LARGS+=(respawn_after_wall_crash:=true)
[ "$DRIVER" != stack ] && LARGS+=(use_zoo_driver:=true "zoo_driver:=$DRIVER")
if [ "$PITWALL" = 1 ]; then
  LARGS+=(pitwall:=true pitwall_record:=/out/pitwall_car.urtel)
  # PITWALL_SCAN_HZ / PITWALL_SCAN_BEAMS: also record the scan (diagnostics; off by default).
  [ -n "${PITWALL_SCAN_HZ:-}" ] && LARGS+=("pitwall_scan_hz:=$PITWALL_SCAN_HZ" "pitwall_scan_beams:=${PITWALL_SCAN_BEAMS:-180}")
  [ "$COMMANDS" = 1 ] && LARGS+=(pitwall_commands:=initial_pose "pitwall_token:=$TOKEN")
fi
PHOST="${PITWALL_HOST:-127.0.0.1}"

PITWALL_BIN=target/unicorn-zoo/release/ur-pitwall
if [ "$PITWALL" = 1 ] && [ ! -x "$PITWALL_BIN" ]; then
  echo "[view] building ur-pitwall"
  # ur-pitwall lives in the pitwall/ submodule (its own cargo workspace); same target dir as before.
  (cd pitwall && CARGO_TARGET_DIR=../target/unicorn-zoo ~/.cargo/bin/cargo build --release -p ur-pitwall)
fi

RVIZ_CFG=/work/unicorn-racing-stack/stack_master/config/pitwall.rviz
APP_PID=""
cleanup() {
  [ -n "$APP_PID" ] && kill "$APP_PID" 2>/dev/null || true
  docker rm -f ur-view-stack ur-view-rviz >/dev/null 2>&1 || true
}
# Clean up exactly once (on exit; a signal just exits), so a stopped script cannot remove
# the containers of a script started right after it.
trap cleanup EXIT
trap 'exit 130' INT TERM
cleanup

# The viewer connects (and reconnects) by itself, so it can start before the stack.
if [ "$PITWALL" = 1 ] && [ "$VIEWER" = 1 ]; then
  if [ -n "$RECORD" ]; then
    "$PITWALL_BIN" record --connect "$PHOST:7400" --out "$RECORD" --seconds "$((DUR + 30))" & APP_PID=$!
    echo "[view] recording the pitwall stream from $PHOST:7400 to $RECORD"
  else
    # shellcheck disable=SC2086
    "$PITWALL_BIN" --connect "$PHOST:7400" --token "$TOKEN" --record "$OUT/pitwall_viewer.urtel" ${PITWALL_ARGS:-} & APP_PID=$!
    echo "[view] UR Pitwall connecting to $PHOST:7400 (stream also saved to $OUT/pitwall_viewer.urtel)"
  fi
fi

echo "[view] stack: $SCEN (${LARGS[*]}) for ${DUR}s, domain $ROS_DOMAIN_ID"
docker run -d --name ur-view-stack --init --network host --ipc host --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID -e ROS_LOG_DIR=/tmp/roslog \
  -v "$PROJECT:/work" -v "$OUT:/out" -w /work/unicorn-rs unicorn-rust:jazzy bash -c '
    source /opt/ros/jazzy/setup.bash; source ros/.msgs/install/setup.bash
    export AMENT_PREFIX_PATH=/work/unicorn-rs/ros/.install:$AMENT_PREFIX_PATH
    exec python3 ros/run_scenario.py --duration '"$DUR"' --out /out/view.json --log /out/launch.log \
      --args '"${LARGS[*]}"' '"${SARGS[*]}" >/dev/null

if [ "$RVIZ" = 1 ]; then
  echo "[view] rviz2 (close the window to stop)"
  XA="${XAUTHORITY:-$HOME/.Xauthority}"
  docker run --name ur-view-rviz --init --network host --ipc host --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e DISPLAY="$DISPLAY" -e XAUTHORITY=/tmp/.Xauthority -e QT_X11_NO_MITSHM=1 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID -e LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-0}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$XA:/tmp/.Xauthority:ro" -v "$PROJECT:/work:ro" \
    unicorn-baseline:jazzy bash -c "source /opt/ros/jazzy/setup.bash; exec rviz2 -d $RVIZ_CFG" \
    2>&1 | grep -v -E "^\[(WARN|INFO)\].*(Message Filter|tf2|Lookup)" || true
else
  # Runs until the stack's duration ends (or SIGTERM / Ctrl-C). Closing the UR Pitwall
  # window does not stop the race: a new viewer reconnects (ur-pitwall --connect HOST:7400).
  [ -n "$APP_PID" ] && [ -z "$RECORD" ] && echo "[view] stop: Ctrl-C here, or kill this script (pid $$)"
  # Background + wait, so a SIGTERM runs the cleanup trap at once.
  docker wait ur-view-stack >/dev/null & wait $! || true
  [ -n "$APP_PID" ] && { sleep 2; kill "$APP_PID" 2>/dev/null || true; wait "$APP_PID" 2>/dev/null || true; }
fi
echo "[view] results: $OUT/view.json, launch log: $OUT/launch.log"
[ "$PITWALL" = 1 ] && echo "[view] car-side recording: $OUT/pitwall_car.urtel (replay: $PITWALL_BIN $OUT/pitwall_car.urtel)"
