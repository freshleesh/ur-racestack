#!/usr/bin/env bash
# Inside the ur-cams container: both camera publishers, each restarted if it dies (depthai can segfault in its own
# close path when the OAK is unplugged while running). Logs in /cams/logs.
source /opt/ros/jazzy/setup.bash
mkdir -p /cams/logs
keep() {  # name, command...
  local n=$1; shift
  while true; do
    echo "[run_pubs] $(date +%T) start $n" >> /cams/logs/$n.log
    "$@" >> /cams/logs/$n.log 2>&1
    echo "[run_pubs] $(date +%T) $n exited ($?), restart in 3 s" >> /cams/logs/$n.log
    sleep 3
  done
}
keep oak python3 -u /cams/oak_pub.py ${OAK_ARGS:-} &
keep zed python3 -u /cams/zed_pub.py ${ZED_ARGS:-} &
wait
