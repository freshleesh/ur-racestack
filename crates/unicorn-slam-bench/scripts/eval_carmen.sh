#!/usr/bin/env bash
# Mapping on the Freiburg/Radish CARMEN logs: unicorn-slam vs Cartographer C++ (stack
# mapping_2d.lua with use_imu_data=false/use_odometry=true: the logs have no IMU), Kümmerle
# relation errors. Appends JSON lines to $OUT.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); cd "$ROOT"
B=target/slam/release/slam-bench; R=target/slam-data; DS=${DS:-../slam_datasets/freiburg}
OUT=${OUT:-$R/results/carmen.jsonl}; mkdir -p "$(dirname "$OUT")"
# CONFIG: Cartographer lua (default: the stack config adapted); PROFILE: our options
# (stack | upstream, must match CONFIG); TIMING: none | sick (beam timing of the import);
# TAG: suffix for the system names; CPUS for Cartographer.
CONFIG=${CONFIG:-bench_mapping_noimu.lua}; PROFILE=${PROFILE:-stack}; TIMING=${TIMING:-none}; TAG=${TAG:-}; CPUS=${CPUS:-4}
DD=$R/carmen; [ "$TIMING" = sick ] && DD=$R/carmen_sick; DD=${DATADIR:-$DD}
B=${BIN:-target/slam-cal/release/slam-bench}
for n in ${LOGS:-intel aces fr079 mit-csail mit-killian}; do
  d=$DD/$n.usds
  SF=""; [ "$TIMING" = sick ] && SF=--sick-timing
  [ -f "$d" ] || $B import-carmen $SF --clf "$DS/$n.clf" --out "$d" > /dev/null
  if [ "${NO_OURS:-0}" != 1 ]; then
    s=$(date +%s.%N); st=$(UR_SLAM_PROFILE=$PROFILE $B run --data "$d" --mode mapping --out "$R/runs/carmen$TAG/$n.csv" --write-map); e=$(date +%s.%N)
    m=$($B eval-relations --relations "$DS/$n.relations" --traj "$R/runs/carmen$TAG/$n.csv")
    echo "{\"system\":\"unicorn-slam-mapping$TAG\",\"dataset\":\"$n\",\"wall_s\":$(echo "$e - $s" | bc),\"run\":$st,\"metrics\":$m}" >> "$OUT"
  fi
  if [ "${NO_CARTO:-0}" != 1 ]; then
    c=$R/carto_carmen$TAG/$n
    [ -f "$c/carto.pbstream" ] || CONFIG=$CONFIG crates/unicorn-slam-bench/baseline/run_cartographer.sh "$d" "$c" $CPUS > /dev/null 2>&1 || { echo "carto failed on $n" >&2; continue; }
    $B pbstream-traj --offset "$(python3 -c "import json;print(json.load(open('$c/bag.json')).get('time_offset', 1.7e9))")" --pbstream "$c/carto.pbstream" --out "$c/global.csv" > "$c/pb.json"
    m=$($B eval-relations --relations "$DS/$n.relations" --traj "$c/global.csv")
    echo "{\"system\":\"cartographer-global$TAG\",\"dataset\":\"$n\",\"run\":$(cat $c/timing.json),\"pb\":$(cat $c/pb.json),\"metrics\":$m}" >> "$OUT"
  fi
done
