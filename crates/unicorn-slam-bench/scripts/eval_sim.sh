#!/usr/bin/env bash
# Runs unicorn-slam (mode $MODE) and, unless NO_CARTO=1, Cartographer C++ (offline, the stack's
# mapping_2d.lua) on every dataset matching $GLOB; appends one JSON line per (system, dataset)
# to $OUT. Usage: MODE=local GLOB='target/slam-data/sim/*.usds' OUT=results.jsonl eval_sim.sh
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); cd "$ROOT"
B=target/slam/release/slam-bench; R=target/slam-data
MODE=${MODE:-local}; OUT=${OUT:-$R/results/eval.jsonl}; TAG=${TAG:-$MODE}
mkdir -p "$(dirname "$OUT")"
for d in ${GLOB:-$R/sim/*.usds}; do
  n=$(basename "$d" .usds)
  if [ "${NO_OURS:-0}" != 1 ]; then
    st=$($B run --data "$d" --mode "$MODE" --out "$R/runs/$TAG/$n.csv")
    m=$($B eval --data "$d" --traj "$R/runs/$TAG/$n.csv" --align)
    echo "{\"system\":\"unicorn-slam-$TAG\",\"dataset\":\"$n\",\"run\":$st,\"metrics\":$m}" >> "$OUT"
  fi
  if [ "${NO_CARTO:-0}" != 1 ]; then
    c=$R/carto/$n
    if [ ! -f "$c/carto.pbstream" ]; then crates/unicorn-slam-bench/baseline/run_cartographer.sh "$d" "$c" 4 > /dev/null 2>&1 || { echo "carto failed on $n" >&2; continue; }; fi
    $B pbstream-traj --offset "$(python3 -c "import json;print(json.load(open('$c/bag.json')).get('time_offset', 1.7e9))")" --pbstream "$c/carto.pbstream" --out "$c/global.csv" > "$c/pb.json"
    $B pbstream-traj --local --offset "$(python3 -c "import json;print(json.load(open('$c/bag.json')).get('time_offset', 1.7e9))")" --pbstream "$c/carto.pbstream" --out "$c/local.csv" > /dev/null
    for k in local global; do
      m=$($B eval --data "$d" --traj "$c/$k.csv" --align)
      echo "{\"system\":\"cartographer-$k\",\"dataset\":\"$n\",\"run\":$(cat $c/timing.json),\"pb\":$(cat $c/pb.json),\"metrics\":$m}" >> "$OUT"
    done
  fi
done
