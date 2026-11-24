#!/usr/bin/env bash
# A/B runner for phase-7 experiments: for each "tag=ENV=VAL,ENV=VAL" config, runs MODE on every
# dataset in GLOB and appends {system: tag, dataset, run, metrics} lines to OUT. ALIGN=1 aligns.
# Usage: MODE=local GLOB='...' OUT=x.jsonl ab.sh 'base=' 'rotpred=UR_SLAM_ROT_PRIOR=prediction'
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); cd "$ROOT"
B=${BIN:-target/slam/release/slam-bench}; R=target/slam-data
MODE=${MODE:-local}; OUT=${OUT:-$R/results/ab.jsonl}; MAPARG=${MAP:+--map $MAP}
AL=""; [ "${ALIGN:-0}" = 1 ] && AL=--align
for d in ${GLOB:-$R/sim/*.usds}; do
  n=$(basename "$d" .usds)
  for cfg in "$@"; do
    tag=${cfg%%=*}; envs=${cfg#*=}
    o=$R/runs/ab/$tag/$n.csv
    st=$(env $(echo "$envs" | tr ',' ' ') $B run --data "$d" --mode "$MODE" $MAPARG --out "$o")
    echo "{\"system\":\"$tag\",\"dataset\":\"$n\",\"run\":$st,\"metrics\":$($B eval --data "$d" --traj "$o" $AL)}" >> "$OUT"
  done
done
