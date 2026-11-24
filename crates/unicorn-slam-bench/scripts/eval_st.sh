#!/usr/bin/env bash
# Mapping, online trajectories: slam_toolbox (sync, packaged params, wheel odometry) vs
# unicorn-slam mapping (final config) per-scan online poses, aligned ATE. Appends to $OUT.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); cd "$ROOT"
B=${BIN:-target/slam-cal/release/slam-bench}; R=target/slam-data
OUT=${OUT:-$R/results/st.jsonl}; mkdir -p "$(dirname "$OUT")"
# VARIANT=default (packaged params) | racing (minimum_time_interval 0, travel 0.1 m / 0.1 rad,
# max_laser_range 30; everything else packaged).
VARIANT=${VARIANT:-default}
if [ "$VARIANT" = racing ]; then
  export ST_SED="s/minimum_time_interval:.*/minimum_time_interval: 0.0/;s/minimum_travel_distance:.*/minimum_travel_distance: 0.1/;s/minimum_travel_heading:.*/minimum_travel_heading: 0.1/;s/max_laser_range:.*/max_laser_range: 30.0/"
fi
for d in ${GLOB:-$R/sim/*_s[1-3].usds}; do
  n=$(basename "$d" .usds)
  s=$R/st/$n; [ "$VARIANT" != default ] && s=$R/st_$VARIANT/$n
  [ -f "$s/traj.csv" ] && [ "$(wc -l < "$s/traj.csv")" -gt 10 ] || crates/unicorn-slam-bench/baseline/run_slam_toolbox.sh "$d" "$s" 3 > /dev/null 2>&1 || { echo "st failed $n" >&2; continue; }
  echo "{\"system\":\"slam_toolbox-$VARIANT-online\",\"dataset\":\"$n\",\"run\":$(cat $s/timing.json),\"metrics\":$($B eval --data "$d" --traj "$s/traj.csv" --align)}" >> "$OUT"
  [ "${NO_OURS:-0}" = 1 ] && continue
  o=$R/runs/st_ours/$n; mkdir -p "$o"
  st=$(UR_SLAM_ODOM=1 UR_SLAM_ROT_PRIOR=prediction UR_SLAM_ONLINE_OUT=$o/online.csv $B run --data "$d" --mode mapping --out "$o/final.csv")
  echo "{\"system\":\"unicorn-slam-final-online\",\"dataset\":\"$n\",\"run\":$st,\"metrics\":$($B eval --data "$d" --traj "$o/online.csv" --align)}" >> "$OUT"
  echo "{\"system\":\"unicorn-slam-final-optimized\",\"dataset\":\"$n\",\"run\":$st,\"metrics\":$($B eval --data "$d" --traj "$o/final.csv" --align)}" >> "$OUT"
done
