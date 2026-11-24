#!/usr/bin/env bash
# Sim-realism variant (RESULTS §2.1): textured walls (texture-map) vs the smooth simulator maps,
# same seeds (6-10), v0.8. Local SLAM (stack vs final), mapping (Cartographer vs ours, stack
# config), localization (ours final/stack, unicorn-pf) on the textured map.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); cd "$ROOT"
B=${BIN:-target/slam-cal/release/slam-bench}; R=target/slam-data; OUT=${OUT:-$R/results/rough.jsonl}
emit() { echo "{\"variant\":\"$VARIANT\",\"system\":\"$1\",\"dataset\":\"$2\",\"run\":$3,\"metrics\":$($B eval --data "$4" --traj "$5" $6)}" >> "$OUT"; }
# VARIANT=rough (textured maps, sim_rough) | smooth (the simulator maps, sim_val v0.8 seeds 6-10).
VARIANT=${VARIANT:-rough}
if [ "$VARIANT" = smooth ]; then GLOBV="$R/sim_val/*_v0.8_s*.usds"; else GLOBV="$R/sim_rough/*.usds"; fi
for d in $GLOBV; do
  n=$(basename "$d" .usds); tr=${n%%_v*}; o=$R/runs/$VARIANT/$n; mkdir -p "$o"
  Y=$R/maps_rough/$tr/${tr}_rough.yaml; [ "$VARIANT" = smooth ] && Y=../unicorn-racing-stack/stack_master/maps/$tr/$tr.yaml
  st=$($B run --data "$d" --mode local --out "$o/local_stack.csv"); emit local-stack "$n" "$st" "$d" "$o/local_stack.csv" ""
  st=$(UR_SLAM_ODOM=1 UR_SLAM_ROT_PRIOR=prediction $B run --data "$d" --mode local --out "$o/local_final.csv"); emit local-final "$n" "$st" "$d" "$o/local_final.csv" ""
  st=$($B run --data "$d" --mode mapping --out "$o/map_ours_stack.csv"); emit mapping-ours-stack "$n" "$st" "$d" "$o/map_ours_stack.csv" --align
  c=$R/carto_$VARIANT/$n
  [ -f "$c/carto.pbstream" ] || crates/unicorn-slam-bench/baseline/run_cartographer.sh "$d" "$c" 3 > /dev/null 2>&1 || true
  if [ -f "$c/carto.pbstream" ]; then
    $B pbstream-traj --pbstream "$c/carto.pbstream" --out "$c/global.csv" > /dev/null
    $B pbstream-traj --local --pbstream "$c/carto.pbstream" --out "$c/local.csv" > /dev/null
    emit mapping-cartographer-stack "$n" "$(cat $c/timing.json)" "$d" "$c/global.csv" --align
    emit local-cartographer-stack "$n" "$(cat $c/timing.json)" "$d" "$c/local.csv" --align
  fi
  st=$($B run --data "$d" --mode localization --map "$Y" --out "$o/loc_stack.csv"); emit loc-ours-stack "$n" "$st" "$d" "$o/loc_stack.csv" ""
  st=$(UR_SLAM_ODOM=1 UR_SLAM_ROT_PRIOR=prediction UR_SLAM_RELOC=1 $B run --data "$d" --mode localization --map "$Y" --out "$o/loc_final.csv"); emit loc-ours-final "$n" "$st" "$d" "$o/loc_final.csv" ""
  st=$($B run --data "$d" --mode pf --map "$Y" --out "$o/pf.csv"); emit loc-unicorn-pf "$n" "$st" "$d" "$o/pf.csv" ""
done
