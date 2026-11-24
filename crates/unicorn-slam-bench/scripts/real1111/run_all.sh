#!/usr/bin/env bash
# Runs one localization variant over every converted real 1111 run (examples/real_loc.rs).
# Usage: run_all.sh <variant> [parallel jobs]   (variants below; outputs in $OUT/<variant>/)
#   slam-loc        unicorn-slam on the frozen map, floor band masked (main)
#   pf              unicorn-pf (stack pf.yaml), floor band masked (main)
#   slam-loc-nomask / pf-nomask   same without the floor mask
#   pf-gyro         unicorn-pf, yaw rate from the MicroStrain gyro instead of /vesc/odom
#   slam-map        unicorn-slam SLAM without a prior map, floor band masked
#   slam-map-noodom same without wheel odometry (gyro + scans)
#   slam-loc-noodom unicorn-slam on the frozen map without wheel odometry (gyro + scans)
#   slam-loc-noodom-nomask  same without the floor mask
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$ROOT"
B=${BIN:-target/real-loc/release/examples/real_loc}
DATA=${DATA:-data/real_1111/usds}
OUT=${OUT:-data/real_1111/runs}
MAP=data/maps/kd_1111_v1_real/kd_1111_v1_real.yaml
V=$1; J=${2:-12}
case $V in
  slam-loc) ARGS="--method slam-loc --map $MAP --floor-mask" ;;
  pf) ARGS="--method pf --map $MAP --floor-mask" ;;
  slam-loc-nomask) ARGS="--method slam-loc --map $MAP" ;;
  pf-nomask) ARGS="--method pf --map $MAP" ;;
  pf-gyro) ARGS="--method pf --map $MAP --floor-mask --pf-yaw gyro" ;;
  slam-map) ARGS="--method slam-map --floor-mask" ;;
  slam-map-noodom) ARGS="--method slam-map --floor-mask --no-odom" ;;
  slam-loc-noodom) ARGS="--method slam-loc --map $MAP --floor-mask --no-odom" ;;
  slam-loc-noodom-nomask) ARGS="--method slam-loc --map $MAP --no-odom" ;;
  *) echo "unknown variant $V" >&2; exit 2 ;;
esac
mkdir -p "$OUT/$V"
ls "$DATA"/*.usds | xargs -P "$J" -I{} sh -c 'n=$(basename {} .usds); '"$B"' --data {} '"$ARGS"' --out '"$OUT/$V"'/$n > /dev/null 2> '"$OUT/$V"'/$n.err || echo "FAILED $n" >&2'
echo "done $V: $(ls "$OUT/$V"/*.csv 2>/dev/null | grep -vc online) csv"
