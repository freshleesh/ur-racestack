#!/usr/bin/env bash
# Phase 2 (results 2026-11-14-real-car-config): runs one unicorn-slam localization variant over
# every converted real 1111 run (examples/real_loc.rs). The wheel odometry comes from
# make_odom.py (data/real_1111/odom/<gains>/<run>.csv) where a variant names one.
# Usage: run_phase2.sh <variant> [parallel jobs] [extra real_loc args...]
#   (outputs in $OUT/<variant>/<run>.csv|json|reloc.csv; extra args are appended, e.g. a
#   relocalization score: run_phase2.sh C-r0.45 14 --reloc-min-score 0.45 needs a base below)
# Variants (all: frozen map, floor band masked, gyro, rotation prior at the prediction,
# two-step relocalization, synchronous graph; as phase 1's slam-loc):
#   A          gyro + scans, no wheel odometry (= phase 1 slam-loc-noodom)
#   default-csv  wheel odometry recomputed with the car's vesc.yaml gains (= recorded /vesc/odom up
#              to its float rounding; measures how much a 1e-6 m input change moves the results)
#   B          wheel odometry with the identified gains + steering actuator (vesc.yaml fixed), fed
#              as the stack feeds /vesc/odom (pose)
#   B-nodelay  same without the steering delay/lag
#   C0         identified wheel speed only (heading from the gyro), no slip gate
#   C          C0 + slip gate (defaults of real_loc: 0.5 m/s, mu*g of the tire set, 0.5 s hold,
#              0.1 s window)
#   A-E / C-E  A / C + velocity carried across relocalization restarts + starting velocity from
#              the identified wheel speed at the first scan
#   C-E-uncal  C-E with the car's vesc.yaml speed gain (uncalibrated wheel speed: what happens if
#              the tire set's gain is not set)
# Any variant name with a suffix after a '+' runs the base variant with the extra args, e.g.
#   run_phase2.sh 'C+r0.45' 14 --reloc-min-score 0.45
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$ROOT"
B=${BIN:-target/real-loc/release/examples/real_loc}
DATA=${DATA:-data/real_1111/usds}
OUT=${OUT:-data/real_1111/runs}
ODOM=data/real_1111/odom
MAP=data/maps/kd_1111_v1_real/kd_1111_v1_real.yaml
V=$1; J=${2:-12}; shift $(( $# >= 2 ? 2 : 1 )); EXTRA="$*"
BASE=${V%%+*}
COMMON="--method slam-loc --map $MAP --floor-mask"
case $BASE in
  A) ARGS="$COMMON --no-odom" ;;
  default-csv) ARGS="$COMMON --odom-csv $ODOM/vesc_yaml/RUN.csv" ;;
  B) ARGS="$COMMON --odom-csv $ODOM/sysid/RUN.csv" ;;
  B-nodelay) ARGS="$COMMON --odom-csv $ODOM/sysid_nodelay/RUN.csv" ;;
  C0) ARGS="$COMMON --odom-csv $ODOM/sysid/RUN.csv --odom-speed-only" ;;
  C) ARGS="$COMMON --odom-csv $ODOM/sysid/RUN.csv --odom-speed-only --slip-gate" ;;
  A-E) ARGS="$COMMON --no-odom --odom-csv $ODOM/sysid/RUN.csv --carry-velocity --init-velocity wheel" ;;
  C-E) ARGS="$COMMON --odom-csv $ODOM/sysid/RUN.csv --odom-speed-only --slip-gate --carry-velocity --init-velocity wheel" ;;
  C-E-uncal) ARGS="$COMMON --odom-csv $ODOM/vesc_yaml/RUN.csv --odom-speed-only --slip-gate --carry-velocity --init-velocity wheel" ;;
  *) echo "unknown variant $BASE" >&2; exit 2 ;;
esac
mkdir -p "$OUT/$V"
printf '%s\n' "$ARGS $EXTRA" > "$OUT/$V/ARGS"
ls "$DATA"/*.usds | xargs -P "$J" -I{} sh -c 'n=$(basename {} .usds); a=$(echo "'"$ARGS $EXTRA"'" | sed "s/RUN/$n/g"); '"$B"' --data {} $a --out '"$OUT/$V"'/$n > /dev/null 2> '"$OUT/$V"'/$n.err || echo "FAILED $n" >&2'
echo "done $V: $(ls "$OUT/$V"/*.csv 2>/dev/null | grep -vc -e online -e reloc) csv"
