#!/bin/bash
# Real-car stress suite ("rcs"): one batch per perturbation cell, same knobs everywhere.
# Usage: [BASELINES=unicorn,mppi] [ONLY="cell ..."] zoo/next/run_rcs.sh BIN OUT [SEEDS] [SEEDBASE]
set -u
BIN=$1; OUT=$2; SEEDS=${3:-10}; SB=${4:-6000}
cd "$(dirname "$0")/../.."
mkdir -p "$OUT"
ALL="pose_noise=0.05,yaw_noise_deg=1,jump=0.15,jump_rate=0.1,pose_lag_ms=40,steer_offset_deg=2,steer_rate=0.5,speed_lag_ms=150,dropout=0.05,false_returns=0.01,scan_hz=10"
CELLS=(
  "nominal|"
  "pose_noise|--rcs pose_noise=0.05,yaw_noise_deg=1"
  "pose_jump|--rcs jump=0.15,jump_rate=0.1"
  "pose_lag|--rcs pose_lag_ms=40"
  "delay_jitter|--cmd-delay-ms 40 --cmd-delay-jitter-ms 40"
  "skew|--scan-skew-ms 50"
  "mu_m30|--mu 0.734"
  "mu_p30|--mu 1.364"
  "steer_off|--rcs steer_offset_deg=2"
  "servo_rate|--rcs steer_rate=0.5"
  "motor_lag|--rcs speed_lag_ms=150"
  "lidar|--rcs dropout=0.05,false_returns=0.01"
  "det10hz|--rcs scan_hz=10"
  "combined|--rcs $ALL --cmd-delay-ms 40 --cmd-delay-jitter-ms 40 --scan-skew-ms 50 --mu 0.734"
)
for c in "${CELLS[@]}"; do
  name=${c%%|*}; args=${c#*|}
  # ONLY="a b": run only these cells.
  if [ -n "${ONLY-}" ] && [[ " $ONLY " != *" $name "* ]]; then continue; fi
  [ -f "$OUT/$name/records.jsonl" ] && continue
  rm -rf "$OUT/$name"
  eval nice -n 10 "$BIN" --drivers "'${BASELINES-unicorn,mppi}'" --driver next --scenarios tt,opp0.6,static --tracks f,map_test \
    --seeds "$SEEDS" --seed-base "$SB" $args --threads 9 --rollout-threads 1 --out "$OUT/$name" > "$OUT/$name.log" 2>&1 || echo "FAIL $name"
done
echo RCS_DONE
