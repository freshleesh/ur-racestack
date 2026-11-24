#!/usr/bin/env bash
# Stage-2 runs. Leaderboard seeds 0-9 (tuning used 1000-1004; see tune_stage2.sh).
# Threads: 4 episode + 4 rollout = 8.
set -euo pipefail
cd "$(dirname "$0")/.."
bin=target/unicorn-zoo/release/unicorn-bench
out=results/zoo/stage2
common=(--seeds 10 --seed-base 0 --threads 4 --rollout-threads 4)
U='unicorn'
Urec='unicorn:{"fixes":"recommended"}'
Uot='unicorn:{"ot_sectors":"all"}'
Uotrec='unicorn:{"ot_sectors":"all","fixes":"recommended"}'

# A. Leaderboard: every driver, five scenarios, four tracks (the stack only on stack maps).
nice -n 10 "$bin" "${common[@]}" --out "$out/leaderboard" \
  --drivers map,pp,stanley,mpc,mppi,mppi_st,ftg,disparity \
  --driver "$U" --driver "$Urec" --driver "$Uot" --driver "$Uotrec" \
  --driver 'unicorn:{"detector":"oracle"}' --driver 'unicorn:{"detector":"dbscan"}' \
  --scenarios tt,static,opp0.5,opp0.7,opp0.9 \
  --tracks f,map_test,f1tenth:Oschersleben,f1tenth:Montreal > "$out/leaderboard.log" 2>&1

# B. Detectors on identical trajectories: MPPI drives (it avoids obstacles from the scan
# and ignores the detector), so the three detectors see the same scans.
nice -n 10 "$bin" "${common[@]}" --out "$out/detection" --drivers "" \
  --driver 'mppi:{"detector":"abd_kf"}' --driver 'mppi:{"detector":"dbscan"}' --driver 'mppi:{"detector":"oracle"}' \
  --scenarios static,opp0.5,opp0.7 \
  --tracks f,map_test,f1tenth:Oschersleben,f1tenth:Montreal > "$out/detection.log" 2>&1

# C. Head-to-head, 3 laps, 4 m start gap, each pair from both orders.
nice -n 10 "$bin" "${common[@]}" --out "$out/h2h" --drivers mpc,mppi,disparity \
  --driver "$U" --driver "$Uotrec" --scenarios "" \
  --h2h "$U;$Uotrec;mpc;mppi;disparity" --tracks f,map_test > "$out/h2h.log" 2>&1
echo done
