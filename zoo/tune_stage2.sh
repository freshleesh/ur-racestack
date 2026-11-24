#!/usr/bin/env bash
# Stage-2 tuning sweep. Tuning data is disjoint from the leaderboard:
#   tuning:      seeds 1000-1004 on f, map_test, f1tenth:Spielberg
#   leaderboard: seeds 0-9 on f, map_test, f1tenth:Oschersleben, f1tenth:Montreal
# Usage: zoo/tune_stage2.sh <round> [extra unicorn-bench args]
set -euo pipefail
cd "$(dirname "$0")/.."
round="${1:?round name}"; shift || true
bin=target/unicorn-zoo/release/unicorn-bench
exec nice -n 10 "$bin" --seeds 5 --seed-base 1000 --scenarios tt,static \
  --tracks f,map_test,f1tenth:Spielberg --threads 4 --rollout-threads 4 \
  --drivers "" --out "results/zoo/stage2/tuning/$round" "$@"
