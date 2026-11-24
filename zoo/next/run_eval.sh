#!/bin/bash
# unicorn-next evaluation on held-out seeds (docs/next/RESULTS.md).
# Usage: zoo/next/run_eval.sh [batch...]   batches: solo dl gen h2h mu replays (default: all)
# Runs under nice with at most 12 threads (shared machine).
set -euo pipefail
cd "$(dirname "$0")/../.."
B=target/release/unicorn-bench
OUT=results/next
mkdir -p $OUT
T="--threads 10 --rollout-threads 2"
NEXT='next'
SAFE=( 'safe:{"inner":"map"}' 'safe:{"inner":"pp"}' 'safe:{"inner":"mpc_obs"}' 'safe:{"inner":"mppi"}' )
run() { local name=$1; shift; echo "== $name"; nice -n 10 $B "$@" --out $OUT/$name > $OUT/$name.log 2>&1 || { echo "FAILED $name"; tail -5 $OUT/$name.log; }; }
batches=${*:-solo dl gen h2h mu}
for b in $batches; do case $b in
  solo)  # stack maps: every baseline incl. the full stack, each also behind the safety filter
    run solo --drivers map,pp,mpc_obs,mppi,unicorn --driver "$NEXT" "${SAFE[@]/#/--driver=}" \
      --driver 'safe:{"inner":"unicorn"}' --driver 'next:{"filter":false}' \
      --scenarios tt,static,opp0.5,opp0.6,opp0.7 --tracks f,map_test --seeds 10 --seed-base 0 $T ;;
  dl)    # held-out downloaded tracks (centreline references)
    run dl --drivers map,pp,mpc_obs,mppi --driver "$NEXT" "${SAFE[@]/#/--driver=}" --driver 'next:{"filter":false}' \
      --scenarios tt,static,opp0.5,opp0.6,opp0.7 --tracks f1tenth:Oschersleben,f1tenth:Montreal --seeds 10 --seed-base 0 $T ;;
  gen)   # downloaded tracks with globalplan racelines, where the stack can run
    run gen --drivers mpc_obs,mppi,unicorn --driver 'unicorn:{"sector_scaling":0.7}' --driver "$NEXT" \
      --scenarios tt,static,opp0.5,opp0.7 --tracks gen:IMS,gen:Hockenheim --seeds 10 --seed-base 0 $T ;;
  h2h)
    run h2h --drivers mppi,mpc_obs,unicorn --driver "$NEXT" --scenarios "" --h2h "next;unicorn;mppi;mpc_obs" \
      --tracks f,map_test --seeds 10 --seed-base 0 $T ;;
  mu)    # friction sweep; drivers keep the nominal μ (not told)
    for mu in 0.5 0.7 1.0; do
      run mu$mu --drivers map,pp,mpc_obs,mppi,unicorn --driver "$NEXT" --driver 'next:{"filter":false}' \
        --scenarios tt --tracks f,map_test,f1tenth:Oschersleben --seeds 10 --seed-base 3000 --mu $mu $T
    done ;;
  # Phase 2: the final `next` (after the racecraft objective and the filter's deadlock
  # escape) on the same seeds; merged with the baselines of phase 1 by zoo/next/tables.py.
  solo_next)
    run solo_next --drivers "" --driver "$NEXT" --driver 'next:{"filter":false}' \
      --scenarios tt,static,opp0.5,opp0.6,opp0.7 --tracks f,map_test --seeds 10 --seed-base 0 $T ;;
  dl_next)
    run dl_next --drivers "" --driver "$NEXT" --driver 'next:{"filter":false}' \
      --scenarios tt,static,opp0.5,opp0.6,opp0.7 --tracks f1tenth:Oschersleben,f1tenth:Montreal --seeds 10 --seed-base 0 $T ;;
  gen_next)
    run gen_next --drivers "" --driver "$NEXT" \
      --scenarios tt,static,opp0.5,opp0.7 --tracks gen:IMS,gen:Hockenheim --seeds 10 --seed-base 0 $T ;;
  h2h_next)
    run h2h_next --drivers mppi,mpc_obs,unicorn --driver "$NEXT" --scenarios "" --h2h "next;unicorn;mppi;mpc_obs" \
      --tracks f,map_test --seeds 10 --seed-base 0 $T ;;
  mu_next)
    for mu in 0.5 0.7 1.0; do
      run mu${mu}_next --drivers "" --driver "$NEXT" --driver 'next:{"filter":false}' \
        --scenarios tt --tracks f,map_test,f1tenth:Oschersleben --seeds 10 --seed-base 3000 --mu $mu $T
    done ;;
  # Racecraft: near-equal-pace and defending opponents, and grid-start head-to-head.
  rc)
    run rc --drivers mppi,mpc_obs,unicorn --driver "$NEXT" \
      --scenarios opp0.85,opp0.9,opp0.95,def0.9,def0.95 --tracks f,map_test --seeds 10 --seed-base 0 $T ;;
  grid)
    run grid --drivers mppi,mpc_obs,unicorn --driver "$NEXT" --driver 'next:{"aggressiveness":0.6}' --scenarios "" \
      --h2h 'next;next:{"aggressiveness":0.6};unicorn;mppi;mpc_obs' --h2h-start grid --h2h-gap 0.8 \
      --tracks f,map_test --seeds 10 --seed-base 0 $T ;;
esac; done
