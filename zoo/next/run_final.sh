#!/bin/bash
# Final-build evaluation (after the improvement rounds): the same batches as the checkpoint,
# with defender v2 and grid v2, into results/next/final/. Usage: zoo/next/run_final.sh BIN
set -u
B=$1
cd "$(dirname "$0")/../.."
OUT=results/next/final
mkdir -p $OUT
T="--threads 8 --rollout-threads 2"
run() { local name=$1; shift; echo "== $name"; nice -n 10 $B "$@" --out $OUT/$name > $OUT/$name.log 2>&1 || echo "FAILED $name"; }
run solo --drivers "" --driver next --driver 'next:{"filter":false}' --scenarios tt,static,opp0.5,opp0.6,opp0.7 --tracks f,map_test --seeds 10 --seed-base 0 $T
run dl --drivers "" --driver next --driver 'next:{"filter":false}' --scenarios tt,static,opp0.5,opp0.6,opp0.7 --tracks f1tenth:Oschersleben,f1tenth:Montreal --seeds 10 --seed-base 0 $T
run gen --drivers "" --driver next --scenarios tt,static,opp0.5,opp0.7 --tracks gen:IMS,gen:Hockenheim --seeds 10 --seed-base 0 $T
for mu in 0.5 0.7 1.0; do
  run mu$mu --drivers "" --driver next --driver 'next:{"filter":false}' --scenarios tt --tracks f,map_test,f1tenth:Oschersleben --seeds 10 --seed-base 3000 --mu $mu $T
done
run rc --drivers mppi,mpc_obs,unicorn --driver next --scenarios opp0.85,opp0.9,opp0.95,def0.9,def0.95 --tracks f,map_test --seeds 10 --seed-base 0 $T
run h2h --drivers mppi,mpc_obs,unicorn --driver next --scenarios "" --h2h "next;unicorn;mppi;mpc_obs" --tracks f,map_test --seeds 10 --seed-base 0 $T
run grid --drivers mppi,mpc_obs,unicorn --driver next --scenarios "" --h2h "next;unicorn;mppi;mpc_obs" --h2h-start grid --h2h-gap 0.8 --tracks f,map_test --seeds 10 --seed-base 0 $T
echo FINAL_DONE
