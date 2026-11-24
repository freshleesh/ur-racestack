#!/usr/bin/env bash
# PF accuracy per fix flag: run_pf_fix_eval.sh WORKDIR. WORKDIR holds d1..d10.bin from
# baseline/run_pf_accuracy.sh. Each dataset runs with the same three filter seeds on every setting.
set -u
W=$1; cd "$(dirname "$0")/.."
E=$W/pf_eval_fix; cp target/unicorn-pf/release/examples/pf_eval "$E"
jobs_max=${2:-10}
limit() { while [ "$(jobs -rp | wc -l)" -ge "$jobs_max" ]; do wait -n; done; }
mkdir -p "$W/fix"
for cfg in off fix_pf_nan_as_max fix_pf_covariance fix_pf_circular_mean fix_pf_laser_velocity all; do
  fix=$cfg; [ "$cfg" = off ] && fix=""
  for s in $(seq 1 10); do for k in 100 300 400; do
    limit; $E run --data "$W/d$s.bin" --seed $((s+k)) --particles 2000 --fix "$fix" --out "$W/fix/${cfg}_${s}_${k}.json" &
  done; done
  for s in $(seq 1 10); do
    limit; $E run --data "$W/d$s.bin" --seed $((s+200)) --particles 2000 --init global --fix "$fix" --out "$W/fix/global_${cfg}_${s}.json" &
    limit; $E closed --seed "$s" --duration 60 --particles 2000 --fix "$fix" --out "$W/fix/closed_${cfg}_${s}.json" > /dev/null &
  done
done
wait; echo done
