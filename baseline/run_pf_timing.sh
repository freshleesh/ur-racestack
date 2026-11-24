#!/usr/bin/env bash
# Timing runs for docs/reports/unicorn-pf.md: run_pf_timing.sh DATA.bin WORKDIR [FRAMES]
# Same dataset both sides, pinned with taskset to physical cores 8-15 (siblings 24-31 not used).
set -u
D=$1; W=$2; F=${3:-400}; cd "$(dirname "$0")/.."
E=target/unicorn-pf/release/examples/pf_eval; PY="baseline/.env/bin/python -W ignore"
mkdir -p "$W"
rust() { # threads cpus n rep trig
  taskset -c "$2" $E run --data "$D" --seed 1 --particles "$3" --threads "$1" --frames "$F" --trig "$5" --out "$W/rust_t$1_$5_n$3_r$4.json"
}
py() { taskset -c 8 $PY baseline/eval_pf_localization.py --data "$D" --seed 1 --particles "$1" --frames "$F" --out "$W/python_n$1_r$2.json"; }
for r in 1 2 3; do
  for n in 1000 2000 2500 3000 3500 4000; do py $n $r; rust 1 8 $n $r table; rust 1 8 $n $r exact; done
  rust 2 8-9 2000 $r table; rust 4 8-11 2000 $r table; rust 8 8-15 2000 $r table
  for n in 5000 6000 7000 8000; do rust 2 8-9 $n $r table; done
  for n in 10000 12000 14000 16000; do rust 4 8-11 $n $r table; done
  for n in 20000 24000 28000 32000; do rust 8 8-15 $n $r table; done
done
echo done
