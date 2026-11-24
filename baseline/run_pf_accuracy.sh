#!/usr/bin/env bash
# Accuracy runs for docs/reports/unicorn-pf.md: usage run_pf_accuracy.sh WORKDIR [SEEDS]
# Same dataset per seed on both sides; the filters' own random streams differ.
set -u
W=$1; SEEDS=${2:-10}; cd "$(dirname "$0")/.."
E=target/unicorn-pf/release/examples/pf_eval; PY="baseline/.env/bin/python -W ignore"
mkdir -p "$W"
jobs_max=8
limit() { while [ "$(jobs -rp | wc -l)" -ge "$jobs_max" ]; do wait -n; done; }
for s in $(seq 1 "$SEEDS"); do
  [ -f "$W/d$s.bin" ] || $E gen --seed "$s" --duration 60 --out "$W/d$s.bin"
done
for s in $(seq 1 "$SEEDS"); do
  limit; $E run --data "$W/d$s.bin" --seed "$((s+100))" --particles 2000 --trig table --out "$W/rust_table_$s.json" &
  limit; $E run --data "$W/d$s.bin" --seed "$((s+100))" --particles 2000 --trig exact --out "$W/rust_exact_$s.json" &
  limit; $PY baseline/eval_pf_localization.py --data "$W/d$s.bin" --seed "$((s+100))" --particles 2000 --out "$W/python_$s.json" &
  limit; $E run --data "$W/d$s.bin" --seed "$((s+200))" --particles 2000 --init global --out "$W/rust_global_$s.json" &
  limit; $PY baseline/eval_pf_localization.py --data "$W/d$s.bin" --seed "$((s+200))" --particles 2000 --init global --out "$W/python_global_$s.json" &
  limit; $E closed --seed "$s" --duration 60 --particles 2000 --out "$W/rust_closed_$s.json" >/dev/null &
  limit; $PY baseline/eval_pf_closed_loop.py --seed "$s" --duration 60 --particles 2000 --out "$W/python_closed_$s.json" >/dev/null &
done
wait
for n in 8000 24000; do for s in $(seq 1 "$SEEDS"); do
  limit; $E run --data "$W/d$s.bin" --seed "$((s+100))" --particles "$n" --out "$W/rust_n${n}_$s.json" &
done; wait; done
# Global initialization, three more filter seeds per dataset.
for s in $(seq 1 "$SEEDS"); do for k in 1 2 3; do
  seed=$((1000+s*10+k))
  limit; $E run --data "$W/d$s.bin" --seed "$seed" --particles 2000 --init global --out "$W/gm_rust_${s}_$k.json" &
  limit; $PY baseline/eval_pf_localization.py --data "$W/d$s.bin" --seed "$seed" --particles 2000 --init global --out "$W/gm_python_${s}_$k.json" &
done; done
wait
echo done
