#!/usr/bin/env bash
# Runs the ORIGINAL stack particle filter (stack_pf.py) over all 38 runs, 4 at a time, each process pinned
# to one of the cores 28-31 at nice 19 (the machine is shared with a real-time simulation).
# Usage: run_pf_all.sh <out-name> <seed> [extra stack_pf.py args]
#   out: data/real_1111/phase2_stack/pf/<out-name>/<run>.npz|json|log
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$ROOT"
NAME=$1; SEED=$2; shift 2
S=crates/unicorn-slam-bench/scripts/real1111_stack
PY=baseline/.env/bin/python
OUT=data/real_1111/phase2_stack/pf/$NAME
mkdir -p "$OUT"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
RUNS=$(ls data/real_1111/phase2_stack/inputs/*.carto.bin | xargs -n1 basename | sed 's/.carto.bin//')
i=0
for core in 28 29 30 31; do
  (
    j=0
    for r in $RUNS; do
      if [ $((j % 4)) -eq $i ]; then
        taskset -c $core nice -n 19 $PY -B $S/stack_pf.py --run "$r" --seed "$SEED" --out "$OUT" "$@" > "$OUT/$r.log" 2>&1 || echo "FAILED $r" >&2
      fi
      j=$((j + 1))
    done
  ) &
  i=$((i + 1))
done
wait
echo "done $NAME: $(ls "$OUT"/*.npz | wc -l) runs"
