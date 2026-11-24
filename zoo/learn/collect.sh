#!/usr/bin/env bash
# Imitation data from MAP on the training tracks (4 processes, nice).
set -euo pipefail
cd "$(dirname "$0")/../.."
ex=target/unicorn-zoo/release/examples/collect_il
out=zoo/learn/data
groups=(
  "f1tenth:Austin f1tenth:BrandsHatch f1tenth:Budapest f1tenth:Catalunya"
  "f1tenth:Hockenheim f1tenth:Melbourne f1tenth:Monza f1tenth:MoscowRaceway"
  "f1tenth:Nuerburgring f1tenth:Sakhir f1tenth:Sepang"
  "f1tenth:Shanghai f1tenth:Silverstone f1tenth:Sochi"
)
i=0
for g in "${groups[@]}"; do
  # shellcheck disable=SC2086
  nice -n 10 "$ex" "$out/il_$i.bin" map 0.05 3 $g > "$out/il_$i.log" 2>&1 &
  i=$((i+1))
done
wait
cat "$out"/il_*.log
