#!/usr/bin/env bash
# Phase 2 (2026-11-14-real-car-config): every table and figure from the runs of run_phase2.sh.
# Usage: evaluate_phase2.sh <out dir> <sweep base variant, e.g. C-E>
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$ROOT"
[ -f crates/unicorn-slam-bench/scripts/paths.local.env ] && set -a && . crates/unicorn-slam-bench/scripts/paths.local.env && set +a
S=crates/unicorn-slam-bench/scripts/real1111
PY=${PY:-python3}
export PYTHONDONTWRITEBYTECODE=1
OUTD=$1; BEST=${2:-C-E}
RUNS=data/real_1111/runs
mkdir -p "$OUTD"
SWEEP="$BEST+r0.35 $BEST+r0.40 $BEST+r0.45 $BEST+r0.50 $BEST+r0.60"
KID="$BEST+kid+r0.35 $BEST+kid+r0.40 $BEST+kid+r0.45 $BEST+kid+r0.50 $BEST+kid+r0.60"
SENS="$BEST+v0.3 $BEST+v1.0 $BEST+h0.25 $BEST+h1.0 $BEST+a3.76 $BEST+stamp C-E-uncal A+stamp A+jit $BEST+jit"
ASWEEP="A-E+r0.35 A-E+r0.40 A-E+r0.45 A-E+r0.50 A-E+r0.60"
NOE="C+r0.45 A+r0.45"
MAIN="A default-csv B B-nodelay C0 C A-E C-E"
ALL="slam-loc $MAIN $SWEEP $KID $SENS $ASWEEP $NOE"
present=""
for m in $ALL; do [ -d "$RUNS/$m" ] && present="$present $m"; done
$PY $S/evaluate.py --runs-dir $RUNS --methods $present --out "$OUTD" > "$OUTD/evaluate.log"
$PY $S/reloc_eval.py --runs-dir $RUNS --methods $(for m in $present; do [ "$m" != slam-loc ] && echo $m; done) \
  --pool $SWEEP $KID --out "$OUTD" > "$OUTD/reloc_eval.log"
cp data/real_1111/phase2/odom_quality_per_run.csv data/real_1111/phase2/odom_quality_per_group.csv "$OUTD/"
$PY $S/phase2_summary.py --dir "$OUTD" --runs-dir $RUNS --main slam-loc A B C C-E "$BEST+r0.45" \
  --labels "default (recorded /vesc/odom)" "A: gyro + scans" "B: vesc.yaml fixed" "C: wheel speed + slip gate" "C-E: C + velocity init/carry" "proposed: C-E + reloc 0.45" \
  --extra default-csv B-nodelay C0 A-E $NOE $SENS $ASWEEP --sweep $SWEEP --sweep-labels 0.35 0.40 0.45 0.50 0.60 > /dev/null
# The kidnap sweep and the A-E sweep as their own summary tables (same script, other variants).
side() {  # side <name> <variants...>
  local n=$1; shift
  mkdir -p "$OUTD/$n"
  cp "$OUTD/per_group.csv" "$OUTD/per_run.csv" "$OUTD/reloc_summary.csv" "$OUTD/$n/"
  $PY $S/phase2_summary.py --dir "$OUTD/$n" --runs-dir $RUNS --main "$@" --labels 0.35 0.40 0.45 0.50 0.60 \
    --sweep "$@" --sweep-labels 0.35 0.40 0.45 0.50 0.60 > /dev/null
  mv "$OUTD/$n/summary.md" "$OUTD/summary_$n.md"; rm -rf "$OUTD/$n"
}
side kidnap $KID
side ae_sweep $ASWEEP
$PY $S/make_tables.py --dir "$OUTD" --main A B "$BEST+r0.45" --ablations slam-loc default-csv B-nodelay C0 C C-E A-E $NOE $SWEEP $KID $SENS $ASWEEP > /dev/null
$PY $S/phase2_figures.py --dir "$OUTD" --runs-dir $RUNS --variants A B "$BEST+r0.45" \
  --labels "A: 자이로 + 스캔" "B: vesc.yaml 보정 오도메트리" "제안: 바퀴 속도 + 슬립 게이트 + 속도 유지 + 재위치추정 0.45" \
  --cases launch_2 launch_normal_2 launch_slick_2 --sweep $SWEEP --kidnap $KID --out "$OUTD"
echo "evaluated: $present"
