#!/usr/bin/env bash
# Conversion, evaluation (phase-1 evaluate.py, unchanged), failure analysis, compute, tables and figures for
# phase 2; then copies the small outputs to the results folder. Light CPU; runs at idle priority.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$ROOT"
[ -f crates/unicorn-slam-bench/scripts/paths.local.env ] && set -a && . crates/unicorn-slam-bench/scripts/paths.local.env && set +a
S=crates/unicorn-slam-bench/scripts/real1111_stack
P1=crates/unicorn-slam-bench/scripts/real1111
PY="chrt -i 0 taskset -c 28-31 ${PY:-python3} -B"
D=data/real_1111/phase2_stack
F=$D/final
RES=${UR_RESULTS:-results}/2026-11-15-stack-localizers-real
export PYTHONDONTWRITEBYTECODE=1
M=$D/carto/maps
# per-scan CSVs in the phase-1 format
$PY $S/to_phase1_csv.py pf --src $D/pf/stack-pf --method stack-pf > /dev/null
for v in seed2 seed3 skipmask; do $PY $S/to_phase1_csv.py pf --src $D/pf/stack-pf-$v --method stack-pf-$v > /dev/null; done
$PY $S/to_phase1_csv.py pf --src $D/pf/stack-pf-cartomap --method stack-pf-cartomap --align $M/map6.align.json > /dev/null
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto --method carto --align $M/map6.align.json > $D/carto/convert_carto.log
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto-map1 --method carto-map1 --align $M/map1.align.json > $D/carto/convert_carto-map1.log
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto-noshift --method carto-noshift --align $M/map6.align.json > /dev/null
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto-map1-imu90 --method carto-map1-imu90 --align $M/map1.align.json > /dev/null
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto-map1-mask --method carto-map1-mask --align $M/map1mask.align.json > /dev/null
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto-map1-stampfix --method carto-map1-stampfix --align $M/map1.align.json --tau 0 > /dev/null
$PY $S/to_phase1_csv.py carto --src $D/carto/loc/carto-rate025 --method carto-rate025 --align $M/map6.align.json > /dev/null
rm -rf $D/runs/carto-sub2; mkdir -p $D/runs/carto-sub2; cp $D/runs/carto/fast_2.csv $D/runs/carto/slow_2.csv $D/runs/carto-sub2/
# the single-run-map primary restricted to the 10-run subset of the sensitivity checks
rm -rf $D/runs/carto-map1-sub; mkdir -p $D/runs/carto-map1-sub
for r in $(ls $D/carto/loc/carto-map1-imu90/*.stats.json | xargs -n1 basename | sed 's/.stats.json//'); do cp $D/runs/carto-map1/$r.csv $D/runs/carto-map1-sub/; done
METHODS="carto carto-stamp carto-map1 carto-map1-stamp stack-pf stack-pf-stamp stack-pf-seed2 stack-pf-seed3 stack-pf-skipmask stack-pf-cartomap carto-noshift carto-map1-sub carto-map1-imu90 carto-map1-mask carto-map1-stampfix carto-sub2 carto-rate025"
mkdir -p $F
$PY $P1/evaluate.py --runs-dir $D/runs --methods $METHODS --out $F --per-scan-dir $D/per_scan > $F/evaluate.log 2>&1
$PY $S/compute_stats.py --pf stack-pf --carto carto carto-map1 carto-rate025 --out $F/compute.json > $F/compute.log
$PY $S/stack_analyze.py --methods stack-pf carto carto-map1 --out $F > $F/analyze.log
$PY $S/carto_episodes.py --variant carto --method carto --dir $F > /dev/null
$PY $S/carto_episodes.py --variant carto-map1 --method carto-map1 --dir $F > /dev/null
$PY $S/make_stack_tables.py --dir $F --stack carto carto-map1 stack-pf \
  --variants carto-stamp carto-map1-stamp stack-pf-stamp stack-pf-seed2 stack-pf-seed3 stack-pf-skipmask stack-pf-cartomap carto-noshift \
  --subset carto-map1-sub carto-map1-imu90 carto-map1-mask carto-map1-stampfix --cpu-check carto-sub2 carto-rate025 > /dev/null
$PY $S/fig_stack.py --dir $F --case spin_slick_1 donut_normal_2
for f in map6 map1 map1mask; do cp $M/$f.align.json $F/; done
cp $M/map6.grid_check.json $F/
cp $D/inputs/init.json $F/init_poses.json
cp $D/inputs/index.json $F/inputs_index.json
mkdir -p $RES
for f in run.md tables.md per_group.csv per_run.csv metrics.json compute.json episodes.csv hazard.csv episode_causes.json \
         carto_episodes_carto.csv carto_episodes_carto-map1.csv map6.align.json map1.align.json map1mask.align.json \
         map6.grid_check.json init_poses.json inputs_index.json fig_groups.png fig_case_spin_slick_1.png fig_case_donut_normal_2.png; do
  [ -f $F/$f ] && cp $F/$f $RES/
done
du -sh $RES
