#!/usr/bin/env bash
# Rust stack with fixes:=recommended at opponent scale 0.7, same setup as bench_crash.sh, 10 reps.
set -u
cd "$(dirname "$0")/.."
OUT=results/ros_scale; mkdir -p "$OUT"
for rep in $(seq 1 10); do
  C="--startup 20 --spawn-s 25 --opp-mode manual --opp-scale 0.7 --opp-drive-topic ${OPP_DRIVE:-/opp_drive} --opp-odom-topic ${OPP_ODOM:-/opp_racecar/odom} --duration 100"
  ROS_DOMAIN_ID=64 timeout 220 docker/run.sh python3 /work/unicorn-rs/ros/run_scenario.py --args map:=f_ot mux:=simple_mux_node fixes:=recommended $C --out /work/unicorn-rs/$OUT/rust_fixrec_0.7_$rep.json --log /work/unicorn-rs/$OUT/rust_fixrec_0.7_$rep.log >/dev/null 2>&1
done
