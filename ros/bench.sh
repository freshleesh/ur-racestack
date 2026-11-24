#!/usr/bin/env bash
# Original vs Rust over real ROS, same recorder, alternating to spread slow drift. Run on the host.
# usage: ros/bench.sh <repeats> <results dir>
set -u
cd "$(dirname "$0")/.."
N=${1:-3}; OUT=${2:-results/ros_bench}; mkdir -p "$OUT"
COMMON="--startup 20 --spawn-s 25 --opp-mode path --opp-speed-delta -5 --duration 90"
for i in $(seq 1 "$N"); do
  ROS_DOMAIN_ID=$((40+i)) timeout 200 docker/run_baseline.sh python3 /work/unicorn-rs/ros/run_scenario.py --launch "stack_master race.launch.xml" --args map:=f sim:=true $COMMON --out /work/unicorn-rs/$OUT/python_$i.json --log /work/unicorn-rs/$OUT/python_$i.log >/dev/null 2>&1
  ROS_DOMAIN_ID=$((50+i)) timeout 200 docker/run.sh python3 /work/unicorn-rs/ros/run_scenario.py --args mux:=simple_mux_node $COMMON --out /work/unicorn-rs/$OUT/rust_$i.json --log /work/unicorn-rs/$OUT/rust_$i.log >/dev/null 2>&1
done
