#!/usr/bin/env bash
# Moving opponent on map f_ot, on both implementations. Opponent speed cap = 2 + delta m/s.
set -u
cd "$(dirname "$0")/.."
OUT=results/ros_opp; mkdir -p "$OUT"
for rep in 1 2; do for delta in 1 2 3 4; do
  C="--startup 20 --spawn-s 25 --opp-mode path --opp-speed-delta $delta --duration 90"
  ROS_DOMAIN_ID=61 timeout 200 docker/run_baseline.sh python3 /work/unicorn-rs/ros/run_scenario.py --launch "stack_master race.launch.xml" --args map:=f_ot sim:=true $C --out /work/unicorn-rs/$OUT/python_${delta}_$rep.json --log /work/unicorn-rs/$OUT/python_${delta}_$rep.log >/dev/null 2>&1
  ROS_DOMAIN_ID=62 timeout 200 docker/run.sh python3 /work/unicorn-rs/ros/run_scenario.py --args map:=f_ot mux:=simple_mux_node $C --out /work/unicorn-rs/$OUT/rust_${delta}_$rep.json --log /work/unicorn-rs/$OUT/rust_${delta}_$rep.log >/dev/null 2>&1
done; done
