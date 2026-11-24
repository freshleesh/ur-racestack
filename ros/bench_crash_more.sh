#!/usr/bin/env bash
# Opponent at a fraction of raceline speed on map f_ot, both implementations. Does the 70% crash
# seen in the in-process scenario also occur on the original stack?
set -u
cd "$(dirname "$0")/.."
OUT=results/ros_scale; mkdir -p "$OUT"
for rep in 5 6 7 8 9 10; do for scale in 0.7; do
  C="--startup 20 --spawn-s 25 --opp-mode manual --opp-scale $scale --opp-drive-topic ${OPP_DRIVE:-/opp_drive} --opp-odom-topic ${OPP_ODOM:-/opp_racecar/odom} --duration 100"
  ROS_DOMAIN_ID=63 timeout 220 docker/run_baseline.sh python3 /work/unicorn-rs/ros/run_scenario.py --launch "stack_master race.launch.xml" --args map:=f_ot sim:=true $C --out /work/unicorn-rs/$OUT/python_${scale}_$rep.json --log /work/unicorn-rs/$OUT/python_${scale}_$rep.log >/dev/null 2>&1
  ROS_DOMAIN_ID=64 timeout 220 docker/run.sh python3 /work/unicorn-rs/ros/run_scenario.py --args map:=f_ot mux:=simple_mux_node $C --out /work/unicorn-rs/$OUT/rust_${scale}_$rep.json --log /work/unicorn-rs/$OUT/rust_${scale}_$rep.log >/dev/null 2>&1
done; done
