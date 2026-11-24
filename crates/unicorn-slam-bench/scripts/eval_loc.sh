#!/usr/bin/env bash
# Localization on sim datasets: unicorn-slam (stack localization config, without and with
# wheel odometry) on the simulator's map and on a Cartographer-built map, unicorn-pf, and
# Cartographer C++ live. Truth frame = sim map frame; results for pbstream maps are mapped
# back with the world<-map alignment of the map-building run. Appends JSON lines to $OUT.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); cd "$ROOT"
B=${BIN:-target/slam-cal/release/slam-bench}; R=target/slam-data; STACK=../unicorn-racing-stack
OUT=${OUT:-$R/results/loc.jsonl}; mkdir -p "$(dirname "$OUT")"
TRACK=${TRACK:-f}; MAPRUN=${MAPRUN:-${TRACK}_v0.5_s5}
YAML=$STACK/stack_master/maps/$TRACK/$TRACK.yaml
PB=$R/carto/$MAPRUN/carto.pbstream
W=$($B align --data $R/sim/$MAPRUN.usds --traj $R/carto/$MAPRUN/global.csv)
# cartographer_ros StartTrajectory applies the initial pose relative to trajectory 0's global
# pose interpolated at time 0, i.e. its FIRST node (node.cpp:616-617 + pose_graph_2d.cc:1053-1056,
# 1117-1118; RESULTS §4.1), so compose with that node's global pose.
$B pbstream-traj --pbstream "$PB" --trajectory 0 --offset 0 --out "$R/carto/$MAPRUN/traj0.csv" > /dev/null
LTG=$(sed -n 2p "$R/carto/$MAPRUN/traj0.csv" | cut -d, -f2-4)
WL=$(python3 -c "
import math
w=[float(x) for x in '$W'.split(',')]; l=[float(x) for x in '$LTG'.split(',')]
c,s=math.cos(w[2]),math.sin(w[2]); print('%r,%r,%r'%(w[0]+c*l[0]-s*l[1], w[1]+s*l[0]+c*l[1], w[2]+l[2]))")
MFW=$(python3 -c "
import math
x,y,t=[float(v) for v in '$W'.split(',')]; c,s=math.cos(t),math.sin(t); print('%r,%r,%r'%(-(c*x+s*y), -(-s*x+c*y), -t))")
emit() { echo "{\"system\":\"$1\",\"dataset\":\"$2\",\"run\":$3,\"metrics\":$($B eval --data "$4" --traj "$5")}" >> "$OUT"; }
for d in ${GLOB:-$R/sim_hold/${TRACK}_v*_s[1-4].usds}; do
  n=$(basename "$d" .usds); o=$R/runs/loc/$n; mkdir -p "$o"
  # Configurations: stack = Cartographer's localization config ported as is; odom = + wheel
  # odometry in the extrapolator; final = + rotation prior at the prediction + relocalization.
  [ "${NO_OURS:-0}" = 1 ] || for cfg in "stack=X=1" "odom=UR_SLAM_ODOM=1" "final=UR_SLAM_ODOM=1,UR_SLAM_ROT_PRIOR=prediction,UR_SLAM_RELOC=1"; do
    tag=${cfg%%=*}; envs=$(echo "${cfg#*=}" | tr ',' ' ')
    st=$(env $envs $B run --data "$d" --mode localization --map "$YAML" --out "$o/ours_simmap_$tag.csv"); emit "unicorn-slam-$tag-simmap" "$n" "$st" "$d" "$o/ours_simmap_$tag.csv"
    st=$(env $envs UR_SLAM_MAP_FROM_WORLD=$MFW $B run --data "$d" --mode localization --map "$PB" --out "$o/ours_cartomap_$tag.csv"); emit "unicorn-slam-$tag-cartomap" "$n" "$st" "$d" "$o/ours_cartomap_$tag.csv"
  done
  [ "${NO_OURS:-0}" = 1 ] || { st=$($B run --data "$d" --mode pf --map "$YAML" --out "$o/pf.csv"); emit "unicorn-pf" "$n" "$st" "$d" "$o/pf.csv"; }
  if [ "${NO_CARTO:-0}" != 1 ]; then
    INIT=$($B initial-pose --data "$d" --world-from-map=$WL)
    for cfg in bench_localization.lua bench_localization_odom.lua; do
      c=$R/cartoloc_$(basename "$(dirname "$d")")/$n/${cfg%.lua}; rm -rf "$c"
      CONFIG=$cfg crates/unicorn-slam-bench/baseline/run_cartographer_loc.sh "$d" "$PB" "$INIT" "$c" 4 > /dev/null 2>&1 || { echo "carto loc failed $n $cfg" >&2; continue; }
      $B transform --traj "$c/tracked.csv" --t=$W --out "$c/world.csv"
      sfx=${cfg#bench_localization}; emit "cartographer-loc${sfx%.lua}" "$n" "$(cat $c/timing.json)" "$d" "$c/world.csv"
      if [ "$cfg" = bench_localization.lua ]; then $B ekf --data "$d" --traj "$c/world.csv" --out "$c/ekf.csv"; emit "cartographer-loc+ekf" "$n" "$(cat $c/timing.json)" "$d" "$c/ekf.csv"; fi
    done
  fi
done
