#!/usr/bin/env bash
# Ground truth for all 11-21 bags: KISS-3D replay on map_1121_1425 (laptop), scan-rate corrected poses.
L="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
B=/media/unicorn/T7/bag/2026_11
LOG=$L/loc_data/gt/run_gt.log
cd $L
# start pose of the mapping bag from GLIM (lidar pose -> base_link: livox at (0.189, 0.005) in base, yaw -0.015)
S1425=$(python3 - <<'PY'
import numpy as np, math
g = np.loadtxt('car_mirror/maps/map_1121_1425/glim/.work/dump/traj_lidar.txt')[0]
x, y, qx, qy, qz, qw = g[1], g[2], g[4], g[5], g[6], g[7]
yl = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)); yb = yl + 0.015
print(x - math.cos(yb) * 0.189 + math.sin(yb) * 0.005, y - math.sin(yb) * 0.189 - math.cos(yb) * 0.005, yb)
PY
)
echo "$(date +%T) START gt batch, 1425 start pose: $S1425" >> $LOG
for b in rec_1121_2104 rec_1121_2059 rec_1121_2051 rec_1121_2043 rec_1121_2026 rec_1121_2002 rec_1121_1943 rec_1121_1425 rec_1121_1305; do
  st=""; [ "$b" = rec_1121_1425 ] || [ "$b" = rec_1121_1305 ] && st="$S1425"
  echo "$(date +%T) BEGIN $b" >> $LOG
  timeout 180 $L/loc_data/kiss_replay_laptop.sh $B/$b $L/loc_data/gt/$b "$st" 2>&1 | grep -E "REPLAY_DONE|saved" | tr '\n' ' ' | sed "s/^/$(date +%T) /" >> $LOG
  echo "" >> $LOG
  [ ${PIPESTATUS[0]} -eq 124 ] && echo "$(date +%T) TIMEOUT $b" >> $LOG
done
echo "$(date +%T) GT_ALL_DONE" >> $LOG
