#!/usr/bin/env bash
# Runs Cartographer C++ (offline node, the stack's mapping_2d.lua) on a .usds dataset inside
# unicorn-slam-baseline:jazzy. Usage: run_cartographer.sh <data.usds> <out_dir> [threads]
# Writes <out_dir>/carto.pbstream and timing.json. Containers are named ur-slam-*.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
DATA=$(realpath "$1"); OUT=$(realpath -m "$2"); THREADS=${3:-4}
STACK=${STACK:-$HERE/../../../../unicorn-racing-stack}
mkdir -p "$OUT/cfg"
cp "$STACK/stack_master/config/mapping_2d.lua" "$STACK/stack_master/config/localization_2d.lua" "$OUT/cfg/"
cp "$HERE/cartographer/"*.lua "$OUT/cfg/"
NAME=ur-slam-carto-$(basename "$OUT")-$$
docker run --rm --name "$NAME" --cpus "$THREADS" -u "$(id -u):$(id -g)" -e HOME=/tmp -e CONFIG="${CONFIG:-bench_mapping.lua}" -e UR_SLAM_IMU_GRAVITY_ONLY="${UR_SLAM_IMU_GRAVITY_ONLY:-0}" \
  -v "$DATA:/data/in.usds:ro" -v "$OUT:/out" -v "$HERE:/bench:ro" unicorn-slam-baseline:jazzy bash -c '
  set -e; . /opt/ros/jazzy/setup.sh; . /ws/install/setup.sh
  rm -rf /out/bag; python3 /bench/usds_to_bag.py /data/in.usds /out/bag > /out/bag.json
  # Cartographer asset dirs: lua includes resolve map_builder.lua etc. from the package.
  CFG=/ws/install/cartographer_ros/share/cartographer_ros/configuration_files
  cp -n $CFG/*.lua /out/cfg/ 2>/dev/null || true
  cp -n /ws/install/cartographer/share/cartographer/configuration_files/*.lua /out/cfg/ 2>/dev/null || true
  python3 - <<"PY"
import json, os, resource, subprocess, time
cmd = ["ros2", "run", "cartographer_ros", "cartographer_offline_node",
       "-configuration_directory", "/out/cfg", "-configuration_basenames", os.environ.get("CONFIG", "bench_mapping.lua"),
       "-bag_filenames", "/out/bag", "-save_state_filename", "/out/carto.pbstream", "-use_bag_transforms=true"]
s = time.time()
with open("/out/carto.log", "w") as o, open("/out/carto.err", "w") as e:
    rc = subprocess.call(cmd, stdout=o, stderr=e)
wall = time.time() - s
ru = resource.getrusage(resource.RUSAGE_CHILDREN)
json.dump({"rc": rc, "wall_s": wall, "cpu_s": ru.ru_utime + ru.ru_stime, "max_rss_mb": ru.ru_maxrss / 1024}, open("/out/timing.json", "w"))
if rc != 0:
    print(open("/out/carto.err").read()[-3000:]); raise SystemExit(rc)
PY'
echo "$OUT/carto.pbstream"
