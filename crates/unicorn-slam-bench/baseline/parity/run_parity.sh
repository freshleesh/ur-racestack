#!/usr/bin/env bash
# Builds the parity harness against the image's libcartographer and writes the golden output.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
FIX=$(realpath "$HERE/../../../unicorn-slam/tests/fixtures")
docker run --rm --name ur-slam-parity-$$ --cpus 4 -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$HERE:/src:ro" -v "$FIX:/fix" unicorn-slam-baseline:jazzy bash -c '
  set -e; . /opt/ros/jazzy/setup.sh; . /ws/install/setup.sh
  mkdir -p /tmp/b && cd /tmp/b && cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/ws/install/cartographer /src > /dev/null && make -j4 2>&1 | grep -E "error|warning: unused" || true
  ./parity /fix/parity_input.txt > /fix/parity_cartographer.txt'
wc -l "$FIX/parity_cartographer.txt"
