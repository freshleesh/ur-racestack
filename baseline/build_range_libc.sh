#!/usr/bin/env bash
# Builds the ORIGINAL range_libc pybind11 wrapper out-of-tree into baseline/.range_libc/
# (same flags as range_libc/pywrapper/setup.py); nothing is written under the source tree.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="$HERE/.env/bin/python"
RL="$HERE/../../unicorn-racing-stack/race_utils/raycaster/range_libc"
OUT="$HERE/.range_libc"
mkdir -p "$OUT/pb"
[ -d "$OUT/pb/pybind11" ] || "$PY" -m pip install --quiet --no-deps --target "$OUT/pb" pybind11
EXT=$("$PY" -c "import sysconfig;print(sysconfig.get_config_var('EXT_SUFFIX'))")
INC=$("$PY" -c "import sysconfig;print(sysconfig.get_paths()['include'])")
g++ -O3 -ffast-math -fno-math-errno -w -std=c++17 -fPIC -shared -fvisibility=hidden \
  -I"$RL" -I"$RL/pywrapper" -I"$INC" -I"$OUT/pb/pybind11/include" \
  "$RL/pywrapper/range_libc_pybind.cpp" "$RL/vendor/lodepng/lodepng.cpp" \
  -o "$OUT/range_libc$EXT"
echo "built $OUT/range_libc$EXT"
