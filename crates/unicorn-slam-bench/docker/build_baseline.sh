#!/usr/bin/env bash
# Builds unicorn-slam-baseline:jazzy. Copies the vendored Cartographer sources (read only)
# into a private build context; nothing under unicorn-racing-stack/ is written.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
STACK=${STACK:-$HERE/../../../../unicorn-racing-stack}
CTX=${CTX:-$(mktemp -d)}
mkdir -p "$CTX/src"
rsync -a --delete --exclude .git "$STACK/state_estimation/cartographer" "$STACK/state_estimation/cartographer_ros" "$CTX/src/"
cp "$HERE/Dockerfile" "$CTX/Dockerfile"
docker build --cpuset-cpus 0-7 -t unicorn-slam-baseline:jazzy "$CTX"
