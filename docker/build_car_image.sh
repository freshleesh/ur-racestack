#!/usr/bin/env bash
# Builds unicorn-car:jazzy (Dockerfile.car) on top of unicorn-rust:jazzy. Run from anywhere; needs the
# lab stack checkout next to unicorn-rs (as for every racestack build) and internet (apt, Livox repos).
set -euo pipefail
cd "$(dirname "$0")/.."
docker image inspect unicorn-rust:jazzy >/dev/null 2>&1 || docker build -t unicorn-rust:jazzy docker/
docker build -t "${UR_CAR_IMAGE:-unicorn-car:jazzy}" --build-context stack=../unicorn-racing-stack -f docker/Dockerfile.car "$@" docker/
docker run --rm "${UR_CAR_IMAGE:-unicorn-car:jazzy}" cat /opt/unicorn_versions
