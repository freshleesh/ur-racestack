#!/usr/bin/env bash
# Builds unicorn-car:jazzy (Dockerfile.car) on top of unicorn-rust:jazzy. Run from anywhere; needs internet
# (apt and the unicorn-racing driver repositories). Extra arguments go to docker build (e.g. --build-arg VESC_REF=...).
set -euo pipefail
cd "$(dirname "$0")/.."
docker image inspect unicorn-rust:jazzy >/dev/null 2>&1 || docker build -t unicorn-rust:jazzy docker/
docker build -t "${UR_CAR_IMAGE:-unicorn-car:jazzy}" -f docker/Dockerfile.car "$@" docker/
docker run --rm "${UR_CAR_IMAGE:-unicorn-car:jazzy}" cat /opt/unicorn_versions
