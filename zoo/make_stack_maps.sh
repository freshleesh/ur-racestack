#!/usr/bin/env bash
# Builds stack-style map folders for downloaded f1tenth_racetracks tracks (GPL-3.0 data,
# untracked cache), so the full UNICORN stack can run on them:
#   zoo/cache/stack_maps/<Name>/{<Name>.yaml, <Name>.png}   copied from the f1tenth cache
#   global_waypoints.json                                     from unicorn-globalplan (--sim)
#   speed_scaling.yaml, ot_sectors.yaml                       default sectors (see below)
# Usage: zoo/make_stack_maps.sh Name [Name ...]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$here/.."
src="$here/cache/f1tenth_racetracks"
dst="$here/cache/stack_maps"
stack="${STACK_ROOT:-$root/../unicorn-racing-stack}"
bin="$root/target/unicorn-zoo/release/unicorn-globalplan"
for name in "$@"; do
  case "$name" in *[!A-Za-z0-9_-]*) echo "bad name $name" >&2; exit 2 ;; esac
  d="$dst/$name"; mkdir -p "$d"
  # Data only: the yaml's image field is rewritten to the local png name.
  sed -e "s|^image:.*|image: $name.png|" "$src/$name/${name}_map.yaml" > "$d/$name.yaml"
  cp --no-dereference "$src/$name/${name}_map.png" "$d/$name.png"
  nice "$bin" --stack-root "$stack" --map "$name" --map-dir "$d" --sim \
       --output "$d/global_waypoints.json" --timing "$d/globalplan_timing.json"
  "$root/target/unicorn-zoo/release/examples/default_sectors" "$d/global_waypoints.json" "$d"
done
