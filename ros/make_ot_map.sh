#!/usr/bin/env bash
# Makes map f_ot, map f with every ot_flag on, inside a private copy of stack_master.
# usage: make_ot_map.sh <path to a private stack_master share>
set -e
S=$1/maps
[ -d "$S/f" ] || { echo "no map f under $S"; exit 1; }
rm -rf "$S/f_ot"; mkdir -p "$S/f_ot"
cp -rL "$S/f/f.png" "$S/f_ot/f_ot.png"; cp -L "$S/f/f.pgm" "$S/f_ot/f_ot.pgm"
sed 's/^image: f\.png/image: f_ot.png/' "$S/f/f.yaml" > "$S/f_ot/f_ot.yaml"
cp -L "$S/f/global_waypoints.json" "$S/f/speed_scaling.yaml" "$S/f_ot/"
sed 's/ot_flag: false/ot_flag: true/' "$S/f/ot_sectors.yaml" > "$S/f_ot/ot_sectors.yaml"
grep -c "ot_flag: true" "$S/f_ot/ot_sectors.yaml"
