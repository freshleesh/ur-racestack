#!/usr/bin/env bash
# Builds every node and lays out an ament prefix in ros/.install, so launch files can use
# pkg="unicorn_nodes". stack_master is copied, so nothing can write into the original
# checkout. Run through docker/run.sh.
set -eo pipefail
cd /work/unicorn-rs/ros
./build.sh
PREFIX=$PWD/.install
BIN=$CARGO_TARGET_DIR/release
rm -rf "$PREFIX"
mkdir -p "$PREFIX/lib/unicorn_nodes" "$PREFIX/share/unicorn_nodes" "$PREFIX/share/ament_index/resource_index/packages"
for src in src/bin/*.rs; do
  name=$(basename "$src" .rs)
  [ -x "$BIN/$name" ] && ln -s "$BIN/$name" "$PREFIX/lib/unicorn_nodes/$name"
done
cp -r launch "$PREFIX/share/unicorn_nodes/launch"
cp -r config "$PREFIX/share/unicorn_nodes/config"
cat > "$PREFIX/share/unicorn_nodes/package.xml" <<'XML'
<package format="3"><name>unicorn_nodes</name><version>0.1.0</version><description>Rust nodes</description><maintainer email="none@none.invalid">none</maintainer><license>MIT</license></package>
XML
cp -r /work/unicorn-rs/stack/stack_master "$PREFIX/share/stack_master"
mkdir -p "$PREFIX/share/state_machine"
cp -r /work/unicorn-rs/stack/state_machine/config "$PREFIX/share/state_machine/config"
for pkg in unicorn_nodes stack_master state_machine; do
  touch "$PREFIX/share/ament_index/resource_index/packages/$pkg"
done
# Pit tools (no ROS): unicorn-maketrack (SLAM map -> cleaned map, raceline, sectors), run by ur-pit's map tools.
(cd /work/unicorn-rs && cargo build --release -q -p unicorn-globalplan --bin unicorn-maketrack)
ln -sf "$BIN/unicorn-maketrack" "$PREFIX/lib/unicorn_nodes/unicorn-maketrack"
echo "installed $(ls "$PREFIX/lib/unicorn_nodes" | wc -l) nodes into $PREFIX"
./make_ot_map.sh "$PREFIX/share/stack_master" >/dev/null
