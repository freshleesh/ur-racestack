#!/usr/bin/env bash
# unicorn3's Control Board, everything from the car image (no conda). Same options as ros/control_board.sh:
#   cars/unicorn3/board.sh --bind 0.0.0.0:7600 --token T            board now (modules wait for a click)
#   cars/unicorn3/board.sh --boot --autostart-only pitwall --bind 0.0.0.0:7600 --token T   at every power-on
#   cars/unicorn3/board.sh --status | --down
set -euo pipefail
cd "$(dirname "$0")/../.."
export UR_IMAGE="${UR_IMAGE:-unicorn-car:jazzy}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
# Devices come and go (battery, gamepad): bind all of /dev, allow USB serial (major 166) and input
# (13: the Xbox gamepad for joy_node), and udev so a gamepad switched on later is seen. The container user
# joins the host's input and dialout groups: the device files belong to them.
GROUPS_ADD=""
for g in input dialout; do gid=$(getent group "$g" | cut -d: -f3); [ -n "$gid" ] && GROUPS_ADD="$GROUPS_ADD --group-add $gid"; done
export UR_DOCKER_EXTRA="-v /dev:/dev \"--device-cgroup-rule=c 166:* rmw\" \"--device-cgroup-rule=c 13:* rmw\" -v /run/udev:/run/udev:ro $GROUPS_ADD -e CYCLONEDDS_URI=file:///work/unicorn-rs/cars/unicorn3/cyclonedds-local.xml ${UR_DOCKER_EXTRA:-}"
case " $* " in *" --status "*|*" --down "*) exec ros/control_board.sh "$@" ;; esac
exec ros/control_board.sh cars/unicorn3/unicorn3_car.yaml --no-autostart "$@"
