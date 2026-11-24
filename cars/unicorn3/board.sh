#!/usr/bin/env bash
# unicorn3's Control Board, everything from the car image (no conda). Same options as ros/control_board.sh:
#   cars/unicorn3/board.sh --bind 0.0.0.0:7600 --token T            board now (modules wait for a click)
#   cars/unicorn3/board.sh --boot --autostart-only pitwall --bind 0.0.0.0:7600 --token T   at every power-on
#   cars/unicorn3/board.sh --status | --down
set -euo pipefail
cd "$(dirname "$0")/../.."
export UR_IMAGE="${UR_IMAGE:-unicorn-car:jazzy}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
# Serial devices come and go with the battery: bind all of /dev and allow USB serial (major 166).
export UR_DOCKER_EXTRA="-v /dev:/dev \"--device-cgroup-rule=c 166:* rmw\" -e CYCLONEDDS_URI=file:///work/unicorn-rs/cars/unicorn3/cyclonedds-local.xml ${UR_DOCKER_EXTRA:-}"
case " $* " in *" --status "*|*" --down "*) exec ros/control_board.sh "$@" ;; esac
exec ros/control_board.sh cars/unicorn3/unicorn3_car.yaml --no-autostart "$@"
