#!/usr/bin/env bash
# Run on the LAPTOP (192.168.70.1, Xbox pad on /dev/input/js0): joy_node -> /joy on car11's domain 11, unicast to the car.
# Gate: LB held = manual (left stick speed, right stick steering), RB held = autodrive (deadman: release = stop).
# Needs a ROS 2 Jazzy with joy + rmw_cyclonedds_cpp: the conda env `unicorn` (default) or set ROS_SETUP.
set -euo pipefail
CAR=${CAR_IP:-192.168.70.11}
IF=${JOY_IF:-$(ip -o -4 route get "$CAR" | sed -nE 's/.* dev ([^ ]+).*/\1/p')}
CFG=$(mktemp --suffix=.xml)
cat > "$CFG" <<XML
<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any">
  <General><Interfaces><NetworkInterface name="$IF"/></Interfaces><AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>200</MaxAutoParticipantIndex><Peers><Peer address="$CAR"/></Peers></Discovery>
</Domain></CycloneDDS>
XML
set +u   # conda / ROS setup scripts read unset variables
if [ -n "${ROS_SETUP:-}" ]; then source "$ROS_SETUP"; else source ~/miniforge3/etc/profile.d/conda.sh; conda activate unicorn; fi
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-11} CYCLONEDDS_URI=file://$CFG
echo "joy_node -> $CAR (domain $ROS_DOMAIN_ID, via $IF); Ctrl-C to stop"
exec ros2 run joy joy_node --ros-args -p autorepeat_rate:=50.0 -p deadzone:=0.05
