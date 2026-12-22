#!/usr/bin/env bash
# nuc2, once, as the user with sudo:  sudo bash ~/racestack/unicorn-rs/cars/nuc2/setup_root.sh
#  1) Docker (Ubuntu docker.io + buildx) and the user nuc2 in the docker group
#  2) static 192.168.70.12/24 (gateway / DNS = the laptop 192.168.70.1) on the UNICORN_RACING_5G WiFi profile
# The WiFi reconnects with the new address at the end: an ssh session on 192.168.70.54 drops; use 192.168.70.12.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
U=${SUDO_USER:-nuc2}
apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq docker.io docker-buildx >/dev/null
systemctl enable --now docker
usermod -aG docker "$U"
echo "docker $(docker --version | cut -d' ' -f3) installed, $U in group docker (log in again to use it without sudo)"
C=UNICORN_RACING_5G
nmcli con mod "$C" ipv4.method manual ipv4.addresses 192.168.70.12/24 ipv4.gateway 192.168.70.1 ipv4.dns 192.168.70.1 connection.autoconnect-priority 10
echo "WiFi '$C' -> 192.168.70.12 static; reconnecting in 3 s (this ssh session may drop)"
sleep 3
nmcli con up "$C" >/dev/null 2>&1 &
