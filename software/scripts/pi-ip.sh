#!/usr/bin/env bash
# Prints the Pi's current IPv4 (only the IP on stdout; messages on stderr), on any network.
# Copied from scripts/pi-ip.sh of the wallens repository (same MACs), plus the hotspot:
#   1. WALLENS_IP=<ip> wins;
#   2. this PC on the Pi's hotspot (an address in 10.42.0.0/24): the Pi is 10.42.0.1;
#   3. the last IP found (~/.cache/wallens/pi-ip), confirmed by the Pi's MAC in the ARP table;
#   4. ping sweep of the local /24 networks and the MAC again (LABORATORIOS blocks mDNS, DHCP changes the IP);
#   5. wallens.local.
# Used by deploy.sh, start.sh, stop.sh, hotspot.sh and the ssh alias "wallens" (ssh-alias.sh).
set -euo pipefail

[ -n "${WALLENS_IP:-}" ] && { echo "$WALLENS_IP"; exit 0; }
HOTSPOT_PI=10.42.0.1
if ip -4 -o addr show scope global | awk '{print $4}' | grep -q '^10\.42\.0\.'; then
  echo "$HOTSPOT_PI"; exit 0
fi

MACS=("$@")
[ ${#MACS[@]} -eq 0 ] && MACS=(d8:3a:dd:46:9f:2b d8:3a:dd:46:9f:27)     # wlan0, eth0

find_mac() {
  local m
  for m in "${MACS[@]}"; do
    ip -4 neigh show | awk -v m="${m,,}" '{for (i = 1; i < NF; i++) if ($i == "lladdr" && tolower($(i+1)) == m && $NF != "FAILED") {print $1; f=1; exit}} END {exit !f}' && return 0
  done
  return 1
}

CACHE=~/.cache/wallens/pi-ip
found() { mkdir -p "$(dirname "$CACHE")"; echo "$1" | tee "$CACHE"; exit 0; }
if [ -f "$CACHE" ]; then
  ping -c1 -W1 "$(cat "$CACHE")" >/dev/null 2>&1 || true
fi
ip=$(find_mac) && found "$ip"

mapfile -t NETS < <(ip -4 -o addr show scope global | awk '$2!~/^(docker|br-|veth)/ {print $4}' \
  | awk -F'[./]' '$5>=24 {print $1"."$2"."$3}' | sort -u)
for net in "${NETS[@]}"; do
  seq 1 254 | xargs -P 64 -I{} ping -c1 -W1 "$net.{}" >/dev/null 2>&1 || true
done
ip=$(find_mac) && found "$ip"

ip=$(getent ahostsv4 wallens.local 2>/dev/null | awk '{print $1; exit}') && [ -n "$ip" ] && found "$ip"

echo "Pi not found (${MACS[*]}) in ${NETS[*]:-no network}. Same WiFi or the Wallens hotspot? Try WALLENS_IP=<ip>." >&2
exit 1
