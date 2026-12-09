#!/bin/bash
# Start the camera viewer, putting the USB Ethernet adapter on the camera's subnet first.
# Usage: ./start.sh
set -e
cd "$(dirname "$0")"

CAM_IP="$(python3 camera_env.py)"
IFACE="en7"
HOST_IP="192.168.1.100"

echo "== checking adapter =="
if ! ifconfig "$IFACE" >/dev/null 2>&1; then
  echo "ERROR: $IFACE not found. Plug the USB Ethernet adapter in and rerun."
  echo "       (Adapter may also appear as en8/en9 — check: networksetup -listallhardwareports)"
  exit 1
fi
ifconfig "$IFACE" | grep -q "inet $HOST_IP" || {
  echo "== setting $IFACE to $HOST_IP/24 (needs your Mac password) =="
  sudo ifconfig "$IFACE" inet "$HOST_IP" netmask 255.255.255.0 up
}

echo "== pinging camera =="
if ! ping -c 2 -W 1000 "$CAM_IP" >/dev/null 2>&1; then
  echo "ERROR: camera at $CAM_IP is not answering."
  echo "  - is it powered on and cabled to the adapter?"
  echo "  - ARP entry: arp -a | grep 192.168.1"
  exit 1
fi

echo "== starting viewer on http://127.0.0.1:8090 =="
exec python3 viewer.py
