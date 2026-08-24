#!/usr/bin/env bash
set -euo pipefail

interface="${1:-vcan0}"

if [[ "$(uname -s)" != "Linux" ]]; then
  echo "SocketCAN/vcan requires Linux. Run the simulation in the provided container."
  exit 1
fi

if ! ip link show "$interface" >/dev/null 2>&1; then
  # The driver may be built into the kernel (common in containers), in which
  # case modprobe has nothing to do and `ip link add` is still valid.
  modprobe vcan 2>/dev/null || true
  ip link add dev "$interface" type vcan
fi

ip link set up "$interface"
ip -details link show "$interface"
