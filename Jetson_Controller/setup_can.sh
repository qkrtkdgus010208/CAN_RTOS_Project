#!/usr/bin/env bash
# Bring up SocketCAN interface on NVIDIA Jetson:
#   Real hardware CAN : sudo ./setup_can.sh can0 500000
#   Virtual test CAN  : sudo ./setup_can.sh vcan0

set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-500000}"

if [[ "${EUID}" -ne 0 ]]; then
  echo "[ERROR] Run with sudo: sudo $0 ${IFACE} ${BITRATE}" >&2
  exit 1
fi

if [[ "${IFACE}" == vcan* ]]; then
  modprobe vcan
  if ! ip link show "${IFACE}" >/dev/null 2>&1; then
    ip link add dev "${IFACE}" type vcan
  fi
  ip link set "${IFACE}" up
  echo "[OK] Virtual CAN interface '${IFACE}' is UP."
  ip -details link show "${IFACE}"
  exit 0
fi

modprobe can
modprobe can_raw
modprobe mttcan

ip link set "${IFACE}" down 2>/dev/null || true
ip link set "${IFACE}" type can bitrate "${BITRATE}" restart-ms 100
ip link set "${IFACE}" txqueuelen 128
ip link set "${IFACE}" up

echo "[OK] Hardware CAN interface '${IFACE}' is UP at ${BITRATE} bps (restart-ms=100)."
ip -details link show "${IFACE}"
