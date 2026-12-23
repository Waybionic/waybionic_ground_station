#!/bin/bash
set -e

echo "=== Setting up Virtual CAN interface (vcan0) ==="

# Load the virtual CAN kernel module
sudo modprobe vcan

# Create the vcan0 link unless it already exists
if ! ip link show vcan0 >/dev/null 2>&1; then
  sudo ip link add dev vcan0 type vcan
fi

# Bring the interface up
sudo ip link set up vcan0

echo "✅ vcan0 is up and running!"
echo "You can monitor traffic by running: candump vcan0"
