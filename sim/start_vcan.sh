#!/usr/bin/env bash
# Virtual CAN bus for SITL tests in the VM (run once per boot).
set -e
sudo modprobe vcan
ip link show vcan0 >/dev/null 2>&1 || sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
ip -details link show vcan0 | head -2
