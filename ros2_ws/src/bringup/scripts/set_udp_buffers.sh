#!/bin/bash
# Raise kernel UDP/socket buffers for multi-robot ROS2. Needs sudo once.
set -euo pipefail
CONF=/etc/sysctl.d/99-ros-udp-buffers.conf
sudo tee "$CONF" >/dev/null <<'SYSCTL'
# ROS2 multi-robot / Nav2 large topics
net.core.rmem_max = 16777216
net.core.wmem_max = 16777216
net.core.rmem_default = 4194304
net.core.wmem_default = 4194304
net.ipv4.udp_mem = 8388608 12582912 16777216
net.ipv4.udp_rmem_min = 8192
net.ipv4.udp_wmem_min = 8192
SYSCTL
sudo sysctl -p "$CONF"
sysctl net.core.rmem_max net.core.wmem_max net.core.rmem_default net.core.wmem_default
