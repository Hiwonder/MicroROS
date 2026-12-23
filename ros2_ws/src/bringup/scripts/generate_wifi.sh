#!/bin/bash
set -euo pipefail

[[ $EUID -eq 0 ]] || exec sudo bash "$0" "$@"
exec >/dev/null 2>&1

IFACE=ens33

dhclient -x "$IFACE" || true
ip link set "$IFACE" up
# Drop LAN and Avahi link-local (169.254.*) so only one IPv4 remains after DHCP.
ip -4 addr flush dev "$IFACE" scope global
ip -4 addr flush dev "$IFACE" scope link
dhclient -1 "$IFACE"

# Remove Avahi APIPA if it reappears beside the DHCP address.
ip -4 -o addr show dev "$IFACE" scope global | grep -q 'inet '
ip -4 addr show dev "$IFACE" scope link 2>/dev/null | grep -q 'inet 169\.254\.' && \
  ip -4 addr flush dev "$IFACE" scope link || true
