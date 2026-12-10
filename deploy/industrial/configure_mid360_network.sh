#!/usr/bin/env bash
# One-time, explicit setup of the dedicated lidar cable; never alters Wi-Fi.
set -euo pipefail
if [ "$EUID" -ne 0 ]; then
  echo "Run this reviewed setup script with sudo on the industrial PC."
  exit 1
fi
interface=enp3s0
profile=rm-mid360
test -d "/sys/class/net/$interface" || { echo "Expected lidar interface missing"; exit 1; }
test "$(cat "/sys/class/net/$interface/carrier")" = 1 || { echo "No cable carrier; check power/cable"; exit 1; }
if nmcli -g connection.id con show "$profile" >/dev/null 2>&1; then
  test "$(nmcli -g connection.interface-name con show "$profile")" = "$interface" || {
    echo "Existing profile belongs to another interface; left unchanged"; exit 1;
  }
  nmcli con modify "$profile" ipv4.method manual ipv4.addresses 192.168.1.50/24 \
    ipv4.gateway '' ipv4.dns '' ipv4.never-default yes ipv4.ignore-auto-dns yes \
    ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 100
else
  nmcli con add type ethernet ifname "$interface" con-name "$profile" \
    ipv4.method manual ipv4.addresses 192.168.1.50/24 ipv4.never-default yes \
    ipv4.ignore-auto-dns yes ipv6.method disabled \
    connection.autoconnect yes connection.autoconnect-priority 100
fi
nmcli con up "$profile" ifname "$interface"
ip -br -4 addr show dev "$interface"
ip -4 route show default
echo "Dedicated 192.168.1.50/24 lidar port enabled; verify actual lidar IP next."
echo "Rollback: sudo nmcli con down rm-mid360; sudo nmcli con delete rm-mid360"
