#!/bin/bash
# Give the robot its own Wi-Fi hotspot for testing away from home.
#
#   sudo ./setup_hotspot.sh [SSID]        (SSID defaults to TennisBot)
#
# What it does:
#   - installs NetworkManager and hands Wi-Fi over to it (Ubuntu Server uses
#     systemd-networkd, which cannot run a hotspot)
#   - keeps the existing home Wi-Fi (from /etc/netplan) as the first choice
#   - adds a hotspot that starts whenever the home Wi-Fi is not in range
#
# At home nothing changes. Away from home, join the hotspot from a laptop or phone
# and connect to the robot at 10.42.0.1 (e.g. ssh user@10.42.0.1).
#
# The switch-over drops the Wi-Fi for a few seconds. If you run this over SSH the
# session will drop: the script keeps going on its own and logs to
# /var/log/tennisbot-hotspot.log. Do it with the robot within reach in case the
# home Wi-Fi does not come back; the hotspot then comes up instead.
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo: sudo $0 ${1:-}" >&2
    exit 1
fi

SSID="${1:-TennisBot}"
CON=tennisbot-hotspot
LOG=/var/log/tennisbot-hotspot.log

while true; do
    read -r -s -p "Password for the '$SSID' hotspot (8 to 63 characters): " PASS; echo
    read -r -s -p "Again: " PASS2; echo
    if [ "$PASS" != "$PASS2" ]; then echo "They differ; try again."; continue; fi
    if [ ${#PASS} -lt 8 ] || [ ${#PASS} -gt 63 ]; then echo "Must be 8 to 63 characters."; continue; fi
    break
done

echo "Working; progress goes to $LOG (the SSH session may drop near the end)."
trap '' HUP                 # keep going if the SSH session drops
exec >>"$LOG" 2>&1
echo "=== $(date) setting up hotspot '$SSID'"

apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y network-manager

# Stop cloud-init from rewriting the network config on a later boot.
echo 'network: {config: disabled}' > /etc/cloud/cloud.cfg.d/99-disable-network-config.cfg

# Hotspot profile. Priority -10, so the home Wi-Fi (priority 0) wins whenever it is
# in range; the hotspot is the fallback. WPA2-only (rsn/ccmp, no PMF): the Pi 4's
# Wi-Fi chip turns phones away with "wrong password" when the hotspot offers the
# default WPA/WPA2 mix (seen 2026-12-16). Created before the switch-over, so it is
# there to fall back on if the home Wi-Fi does not come back.
nmcli connection delete "$CON" 2>/dev/null || true
nmcli connection add type wifi ifname wlan0 con-name "$CON" ssid "$SSID" \
    autoconnect yes connection.autoconnect-priority -10 \
    802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" \
    wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.pmf disable \
    ipv4.method shared ipv6.method ignore
unset PASS PASS2

# Hand all netplan devices (wlan0 with the home Wi-Fi) over to NetworkManager.
cat > /etc/netplan/99-tennisbot-networkmanager.yaml <<'EOF'
network:
  version: 2
  renderer: NetworkManager
EOF
chmod 600 /etc/netplan/99-tennisbot-networkmanager.yaml
systemctl enable NetworkManager
netplan generate
netplan apply

sleep 20
nmcli -t -f NAME,DEVICE,STATE connection show --active
ip -4 -br addr show wlan0
echo "=== done"
