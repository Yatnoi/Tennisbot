#!/usr/bin/env bash
# One-time cleanup of the Pi: free disk space and turn off background services
# a robot doesn't need, so the CPU is left for the camera, vision and motors.
# Run with: sudo bash scripts/debloat_pi.sh
# Everything here can be undone: services are only disabled (systemctl enable
# --now <name> brings one back), and the deleted files are caches and old logs.
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "Run with sudo."; exit 1; }

echo "== Disk: apt cache, old logs =="
apt-get clean
journalctl --vacuum-size=100M
find /var/log -type f \( -name '*.gz' -o -name '*.[0-9]' \) -delete

echo "== Journal: cap its size from now on =="
mkdir -p /etc/systemd/journald.conf.d
printf '[Journal]\nSystemMaxUse=100M\n' > /etc/systemd/journald.conf.d/tennisbot.conf
systemctl restart systemd-journald

echo "== Services the robot doesn't need =="
# ModemManager: mobile-broadband modems (none fitted).
# fwupd: firmware-update daemon for PC hardware.
# lttng-sessiond: kernel/ROS tracing daemon, only for profiling.
# udisks2: auto-mounting USB drives.
# unattended-upgrades + apt timers: automatic updates that can start mid-run
#   and load the CPU; update by hand with `sudo apt update && sudo apt upgrade`.
for s in ModemManager fwupd lttng-sessiond udisks2 unattended-upgrades \
         apt-daily.timer apt-daily-upgrade.timer; do
    if systemctl list-unit-files "$s"* --no-legend | grep -q .; then
        systemctl disable --now "$s" && echo "disabled $s"
    fi
done

echo
df -h /
echo "Done. Kept: ssh, NetworkManager (Wi-Fi and hotspot), avahi (Ballboy.local), cron, time sync."
