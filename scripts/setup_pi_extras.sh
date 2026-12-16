#!/bin/bash
# One-time system changes TennisBot needs on the Pi. Safe to run again.
#
#   sudo ./setup_pi_extras.sh        then reboot: sudo reboot
#
# 1. Hardware PWM on GPIO18 (physical pin 12) for the arm servo, usable without
#    root by the dialout group. Steady pulses, so the arm can hold closed with no jitter.
# 2. Permission for the robot user to raise base_node's CPU priority, so start-up
#    load spikes don't trip the motor boards' 200 ms watchdog.
# 3. Hotspot fallback: the TennisBot hotspot no longer starts by itself; instead, if
#    wlan0 has no connection 60 s after boot, it is started. At home the home Wi-Fi
#    always gets the first minute.
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo: sudo $0" >&2
    exit 1
fi
ROBOT_USER="${SUDO_USER:-user}"

# 1. Hardware PWM
CONFIG=/boot/firmware/config.txt
if ! grep -q '^dtoverlay=pwm,pin=18,func=2' "$CONFIG"; then
    echo 'dtoverlay=pwm,pin=18,func=2' >> "$CONFIG"
    echo "PWM: added the overlay to $CONFIG"
fi
cat > /etc/udev/rules.d/99-tennisbot-pwm.rules <<'EOF'
SUBSYSTEM=="pwm*", PROGRAM="/bin/sh -c 'chown -R root:dialout /sys/class/pwm && chmod -R 770 /sys/class/pwm; chown -R root:dialout /sys/devices/platform/soc/*.pwm/pwm/pwmchip* && chmod -R 770 /sys/devices/platform/soc/*.pwm/pwm/pwmchip*'"
EOF
echo "PWM: udev rule written (dialout group can use it)"

# 2. CPU priority
echo "$ROBOT_USER - nice -10" > /etc/security/limits.d/tennisbot.conf
echo "Priority: $ROBOT_USER may raise priority to nice -10"

# 3. Hotspot fallback
if nmcli -t -f NAME connection show | grep -qx tennisbot-hotspot; then
    nmcli connection modify tennisbot-hotspot connection.autoconnect no
    cat > /usr/local/bin/tennisbot-hotspot-fallback <<'EOF'
#!/bin/bash
# Start the TennisBot hotspot if wlan0 is still not connected 60 s after boot.
for _ in $(seq 1 60); do
    state=$(nmcli -t -f GENERAL.STATE device show wlan0 2>/dev/null | cut -d: -f2)
    case "$state" in 100*) exit 0 ;; esac      # 100 = connected
    sleep 1
done
nmcli connection up tennisbot-hotspot
EOF
    chmod 755 /usr/local/bin/tennisbot-hotspot-fallback
    cat > /etc/systemd/system/tennisbot-hotspot-fallback.service <<'EOF'
[Unit]
Description=Start the TennisBot hotspot if no Wi-Fi network is joined within 60 s
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/bin/tennisbot-hotspot-fallback

[Install]
WantedBy=multi-user.target
EOF
    systemctl daemon-reload
    systemctl enable tennisbot-hotspot-fallback.service
    echo "Hotspot: now starts only if no Wi-Fi is joined 60 s after boot"
else
    echo "Hotspot: no tennisbot-hotspot connection found; run setup_hotspot.sh first" >&2
fi

echo "Done. Reboot to finish: sudo reboot"
