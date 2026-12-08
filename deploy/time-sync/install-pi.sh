#!/usr/bin/env bash
set -euo pipefail
test "$(id -u)" = 0 || { echo 'Run this installer with sudo on the Pi.' >&2; exit 1; }
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
project=$(dirname -- "$(dirname -- "$here")")
host=${1:?Pass the Ubuntu hostname, normally hostname.local}
config=$(mktemp)
trap 'rm -f -- "$config"' EXIT
PYTHONPATH="$project${PYTHONPATH:+:$PYTHONPATH}" python3 -m lyo_robot.time_sync client-config --host "$host" > "$config"
backup="/var/backups/lyo-time-$(date +%Y%m%d-%H%M%S)"
mkdir -p -- "$backup"
for path in /etc/chrony/chrony.conf /etc/default/chrony /etc/systemd/timesyncd.conf; do
    if [ -f "$path" ]; then cp --parents -- "$path" "$backup"; fi
done
export DEBIAN_FRONTEND=noninteractive
apt-get install -y chrony avahi-daemon libnss-mdns
/usr/sbin/chronyd -p -f "$config" >/dev/null
install -m 644 -- "$config" /etc/chrony/chrony.conf
# Match the local clock server and ROS transport, both configured for IPv4.
if [ -f /etc/default/chrony ]; then
    sed -i 's/^DAEMON_OPTS=.*/DAEMON_OPTS="-F 1 -4"/' /etc/default/chrony
fi
systemctl enable chrony.service
systemctl restart chrony.service
mkdir -p /usr/local/libexec /etc/NetworkManager/dispatcher.d
install -m 755 -- "$here/../pi5/lyo-network-ready.py" /usr/local/libexec/lyo-network-ready
install -m 755 -- "$here/../pi5/90-lyo-network" /etc/NetworkManager/dispatcher.d/90-lyo-network
install -m 644 -- "$here/../pi5/lyo-network-ready.service" /etc/systemd/system/lyo-network-ready.service
install -m 644 -- "$here/../pi5/lyo-network-ready.timer" /etc/systemd/system/lyo-network-ready.timer
systemctl daemon-reload
systemctl enable lyo-network-ready.service
systemctl enable --now lyo-network-ready.timer
systemctl start --no-block lyo-network-ready.service
if command -v nmcli >/dev/null && nmcli connection show Lyo-Demo >/dev/null 2>&1; then
    nmcli connection modify Lyo-Demo connection.autoconnect yes \
        connection.autoconnect-retries 0 connection.autoconnect-priority 50
fi
echo "Original clock configuration saved in $backup"
chronyc tracking
