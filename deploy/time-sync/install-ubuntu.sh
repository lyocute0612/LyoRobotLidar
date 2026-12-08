#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
project=$(dirname -- "$(dirname -- "$here")")
data="$HOME/.local/share/lyorobotlidar/time"
config="$HOME/.config/lyorobotlidar/time"
runtime="${XDG_RUNTIME_DIR:?Run as the Ubuntu desktop user}/lyo-clock"
mkdir -p -- "$data" "$config" "$HOME/.config/systemd/user"
if [ ! -x "$data/chronyd" ]; then
    if command -v chronyd >/dev/null; then
        ln -s "$(command -v chronyd)" "$data/chronyd"
    else
        packages=$(mktemp -d)
        trap 'rm -rf -- "$packages"' EXIT
        (cd -- "$packages" && apt-get download chrony)
        package=$(find "$packages" -maxdepth 1 -name 'chrony_*.deb' -print -quit)
        test -n "$package"
        dpkg-deb --extract "$package" "$data/runtime"
        ln -s "$data/runtime/usr/sbin/chronyd" "$data/chronyd"
    fi
fi
PYTHONPATH="$project${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -m lyo_robot.time_sync \
    server-config --runtime "$runtime" "$@" > "$config/chrony.conf.new"
"$data/chronyd" -p -f "$config/chrony.conf.new" >/dev/null
mv -- "$config/chrony.conf.new" "$config/chrony.conf"
cat > "$HOME/.config/systemd/user/lyo-clock.service" <<'UNIT'
[Unit]
Description=Lyo local clock reference for Raspberry Pi

[Service]
ExecStart="%h/.local/share/lyorobotlidar/time/chronyd" -d -x -U -u %u -f "%h/.config/lyorobotlidar/time/chrony.conf"
RuntimeDirectory=lyo-clock
RuntimeDirectoryMode=0700
Restart=on-failure
RestartSec=3
NoNewPrivileges=true
ProtectSystem=strict
ProtectHome=read-only
ReadWritePaths=%t/lyo-clock

[Install]
WantedBy=default.target
UNIT
systemctl --user daemon-reload
systemctl --user enable lyo-clock.service
systemctl --user restart lyo-clock.service
PYTHONPATH="$project${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 - <<'PY'
import time
from lyo_robot.time_sync import query_clock
for attempt in range(12):
    try:
        offset, delay = query_clock('127.0.0.1', timeout=.3)
        assert abs(offset) < .05
        print(f'Local clock server ready: offset={offset:+.6f}s')
        break
    except (OSError, ValueError):
        time.sleep(.2)
else:
    raise SystemExit('Clock server did not become ready; inspect journalctl --user -u lyo-clock')
PY
systemctl --user is-active lyo-clock.service
