#!/usr/bin/python3
"""Refresh clock/DDS after a real change of the Pi's LAN/Wi-Fi addresses.

No velocity commands are produced. Restarting the Agent revokes the board
connection; the operator must explicitly enable driving again in Lyo.
"""
import fcntl
import json
from pathlib import Path
import subprocess

CONTAINERS = ('microros-pi', 'ydlidar-s2', 'x3-astra')


def physical_addresses(links):
    return sorted((link['ifname'], entry['local']) for link in links
                  if link['ifname'].startswith(('eth', 'en', 'wl'))
                  for entry in link.get('addr_info', ())
                  if entry.get('scope') == 'global' and entry.get('family') == 'inet')


def update(checkpoint=Path('/run/lyo-network-addresses.json'), run=subprocess.run,
           maintenance=Path('/run/lyo-maintenance')):
    if maintenance.exists():
        print('Lyo maintenance: leave containers untouched', flush=True)
        return
    result = run(['ip', '-j', '-4', 'address', 'show', 'up'],
                 capture_output=True, text=True, check=True, timeout=3)
    addresses = physical_addresses(json.loads(result.stdout))
    # Refresh DNS too: the Ubuntu clock can appear after the Pi already booted.
    for args in (['chronyc', 'refresh'], ['chronyc', 'online']):
        run(args, capture_output=True, timeout=3, check=False)
    try:
        previous = json.loads(checkpoint.read_text())
    except (OSError, ValueError):
        previous = None
    current = [list(pair) for pair in addresses]
    changed = current != previous
    if current:
        for name in CONTAINERS:
            state = run(['docker', 'inspect', '--format',
                         '{{json .HostConfig.Devices}}|{{.State.Running}}', name],
                        capture_output=True, text=True, timeout=4)
            if state.returncode:
                print(f'Optional container {name} is not installed', flush=True)
                continue
            devices, running = state.stdout.strip().rsplit('|', 1)
            if any(not Path(item['PathOnHost']).exists() for item in json.loads(devices) or ()):
                print(f'Waiting for the USB device of {name}', flush=True)
                continue
            if running == 'true' and not changed:
                continue
            action = 'restart' if running == 'true' else 'start'
            result = run(['docker', action, name], capture_output=True, timeout=25)
            if result.returncode:
                print(f'{name} could not start yet; retry on the next check', flush=True)
    temporary = checkpoint.with_suffix('.tmp')
    temporary.write_text(json.dumps(current) + '\n')
    temporary.replace(checkpoint)
    print('Lyo network state updated', current, flush=True)


if __name__ == '__main__':
    with open('/run/lyo-network-ready.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        update()
