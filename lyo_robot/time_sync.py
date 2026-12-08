"""Configuration and read-only checks for a local Ubuntu clock reference.

The server uses chronyd -x with no upstreams: it exports Ubuntu's actual
system clock, including offline use, without competing with its NTP client.
"""

import argparse
from ipaddress import IPv4Network
from pathlib import Path
import re
import socket
import struct
import time

PORT = 1123
DEFAULT_NETWORKS = ('192.168.1.0/24', '10.42.51.0/24', '192.168.77.0/24')
PRIVATE_NETWORKS = tuple(IPv4Network(n) for n in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))


def server_config(runtime, networks=DEFAULT_NETWORKS):
    runtime = Path(runtime)
    if not runtime.is_absolute() or any(c.isspace() or c == '"' for c in str(runtime)):
        raise ValueError('Use an absolute runtime directory without quotes/newlines')
    allowed = [str(IPv4Network(n, strict=True)) for n in networks]
    if not allowed:
        raise ValueError('At least one private network is required')
    for network in allowed:
        if not any(IPv4Network(network).subnet_of(n) for n in PRIVATE_NETWORKS):
            raise ValueError('Only private networks may use the robot clock')
    return '\n'.join((
        '# Managed by Lyo. Read-only wall-clock server; run with -x.',
        f'port {PORT}', 'bindaddress 0.0.0.0', 'local stratum 10',
        'cmdport 0', 'bindcmdaddress /', f'pidfile {runtime}/chronyd.pid', 'allow 127.0.0.1',
        *(f'allow {network}' for network in allowed), '',
    ))


def client_config(host):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.-]{0,252}', host):
        raise ValueError('Invalid Ubuntu hostname/address')
    sources = tuple(dict.fromkeys((host, '10.42.51.1', '192.168.77.1')))
    return '\n'.join((
        '# Managed by Lyo. Ubuntu is the only clock authority, also offline.',
        *(f'server {source} port {PORT} iburst minpoll 2 maxpoll 4 maxdelay 0.5'
          for source in sources),
        'makestep 0.1 -1', 'rtcsync', 'driftfile /var/lib/chrony/chrony.drift',
        'logdir /var/log/chrony', 'port 0', 'cmdport 0', '',
    ))


def query_clock(host, port=PORT, timeout=1.):
    """Return server-minus-local offset and network delay; never set a clock."""
    address = socket.gethostbyname(host)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        sock.connect((address, port))
        start = time.time()
        seconds = start + 2208988800
        transmit = struct.pack('!II', int(seconds) & 0xffffffff,
                               int((seconds % 1) * 2**32))
        request = bytes([0x23]) + bytes(39) + transmit
        sock.send(request)
        reply = sock.recv(512)
        end = time.time()
    if (len(reply) < 48 or reply[0] & 7 != 4 or reply[0] >> 6 == 3
            or not 1 <= reply[1] <= 15 or reply[24:32] != transmit):
        raise ValueError('Invalid or unsynchronised NTP response')
    def stamp(offset):
        s, fraction = struct.unpack_from('!II', reply, offset)
        value = s - 2208988800 + fraction / 2**32
        return value + round((start - value) / 2**32) * 2**32
    received, sent = stamp(32), stamp(40)
    return ((received - start) + (sent - end)) / 2, (end - start) - (sent - received)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    server = sub.add_parser('server-config')
    server.add_argument('--runtime', type=Path, required=True)
    server.add_argument('--allow', action='append')
    client = sub.add_parser('client-config')
    client.add_argument('--host', required=True)
    check = sub.add_parser('check')
    check.add_argument('host')
    check.add_argument('--port', type=int, default=PORT)
    args = parser.parse_args()
    if args.action == 'server-config':
        print(server_config(args.runtime, args.allow or DEFAULT_NETWORKS), end='')
    elif args.action == 'client-config':
        print(client_config(args.host), end='')
    else:
        offset, delay = query_clock(args.host, args.port)
        print(f'Clock offset {offset:+.6f} s; network delay {delay:.6f} s')


if __name__ == '__main__':
    main()
