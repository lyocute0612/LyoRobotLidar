"""Emulate the board's USB configuration window using a Linux pseudo-terminal."""

import os
import pty
import signal
import struct
import tty
from time import monotonic


def frame(address, payload, *, direction=0xf7):
    packet = bytes((0xff, direction, 5 + len(payload), address)) + payload
    return packet + bytes((sum(packet) & 0xff,))


class ConfigBoard:
    """Keep pending values in virtual flash until a reboot applies them."""

    defaults = {
        1: b"lyo-simulation", 2: b"test-only", 3: bytes((127, 0, 0, 1)), 4: struct.pack("<H", 8090),
        5: b"\x01\x00", 6: struct.pack("<H", 20), 7: struct.pack("<I", 921600), 8: b"\x00\x00",
        9: struct.pack("<hhh", 100, 20, 20), 10: struct.pack("<hhh", 100, 0, 20), 11: b"\x00",
    }

    def __init__(self):
        self.pending = self.defaults.copy()
        self.buffer = bytearray()
        self.reboot()

    def reboot(self):
        self.active = self.pending.copy()
        self.config_until = monotonic() + 5

    def consume(self, data):
        self.buffer.extend(data)
        response = bytearray()
        while True:
            head = self.buffer.find(b"\xff\xf8")
            if head < 0:
                self.buffer[:] = b"\xff" if self.buffer.endswith(b"\xff") else b""
                break
            del self.buffer[:head]
            if len(self.buffer) < 3:
                break
            length = self.buffer[2]
            if not 5 <= length <= 69:
                del self.buffer[0]
                continue
            if len(self.buffer) < length:
                break
            packet = bytes(self.buffer[:length])
            if sum(packet[:-1]) & 0xff != packet[-1]:
                del self.buffer[0]
                continue
            del self.buffer[:length]
            if monotonic() < self.config_until:
                response.extend(self.respond(packet[3], packet[4:-1]))
        return response

    def respond(self, address, payload):
        if address == 0x50 and len(payload) == 2:
            requested = payload[0]
            if requested == 0x51:
                return frame(requested, b"\x02\x00\x00")
            if requested in self.pending:
                return frame(requested, self.pending[requested][:39])
        elif address == 8 and len(payload) == 2 and payload[0] in (1, 2):
            new_offsets = bytearray(self.pending[address])
            new_offsets[payload[0] - 1] = payload[1]
            self.pending[address] = bytes(new_offsets)
        elif address == 0x21 and payload == b"\x5f\x5f":
            self.pending = self.defaults.copy()
        elif address == 0x20 and payload == b"\x5f\x5f":
            self.reboot()
        elif address in (1, 2, 11) and 1 <= len(payload) <= 39:
            self.pending[address] = payload
        elif address in (3, 4, 5, 6, 7, 9, 10) and len(payload) == len(self.defaults[address]):
            self.pending[address] = payload
        return b""


def run_config_sim():
    board = ConfigBoard()
    master, slave = pty.openpty()
    tty.setraw(slave)
    old = signal.signal(signal.SIGUSR1, lambda *_: board.reboot())
    try:
        print(f"{os.ttyname(slave)} (virtual MicroROS USB; PID {os.getpid()}; SIGUSR1 resets it)", flush=True)
        while True:
            data = board.consume(os.read(master, 4096))
            if data:
                os.write(master, data)
    except KeyboardInterrupt:
        return 0
    finally:
        signal.signal(signal.SIGUSR1, old)
        os.close(master)
        os.close(slave)
