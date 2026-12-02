"""Serial transport for the Yahboom ROSMASTER X3 and a simulated board."""

import struct
from time import monotonic, sleep

X3_TYPE = 1
ENCODER_REPORT = 0x0D
MOTION_COMMAND = 0x12
AUTO_REPORT = 0x01
REQUEST_REPORT = 0x50
VERSION_REPORT = 0x51
STOP = (0.0, 0.0, 0.0)
SIM_TURN_RADIUS = .15

REPORT_HEADER = b"\xff\xfb"
COMMAND_HEADER = b"\xff\xfc"
ENCODERS = struct.Struct("<4i")
MOTION = struct.Struct("<B3h")


def command_packet(function, payload):
    body = bytes((len(payload) + 3, function)) + payload
    return COMMAND_HEADER + body + bytes((sum(body) & 0xFF,))


class EncoderReports:
    def __init__(self):
        self.buffer = bytearray()
        self.firmware = None

    def feed(self, data):
        self.buffer.extend(data)
        newest = None
        while True:
            start = self.buffer.find(REPORT_HEADER)
            if start < 0:
                self.buffer[:] = b"\xff" if self.buffer.endswith(b"\xff") else b""
                return newest
            del self.buffer[:start]
            if len(self.buffer) < 3:
                return newest
            length = self.buffer[2]
            if not 3 <= length <= 64:
                del self.buffer[0]
                continue
            end = length + 2
            if len(self.buffer) < end:
                return newest
            if sum(self.buffer[2:end - 1]) & 0xFF != self.buffer[end - 1]:
                del self.buffer[0]
                continue
            if self.buffer[3] == ENCODER_REPORT and length == ENCODERS.size + 3:
                newest = ENCODERS.unpack_from(self.buffer, 4)
            elif self.buffer[3] == VERSION_REPORT and length == 5:
                self.firmware = tuple(self.buffer[4:6])
            del self.buffer[:end]


class YahboomBoard:
    def __init__(self, port, *, probe_only=False):
        import serial

        self.serial = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.04, exclusive=True)
        self.serial.dtr = self.serial.rts = False
        self.serial.port = port
        self.serial.open()
        self.reports = EncoderReports()
        self.control_enabled = not probe_only
        try:
            self.firmware = self.identify()
            if self.control_enabled:
                self.set_velocity(STOP)
                self.write(AUTO_REPORT, b"\x01\x00")
        except BaseException:
            self.serial.close()
            raise

    def identify(self):
        for _ in range(2):
            self.write(REQUEST_REPORT, bytes((VERSION_REPORT, 0)))
            deadline = monotonic() + .40
            while monotonic() < deadline:
                self.read_encoders()
                if self.reports.firmware is not None:
                    return self.reports.firmware
                sleep(.015)
        raise OSError("The device did not answer the Yahboom firmware query.")

    def write(self, function, payload):
        packet = command_packet(function, payload)
        if self.serial.write(packet) != len(packet):
            raise OSError("Incomplete write to Yahboom controller.")

    def set_velocity(self, velocity):
        self.write(MOTION_COMMAND, MOTION.pack(X3_TYPE, *(round(axis * 1000) for axis in velocity)))

    def read_encoders(self):
        return self.reports.feed(self.serial.read(4096))

    def close(self):
        try:
            if self.control_enabled:
                self.set_velocity(STOP)
        finally:
            self.serial.close()


class SimulatedYahboom:
    """Exercise the drive path without opening a device or assuming real wheel calibration."""

    def __init__(self):
        self.velocity = STOP
        self.counts = [0.0] * 4
        self.updated = monotonic()

    def set_velocity(self, velocity):
        self.velocity = velocity

    def read_encoders(self):
        now = monotonic()
        elapsed, self.updated = now - self.updated, now
        self.step(elapsed)
        return tuple(round(count) for count in self.counts)

    def step(self, elapsed):
        self.integrate(self.velocity, elapsed)

    def integrate(self, velocity, elapsed):
        for index, distance in enumerate(wheel_velocities(velocity)):
            self.counts[index] += 2000 * elapsed * distance

    def close(self):
        self.set_velocity(STOP)


def wheel_velocities(velocity):
    vx, vy, turn = velocity
    yaw = turn * SIM_TURN_RADIUS
    return vx - vy - yaw, vx + vy - yaw, vx + vy + yaw, vx - vy + yaw


def body_velocity(wheels):
    a, b, c, d = wheels
    return (a + b + c + d) / 4, (-a + b + c - d) / 4, (-a - b + c + d) / (4 * SIM_TURN_RADIUS)
