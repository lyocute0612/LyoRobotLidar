"""Workstation endpoint for the manual-drive connection."""

import json
from time import monotonic
from uuid import uuid4

from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int64MultiArray, String

from ..drive import COMMAND_TIMEOUT, DRIVE_PERIOD, command_qos, decode, drive_topic, token
from ..yahboom import STOP

STATUS_TIMEOUT = 0.45


class DriveLink:
    def __init__(self, node, mode):
        self.mode = mode
        self.owner = uuid4().hex
        self.lease = ""
        self.sequence = 0
        self.status = {}
        self.status_at = -100.0
        self.counts = ()
        self.encoder_at = -100.0
        self.sent_at = -100.0
        self.armed_at = -100.0
        self.publisher = node.create_publisher(String, drive_topic(mode, "command"), command_qos())
        node.create_subscription(String, drive_topic(mode, "status"), self.receive_status, qos_profile_sensor_data)
        node.create_subscription(Int64MultiArray, drive_topic(mode, "encoders"), self.receive_encoders,
                                 qos_profile_sensor_data)

    def receive_status(self, message):
        status = decode(message.data)
        if (token(status.get("lease")) and type(status.get("ready")) is bool
                and (status.get("owner") == "" or token(status.get("owner")))):
            self.status = status
            self.status_at = monotonic()

    def receive_encoders(self, message):
        if len(message.data) == 4:
            self.counts = tuple(message.data)
            self.encoder_at = monotonic()

    def connected(self, now):
        return now - self.status_at < STATUS_TIMEOUT and self.status.get("ready", False)

    def available(self, now):
        return self.connected(now) and not self.status["owner"]

    def can_move(self, now):
        return (bool(self.lease) and self.connected(now) and self.status["lease"] == self.lease
                and self.status["owner"] == self.owner)

    def arm(self):
        now = monotonic()
        if not self.available(now):
            return False
        self.lease = self.status["lease"]
        self.armed_at = now
        self.send(STOP, now)
        return True

    def send(self, velocity, now, *, active=True):
        self.sequence += 1
        message = {"lease": self.lease, "owner": self.owner, "seq": self.sequence,
                   "active": active, "velocity": velocity}
        self.publisher.publish(String(data=json.dumps(message)))
        self.sent_at = now

    def disarm(self):
        if self.lease:
            self.send(STOP, monotonic(), active=False)
            self.lease = ""

    def tick(self, now, velocity):
        if not self.lease:
            return False
        acknowledged = self.can_move(now)
        pending = (now - self.armed_at < COMMAND_TIMEOUT and self.available(now)
                   and self.status["lease"] == self.lease)
        if not acknowledged and not pending:
            self.disarm()
            return False
        if now - self.sent_at >= DRIVE_PERIOD:
            self.send(velocity if acknowledged else STOP, now)
        return True
