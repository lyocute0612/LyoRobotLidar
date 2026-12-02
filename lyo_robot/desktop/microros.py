"""MicroROS telemetry and virtual bench controls for the Lyo desktop."""

import math
from time import monotonic

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt16, UInt16MultiArray
from std_srvs.srv import SetBool, Trigger

from ..microros import SIM_BOARD
from .toolkit import GLib, Gtk


class BoardPanel:
    def __init__(self, node):
        self.window = None
        self.state = self.voltage = self.pose = self.gyro = None
        self.received = 0.
        self.reference = None
        node.create_subscription(UInt16MultiArray, f"{SIM_BOARD}/state", self.receive_state, qos_profile_sensor_data)
        node.create_subscription(UInt16, "/battery", self.receive_voltage, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self.receive_pose, qos_profile_sensor_data)
        node.create_subscription(Imu, "/imu/data", self.receive_imu, qos_profile_sensor_data)
        self.services = {key: node.create_client(service, f"{SIM_BOARD}/{key}")
                         for key, service in (("agent", SetBool), ("low_battery", SetBool),
                                              ("key", Trigger), ("reset", Trigger))}

    def receive_state(self, message):
        if len(message.data) == 6:
            self.state, self.received = tuple(message.data), monotonic()

    def receive_voltage(self, message):
        self.voltage = message.data / 10.

    def receive_pose(self, message):
        pose = message.pose.pose
        self.pose = (pose.position.x, pose.position.y, 2 * math.atan2(pose.orientation.z, pose.orientation.w))

    def receive_imu(self, message):
        self.gyro = message.angular_velocity.z

    def open(self, parent):
        if self.window is not None:
            self.window.present()
            return
        window = Gtk.Window(title="Bo MicroROS giả lập", transient_for=parent, destroy_with_parent=True,
                            default_width=460)
        self.window = window
        self.window.connect("destroy", self.on_close)
        panel = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12, margin=18)
        self.readings = Gtk.Label(xalign=0, wrap=True, lines=4)
        panel.pack_start(self.readings, False, False, 0)
        panel.pack_start(Gtk.Separator(), False, False, 0)

        self.outputs = self.buttons(("Bấm nút bo", lambda _: self.request("key", Trigger.Request())))
        panel.pack_start(self.outputs, False, False, 0)
        panel.pack_start(Gtk.Separator(), False, False, 0)
        self.agent_button = Gtk.Button(label="Ngắt agent")
        self.agent_button.connect("clicked", self.toggle_agent)
        faults = self.buttons(
            ("Khởi động lại bo", lambda _: self.request("reset", Trigger.Request())),
            ("Đặt mốc đo", self.mark_pose),
        )
        faults.pack_start(self.agent_button, False, False, 0)
        panel.pack_start(faults, False, False, 0)
        self.low_battery = Gtk.CheckButton(label="Giả lập pin yếu")
        self.low_battery.set_active(self.voltage is not None and self.voltage < 7.)
        self.low_battery.connect("toggled", lambda button: self.request(
            "low_battery", SetBool.Request(data=button.get_active())))
        panel.pack_start(self.low_battery, False, False, 0)
        self.feedback = Gtk.Label(xalign=0, wrap=True)
        panel.pack_start(self.feedback, False, False, 0)
        window.add(panel)
        self.refresh()
        window.show_all()
        self.timer = GLib.timeout_add(110, self.refresh)

    def buttons(self, *options):
        row = Gtk.Box(spacing=8, homogeneous=True)
        for title, action in options:
            button = Gtk.Button(label=title)
            button.connect("clicked", action)
            row.pack_start(button, True, True, 0)
        return row

    def mark_pose(self, _):
        if self.pose is not None and self.state and self.state[0]:
            self.reference = self.pose
            self.feedback.set_text("Đã đặt mốc để đo độ dời và góc quay.")

    def request(self, key, data):
        client = self.services[key]
        if client.service_is_ready():
            client.call_async(data)
        else:
            self.feedback.set_text("Bo chưa sẵn sàng. Hãy thử lại khi có dữ liệu.")

    def toggle_agent(self, _):
        if self.state:
            self.request("agent", SetBool.Request(data=not self.state[0]))

    def refresh(self):
        fresh = self.state is not None and monotonic() - self.received < 1.
        online, _, _, _, led, reset = self.state if fresh else (0, 0, 0, 0, 0, 0)
        self.outputs.set_sensitive(bool(online))
        self.agent_button.set_sensitive(fresh and not reset)
        self.agent_button.set_label("Ngắt agent" if online else "Nối lại agent")
        if not fresh:
            report = "Đang chờ bo giả lập…"
        else:
            status = "Đang khởi động" if reset else ("Đã kết nối" if online else "Mất kết nối")
            volts = "–" if self.voltage is None or not online else f"{self.voltage:.1f} V"
            rate = "–" if self.gyro is None or not online else f"{math.degrees(self.gyro):+.1f} °/s"
            report = f"{status}   ·   Pin {volts}   ·   LED {'sáng' if led else 'tắt'}\nIMU {rate}"
            if self.reference and self.pose and online:
                x, y, yaw = (value - start for value, start in zip(self.pose, self.reference))
                report += f"   ·   Từ mốc {math.hypot(x, y):.2f} m / {math.degrees(math.remainder(yaw, math.tau)):+.1f}°"
        self.readings.set_text(report)
        return True

    def on_close(self, *_):
        GLib.source_remove(self.timer)
        self.window = None
