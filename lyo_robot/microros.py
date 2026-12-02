"""Yahboom ESP32 MicroROS-Board interfaces and read-only identification."""

import math
import sys
from time import monotonic

BOARD_NODE = "YB_Car_Node"
BOARD_OUTPUTS = {
    "odom_raw": "nav_msgs/msg/Odometry", "imu": "sensor_msgs/msg/Imu",
    "scan": "sensor_msgs/msg/LaserScan", "battery": "std_msgs/msg/UInt16",
}
BOARD_INPUTS = {
    "cmd_vel": "geometry_msgs/msg/Twist", "beep": "std_msgs/msg/UInt16",
    "servo_s1": "std_msgs/msg/Int32", "servo_s2": "std_msgs/msg/Int32",
}
SERVO_LIMITS = {"servo_s1": (-90, 90), "servo_s2": (-90, 20)}
SIM_BOARD = "/x3/sim/microros"
VERSION_REQUEST = bytes.fromhex("ff f8 07 50 51 00 9f")


def board_namespace(value):
    return "/" + value.strip("/") if value.strip("/") else "/"


def unpack_version(data):
    for index in range(len(data) - 7):
        packet = data[index:index + 8]
        if packet[:4] == b"\xff\xf7\x08\x51" and sum(packet[:-1]) & 0xff == packet[-1]:
            return tuple(packet[4:7])
    return None


def probe_microros(port):
    """Ask for version only during the configuration window after a manual reset."""
    try:
        import serial

        with serial.Serial(baudrate=115200, timeout=.06, write_timeout=.15, exclusive=True) as link:
            link.dtr = link.rts = False
            link.port = str(port)
            link.open()
            deadline = monotonic() + 4
            data = b""
            while monotonic() < deadline:
                link.write(VERSION_REQUEST)
                data = (data + link.read(96))[-256:]
                result = unpack_version(data)
                if result is not None:
                    print("Yahboom MicroROS firmware " + ".".join(map(str, result)))
                    return 0
    except (ImportError, OSError) as exc:
        print(f"Cannot query the MicroROS board: {exc}", file=sys.stderr)
        return 1
    print("No MicroROS firmware reply. Check the port and the 5-second configuration window.",
          file=sys.stderr)
    return 1


def check_microros(timeout, namespace):
    """Verify the board's graph and fresh telemetry without publishing commands."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from .lidar import has_scan_returns

    namespace = board_namespace(namespace)
    prefix = namespace.rstrip("/")
    rclpy.init()
    node = rclpy.create_node("lyo_microros_check")
    try:
        heard = {}
        scan_has_hits = False
        board_telemetry = ("odom_raw", "imu", "battery")

        def record(kind):
            def receive(message):
                nonlocal scan_has_hits
                heard[kind] = monotonic()
                if kind == "scan":
                    scan_has_hits |= has_scan_returns(message)
            return receive

        for kind, type_name in BOARD_OUTPUTS.items():
            node.create_subscription(get_message(type_name), f"{prefix}/{kind}", record(kind),
                                     qos_profile_sensor_data)
        stop = monotonic() + timeout
        while monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=.15)
            if (BOARD_NODE, namespace) not in node.get_node_names_and_namespaces():
                continue
            inputs = dict(node.get_subscriber_names_and_types_by_node(BOARD_NODE, namespace))
            outputs = dict(node.get_publisher_names_and_types_by_node(BOARD_NODE, namespace))
            if (all(value in inputs.get(f"{prefix}/{key}", ()) for key, value in BOARD_INPUTS.items())
                    and all(value in outputs.get(f"{prefix}/{key}", ()) for key, value in BOARD_OUTPUTS.items())
                    and all(monotonic() - heard.get(key, float("-inf")) < 1.6 for key in board_telemetry)
                    and all(len(node.get_publishers_info_by_topic(f"{prefix}/{key}")) == 1
                            for key in board_telemetry)):
                print(f"{prefix}/{BOARD_NODE}: cmd_vel, beep, S1/S2, odometry, IMU, LiDAR, battery")
                print("ROS scan: valid ranges" if scan_has_hits else
                      "ROS scan: messages without valid ranges" if "scan" in heard else "ROS scan: no messages yet")
                return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(f"Incomplete or ambiguous {prefix}/{BOARD_NODE} interface. Telemetry received: "
          f"{', '.join(sorted(heard)) or 'none'}", file=sys.stderr)
    return 1


class MicroRosDrive:
    """Publish ROS Twist only on explicit arming and with live board odometry."""

    def __init__(self, node, namespace):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, qos_profile_sensor_data

        self.node, self.namespace = node, board_namespace(namespace)
        prefix = self.namespace.rstrip("/")
        self.twist = Twist
        self.velocity_topic, self.odom_topic = f"{prefix}/cmd_vel", f"{prefix}/odom_raw"
        self.publisher = node.create_publisher(Twist, self.velocity_topic, QoSProfile(depth=1))
        node.create_subscription(Odometry, self.odom_topic, self.receive_odom, qos_profile_sensor_data)
        self.feedback = self.sent = self.valid_graph = False
        self.checked_at = float("-inf")

    def receive_odom(self, msg):
        twist = msg.twist.twist
        self.feedback = (bool(msg.header.frame_id) and
                         all(map(math.isfinite, (twist.linear.x, twist.linear.y, twist.angular.z))))

    def check_graph(self):
        now = monotonic()
        if now - self.checked_at < .10:
            return self.valid_graph
        self.checked_at = now
        sources = self.node.get_publishers_info_by_topic(self.odom_topic)
        targets = self.node.get_subscriptions_info_by_topic(self.velocity_topic)
        publishers = self.node.get_publishers_info_by_topic(self.velocity_topic)
        self.valid_graph = (len(sources) == 1 and (sources[0].node_name, sources[0].node_namespace)
                            == (BOARD_NODE, self.namespace)
                            and any((target.node_name, target.node_namespace) == (BOARD_NODE, self.namespace)
                                    for target in targets)
                            and len(publishers) == 1 and publishers[0].node_name == self.node.get_name())
        return self.valid_graph

    def consume_feedback(self):
        fresh, self.feedback = self.feedback, False
        return fresh and self.check_graph()

    def set_velocity(self, velocity, armed):
        if not armed or not self.check_graph():
            self.close()
            return
        msg = self.twist()
        msg.linear.x, msg.linear.y, msg.angular.z = velocity
        self.publisher.publish(msg)
        self.sent = True

    def close(self):
        if self.sent:
            self.publisher.publish(self.twist())
            self.sent = False
