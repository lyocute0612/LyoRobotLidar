"""Yahboom ESP32 MicroROS-Board interfaces and read-only identification."""

import math
import sys
from collections import Counter
from time import monotonic

BOARD_NODE = "YB_Car_Node"
ENCODER_PORTS_TOPIC = "wheel_encoder_ports"
BOARD_OUTPUTS = {
    "odom_raw": "nav_msgs/msg/Odometry", "imu": "sensor_msgs/msg/Imu",
    "battery": "std_msgs/msg/UInt16",
}
ENCODER_OUTPUTS = {
    ENCODER_PORTS_TOPIC: "std_msgs/msg/Int64MultiArray",
    "wheel_encoders": "std_msgs/msg/Int64MultiArray",
    "encoder_fault_ports": "std_msgs/msg/UInt16",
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


def fault_ports(mask):
    return ", ".join(f"M{port + 1}" for port in range(4) if mask & (1 << port))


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


def check_microros(timeout, namespace, *, observe=False, require_encoders=False):
    """Verify the board's graph and fresh telemetry without publishing commands."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from .lidar import has_scan_returns
    from .microros_calibration import PoseMeasurement, planar_pose

    namespace = board_namespace(namespace)
    prefix = namespace.rstrip("/")
    rclpy.init()
    node = rclpy.create_node("lyo_microros_check")
    expected_outputs = BOARD_OUTPUTS | ENCODER_OUTPUTS
    freshness = 1.6
    observation_gap = .55
    try:
        heard, values, endpoint = {}, {}, {}
        received = Counter()
        interrupted = set()
        first_ports = None
        measurement = PoseMeasurement()
        last_scan = last_valid_scan = float("-inf")
        board_ok = False

        def publish_source(kind):
            sources = node.get_publishers_info_by_topic(f"{prefix}/{kind}")
            if not sources:
                return "not advertised", None
            if len(sources) == 1 and (sources[0].node_name, sources[0].node_namespace) == (BOARD_NODE, namespace):
                return "", tuple(sources[0].endpoint_gid)
            return "ambiguous publisher", None

        def source_status(kind, now):
            error, gid = publish_source(kind)
            if error:
                return error
            if gid != endpoint.get(kind):
                return "waiting for valid samples"
            return "live" if now - heard[kind] < freshness else "stale"

        def record(kind):
            def receive(message):
                nonlocal first_ports
                error, gid = publish_source(kind)
                if error:
                    if kind in heard:
                        interrupted.add(kind)
                    return
                if kind in (ENCODER_PORTS_TOPIC, "wheel_encoders"):
                    if len(message.data) != 4:
                        return
                    values[kind] = tuple(message.data)
                    if kind == ENCODER_PORTS_TOPIC and first_ports is None:
                        first_ports = values[kind]
                elif kind == "encoder_fault_ports":
                    if not 0 <= message.data <= 0xF:
                        return
                    values[kind] = message.data
                elif kind == "odom_raw" and observe:
                    pose = planar_pose(message)
                    if pose is None:
                        return
                    measurement.add(pose)
                now = monotonic()
                if kind in heard and (now - heard[kind] >= observation_gap or endpoint[kind] != gid):
                    interrupted.add(kind)
                heard[kind], endpoint[kind] = now, gid
                received[kind] += 1
            return receive

        def receive_scan(message):
            nonlocal last_scan, last_valid_scan
            last_scan = monotonic()
            if has_scan_returns(message):
                last_valid_scan = last_scan

        for kind, type_name in expected_outputs.items():
            node.create_subscription(get_message(type_name), f"{prefix}/{kind}", record(kind),
                                     qos_profile_sensor_data)
        node.create_subscription(get_message("sensor_msgs/msg/LaserScan"), "/scan", receive_scan,
                                 qos_profile_sensor_data)
        started = monotonic()
        stop = started + timeout
        while monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=max(0., min(.15, stop - monotonic())))
            if observe:
                continue
            now = monotonic()
            if now - started < 1. or now - last_valid_scan >= freshness or not all(
                    source_status(kind, now) == "live" for kind in BOARD_OUTPUTS):
                continue
            port_status = source_status(ENCODER_PORTS_TOPIC, now)
            fault_status = source_status("encoder_fault_ports", now)
            if port_status == fault_status == "live" or (not require_encoders and port_status == "not advertised"):
                break
        now = monotonic()
        for kind in (ENCODER_PORTS_TOPIC, "odom_raw"):
            if now - heard.get(kind, -math.inf) >= observation_gap:
                interrupted.add(kind)
        if (BOARD_NODE, namespace) in node.get_node_names_and_namespaces():
            inputs = dict(node.get_subscriber_names_and_types_by_node(BOARD_NODE, namespace))
            board_ok = (all(value in inputs.get(f"{prefix}/{key}", ()) for key, value in BOARD_INPUTS.items())
                        and all(source_status(kind, now) == "live" for kind in BOARD_OUTPUTS))
        print(f"Board {prefix}/{BOARD_NODE}: " + (
            "odometry, IMU and battery received" if board_ok else "missing or ambiguous board interface or telemetry"))
        port_status = source_status(ENCODER_PORTS_TOPIC, now)
        fault_status = source_status("encoder_fault_ports", now)
        fault = values.get("encoder_fault_ports") if fault_status == "live" else None
        print(f"Physical encoders /wheel_encoder_ports: {port_status}.")
        measured_ports = received[ENCODER_PORTS_TOPIC] > 1 and ENCODER_PORTS_TOPIC not in interrupted
        if port_status == "live":
            for i, count in enumerate(values[ENCODER_PORTS_TOPIC]):
                diff = f" · Δ {count - first_ports[i]:+d}" if observe and measured_ports else ""
                state = "fault unknown"
                if fault is not None:
                    state = "fault: no encoder feedback" if fault & (1 << i) else "no fault reported"
                print(f"  M{i + 1}: {count:+d}{diff} · {state}")
            if observe and not measured_ports:
                print("  Encoder observation interrupted or insufficient. Repeat before using deltas.")
        elif port_status == "not advertised" and source_status("wheel_encoders", now) == "live":
            print(f"Wheel positions FL/RL/FR/RR only: {values['wheel_encoders']}.")
        print(f"Encoder fault mask: {fault_status}." if fault is None else
              f"Encoder fault mask: 0x{fault:X}" + (f" · {fault_ports(fault)}" if fault else "."))
        if observe:
            if received["odom_raw"] > 1 and "odom_raw" not in interrupted and source_status("odom_raw", now) == "live":
                x, y, yaw = measurement.result()
                print(f"Raw odometry movement: X {x:+.4f} m · Y {y:+.4f} m · yaw {yaw:+.2f}° accumulated.")
            else:
                print("Raw odometry measurement unavailable or interrupted.")
        print("LiDAR /scan: " + ("valid ranges" if now - last_valid_scan < freshness else
              "messages without valid ranges" if now - last_scan < freshness else "no recent data"))
        ports_ok = port_status == "live" and (not observe or measured_ports)
        if not require_encoders and port_status == "not advertised":
            return 0 if board_ok and (fault == 0 or fault_status == "not advertised") else 1
        return 0 if board_ok and ports_ok and fault == 0 else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class MicroRosDrive:
    """Publish ROS Twist only on explicit arming and with live board odometry."""

    def __init__(self, node, namespace):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, qos_profile_sensor_data
        from std_msgs.msg import Int64MultiArray, UInt16

        self.node, self.namespace = node, board_namespace(namespace)
        prefix = self.namespace.rstrip("/")
        self.twist = Twist
        self.velocity_topic, self.odom_topic = f"{prefix}/cmd_vel", f"{prefix}/odom_raw"
        self.encoder_topic = f"{prefix}/{ENCODER_PORTS_TOPIC}"
        self.publisher = node.create_publisher(Twist, self.velocity_topic, QoSProfile(depth=1))
        node.create_subscription(Odometry, self.odom_topic, self.receive_odom, qos_profile_sensor_data)
        node.create_subscription(UInt16, f"{prefix}/encoder_fault_ports", self.receive_fault, qos_profile_sensor_data)
        node.create_subscription(Int64MultiArray, self.encoder_topic, self.receive_encoders, qos_profile_sensor_data)
        self.feedback = self.sent = self.valid_graph = False
        self.encoder_fault_ports = 0
        self.encoder_counts = None
        self.checked_at = float("-inf")

    def receive_odom(self, msg):
        twist = msg.twist.twist
        self.feedback = (bool(msg.header.frame_id) and
                         all(map(math.isfinite, (twist.linear.x, twist.linear.y, twist.angular.z))))

    def receive_fault(self, msg):
        if 0 <= msg.data <= 0xF:
            self.encoder_fault_ports = msg.data

    def receive_encoders(self, msg):
        sources = self.node.get_publishers_info_by_topic(self.encoder_topic)
        if (len(msg.data) == 4 and len(sources) == 1
                and (sources[0].node_name, sources[0].node_namespace) == (BOARD_NODE, self.namespace)):
            self.encoder_counts = tuple(msg.data)

    def read_encoders(self):
        counts, self.encoder_counts = self.encoder_counts, None
        return counts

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
        return fresh and not self.encoder_fault_ports and self.check_graph()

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
