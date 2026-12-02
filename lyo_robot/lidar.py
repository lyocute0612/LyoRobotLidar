"""Launch the YDLIDAR, normalize scans and estimate odometry from LiDAR."""

import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import monotonic_ns

from .ros_runtime import LiveSensorClock, ros, spin, write_yaml
from .topics import STABLE_SCAN


def parse_laser_mount(fields):
    x, y, z, yaw = (float(text.strip().replace(",", ".").replace("−", "-")) for text in fields)
    if not all(map(math.isfinite, (x, y, z, yaw))) or z < 0 or not -180 <= yaw <= 180:
        raise ValueError("Invalid mount coordinates or yaw")
    return x / 100, y / 100, z / 100, math.radians(yaw)


def load_laser_mount(path):
    try:
        values = json.loads(path.read_text())
        if (isinstance(values, list) and len(values) == 4
                and all(type(value) in (float, int) and math.isfinite(value) for value in values)
                and values[2] >= 0 and abs(values[3]) <= math.pi):
            return tuple(values)
    except (OSError, ValueError, OverflowError):
        pass
    return None


def save_laser_mount(path, mount):
    with NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as output:
        temporary = Path(output.name)
    try:
        temporary.write_text(json.dumps(mount, allow_nan=False) + "\n")
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def lidar(args, state):
    config = write_yaml(state, "lidar.yaml", {
        "ydlidar_ros2_driver_node": {"ros__parameters": {
            "port": args.port, "frame_id": "laser_frame", "baudrate": 115200,
            "lidar_type": 1, "device_type": 0, "sample_rate": 3,
            "isSingleChannel": True, "support_motor_dtr": True,
            "reversion": False, "inverted": False, "range_min": 0.1, "range_max": 8.0,
        }},
    })
    return ros("run", "ydlidar_ros2_driver", "ydlidar_ros2_driver_node",
               "--ros-args", "--params-file", config)


def odometry(args, state):
    config = write_yaml(state, "rf2o.yaml", {
        "CLaserOdometry2DNode": {"ros__parameters": {
            "laser_scan_topic": args.scan_topic, "odom_topic": "/odom",
            "base_frame_id": args.base_frame, "odom_frame_id": "odom",
            "publish_tf": True, "init_pose_from_topic": "", "freq": 12.0,
        }},
    })
    return ros("run", "rf2o_laser_odometry", "rf2o_laser_odometry_node",
               "--ros-args", "--params-file", config, "--log-level", "error")


def has_scan_returns(message):
    return any(math.isfinite(value) and 0 < value and message.range_min <= value <= message.range_max
               for value in message.ranges)


def normalize_scan(message, samples):
    span = message.angle_max - message.angle_min
    input_count = len(message.ranges)
    if (input_count < 2 or not math.isfinite(span) or span <= 0 or message.angle_increment <= 0
            or not has_scan_returns(message)):
        return None
    # The YDLIDAR sweeps the same angles with a variable number of measurements.
    # Nearest-neighbor sampling preserves discontinuities at obstacle edges.
    indexes = [round(index * (input_count - 1) / (samples - 1)) for index in range(samples)]
    message.angle_increment = span / (samples - 1)
    message.time_increment *= (input_count - 1) / (samples - 1)
    message.ranges = [message.ranges[index] for index in indexes]
    message.intensities = ([message.intensities[index] for index in indexes]
                           if len(message.intensities) == input_count else [])
    return message


def stable_scan(samples):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("x3_scan_stable")
    publisher = node.create_publisher(LaserScan, STABLE_SCAN, 5)
    clock = LiveSensorClock()

    def receive(message):
        adjusted = normalize_scan(message, samples)
        if adjusted is not None and clock.align(adjusted.header, node.get_clock().now().nanoseconds,
                                                monotonic_ns()):
            publisher.publish(adjusted)

    node.create_subscription(LaserScan, "/scan", receive, qos_profile_sensor_data)
    spin(node, rclpy)
