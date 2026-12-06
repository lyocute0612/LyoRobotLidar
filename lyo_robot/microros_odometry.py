"""Adapt board odometry to Lyo's odom frame without commanding the robot."""

from math import cos, hypot, isfinite, sin
from time import monotonic_ns

from .microros import BOARD_NODE, board_namespace
from .microros_calibration import CalibratedOdometry, calibration_path, load_odometry_scales
from .ros_runtime import LiveSensorClock, spin, stamp_ns

MICROROS_BASE = "base_footprint"
NODE_NAME = "lyo_microros_odometry"


def normalize_odom(message, prefix, now):
    """Validate a live MicroROS sample and retain its pose, twist and covariance."""
    if (message.header.frame_id not in ("odom_frame", "odom", f"{prefix}/odom_frame")
            or message.child_frame_id not in (MICROROS_BASE, f"{prefix}/{MICROROS_BASE}")):
        return None
    stamp = stamp_ns(message.header)
    if stamp <= 0 or not -250_000_000 <= now - stamp <= 750_000_000:
        return None
    p, q = message.pose.pose.position, message.pose.pose.orientation
    linear, angular = message.twist.twist.linear, message.twist.twist.angular
    if not all(map(isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w, linear.x, linear.y, linear.z,
                              angular.x, angular.y, angular.z, *message.pose.covariance,
                              *message.twist.covariance))):
        return None
    norm = hypot(q.x, q.y, q.z, q.w)
    if not .5 <= norm <= 1.5:
        return None
    q.x, q.y, q.z, q.w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    message.header.frame_id, message.child_frame_id = "odom", MICROROS_BASE
    return message


def run_microros_odom(args):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    namespace = board_namespace(args.namespace)
    prefix = namespace.rstrip("/")
    source = f"{prefix}/odom_raw"
    path = calibration_path()
    scales = load_odometry_scales(path) if not prefix else None
    rclpy.init()
    node = rclpy.create_node(NODE_NAME)
    publisher = tf = static_tf = None
    graph_ok = False
    last_stamp = 0
    clock = LiveSensorClock()
    calibration = None
    endpoint = None
    if scales is not None:
        node.get_logger().info(f"Using odometry calibration from {path}: {scales}")

    def check_graph():
        nonlocal graph_ok, publisher, endpoint, calibration, last_stamp, clock
        feeds = node.get_publishers_info_by_topic(source)
        others = node.get_publishers_info_by_topic("/odom")
        conflict = len(others) > int(publisher is not None) or any(
            (ep.node_name, ep.node_namespace) != (NODE_NAME, "/") for ep in others)
        graph_ok = (len(feeds) == 1 and (feeds[0].node_name, feeds[0].node_namespace)
                    == (BOARD_NODE, namespace) and not conflict)
        if graph_ok:
            current = tuple(feeds[0].endpoint_gid)
            if current != endpoint:
                endpoint = current
                last_stamp = 0
                clock = LiveSensorClock()
                calibration = CalibratedOdometry(scales) if scales is not None else None
        if not graph_ok and publisher is not None:
            node.destroy_publisher(publisher)
            publisher = None

    def receive(message):
        nonlocal publisher, tf, static_tf, last_stamp
        if not graph_ok:
            return
        now = node.get_clock().now()
        if not clock.align(message.header, now.nanoseconds, monotonic_ns()):
            return
        output = normalize_odom(message, prefix, now.nanoseconds)
        if output is None or stamp_ns(output.header) == last_stamp:
            return
        last_stamp = stamp_ns(output.header)
        if calibration is not None:
            calibration.apply(output)
        if publisher is None:
            publisher = node.create_publisher(Odometry, "/odom", 8)
        if tf is None:
            tf = TransformBroadcaster(node)
        if args.laser_mount and static_tf is None:
            x, y, z, yaw = args.laser_mount
            mount = TransformStamped()
            mount.header.stamp, mount.header.frame_id = now.to_msg(), MICROROS_BASE
            mount.child_frame_id = "laser_frame"
            mount.transform.translation.x, mount.transform.translation.y, mount.transform.translation.z = x, y, z
            mount.transform.rotation.z, mount.transform.rotation.w = sin(yaw / 2), cos(yaw / 2)
            static_tf = StaticTransformBroadcaster(node)
            static_tf.sendTransform(mount)
        publisher.publish(output)
        transform = TransformStamped(header=output.header, child_frame_id=output.child_frame_id)
        p = output.pose.pose.position
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = p.x, p.y, p.z
        transform.transform.rotation = output.pose.pose.orientation
        tf.sendTransform(transform)

    node.create_subscription(Odometry, source, receive, qos_profile_sensor_data)
    node.create_timer(.35, check_graph)
    spin(node, rclpy)
    return 0
