"""A local X3 test room with mecanum motion, collision, lidar and RGB-D."""

import math
from pathlib import Path

from .ros_runtime import write_yaml
from .yahboom import STOP, SimulatedYahboom, body_velocity, wheel_velocities

SIM_DOMAIN = 169
SIM_NAV_DOMAIN = 170
SIM_ROOM_FILE = "phong-gia-lap.yaml"

# Rectangles are shared by the collision model, ray sensor and Nav2 map.
ROOM_LIMITS = (-2.4, -1.8, 2.4, 1.8)
OBSTACLES = (
    (-2.40, -1.80, -2.32, 1.80), (2.32, -1.80, 2.40, 1.80),
    (-2.40, -1.80, 2.40, -1.72), (-2.40, 1.72, 2.40, 1.80),
    (1.34, .38, 1.74, 1.18), (-1.45, -.96, -.93, -.55), (.15, -1.58, .72, -1.17),
)

RESOLUTION = .05
ROBOT_RADIUS = .23


def inside(x, y, rectangle):
    left, bottom, right, top = rectangle
    return left <= x <= right and bottom <= y <= top


def write_room_map(state):
    state = Path(state)
    state.mkdir(parents=True, exist_ok=True)
    left, bottom, right, top = ROOM_LIMITS
    width, height = round((right-left) / RESOLUTION), round((top-bottom) / RESOLUTION)
    pixels = bytearray()
    for row in range(height):
        y = top - (row + .5) * RESOLUTION
        for col in range(width):
            x = left + (col + .5) * RESOLUTION
            pixels.append(0 if any(inside(x, y, area) for area in OBSTACLES) else 254)
    map_image = state / "phong-gia-lap.pgm"
    map_image.write_bytes(f"P5\n{width} {height}\n255\n".encode() + pixels)
    return write_yaml(state, SIM_ROOM_FILE, {
        "image": map_image.name, "mode": "trinary", "resolution": RESOLUTION,
        "origin": [left, bottom, 0.0], "negate": 0, "occupied_thresh": .65, "free_thresh": .25,
    })


class SimulatedRoom(SimulatedYahboom):
    def __init__(self):
        super().__init__()
        self.x = self.y = self.yaw = 0.0
        self.actual = self.velocity
        self.blocked = False
        self.motors = WheelSpeedControl()

    def set_velocity(self, velocity):
        super().set_velocity(velocity)
        if velocity == STOP:
            self.motors.reset()

    def collides(self, x, y):
        for left, bottom, right, top in OBSTACLES:
            near_x = max(left, min(right, x))
            near_y = max(bottom, min(top, y))
            if math.hypot(x-near_x, y-near_y) < ROBOT_RADIUS:
                return True
        return False

    def step(self, elapsed):
        elapsed = min(elapsed, .10)
        vx, vy, turn = body_velocity(self.motors.step(wheel_velocities(self.velocity), elapsed))
        heading = self.yaw + turn * elapsed / 2
        x = self.x + (vx * math.cos(heading) - vy * math.sin(heading)) * elapsed
        y = self.y + (vx * math.sin(heading) + vy * math.cos(heading)) * elapsed
        self.blocked = (vx != 0 or vy != 0) and self.collides(x, y)
        if self.blocked:
            vx, vy = 0.0, 0.0
            self.motors.reset()
        else:
            self.x, self.y = x, y
        self.yaw = math.remainder(self.yaw + turn * elapsed, math.tau)
        self.actual = vx, vy, turn
        self.integrate(self.actual, elapsed)

    def raycast(self, angles):
        import numpy as np

        cx, cy = np.cos(angles), np.sin(angles)
        result = np.full(angles.shape, 8.0)
        for left, bottom, right, top in OBSTACLES:
            with np.errstate(divide="ignore", invalid="ignore"):
                tx0, tx1 = (left - self.x) / cx, (right - self.x) / cx
                ty0, ty1 = (bottom - self.y) / cy, (top - self.y) / cy
            enter = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
            leave = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
            result = np.minimum(result, np.where((enter >= 0) & (leave >= enter), enter, 8.0))
        return result


class WheelSpeedControl:
    """Four sampled PID loops around a virtual motor with a 120 ms time constant."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.speed = [0.] * 4
        self.integral = [0.] * 4
        self.previous = [0.] * 4

    def step(self, targets, dt):
        if dt <= 0:
            return tuple(self.speed)
        motor_response = -math.expm1(-dt / .12)
        for index, target in enumerate(targets):
            error = target - self.speed[index]
            accumulated = self.integral[index] + error * dt
            self.integral[index] = max(-.10, min(.10, accumulated))
            change = (error - self.previous[index]) / max(dt, .02)
            self.previous[index] = error
            effort = target + .55 * error + .40 * self.integral[index] + .008 * change
            limit = .35
            effort = max(-limit, min(limit, effort))
            self.speed[index] += motor_response * (effort - self.speed[index])
        return tuple(self.speed)


_QR_LYO = """
.........................
.........................
..#######..#.##.#######..
..#.....#.##.#..#.....#..
..#.###.#.##..#.#.###.#..
..#.###.#..#.#..#.###.#..
..#.###.#.#...#.#.###.#..
..#.....#.#..##.#.....#..
..#######.#.#.#.#######..
..........#####..........
..##.#..##.##...###.##...
..##.#.#.#####....###.#..
....###.#.##..####.##.#..
..#..#....#.#.#.#.##.##..
......######..#.##...#...
..........#.#.####..#....
..#######.###.#..##..#...
..#.....#........##......
..#.###.#...#.##...##....
..#.###.#.#.#.##.##..##..
..#.###.#..#.######...#..
..#.....#.#..#.#.........
..#######.#.#.#.##.#.#...
.........................
.........................
""".strip().splitlines()


class VirtualCamera:
    """Render a textured RGB-D room using the same walls as the laser scan."""

    width, height, focal = 320, 240, 205.0

    def __init__(self, image=None):
        import cv2
        import numpy as np

        self.u = (np.arange(self.width)[None, :] - (self.width-1)/2) / self.focal
        self.v = (np.arange(self.height)[:, None] - (self.height-1)/2) / self.focal
        self.fixture = None
        if image:
            pixels = cv2.imread(str(image))
            if pixels is None:
                raise ValueError(f"Cannot open test image {image}")
            source_h, source_w = pixels.shape[:2]
            scale = min(self.width/source_w, self.height/source_h)
            w, h = max(1, round(source_w*scale)), max(1, round(source_h*scale))
            x, y = (self.width-w)//2, (self.height-h)//2
            self.fixture = np.empty((self.height, self.width, 3), dtype=np.uint8)
            self.fixture.fill(118)
            self.fixture[y:y+h, x:x+w] = cv2.resize(pixels, (w, h), interpolation=cv2.INTER_AREA)
        modules = np.array([list(row) for row in _QR_LYO])
        self.qr = np.pad(np.where(modules == "#", 0, 255).astype(np.uint8), 2, constant_values=255)

    def frame(self, room):
        import numpy as np

        if self.fixture is not None:
            return self.fixture, np.full((self.height, self.width), 1500, dtype=np.uint16)
        yaw = room.yaw
        offsets = np.arctan(self.u[0])
        wall = room.raycast(yaw - offsets)[None, :] * np.cos(offsets)[None, :]
        with np.errstate(divide="ignore", invalid="ignore"):
            floor = np.where(self.v > 0, .43 / self.v, np.inf)
            ceiling = np.where(self.v < 0, -1.27 / self.v, np.inf)
        depth = np.clip(np.minimum(np.minimum(wall, floor), ceiling), .12, 8)
        floor_visible = floor < np.minimum(wall, ceiling)
        wall_visible = wall <= np.minimum(floor, ceiling)
        x = room.x + depth * (math.cos(yaw) + self.u * math.sin(yaw))
        y = room.y + depth * (math.sin(yaw) - self.u * math.cos(yaw))
        z = .43 - depth * self.v
        tile = np.floor(x * 15).astype(int) ^ np.floor(y * 15).astype(int) ^ np.floor(z * 15).astype(int)
        grain = (tile * 37 % 61).astype(float)
        brightness = np.clip((162 + grain) - depth * 13, 45, 218)
        bgr = np.stack((brightness * .82, brightness * .91, brightness), axis=-1).astype(np.uint8)
        bgr[floor_visible] = bgr[floor_visible] * .78
        line = floor_visible & (abs(y+.06) < .042) & (x > -.5)
        bgr[line] = (12, 217, 251)
        red = wall_visible & (x > 2.26) & (abs(y + .92) < .25) & (abs(z-.56) < .25)
        bgr[red] = (28, 23, 224)
        q = wall_visible & (x > 2.26) & (abs(y) < .53) & (abs(z-.79) < .53)
        u = np.clip(((.53 - y[q]) / 1.06 * self.qr.shape[1]).astype(int), 0, self.qr.shape[1]-1)
        v = np.clip(((1.32 - z[q]) / 1.06 * self.qr.shape[0]).astype(int), 0, self.qr.shape[0]-1)
        bgr[q] = self.qr[v, u, None]
        return bgr, (depth * 1000).astype(np.uint16)


def room_odometry(message_type, room, stamp, frame, child, yaw):
    msg = message_type()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, frame, child
    msg.pose.pose.position.x, msg.pose.pose.position.y = room.x, room.y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = room.actual
    for index in (0, 7, 35):
        msg.pose.covariance[index] = .02
        msg.twist.covariance[index] = .0001
    return msg


class SimulationSensors:
    def __init__(self, node, room, image, microros):
        import numpy as np
        from cv_bridge import CvBridge
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

        from .topics import STABLE_SCAN

        self.node, self.room, self.microros = node, room, microros
        self.camera, self.codec = VirtualCamera(image), CvBridge()
        self.angle = np.linspace(-math.pi, math.pi, 497)
        self.odom_type, self.scan_type, self.tf_type = Odometry, LaserScan, TransformStamped
        self.odom = node.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.scan = node.create_publisher(LaserScan, STABLE_SCAN, qos_profile_sensor_data)
        self.color = node.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
        self.depth = node.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
        self.calibration = node.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
        self.tf = TransformBroadcaster(node)
        self.static_tf = StaticTransformBroadcaster(node)
        stamp = node.get_clock().now().to_msg()
        mount = TransformStamped()
        mount.header.stamp, mount.header.frame_id, mount.child_frame_id = stamp, "laser_frame", "camera_link"
        mount.transform.translation.z = .43
        mount.transform.rotation.w = 1.
        optical = TransformStamped()
        optical.header.stamp, optical.header.frame_id = stamp, "camera_link"
        optical.child_frame_id = "camera_color_optical_frame"
        optical.transform.rotation.x, optical.transform.rotation.y = -.5, .5
        optical.transform.rotation.z, optical.transform.rotation.w = -.5, .5
        base = TransformStamped()
        base.header.stamp, base.header.frame_id, base.child_frame_id = stamp, "laser_frame", "base_footprint"
        base.transform.translation.z = -.11
        base.transform.rotation.w = 1.
        self.static_tf.sendTransform([mount, optical, base])
        self.info = CameraInfo(width=self.camera.width, height=self.camera.height, distortion_model="plumb_bob")
        f, cx, cy = self.camera.focal, (self.camera.width-1)/2, (self.camera.height-1)/2
        self.info.d = [0.] * 5
        self.info.k = [f, 0., cx, 0., f, cy, 0., 0., 1.]
        self.info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        self.info.p = [f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]
        node.create_timer(1 / 12, self.publish_scan)
        node.create_timer(.10, self.publish_camera)

    def publish(self):
        if not self.microros.available:
            return
        room = self.room
        stamp = self.node.get_clock().now().to_msg()
        odom = room_odometry(self.odom_type, room, stamp, "odom", "laser_frame", self.microros.yaw)
        self.odom.publish(odom)
        tf = self.tf_type(header=odom.header, child_frame_id=odom.child_frame_id)
        tf.transform.translation.x, tf.transform.translation.y = room.x, room.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)
    def publish_scan(self):
        if not self.microros.available:
            return
        scan = self.scan_type()
        scan.header.stamp, scan.header.frame_id = self.node.get_clock().now().to_msg(), "laser_frame"
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = math.tau / (len(self.angle)-1)
        scan.scan_time, scan.range_min, scan.range_max = 1 / 12, .1, 8.
        scan.ranges = self.room.raycast(self.angle + self.room.yaw).tolist()
        self.scan.publish(scan)
        self.microros.scan.publish(scan)

    def publish_camera(self):
        stamp = self.node.get_clock().now().to_msg()
        color, depth = self.camera.frame(self.room)
        rgb_msg = self.codec.cv2_to_imgmsg(color, encoding="bgr8")
        depth_msg = self.codec.cv2_to_imgmsg(depth, encoding="16UC1")
        self.info.header.stamp, self.info.header.frame_id = stamp, "camera_color_optical_frame"
        rgb_msg.header = depth_msg.header = self.info.header
        self.color.publish(rgb_msg)
        self.depth.publish(depth_msg)
        self.calibration.publish(self.info)
