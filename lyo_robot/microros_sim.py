"""Software model of the factory ESP32 board's ROS interfaces."""

from math import degrees, isfinite, radians, remainder, tau
from time import monotonic

from .microros import ENCODER_PORTS_TOPIC, SERVO_LIMITS, SIM_BOARD
from .yahboom import STOP


class Peripherals:
    def __init__(self):
        self.servos = dict.fromkeys(SERVO_LIMITS, 0)
        self.buzzer_until = 0.0
        self.connected = True
        self.battery = 82

    def set_servo(self, channel, angle):
        low, high = SERVO_LIMITS[channel]
        self.servos[channel] = max(low, min(high, angle))

    def beep(self, value, now):
        if value == 1:
            self.buzzer_until = float("inf")
        else:
            duration = min(10000, max(10, value)) // 10 * .01 if value else 0
            self.buzzer_until = now + duration

    def restore_outputs(self):
        for channel in SERVO_LIMITS:
            self.set_servo(channel, 0)
        self.buzzer_until = 0


class MicroRosSimulation:
    def __init__(self, node, room):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, JointState, LaserScan
        from std_msgs.msg import Int32, Int64MultiArray, UInt16, UInt16MultiArray
        from std_srvs.srv import SetBool, Trigger

        self.node, self.room = node, room
        self.io = Peripherals()
        self.command, self.command_time = STOP, float("-inf")
        self.skip_until = float("-inf")
        self.start_at = monotonic()
        self.remembered_velocity = STOP
        self.sample_at = self.start_at
        self.yaw = room.yaw
        self.raw, self.filtered, self.battery_msg = Imu, Imu, UInt16
        self.odom_msg, self.status_msg, self.joint_msg = Odometry, UInt16MultiArray, JointState
        self.encoder_msg = Int64MultiArray
        self.encoder_origin = tuple(room.counts)
        self.battery = node.create_publisher(UInt16, "/battery", 1)
        self.imu = node.create_publisher(Imu, "/imu", 5)
        self.imu_filtered = node.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        self.odom = node.create_publisher(Odometry, "/odom_raw", 5)
        self.encoder_ports = node.create_publisher(Int64MultiArray, f"/{ENCODER_PORTS_TOPIC}", qos_profile_sensor_data)
        self.encoder_fault = node.create_publisher(UInt16, "/encoder_fault_ports", qos_profile_sensor_data)
        self.scan = node.create_publisher(LaserScan, "/scan", 2)
        self.status = node.create_publisher(UInt16MultiArray, f"{SIM_BOARD}/state", qos_profile_sensor_data)
        self.joints = node.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", self.receive_motion, 1)
        node.create_subscription(UInt16, "/beep", self.receive_beep, 1)
        for channel in SERVO_LIMITS:
            node.create_subscription(Int32, f"/{channel}",
                                     lambda msg, key=channel: self.receive_servo(key, msg), 1)
        node.create_service(SetBool, f"{SIM_BOARD}/agent", self.switch_agent)
        node.create_service(SetBool, f"{SIM_BOARD}/low_battery", self.switch_battery)
        node.create_service(Trigger, f"{SIM_BOARD}/key", self.press_key)
        node.create_service(Trigger, f"{SIM_BOARD}/reset", self.reset)
        node.create_timer(1., self.publish_battery)
        node.create_timer(1 / 25, self.publish_imu)
        node.create_timer(1 / 11, self.publish_odom)
        node.create_timer(.10, self.publish_status)

    @property
    def available(self):
        return self.io.connected and monotonic() >= self.skip_until

    def receive_motion(self, message):
        from .drive import bounded_velocity

        value = (message.linear.x, message.linear.y, message.angular.z)
        if self.available:
            self.command = bounded_velocity(value) if all(map(isfinite, value)) else STOP
            self.command_time = monotonic()

    def receive_beep(self, message):
        if self.available:
            self.io.beep(message.data, monotonic())

    def receive_servo(self, channel, message):
        if self.available:
            self.io.set_servo(channel, message.data)

    def clear_motion(self):
        self.command, self.command_time = STOP, float("-inf")
        self.room.set_velocity(STOP)

    def switch_agent(self, request, response):
        if request.data != self.io.connected:
            self.io.connected = request.data
            self.io.buzzer_until = 0
            self.clear_motion()
        response.success = True
        return response

    def switch_battery(self, request, response):
        self.io.battery = 68 if request.data else 82
        self.publish_battery()
        response.success = True
        return response

    def press_key(self, request, response):
        if self.available:
            self.io.beep(300, monotonic())
        response.success = self.available
        return response

    def reset(self, request, response):
        self.start_at = monotonic()
        self.skip_until = self.start_at + 1.
        self.io.restore_outputs()
        self.clear_motion()
        self.encoder_origin = tuple(self.room.counts)
        response.success = True
        return response

    def publish_battery(self):
        if self.available:
            self.battery.publish(self.battery_msg(data=self.io.battery))

    def publish_status(self):
        now = monotonic()
        self.status.publish(self.status_msg(data=[
            int(self.available), int(now < self.io.buzzer_until),
            self.io.servos["servo_s1"] + 90, self.io.servos["servo_s2"] + 90,
            int(self.available or int((now - self.start_at) / .30) % 2 == 0), int(now < self.skip_until),
        ]))
        joints = self.joint_msg()
        joints.header.stamp = self.node.get_clock().now().to_msg()
        joints.name = ["wheel_1", "wheel_2", "wheel_3", "wheel_4", "servo_s1", "servo_s2"]
        # Simulated encoder scale is 2000 counts/m, with a 48 mm virtual wheel radius.
        joints.position = [count / 96 for count in self.room.counts] + [
            radians(self.io.servos[channel]) for channel in SERVO_LIMITS]
        self.joints.publish(joints)

    def publish_odom(self):
        if self.available:
            from .simulation import room_odometry

            msg = room_odometry(self.odom_msg, self.room, self.node.get_clock().now().to_msg(),
                                "odom_frame", "base_footprint", self.room.yaw)
            self.odom.publish(msg)
            counts = [round(count - origin) for count, origin in zip(self.room.counts, self.encoder_origin)]
            self.encoder_ports.publish(self.encoder_msg(data=counts))
            self.encoder_fault.publish(self.battery_msg(data=0))

    def publish_imu(self):
        from math import cos, sin

        now = monotonic()
        dt = min(now - self.sample_at, .10)
        self.sample_at = now
        vx, vy, turn = self.room.actual
        prior_x, prior_y, _ = self.remembered_velocity
        self.remembered_velocity = self.room.actual
        if not self.available or dt <= 0:
            return
        ax, ay = (vx - prior_x) / dt - turn * vy, (vy - prior_y) / dt + turn * vx
        stamp = self.node.get_clock().now().to_msg()
        raw = self.raw()
        raw.header.stamp, raw.header.frame_id = stamp, "imu_frame"
        raw.orientation.w = 1.
        raw.orientation_covariance[0] = -1.
        raw.angular_velocity.z = degrees(turn)
        raw.linear_acceleration.x, raw.linear_acceleration.y = ax / 9.80665, ay / 9.80665
        raw.linear_acceleration.z = 1.
        self.imu.publish(raw)

        # Planar estimator combines gyro integration with encoder yaw.
        predicted = remainder(self.yaw + radians(raw.angular_velocity.z) * dt, tau)
        self.yaw = remainder(predicted + .20 * remainder(self.room.yaw - predicted, tau), tau)
        imu = self.filtered(header=raw.header)
        imu.orientation.z, imu.orientation.w = sin(self.yaw / 2), cos(self.yaw / 2)
        imu.angular_velocity.z = radians(raw.angular_velocity.z)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = ax, ay, 9.80665
        for index in (0, 4, 8):
            imu.orientation_covariance[index] = .02
            imu.angular_velocity_covariance[index] = .002
            imu.linear_acceleration_covariance[index] = .03
        self.imu_filtered.publish(imu)
