"""Manual-drive lease, encoder feedback and Pi-side watchdog."""

import json
import math
import re
import signal
import sys
from time import monotonic
from uuid import uuid4

from .yahboom import STOP, SimulatedYahboom, YahboomBoard

DRIVE_MODES = ("sim", "hardware", "microros")
COMMAND_TIMEOUT = 0.25
ENCODER_TIMEOUT = 0.40
DRIVE_PERIOD = 0.05
MAX_LINEAR = 0.12
MAX_ROTATION = 0.35

TOKEN = re.compile(r"[0-9a-f]{32}")


def drive_topic(mode, name):
    if mode not in DRIVE_MODES:
        raise ValueError("Invalid drive mode.")
    return f"/x3/drive/{mode}/{name}"


def decode(text):
    if len(text) <= 600:
        try:
            data = json.loads(text)
        except (ValueError, RecursionError):
            return {}
        if isinstance(data, dict):
            return data
    return {}


def token(value):
    return isinstance(value, str) and TOKEN.fullmatch(value) is not None


def command_qos():
    from rclpy.duration import Duration
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                      lifespan=Duration(seconds=COMMAND_TIMEOUT))

def bounded_velocity(axes, max_linear=MAX_LINEAR, max_lateral=None):
    x, y, turn = axes
    if max_lateral is not None:
        y = max(-max_lateral, min(max_lateral, y))
    scale = max_linear / max(max_linear, math.hypot(x, y))
    return x * scale, y * scale, max(-MAX_ROTATION, min(MAX_ROTATION, turn))


class DriveSession:
    def __init__(self, max_linear=MAX_LINEAR, max_lateral=None):
        self.max_linear, self.max_lateral = max_linear, max_lateral
        self.encoder_at = None
        self.command_at = None
        self.ready = False
        self.revoke("waiting_for_encoders")

    def revoke(self, reason):
        self.lease = uuid4().hex
        self.owner = ""
        self.sequence = -1
        self.command_at = None
        self.velocity = STOP
        self.reason = reason

    def advance(self, now, feedback):
        if feedback:
            self.encoder_at = now
        ready = self.encoder_at is not None and now - self.encoder_at < ENCODER_TIMEOUT
        if self.ready and not ready:
            self.revoke("encoder_timeout")
        elif self.command_at is not None and now - self.command_at >= COMMAND_TIMEOUT:
            self.revoke("command_timeout")
        self.ready = ready

    def accept(self, command, now):
        sender, seq = command.get("owner"), command.get("seq")
        if (not self.ready or command.get("lease") != self.lease or not token(sender)
                or self.owner not in ("", sender) or type(seq) is not int or not self.sequence < seq < 2**53):
            return
        if command.get("active") is False and self.owner == sender:
            self.revoke("released")
            return
        axes = command.get("velocity")
        if (command.get("active") is not True or not isinstance(axes, list) or len(axes) != 3
                or any(type(axis) not in (int, float) or not -10 <= axis <= 10 for axis in axes)):
            if self.owner == sender:
                self.revoke("invalid_command")
            return
        if not self.owner and any(axes):
            return
        self.velocity = bounded_velocity(axes, self.max_linear, self.max_lateral)
        self.owner, self.sequence, self.command_at = sender, seq, now
        self.reason = "active"

    def status(self):
        return {"ready": self.ready, "lease": self.lease, "owner": self.owner,
                "moving": self.velocity != STOP, "reason": self.reason,
                "max_linear": self.max_linear, "max_lateral": self.max_lateral or self.max_linear}


def probe_board(port):
    try:
        board = YahboomBoard(str(port), probe_only=True)
        board.close()
    except (ImportError, OSError) as exc:
        print(f"Cannot identify Yahboom controller: {exc}", file=sys.stderr)
        return 1
    print("Yahboom firmware " + ".".join(map(str, board.firmware)))
    return 0


def run_board(args):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Int64MultiArray, String

    micro_backend = getattr(args, "microros", False)
    mode = "sim" if args.simulate else "microros" if micro_backend else "hardware"
    world = getattr(args, "world", False)
    try:
        if world:
            from .simulation import SimulatedRoom, SimulationSensors

            board = SimulatedRoom()
        elif not micro_backend:
            board = SimulatedYahboom() if args.simulate else YahboomBoard(str(args.port))
        else:
            board = None
    except (ImportError, OSError) as exc:
        print(f"Cannot open Yahboom controller: {exc}", file=sys.stderr)
        return 1

    controller = DriveSession(.25, .12) if micro_backend or args.simulate else DriveSession()
    pending = None
    node = microros_node = None
    stopped = False
    original_signals = {}

    def request_stop(*_):
        nonlocal stopped
        stopped = True

    try:
        if micro_backend:
            # Keep the context alive long enough to deliver the final zero Twist.
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            original_signals = {sig: signal.signal(sig, request_stop)
                                for sig in (signal.SIGINT, signal.SIGTERM)}
        else:
            rclpy.init()
        node = rclpy.create_node(f"lyo_yahboom_{mode}")
        if micro_backend:
            from .microros import MicroRosDrive

            board = MicroRosDrive(node, args.namespace)
        status = node.create_publisher(String, drive_topic(mode, "status"), qos_profile_sensor_data)
        encoders = node.create_publisher(Int64MultiArray, drive_topic(mode, "encoders"), qos_profile_sensor_data)
        microros = sensors = None
        if world:
            from .microros import BOARD_NODE
            from .microros_sim import MicroRosSimulation

            microros_node = rclpy.create_node(BOARD_NODE, enable_rosout=False, start_parameter_services=False)
            microros = MicroRosSimulation(microros_node, board)
            sensors = SimulationSensors(node, board, args.sim_image, microros)
        navigation_command = None

        def receive_sim_velocity(message):
            nonlocal navigation_command
            axes = (message.linear.x, message.linear.y, message.angular.z)
            if all(math.isfinite(axis) for axis in axes):
                navigation_command = bounded_velocity(axes), monotonic()

        if sensors:
            node.create_subscription(Twist, drive_topic("sim", "nav_velocity"), receive_sim_velocity, command_qos())

        def receive(message):
            nonlocal pending
            pending = message.data, monotonic()

        def update():
            nonlocal pending, navigation_command
            counts = board.read_encoders()
            now = monotonic()
            was_manual = bool(controller.owner)
            feedback = counts is not None
            if micro_backend:
                feedback = board.consume_feedback()
                if controller.ready and (board.encoder_fault_ports or not board.check_graph()):
                    controller.encoder_at = None
            if microros and not microros.available:
                counts = None
                feedback = False
                if controller.ready:
                    controller.encoder_at = None
            controller.advance(now, feedback)
            if pending is not None:
                text, arrived = pending
                pending = None
                if now - arrived < COMMAND_TIMEOUT:
                    controller.accept(decode(text), arrived)
            velocity = controller.velocity
            state = controller.status()
            if micro_backend:
                state["encoder_fault_ports"] = board.encoder_fault_ports
            if microros:
                available = microros.available
                if not available or was_manual or controller.owner:
                    navigation_command = None
                    microros.command_time = -math.inf
                else:
                    if now - microros.command_time < COMMAND_TIMEOUT:
                        velocity = microros.command
                    if navigation_command is not None:
                        candidate, timestamp = navigation_command
                        if now - timestamp < COMMAND_TIMEOUT:
                            velocity = candidate
                state["moving"] = velocity != STOP
                state["blocked"] = board.blocked
                sensors.publish()
            if micro_backend:
                board.set_velocity(velocity, controller.ready and bool(controller.owner))
            else:
                board.set_velocity(velocity)
            if counts is not None:
                encoders.publish(Int64MultiArray(data=list(counts)))
            status.publish(String(data=json.dumps(state)))

        node.create_subscription(String, drive_topic(mode, "command"), receive, command_qos())
        node.create_timer(DRIVE_PERIOD, update, clock=Clock(clock_type=ClockType.STEADY_TIME))
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        if microros_node is not None:
            executor.add_node(microros_node)
        try:
            while not stopped and rclpy.ok():
                executor.spin_once(timeout_sec=.1)
        finally:
            executor.shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as exc:
        print(f"Yahboom link stopped: {exc}", file=sys.stderr)
        return 1
    finally:
        try:
            if board is not None:
                board.close()
        except OSError as exc:
            print(f"Cannot send zero to Yahboom: {exc}", file=sys.stderr)
        for current in (microros_node, node):
            if current is not None:
                current.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in original_signals.items():
            signal.signal(sig, handler)
    return 0
