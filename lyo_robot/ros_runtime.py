"""ROS process lifecycle, YAML configuration and launcher paths."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
from time import sleep

LAUNCHER_PATH = Path(__file__).resolve().parents[1] / "rosmaster_x3.py"

UDP_PROFILE = """<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor><transport_id>x3_udp</transport_id><type>UDPv4</type></transport_descriptor>
  </transport_descriptors>
  <participant profile_name="x3_udp_only" is_default_profile="true">
    <rtps><userTransports><transport_id>x3_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports></rtps>
  </participant>
</profiles>
"""

def signal_process_group(process, sig):
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        pass


def configure(args):
    state = args.state_dir.expanduser().resolve()
    state.mkdir(parents=True, exist_ok=True)
    os.environ.update(
        ROS_DOMAIN_ID=str(args.domain),
        ROS_LOCALHOST_ONLY="1" if getattr(args, "local_only", False) else "0",
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        X3_STATE_DIR=str(state),
    )
    for name, path in (("ROS_HOME", state), ("ROS_LOG_DIR", state / "log")):
        if getattr(args, "local_only", False):
            os.environ[name] = str(path)
        else:
            os.environ.setdefault(name, str(path))
    if args.udp_only:
        profile = state / "fastdds-udp.xml"
        if not profile.exists() or profile.read_text() != UDP_PROFILE:
            with tempfile.NamedTemporaryFile(mode="w", dir=state, delete=False) as temporary:
                temporary.write(UDP_PROFILE)
            os.replace(temporary.name, profile)
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    return state


def ros(*args):
    return ["ros2", *map(str, args)]


def write_yaml(state, name, data):
    import yaml

    path = state / name
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return path


def read_package_yaml(package, filename):
    import yaml
    from ament_index_python.packages import get_package_share_directory

    path = Path(get_package_share_directory(package)) / filename
    return yaml.safe_load(path.read_text())


def supervise(commands):
    children = []

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    old_sigterm = signal.signal(signal.SIGTERM, stop)
    try:
        for command in commands:
            children.append(subprocess.Popen(command, start_new_session=True))
        while True:
            for child in children:
                status = child.poll()
                if status is not None:
                    return status or 1
            sleep(0.1)
    except KeyboardInterrupt:
        return 0
    finally:
        for child in children:
            if child.poll() is None:
                signal_process_group(child, signal.SIGINT)
        for child in children:
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                signal_process_group(child, signal.SIGKILL)
                child.wait()
        signal.signal(signal.SIGTERM, old_sigterm)


def spin(node, rclpy):
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class LiveSensorClock:
    """Translate a stable remote clock offset after observing a progressing stream."""

    def __init__(self):
        self.offset = 0
        self.candidate = None

    def align(self, header, now, arrival):
        source = stamp_ns(header)
        if source <= 0:
            return False
        lag = now - source
        if self.offset and -250_000_000 <= lag - self.offset <= 750_000_000:
            corrected = source + self.offset
            header.stamp.sec, header.stamp.nanosec = divmod(corrected, 1_000_000_000)
            self.candidate = None
            return True
        if -250_000_000 <= lag <= 750_000_000:
            self.offset = 0
            self.candidate = None
            return True

        # A single old message or a queued burst is insufficient to set an offset.
        if self.candidate is not None:
            start, received, best = self.candidate
            elapsed = arrival - received
            source_elapsed = source - start
            if 0 < source_elapsed and abs(source_elapsed - elapsed) <= 80_000_000 and elapsed < 1_000_000_000:
                best = min(best, lag)
                if elapsed < 140_000_000:
                    self.candidate = start, received, best
                    return False
                self.offset = best
                self.candidate = None
                corrected = source + best
                header.stamp.sec, header.stamp.nanosec = divmod(corrected, 1_000_000_000)
                return True
        self.candidate = source, arrival, lag
        return False
