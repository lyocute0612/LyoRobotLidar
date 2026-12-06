"""Start and stop desktop ROS groups and collect their logs."""

import os
import signal
import subprocess
import sys
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic

from ..microros_odometry import MICROROS_BASE
from ..ros_runtime import LAUNCHER_PATH, signal_process_group
from ..simulation import SIM_NAV_DOMAIN
from ..topics import RGB_PREVIEW, STABLE_SCAN
from . import DESKTOP_NAME

def desktop_environment(args):
    work = args.work_dir.expanduser().resolve()
    setup = work / "x3-env.sh"
    if setup.is_file() and not args.loaded:
        code = 'source "$1" >&2 && shift && exec "$@"'
        os.execv("/bin/bash", ["bash", "-c", code, DESKTOP_NAME, str(setup), sys.executable,
                               str(LAUNCHER_PATH), *sys.argv[1:], "--loaded"])
    return work


class DesktopJobs:
    def __init__(self, work, state, domain, simulation=False, *, odom_source="rf2o", laser_mount=None,
                 drive_mode=None):
        self.work = work
        self.state = state
        self.domain = domain
        self.simulation = simulation
        self.microros_odom = odom_source == "microros"
        self.base_frame = MICROROS_BASE if self.microros_odom else "laser_frame"
        self.laser_mount = laser_mount
        self.drive_mode = drive_mode
        self.nav_domain = SIM_NAV_DOMAIN if simulation else (85 if domain != 85 else 86)
        self.llm_url = f"http://127.0.0.1:{8081 if simulation else 8080}"
        self.script = LAUNCHER_PATH
        self.jobs = {}
        self.errors = {}
        self.line_hsv = None
        self.saved_3d_map = None
        self.orb_map = None
        self.saved_orb_map = None
        self.log_dir = state / "jobs"
        self.log_dir.mkdir(parents=True, exist_ok=True)

    def command(self, key, mode, *options, python=sys.executable, domain=None):
        domain = self.domain if domain is None else domain
        local = ["--local-only"] if self.simulation else []
        return [str(python), str(self.script), "--udp-only", *local, "--domain", str(domain), "--state-dir",
                str(self.state / key), mode, *map(str, options)]

    def specs(self, group, map_path):
        work = self.work
        if group == "lidar":
            jobs = {"scan": self.command("scan", "scan-stable")}
            if not self.microros_odom:
                jobs["odometry"] = self.command("odometry", "odometry", "--scan-topic", STABLE_SCAN)
            return jobs
        if group == "board-odom":
            mount = ("--laser-mount", *self.laser_mount) if self.laser_mount else ()
            return {"board-odom": self.command("board-odom", "microros-odom", *mount)}
        if group == "drive-connector":
            return {"drive-connector": self.command("drive-connector", "drive-board", "--microros")}
        if group == "mapping2d":
            return {"slam": self.command("slam", "slam", "--scan-topic", STABLE_SCAN,
                                         "--base-frame", self.base_frame)}
        if group == "mapping3d":
            database = self.saved_3d_map or self.state / "maps/lyo-3d.db"
            options = ("--localization",) if self.saved_3d_map else ()
            return {
                "rgbd-local": self.command("rgbd-local", "rgbd-local"),
                "rgbd-cloud": self.command("rgbd-cloud", "rgbd-map-cloud"),
                "rtabmap": self.command("rtabmap", "rtabmap", "--orb", "--raw-rgbd", "--database",
                                        database, *options),
            }
        if group == "orbslam2":
            orb = work / "lyo-orbslam2"
            binary = orb / "build/lyo-orbslam2"
            vocabulary = orb / "source/orb_slam2/Vocabulary/ORBvoc.txt"
            if not binary.is_file() or not vocabulary.with_suffix(".txt.bin").is_file():
                raise ValueError("Chưa có bộ ORB-SLAM2. Xem hướng dẫn cài trong README.")
            maps = self.state / "maps"
            maps.mkdir(exist_ok=True)
            self.orb_map = Path(mkdtemp(prefix="orbslam2-", dir=maps))
            environment = ["env", f"ROS_DOMAIN_ID={self.domain}",
                           f"ROS_LOCALHOST_ONLY={int(self.simulation)}"]
            return {"orbslam2": [*environment, str(binary), "--ros-args",
                                 "-p", f"vocabulary:={vocabulary}", "-p", f"directory:={self.orb_map}"],
                    "orb-rgbd-local": self.command("orb-rgbd-local", "rgbd-local")}
        if group == "vision":
            mp = work / "x3-vision/advanced-venv/bin/python"
            models = work / "x3-vision/models"
            options = {"hands": "hand_landmarker", "face": "face_landmarker", "pose": "pose_landmarker_lite"}
            result = {mode: self.command(mode, mode, "--fps", "5", python=mp)
                      for mode in ("line", "color", "qr")}
            if self.line_hsv:
                result["line"].extend(("--hsv", *map(str, self.line_hsv)))
            result["kcf"] = self.command("kcf", "kcf", "--fps", "12", python=mp)
            result.update({
                mode: self.command(mode, mode, "--fps", "10" if mode == "hands" else "6",
                                   "--image-topic", RGB_PREVIEW, "--model", models / (name + ".task"), python=mp)
                for mode, name in options.items()
            })
            result["yolo"] = self.command("yolo", "yolo", "--fps", "3", "--threads", "2", "--model",
                                          work / "x3-ai/yolo11n.pt", python=work / "x3-ai/venv/bin/python")
            return result
        if group == "navigation":
            domain = self.nav_domain
            simulation = ("--sim-motion",) if self.simulation else ()
            bounded = ("--bounded-drive",) if self.drive_mode == "microros" and self.microros_odom else ()
            return {
                "nav-relay": self.command("nav-relay", "nav-relay", str(domain),
                                          "--base-frame", self.base_frame, *simulation),
                "nav2": self.command("nav2", "nav2", map_path, "--initial-pose", "0", "0", "0",
                                     "--base-frame", self.base_frame, *simulation, *bounded, domain=domain),
            }
        return {"llm": self.command("llm", "llm-serve", "--binary",
                                    work / "x3-llm/runtime/build/bin/llama-server", "--weights",
                                    work / "x3-llm/qwen2.5-1.5b-instruct-q4_k_m.gguf",
                                    "--port", self.llm_url.rsplit(":", 1)[-1])}

    def start_simulation(self, image):
        fixture = ("--sim-image", image) if image else ()
        return self.start_commands("simulation", {
            "sim-board": self.command("sim-board", "drive-board", "--simulate", "--world", *fixture),
            "sim-camera": self.command("sim-camera", "bridge"),
            "sim-model": self.command("sim-model", "sim-model"),
        })

    def start(self, group, map_path):
        return self.start_commands(group, self.specs(group, map_path))

    def start_commands(self, group, commands):
        self.errors.pop(group, None)
        for key, command in commands.items():
            if not self.start_job(key, group, command):
                self.stop(group)
                return False
        return True

    def owned(self, group):
        return any(name == group for name, _, _ in self.jobs.values())

    def stopping(self, group):
        return any(name == group and deadline is not None for name, _, deadline in self.jobs.values())

    def start_job(self, key, group, command):
        if key in self.jobs:
            return True
        log = self.log_dir / f"{key}.log"
        try:
            with log.open("w") as output:
                # ROS launch must use noninteractive shutdown for a managed SLAM job.
                stdin = subprocess.DEVNULL if key == "slam" else None
                process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                           stdin=stdin, start_new_session=True)
        except OSError as exc:
            self.errors[group] = f"{key} · {exc}"
            return False
        self.jobs[key] = (group, process, None)
        return True

    def stop(self, group=None):
        for key, (name, _, _) in tuple(self.jobs.items()):
            if group is None or name == group:
                self.stop_job(key)

    def stop_job(self, key):
        if key in self.jobs:
            name, process, deadline = self.jobs[key]
            if deadline is None:
                if key == "slam":
                    # ROS launch forwards SIGINT to SLAM. Sending it to the whole
                    # group too can kill SLAM before it leaves the DDS graph.
                    process.send_signal(signal.SIGINT)
                else:
                    signal_process_group(process, signal.SIGINT)
                self.jobs[key] = (name, process, monotonic() + 12)

    def poll(self):
        failed = {}
        for key, (group, process, deadline) in tuple(self.jobs.items()):
            status = process.poll()
            if status is not None:
                del self.jobs[key]
                if deadline is None:
                    signal_process_group(process, signal.SIGINT)
                    detail = f"mã thoát {status}" if status else "đã thoát ngoài dự kiến"
                    failed.setdefault(group, f"{key} · {detail}. Xem Nhật ký.")
                elif key == "orbslam2":
                    if status == 0 and all((self.orb_map / file).is_file() for file in ("map.pcd", "map.bt")):
                        self.saved_orb_map = self.orb_map
                    elif status == 0:
                        failed.setdefault(group, "Chưa có dữ liệu ORB-SLAM2 để lưu.")
                    else:
                        failed.setdefault(group, f"Không lưu được bản đồ ORB-SLAM2 (mã {status}). Xem Nhật ký.")
            elif deadline is not None and monotonic() > deadline:
                signal_process_group(process, signal.SIGKILL)
        for group, message in failed.items():
            self.errors[group] = message
            self.stop(group)
