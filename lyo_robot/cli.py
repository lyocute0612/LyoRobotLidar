"""ROSMASTER X3 bring-up and sensor checks for ROS 2 Humble.

Source your ROS and built workspaces before running the commands. The Pi uses
YDLIDAR's Humble driver and Orbbec's ros2_astra_camera. The workstation uses
SLAM Toolbox, Nav2, RF2O, RTAB-Map, joy and teleop_twist_joy. The camera bridge
needs cv_bridge, message_filters and OpenCV on the Pi. RTAB-Map needs the
compressed and compressedDepth image_transport plugins on the workstation.
Run yolo with the Ubuntu system Python's virtual environment and Ultralytics.
Line, color and QR use OpenCV and publish observations and annotated images
under /x3/vision. On Ubuntu 22.04 use a system-site-packages Python venv with
numpy<2 and opencv-python-headless==4.11.0.86 for QR decoding. The distro's
OpenCV can detect a QR outline without being able to read it. LLM questions
use local llama.cpp and a sampled ROS snapshot.

For KCF and MediaPipe on Ubuntu, create a venv with --system-site-packages
and install 'numpy<2', 'opencv-contrib-python==4.11.0.86' and
'mediapipe==0.10.32'. Use one OpenCV wheel in that venv. Download the
official MediaPipe task bundles from storage.googleapis.com/mediapipe-models:
  hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
  face_landmarker/face_landmarker/float16/1/face_landmarker.task
  pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task
Landmark coordinates are normalized to the image. Pose landmarks include
visibility. For KCF, send [x, y, width, height] in pixels on
/x3/vision/kcf/roi (std_msgs/msg/Int32MultiArray) to select another target.
An empty array clears the target. Select a new target after tracking loss.

Examples:
  python3 rosmaster_x3.py app
  python3 rosmaster_x3.py lidar --port /dev/lidar
  python3 rosmaster_x3.py camera
  python3 rosmaster_x3.py --udp-only odometry
  python3 rosmaster_x3.py --udp-only slam
  python3 rosmaster_x3.py --udp-only save-map maps/test
  python3 rosmaster_x3.py --udp-only save-scan maps/test
  python3 rosmaster_x3.py --udp-only rtabmap --database maps/rgbd.db
  python3 rosmaster_x3.py --udp-only rtabmap --orb --database maps/rgbd-orb.db
  python3 rosmaster_x3.py --udp-only yolo --model /path/to/yolo11n.pt
  python3 rosmaster_x3.py --udp-only line --preset yellow
  python3 rosmaster_x3.py --udp-only color --preset red
  python3 rosmaster_x3.py --udp-only qr
  python3 rosmaster_x3.py --udp-only kcf --bbox 112 66 72 84
  python3 rosmaster_x3.py --udp-only hands --model models/hand_landmarker.task
  python3 rosmaster_x3.py --udp-only face --model models/face_landmarker.task
  python3 rosmaster_x3.py --udp-only pose --model models/pose_landmarker_lite.task
  python3 rosmaster_x3.py llm-serve --weights /path/to/model.gguf
  python3 rosmaster_x3.py --udp-only llm "LiDAR đo được gì phía trước?"
  python3 rosmaster_x3.py --udp-only gamepad
  python3 rosmaster_x3.py --udp-only amcl maps/test.yaml
  python3 rosmaster_x3.py --udp-only nav2 maps/test.yaml --params x3-nav2.yaml

Use SLAM or AMCL for the same map frame at a given time. The default odometry
estimates motion from LiDAR and uses laser_frame as its reference. Configure
the chassis TF, footprint and wheel odometry before commanding the real robot.
Gamepad commands go to /x3/teleop/joy_cmd_vel for bench testing.

Upstream packages:
  github.com/YDLIDAR/ydlidar_ros2_driver (humble)
  github.com/orbbec/ros2_astra_camera
  github.com/MAPIRlab/rf2o_laser_odometry (ros2)
  github.com/SteveMacenski/slam_toolbox and github.com/ros-navigation/navigation2
  github.com/introlab/rtabmap_ros
"""

import argparse
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from .camera import bridge, camera, local_rgbd
from .desktop import DESKTOP_NAME
from .desktop.jobs import desktop_environment
from .lidar import lidar, odometry, stable_scan
from .llm import LLM_MODEL, llm
from .mapping_2d import archive_live_map, save_live_scan, save_map_command, slam
from .mapping_3d import run_rtabmap
from .navigation import navigation, navigation_relay
from .ros_runtime import LAUNCHER_PATH, configure, ros, supervise
from .teleop import gamepad
from .topics import DEPTH, LANDMARK_MODES, RGB, STABLE_SCAN, VISION_MODES
from .vision.color_line import HSV_PRESETS
from .vision.stream import vision
from .vision.yolo import yolo

def positive_number(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("expected a finite number greater than 0")
    return number


def fraction(value):
    number = float(value)
    if not 0 <= number < 1:
        raise argparse.ArgumentTypeError("expected a fraction from 0 up to 1")
    return number


def arguments():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--domain", type=int, default=int(os.environ.get("ROS_DOMAIN_ID", "20")))
    parser.add_argument("--udp-only", action="store_true", help="Use UDP-only Fast DDS on the workstation.")
    default_state = Path(tempfile.gettempdir()) / f"rosmaster-x3-{os.getuid()}"
    parser.add_argument("--state-dir", type=Path, default=Path(os.environ.get("X3_STATE_DIR", default_state)))
    modes = parser.add_subparsers(dest="mode", required=True)
    app = modes.add_parser("app", help=f"Open the {DESKTOP_NAME} Ubuntu application.")
    app.add_argument("--work-dir", type=Path, default=LAUNCHER_PATH.parent.parent / "work")
    app.add_argument("--loaded", action="store_true", help=argparse.SUPPRESS)
    modes.add_parser("status", help="List visible ROS topics and their message types.")
    modes.add_parser("lidar").add_argument("--port", default="/dev/lidar")
    modes.add_parser("camera", help="Start Astra and the paired compressed RGB-D bridge.")
    modes.add_parser("bridge", help="Compress and synchronize a running Astra camera.")
    modes.add_parser("rgbd-local", help="Decode paired RGB-D input for workstation mapping.")
    scans = modes.add_parser("scan-stable", help="Normalize YDLIDAR scans to a fixed angular grid.")
    scans.add_argument("--samples", type=int, choices=range(2, 2049), metavar="2..2048", default=497)
    relay = modes.add_parser("nav-relay", help="Relay LiDAR and odometry to an isolated navigation domain.")
    relay.add_argument("destination_domain", type=int)
    relay.add_argument("--scan-topic", default=STABLE_SCAN)
    for mode in ("odometry", "slam"):
        sub = modes.add_parser(mode)
        sub.add_argument("--base-frame", default="laser_frame")
        sub.add_argument("--scan-topic", default="/scan")
        if mode == "slam":
            sub.add_argument("--posegraph", type=Path)
            sub.add_argument("--start-pose", type=float, nargs=3, metavar=("X", "Y", "YAW"))
    modes.add_parser("save-map").add_argument("path", type=Path)
    modes.add_parser("save-scan").add_argument("path", type=Path)
    modes.add_parser("archive-map", help="Save the current 2D map and editable SLAM graph in a new directory.").add_argument(
        "directory", type=Path)
    for mode in ("amcl", "nav2"):
        sub = modes.add_parser(mode)
        sub.add_argument("map", type=Path)
        sub.add_argument("--params", type=Path, help="Use the supplied X3 parameters verbatim.")
        sub.add_argument("--base-frame", default="laser_frame", help="Base frame for generated bench parameters.")
        sub.add_argument("--initial-pose", type=float, nargs=3, metavar=("X", "Y", "YAW"))
    mapping = modes.add_parser("rtabmap")
    mapping.add_argument("--database", type=Path, required=True)
    mapping.add_argument("--orb", action="store_true",
                         help="Use the Astra ORB profile with its own RTAB-Map database.")
    mapping.add_argument("--raw-rgbd", action="store_true", help="Subscribe to the workstation RGB-D decoder.")
    mapping.add_argument("--localization", action="store_true",
                         help="Localize on a temporary copy of an existing RTAB-Map database.")
    detector = modes.add_parser("yolo")
    detector.add_argument("--model", default="yolo11n.pt")
    detector.add_argument("--device", default="cpu")
    detector.add_argument("--image-topic", default=f"{RGB}/compressed")
    detector.add_argument("--fps", type=positive_number, default=5.0)
    detector.add_argument("--threads", type=int, choices=range(1, 17), metavar="1..16", default=2)
    for mode, help_text in (
        ("line", "Measure the offset and heading of a floor line."),
        ("color", "Locate a color target and measure its depth."),
        ("qr", "Read QR codes visible to the camera."),
        ("kcf", "Track a user-selected region across camera frames."),
        ("hands", "Find MediaPipe hand landmarks and handedness."),
        ("face", "Find MediaPipe face landmarks."),
        ("pose", "Find MediaPipe body pose landmarks."),
    ):
        vision_parser = modes.add_parser(mode, help=help_text)
        vision_parser.add_argument("--image-topic", default=f"{RGB}/compressed")
        vision_parser.add_argument("--fps", type=positive_number, default=5.0)
        vision_parser.add_argument("--image-file", type=Path, help="Process a saved image once.")
        vision_parser.add_argument("--output", type=Path, help="Save the annotated --image-file.")
        if mode in ("line", "color"):
            vision_parser.add_argument("--preset", choices=HSV_PRESETS,
                                       default="yellow" if mode == "line" else "red")
            vision_parser.add_argument("--hsv", nargs=6, type=int,
                                       metavar=("H_MIN", "S_MIN", "V_MIN", "H_MAX", "S_MAX", "V_MAX"))
            vision_parser.add_argument("--min-area", type=positive_number, default=0.004)
        if mode == "line":
            vision_parser.add_argument("--roi-top", type=fraction, default=0.55)
        if mode == "color":
            vision_parser.add_argument("--depth-topic", default=f"{DEPTH}/compressedDepth",
                                       help="Aligned depth with matching stamps and frame IDs. Use '' to disable.")
        if mode == "kcf":
            vision_parser.add_argument("--bbox", nargs=4, type=int, metavar=("X", "Y", "WIDTH", "HEIGHT"),
                                       help="Initial target in pixels. Update it on /x3/vision/kcf/roi.")
        if mode in LANDMARK_MODES:
            vision_parser.add_argument("--model", required=True, type=Path,
                                       help="Official MediaPipe .task model for this mode.")
            vision_parser.add_argument("--max-detections", type=int, choices=range(1, 5),
                                       default=2 if mode == "hands" else 1)
            vision_parser.add_argument("--confidence", type=fraction, default=0.5)
    serve = modes.add_parser("llm-serve", help="Start an installed llama-server on this computer.")
    serve.add_argument("--binary", default="llama-server")
    serve.add_argument("--weights", type=Path, required=True)
    serve.add_argument("--model", default=LLM_MODEL)
    serve.add_argument("--port", type=int, default=8080)
    query = modes.add_parser("llm", help="Ask the local language model about live ROS data.")
    query.add_argument("question", nargs="*")
    query.add_argument("--model", default=LLM_MODEL)
    query.add_argument("--endpoint", default="http://127.0.0.1:8080/v1/chat/completions")
    query.add_argument("--sample-seconds", type=positive_number, default=2.5)
    query.add_argument("--context-only", action="store_true", help="Print ROS data without calling the LLM.")
    query.add_argument("--show-context", action="store_true", help="Show the exact ROS data used in the answer.")
    joystick = modes.add_parser("gamepad")
    joystick.add_argument("--device", type=int, default=0)
    joystick.add_argument("--no-device", action="store_true", help="Convert test Joy messages without SDL input.")
    args = parser.parse_args()
    if args.mode == "slam":
        if bool(args.posegraph) != bool(args.start_pose):
            parser.error("slam requires --posegraph and --start-pose together")
        if args.posegraph and (not all(map(math.isfinite, args.start_pose)) or not all(
                Path(f"{args.posegraph}.{suffix}").is_file() for suffix in ("posegraph", "data"))):
            parser.error("slam needs readable posegraph/data files and a finite start pose")
    if args.mode in VISION_MODES and args.output and not args.image_file:
        parser.error("--output requires --image-file")
    if args.mode == "kcf":
        if args.image_file and not args.bbox:
            parser.error("kcf --image-file requires --bbox")
        if args.bbox and (min(args.bbox[:2]) < 0 or min(args.bbox[2:]) < 8):
            parser.error("--bbox requires nonnegative X and Y and dimensions of at least 8 pixels")
        if args.bbox:
            args.bbox = tuple(args.bbox)
    if args.mode in ("line", "color"):
        if args.min_area >= 1:
            parser.error("--min-area must be less than 1")
        if args.hsv:
            h1, s1, v1, h2, s2, v2 = args.hsv
            if not (0 <= h1 <= 179 and 0 <= h2 <= 179 and 0 <= s1 <= s2 <= 255 and 0 <= v1 <= v2 <= 255):
                parser.error("HSV requires H in 0–179 and ordered S, V values in 0–255")
    if args.mode == "llm" and not args.context_only and not " ".join(args.question).strip():
        parser.error("llm requires a question or --context-only")
    return args


def main():
    args = arguments()
    if args.mode == "app":
        work = desktop_environment(args)
        args.state_dir = work / "x3-control"
        args.udp_only = True
        state = configure(args)
        from .desktop.window import desktop_app

        return desktop_app(work, state, args.domain)
    state = configure(args)
    if args.mode in ("archive-map", "save-scan"):
        try:
            print(archive_live_map(args.directory) if args.mode == "archive-map" else save_live_scan(args.path))
        except (OSError, ValueError, RuntimeError) as exc:
            print(exc, file=sys.stderr)
            return 1
        return 0
    if args.mode == "scan-stable":
        return stable_scan(args.samples)
    if args.mode == "nav-relay":
        return navigation_relay(args)
    if args.mode == "rgbd-local":
        return local_rgbd()
    if args.mode == "bridge":
        return bridge()
    if args.mode == "yolo":
        return yolo(args, state)
    if args.mode in (*VISION_MODES, "llm"):
        try:
            return llm(args) if args.mode == "llm" else vision(args)
        except ValueError as exc:
            print(exc, file=sys.stderr)
            return 1
    if args.mode == "llm-serve":
        weights = args.weights.expanduser().resolve()
        if not weights.is_file() or not 1 <= args.port <= 65535:
            print("Provide an existing GGUF model and a port in 1–65535.", file=sys.stderr)
            return 1
        command = [args.binary, "--host", "127.0.0.1", "--port", str(args.port),
                   "--alias", args.model, "-m", str(weights), "-c", "2048", "-t", "4", "-ngl", "0"]
        try:
            return supervise([command])
        except FileNotFoundError:
            print(f"llama-server not found: {args.binary}", file=sys.stderr)
            return 1
    if args.mode == "camera":
        return supervise([camera(), [sys.executable, str(LAUNCHER_PATH), "bridge"]])
    if args.mode == "gamepad":
        return supervise(gamepad(args, state))
    if args.mode == "lidar":
        command = lidar(args, state)
    elif args.mode == "odometry":
        command = odometry(args, state)
    elif args.mode == "slam":
        command = slam(args, state)
    elif args.mode in ("amcl", "nav2"):
        command = navigation(args, state)
    elif args.mode == "rtabmap":
        try:
            return run_rtabmap(args, state)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            print(f"Không khởi động được RTAB-Map. {exc}", file=sys.stderr)
            return 1
    elif args.mode == "save-map":
        path = args.path.expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        command = save_map_command(path)
    else:
        command = ros("topic", "list", "-t", "--no-daemon", "--spin-time", "2")
    os.execvp(command[0], command)
