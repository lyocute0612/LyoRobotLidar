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
  python3 rosmaster_x3.py --udp-only amcl maps/test.yaml
  python3 rosmaster_x3.py --udp-only nav2 maps/test.yaml --params x3-nav2.yaml

Use SLAM or AMCL for the same map frame at a given time. The default odometry
estimates motion from LiDAR and uses laser_frame as its reference. Configure
the chassis TF, footprint and wheel odometry before commanding the real robot.
The on-screen drive preview uses /x3/teleop/joy_cmd_vel in the isolated navigation domain.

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
from .drive import DRIVE_MODES, probe_board, run_board
from .microros import check_microros, probe_microros
from .lidar import lidar, odometry, stable_scan
from .llm import LLM_MODEL, llm
from .mapping_2d import archive_live_map, save_live_scan, save_map_command, slam
from .mapping_3d import run_color_cloud, run_rtabmap
from .navigation import navigation, navigation_relay
from .ros_runtime import LAUNCHER_PATH, configure, ros, supervise
from .simulation import SIM_DOMAIN, SIM_NAV_DOMAIN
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
    parser.add_argument("--local-only", action="store_true", help="Keep ROS traffic on this computer.")
    default_state = Path(tempfile.gettempdir()) / f"rosmaster-x3-{os.getuid()}"
    parser.add_argument("--state-dir", type=Path, default=Path(os.environ.get("X3_STATE_DIR", default_state)))
    modes = parser.add_subparsers(dest="mode", required=True)
    app = modes.add_parser("app", help=f"Open the {DESKTOP_NAME} Ubuntu application.")
    app.add_argument("--work-dir", type=Path, default=LAUNCHER_PATH.parent.parent / "work")
    app.add_argument("--drive-mode", choices=DRIVE_MODES,
                     help="Select manual-drive controls (MicroROS by default with board odometry).")
    app.add_argument("--simulate-world", action="store_true", help="Open a local Lyo simulation with virtual sensors.")
    app.add_argument("--sim-image", type=Path, help="Optional vision test image for the simulated camera.")
    app.add_argument("--odom-source", choices=("rf2o", "microros"),
                     help="Select odometry (LYO_ODOM_SOURCE; defaults to MicroROS for the real Lyo).")
    app.add_argument("--laser-mount", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW"),
                     help="Measured LiDAR pose from base_footprint in meters and radians (MicroROS).")
    app.add_argument("--loaded", action="store_true", help=argparse.SUPPRESS)
    board = modes.add_parser("drive-board", help="Run the simulated or serial-connected Yahboom endpoint.")
    backend = board.add_mutually_exclusive_group(required=True)
    backend.add_argument("--simulate", action="store_true", help="Simulate motor and encoder feedback without a port.")
    backend.add_argument("--port", type=Path, help="Explicit serial device for the Yahboom X3 board.")
    backend.add_argument("--microros", action="store_true", help="Use the ESP32 board's ROS interface.")
    board.add_argument("--namespace", default="", help="Optional ROS namespace of the ESP32 board.")
    board.add_argument("--probe", action="store_true", help="Read the firmware version without sending motion.")
    board.add_argument("--world", action="store_true", help=argparse.SUPPRESS)
    board.add_argument("--sim-image", type=Path, help=argparse.SUPPRESS)
    probe = modes.add_parser("microros-probe", help="Read an ESP32 MicroROS board firmware version over USB.")
    probe.add_argument("--port", required=True, type=Path)
    check = modes.add_parser("microros-check", help="Check the ESP32 MicroROS board's ROS interfaces and telemetry.")
    check.add_argument("--seconds", type=positive_number, default=8)
    check.add_argument("--namespace", default="")
    check.add_argument("--observe", action="store_true", help="Observe the full period and report encoder and odometry deltas.")
    check.add_argument("--require-encoders", action="store_true", help="Require healthy physical M1-M4 feedback.")
    calibration = modes.add_parser("microros-calibrate", help="Calculate encoder and odometry calibration from measured values offline.")
    calibration.add_argument("--ticks", nargs=5, metavar=("TURNS", "M1", "M2", "M3", "M4"),
                             help="Equal wheel turns and signed count changes ordered by physical port.")
    for option, unit in (("forward", "metres"), ("lateral", "metres"), ("yaw", "degrees")):
        calibration.add_argument(f"--{option}", type=float, nargs=2, action="append", metavar=("ACTUAL", "ODOM"),
                                 help=f"Measured and odometry movement in {unit}; repeat for multiple runs.")
    board_odom = modes.add_parser("microros-odom", help="Convert live MicroROS odometry to /odom on this computer.")
    board_odom.add_argument("--namespace", default="")
    board_odom.add_argument("--laser-mount", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW"))
    modes.add_parser("microros-config-sim", help="Open a virtual USB configuration port for the reference script.")
    modes.add_parser("sim-model", help="Publish the approximated URDF in the local simulation.")
    modes.add_parser("status", help="List visible ROS topics and their message types.")
    modes.add_parser("lidar").add_argument("--port", default="/dev/lidar")
    modes.add_parser("camera", help="Start Astra and the paired compressed RGB-D bridge.")
    modes.add_parser("bridge", help="Compress and synchronize a running Astra camera.")
    modes.add_parser("rgbd-local", help="Decode paired RGB-D input for workstation mapping.")
    modes.add_parser("rgbd-map-cloud", help="Assemble a dense RGB display map from the RTAB-Map graph.")
    qr_file = modes.add_parser("make-qr", help="Save a QR code as a PNG image.")
    qr_file.add_argument("output", type=Path)
    qr_file.add_argument("text")
    scans = modes.add_parser("scan-stable", help="Normalize YDLIDAR scans to a fixed angular grid.")
    scans.add_argument("--samples", type=int, choices=range(2, 2049), metavar="2..2048", default=497)
    relay = modes.add_parser("nav-relay", help="Relay LiDAR and odometry to an isolated navigation domain.")
    relay.add_argument("destination_domain", type=int)
    relay.add_argument("--scan-topic", default=STABLE_SCAN)
    relay.add_argument("--base-frame", default="laser_frame")
    relay.add_argument("--sim-motion", action="store_true", help=argparse.SUPPRESS)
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
        sub.add_argument("--sim-motion", action="store_true", help=argparse.SUPPRESS)
        sub.add_argument("--bounded-drive", action="store_true", help=argparse.SUPPRESS)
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
        if mode in ("color", "kcf"):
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
    args = parser.parse_args()
    if getattr(args, "laser_mount", None) and not all(map(math.isfinite, args.laser_mount)):
        parser.error("--laser-mount needs finite values")
    if args.mode == "app":
        if args.simulate_world and args.drive_mode not in (None, "sim"):
            parser.error("--simulate-world uses simulated drive only")
        if args.sim_image and not args.simulate_world:
            parser.error("--sim-image requires --simulate-world")
        if args.simulate_world and (args.odom_source or args.laser_mount):
            parser.error("The simulated world supplies its own odometry and LiDAR mount")
    if args.mode == "drive-board" and (args.world or args.sim_image):
        if not (args.world and args.simulate and args.local_only and args.domain == SIM_DOMAIN):
            parser.error("The simulated world requires a local simulated board")
    if args.mode == "drive-board" and args.probe and not args.port:
        parser.error("--probe requires an explicit serial --port")
    if args.mode == "drive-board" and args.namespace and not args.microros:
        parser.error("--namespace is for the MicroROS board")
    if args.mode == "sim-model" and not (args.local_only and args.domain == SIM_DOMAIN):
        parser.error("The simulated robot model requires the local simulation domain")
    if getattr(args, "sim_image", None) and not args.sim_image.is_file():
        parser.error("--sim-image requires an existing image file")
    if getattr(args, "sim_motion", False):
        allowed = ((args.mode == "nav-relay" and args.domain == SIM_DOMAIN
                    and args.destination_domain == SIM_NAV_DOMAIN)
                   or (args.mode in ("nav2", "amcl") and args.domain == SIM_NAV_DOMAIN))
        if not (args.local_only and allowed):
            parser.error("Simulated navigation is available only in the local simulation domains")
    if args.mode == "slam":
        if bool(args.posegraph) != bool(args.start_pose):
            parser.error("slam requires --posegraph and --start-pose together")
        if args.posegraph and (not all(map(math.isfinite, args.start_pose)) or not all(
                Path(f"{args.posegraph}.{suffix}").is_file() for suffix in ("posegraph", "data"))):
            parser.error("slam needs readable posegraph/data files and a finite start pose")
    if args.mode == "microros-calibrate" and not any((args.ticks, args.forward, args.lateral, args.yaw)):
        parser.error("microros-calibrate needs --ticks, --forward, --lateral or --yaw")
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
        odom_source = "rf2o" if args.simulate_world else (
            args.odom_source or os.environ.get("LYO_ODOM_SOURCE")
            or ("rf2o" if args.drive_mode in ("hardware", "sim") else "microros"))
        if odom_source not in ("rf2o", "microros") or (args.laser_mount and odom_source != "microros"):
            print("Set the odometry source to rf2o or microros. --laser-mount requires microros.", file=sys.stderr)
            return 1
        if args.simulate_world:
            args.domain, args.drive_mode, args.local_only = SIM_DOMAIN, "sim", True
        elif odom_source == "microros" and args.drive_mode is None:
            args.drive_mode = "microros"
        args.state_dir = work / ("x3-simulation" if args.simulate_world else "x3-control")
        args.udp_only = True
        state = configure(args)
        from .desktop.window import desktop_app

        return desktop_app(work, state, args.domain, args.drive_mode, args.simulate_world,
                           args.sim_image.resolve() if args.sim_image else None,
                           odom_source=odom_source, laser_mount=args.laser_mount)
    if args.mode == "microros-calibrate":
        from .microros_calibration import calibration_report

        try:
            print(calibration_report(args))
        except (ValueError, OverflowError) as error:
            print(error, file=sys.stderr)
            return 1
        return 0
    state = configure(args)
    if args.mode == "make-qr":
        from .vision.qr import write_qr

        try:
            write_qr(args.text, args.output)
        except (ValueError, AttributeError, OSError) as error:
            print(error, file=sys.stderr)
            return 1
        return 0
    if args.mode == "microros-probe":
        return probe_microros(args.port)
    if args.mode == "microros-config-sim":
        from .microros_config_sim import run_config_sim

        return run_config_sim()
    if args.mode == "microros-check":
        return check_microros(args.seconds, args.namespace, observe=args.observe,
                              require_encoders=args.require_encoders)
    if args.mode == "microros-odom":
        from .microros_odometry import run_microros_odom

        return run_microros_odom(args)
    if args.mode == "sim-model":
        from .sim_model import run_sim_model

        return run_sim_model(state)
    if args.mode == "drive-board":
        return probe_board(args.port) if args.probe else run_board(args)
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
    if args.mode == "rgbd-map-cloud":
        return run_color_cloud(state)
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
