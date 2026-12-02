"""SLAM Toolbox configuration and save, archive and resume support."""

from datetime import datetime
import os
from pathlib import Path
from shutil import copy2
import signal
import subprocess
import tempfile

from .ros_runtime import read_package_yaml, ros, signal_process_group, write_yaml
from .topics import STABLE_SCAN

def save_map_command(path):
    return ros("run", "nav2_map_server", "map_saver_cli", "-t", "map", "-f", path, "--fmt", "png")


def record_scan_bundle(raster, graph):
    import rclpy
    import yaml
    from slam_toolbox.srv import SerializePoseGraph

    rclpy.init()
    node = rclpy.create_node("lyo_map_archive")
    try:
        client = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        if not client.wait_for_service(timeout_sec=5):
            raise ValueError("SLAM 2D chưa sẵn sàng để sao lưu.")
        request = SerializePoseGraph.Request(filename=str(graph))
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or future.result() is None or future.result().result != 0:
            raise ValueError("Không lưu được dữ liệu phiên quét SLAM.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    command = [*save_map_command(raster), "--ros-args", "-p", "save_map_timeout:=8.0"]
    process = subprocess.Popen(command, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        output, _ = process.communicate(timeout=16)
    except subprocess.TimeoutExpired as exc:
        signal_process_group(process, signal.SIGKILL)
        process.communicate()
        raise ValueError("Hết thời gian lưu ảnh bản đồ 2D.") from exc
    if process.returncode:
        lines = output.strip().splitlines()
        detail = next((line for line in reversed(lines) if "[ERROR]" in line), str(process.returncode))
        raise ValueError(f"Không lưu được ảnh bản đồ 2D. {detail}")
    files = [Path(f"{graph}.posegraph"), Path(f"{graph}.data"), Path(f"{raster}.png"), Path(f"{raster}.yaml")]
    if not all(file.is_file() and file.stat().st_size for file in files):
        raise ValueError("Bản sao lưu thiếu ảnh hoặc dữ liệu SLAM.")
    try:
        metadata = yaml.safe_load(files[-1].read_text())
    except yaml.YAMLError as exc:
        raise ValueError("Tệp cấu hình bản đồ đã lưu không đọc được.") from exc
    if not isinstance(metadata, dict) or metadata.get("image") != files[-2].name:
        raise ValueError("Ảnh bản đồ không khớp với tệp cấu hình đã lưu.")
    if metadata.get("mode") == "trinary" and metadata.get("free_thresh", 0) > .196:
        # Nav2 Humble can write 0.25 even though unknown pixels are 205/255 in its saved images.
        metadata["free_thresh"] = .196
        files[-1].write_text(yaml.safe_dump(metadata, sort_keys=False))
    return files


def archive_live_map(directory):
    directory = directory.expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=directory, prefix=".pending-") as temporary:
        staging = Path(temporary)
        record_scan_bundle(staging / "map", staging / "slam")
        stamp = datetime.now().astimezone().strftime("%Y-%m-%d_%H-%M-%S")
        suffix = staging.name.removeprefix(".pending-")
        target = directory / f"ban-do-{stamp}-{suffix}"
        staging.rename(target)
        return target / "map.yaml"


def save_live_scan(path):
    path = path.expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".scan-") as temporary:
        staging = Path(temporary)
        stem = staging / path.name
        files = record_scan_bundle(stem, stem)
        previous = staging / "previous"
        previous.mkdir()
        destinations = [path.parent / file.name for file in files]
        for destination in destinations:
            if destination.exists():
                copy2(destination, previous / destination.name)
        installed = []
        try:
            for file, destination in zip(files, destinations):
                os.replace(file, destination)
                installed.append(destination)
        except OSError:
            for destination in reversed(installed):
                backup = previous / destination.name
                if backup.exists():
                    os.replace(backup, destination)
                else:
                    destination.unlink()
            raise
    return destinations[-1]


def saved_graph_base(path):
    candidates = [path.with_suffix("")]
    if path.name == "map.yaml":
        candidates.append(path.parent / "slam")
    for base in candidates:
        files = [Path(f"{base}.{extension}") for extension in ("posegraph", "data")]
        if all(file.is_file() and file.stat().st_size > 0 for file in files):
            return base
    return None


def latest_scan_checkpoint(directory):
    candidates = []
    for path in directory.glob("ban-do-*/map.yaml"):
        present = (path, path.with_suffix(".png"))
        try:
            if all(file.is_file() and file.stat().st_size for file in present) and saved_graph_base(path):
                candidates.append((path.parent.stat().st_mtime_ns, path))
        except OSError:
            continue
    return max(candidates)[1] if candidates else None


def slam(args, state):
    config = read_package_yaml("slam_toolbox", "config/mapper_params_online_async.yaml")
    config["slam_toolbox"]["ros__parameters"].update(
        base_frame=args.base_frame, scan_topic=args.scan_topic, use_sim_time=False,
        min_laser_range=0.1, max_laser_range=8.0, map_update_interval=2.0,
        minimum_travel_distance=0.12, minimum_travel_heading=0.15, min_pass_through=1,
    )
    if args.scan_topic == STABLE_SCAN:
        config["slam_toolbox"]["ros__parameters"].update(
            scan_queue_size=4, transform_timeout=0.35, min_laser_range=0.11)
    if args.posegraph:
        config["slam_toolbox"]["ros__parameters"].update(
            map_file_name=str(args.posegraph.resolve()), map_start_pose=args.start_pose)
    path = write_yaml(state, "slam.yaml", config)
    return ros("launch", "slam_toolbox", "online_async_launch.py",
               "use_sim_time:=false", f"slam_params_file:={path}")
