"""RTAB-Map launch configuration and the compatibility guard for old maps."""

from contextlib import closing
from hashlib import sha256
import os
from pathlib import Path
import shlex
import sqlite3
import subprocess
import tempfile

from .ros_runtime import ros, write_yaml
from .topics import CAMERA_INFO, DEPTH, LOCAL_DEPTH, LOCAL_INFO, LOCAL_RGB, RGB


def run_color_cloud(state):
    """Rebuild display clouds from RGB-D, including maps with coarse cached grids.

    RTAB-Map's map_assembler owns its cache and applies optimized graph poses;
    it never changes the SLAM database or the navigation occupancy grid.
    """
    params = write_yaml(state, "color-cloud.yaml", {"/**": {"ros__parameters": {
        "regenerate_local_grids": True, "rtabmap": "/x3_rgbd/rtabmap",
        "Grid/3D": "true", "Grid/FromDepth": "true", "Grid/CellSize": "0.02",
        "Grid/DepthDecimation": "2", "Grid/RangeMin": "0.15", "Grid/RangeMax": "4.0",
        "Grid/NormalsSegmentation": "false", "Grid/MaxGroundHeight": "0.0",
        "Grid/MaxObstacleHeight": "0.0", "cloud_output_voxelized": True,
    }}})
    command = ros("run", "rtabmap_util", "map_assembler", "--ros-args", "--params-file", params,
                  "-r", "__ns:=/x3_color", "-r", "mapData:=/x3_rgbd/mapData",
                  "-r", "cloud_map:=/x3_rgbd/cloud_rgb")
    os.execvp(command[0], command)

# RTAB-Map 0.23.14 can choose an archived, negative-weight node for a loop
# closure. Its original addLink inserts the edge and then aborts. Reject only
# the edges that would fail that assertion, before either endpoint is changed.
RTABMAP_LINK_GUARD = r"""
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <rtabmap/core/Memory.h>
#include <rtabmap/core/Signature.h>

bool rtabmap::Memory::addLink(const Link &link, bool addInDatabase)
{
    using AddLink = bool (*)(Memory *, const Link &, bool);
    static const auto original = reinterpret_cast<AddLink>(
        dlsym(RTLD_NEXT, "_ZN7rtabmap6Memory7addLinkERKNS_4LinkEb"));
    if (!original) {
        std::fputs("Lyo: the RTAB-Map link function could not be found.\n", stderr);
        std::abort();
    }

    if (isIncremental() && link.from() != link.to() &&
        link.type() >= Link::kGlobalClosure && link.type() <= Link::kUserClosure &&
        (link.type() != Link::kLocalSpaceClosure || link.userDataCompressed().empty())) {
        const auto *source = getSignature(link.from());
        const auto *target = getSignature(link.to());
        if (source && target && !target->hasLink(link.from()) &&
            (source->getWeight() < 0 || target->getWeight() < 0)) {
            std::fprintf(stderr, "Lyo: skipped invalid RTAB-Map link %d (%d) -> %d (%d), type %d.\n",
                         link.from(), source->getWeight(), link.to(), target->getWeight(), link.type());
            return false;
        }
    }
    return original(this, link, addInDatabase);
}
"""


def rtabmap_guard_prefix(state):
    from xml.etree.ElementTree import parse
    from ament_index_python.search_paths import get_search_paths

    manifests = (Path(root) / "share/rtabmap/package.xml" for root in get_search_paths())
    manifest = next((path for path in manifests if path.is_file()), None)
    if manifest is None or parse(manifest).getroot().findtext("version") != "0.23.14":
        return None
    prefix = manifest.parents[2]
    include = prefix / "include/rtabmap-0.23"
    library_name = "librtabmap_core.so.0.23.14"
    library = next((prefix / "lib").glob(f"*/{library_name}"), prefix / "lib" / library_name)
    identity = library.stat()
    kind = sha256(f"{library}:{identity.st_size}:{identity.st_mtime_ns}\n{RTABMAP_LINK_GUARD}".encode())
    guard = state / f"rtabmap-link-guard-{kind.hexdigest()[:16]}.so"
    if not guard.is_file():
        pcl = sorted(Path("/usr/include").glob("pcl-*/pcl/pcl_config.h"))
        if not pcl or not (include / "rtabmap/core/Memory.h").is_file():
            raise ValueError("Thiếu tệp phát triển của RTAB-Map hoặc PCL.")
        opencv = subprocess.run(["pkg-config", "--cflags", "opencv4"], capture_output=True, text=True, timeout=5)
        if opencv.returncode:
            raise ValueError(opencv.stderr.strip())
        with tempfile.TemporaryDirectory(dir=state) as temporary:
            source = Path(temporary) / "guard.cpp"
            built = Path(temporary) / "guard.so"
            source.write_text(RTABMAP_LINK_GUARD)
            build = subprocess.run(
                ["c++", "-std=c++17", "-O2", "-shared", "-fPIC", "-Wl,-z,defs,-z,relro,-z,now",
                 f"-I{include}", f"-I{pcl[-1].parents[1]}", "-I/usr/include/eigen3",
                 *shlex.split(opencv.stdout), str(source), f"-Wl,-rpath-link,{prefix / 'lib'}",
                 str(library), "-lopencv_core", "-ldl", "-o", str(built)],
                capture_output=True, text=True, timeout=60,
            )
            if build.returncode:
                raise ValueError(build.stderr.strip())
            os.replace(built, guard)

    # The upstream launch uses the same prefix for the mapper and odometry.
    command = ('guard=$1; shift; if [ "${1##*/}" = rtabmap ]; then '
               'exec 9<"$guard"; export LD_PRELOAD="/proc/self/fd/9${LD_PRELOAD:+:$LD_PRELOAD}"; '
               'fi; exec "$@"')
    return shlex.join(("sh", "-c", command, "lyo-rtabmap", str(guard)))


def snapshot_database(source, target):
    """Read the original database through SQLite, including any committed WAL data."""
    uri = f"{source.resolve().as_uri()}?mode=ro"
    with closing(sqlite3.connect(uri, uri=True, timeout=5)) as original:
        if original.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND lower(name)='node'").fetchone() is None:
            raise ValueError("Tệp đã chọn không có dữ liệu bản đồ RTAB-Map.")
        with closing(sqlite3.connect(target)) as copy:
            original.backup(copy)


def rtabmap(args, database=None):
    database = database or args.database.expanduser().resolve()
    database.parent.mkdir(parents=True, exist_ok=True)
    rgb, depth, info = (LOCAL_RGB, LOCAL_DEPTH, LOCAL_INFO) if args.raw_rgbd else (RGB, DEPTH, CAMERA_INFO)
    command = ros(
        "launch", "rtabmap_launch", "rtabmap.launch.py", "namespace:=x3_rgbd",
        "frame_id:=camera_link", "map_frame_id:=x3_rgbd_map", "vo_frame_id:=x3_rgbd_odom",
        f"rgb_topic:={rgb}", f"depth_topic:={depth}", f"camera_info_topic:={info}",
        f"compressed:={'false' if args.raw_rgbd else 'true'}",
        "approx_sync:=false" if args.orb else "approx_sync:=true",
        "approx_sync_max_interval:=0.045",
        "qos:=1", "rtabmap_viz:=false", "rviz:=false", f"database_path:={database}",
    )
    if args.localization:
        command.append("localization:=true")
    if args.orb:
        # The Astra bridge stamps RGB, depth and camera info identically.
        # Keep binary descriptors and share features between odometry and mapping.
        command.extend((
            "odom_always_process_most_recent_frame:=false",
            "topic_queue_size:=4", "sync_queue_size:=6",
            "args:=--Vis/FeatureType 2 --Kp/DetectorStrategy 2 "
            "--Vis/CorNNType 3 --Kp/NNStrategy 2 --ORB/ScaleFactor 1.25 --ORB/NLevels 6 "
            "--Vis/MaxFeatures 600 --Kp/MaxFeatures 600 --Mem/UseOdomFeatures true "
            "--RGBD/LinearUpdate 0.08 --RGBD/AngularUpdate 0.12"
        ))
    return command


def run_rtabmap(args, state):
    guard = rtabmap_guard_prefix(state)

    def build_command(database=None):
        command = rtabmap(args, database)
        if guard:
            command.append(f"launch_prefix:={guard}")
        return command

    if not args.localization:
        command = build_command()
        os.execvp(command[0], command)

    # RTAB-Map can write metadata even in localization mode. Run on a copy.
    with tempfile.TemporaryDirectory(prefix="localization-", dir=state) as scratch:
        database = Path(scratch) / "map.db"
        try:
            snapshot_database(args.database.expanduser(), database)
        except sqlite3.Error as exc:
            raise ValueError(f"Không đọc được bản đồ 3D. {exc}") from exc
        with subprocess.Popen(build_command(database)) as launch:
            try:
                return launch.wait()
            except KeyboardInterrupt:
                try:
                    return launch.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    launch.terminate()
                    try:
                        return launch.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        launch.kill()
                        return launch.wait()
