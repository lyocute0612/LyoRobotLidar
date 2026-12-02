#!/usr/bin/env python3
"""Extract the exact Yahboom sample dependencies into a user-selected work directory."""

import argparse
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import tarfile
import zipfile

SHA256 = "d850e6c0e18e1bc20c192bf0e11604123169d7db025e28cc81603365cb167ad4"
PATHS = {
    "esp32_samples/car_motion/components/encoder": "encoder",
    "esp32_samples/pwm_motor/components/pwm_motor": "pwm_motor",
    "esp32_samples/pwm_motor/managed_components/espressif__bdc_motor": "bdc_motor",
    "esp32_samples/beep/components/beep": "beep",
    "esp32_samples/pwm_servo/components/servo": "servo",
    "esp32_samples/voltage/components/battery": "battery",
    **{f"esp32_samples/read_imu/components/{name}": name
       for name in ("icm42670p", "i2c_master", "inv_imu")},
}


def save(root, filename, content):
    name = PurePosixPath(filename)
    if name.is_absolute() or ".." in name.parts:
        raise ValueError(f"Unexpected archive member {filename}")
    target = root.joinpath(*name.parts)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(content)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path, help="Official Samples.zip")
    parser.add_argument("destination", type=Path, help="New or empty vendor directory")
    args = parser.parse_args()
    with args.samples.open("rb") as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != SHA256:
        parser.error("Samples.zip differs from the reviewed Yahboom release")
    destination = args.destination.resolve()
    destination.mkdir(parents=True, exist_ok=True)
    if any(destination.iterdir()):
        parser.error("destination must be empty")

    with zipfile.ZipFile(args.samples) as samples:
        for vendored, local in PATHS.items():
            src = vendored + "/"
            for name in samples.namelist():
                if name.startswith(src) and not name.endswith("/") and not name.endswith("idf_component.yml"):
                    save(destination / local, name[len(src):], samples.read(name))
        with tarfile.open(fileobj=io.BytesIO(samples.read("custom_components.tar.gz")), mode="r:gz") as archive:
            prefix = "custom_components/micro_ros_espidf_component/"
            for member in archive:
                src = member.name.removeprefix("./")
                if not member.isfile() or not src.startswith(prefix):
                    continue
                tail = src[len(prefix):]
                if ".git" in PurePosixPath(tail).parts or tail.startswith(("examples/", "include/")):
                    continue
                if tail in ("libmicroros.a", "esp32_toolchain.cmake"):
                    continue
                if tail.startswith(("micro_ros_src/", "micro_ros_dev/")) and not tail.startswith(
                        ("micro_ros_src/src/", "micro_ros_dev/src/")):
                    continue
                save(destination / "micro_ros_espidf_component", tail, archive.extractfile(member).read())

    pwm = destination / "pwm_motor/CMakeLists.txt"
    pwm.write_text(pwm.read_text().replace("REQUIRES driver", "REQUIRES driver bdc_motor"))
    component = destination / "micro_ros_espidf_component"
    meta = component / "colcon.meta"
    configuration = json.loads(meta.read_text())
    flags = configuration["names"]["rmw_microxrcedds"]["cmake-args"]
    for i, flag in enumerate(flags):
        if flag.startswith("-DRMW_UXRCE_MAX_PUBLISHERS="):
            flags[i] = "-DRMW_UXRCE_MAX_PUBLISHERS=6"
        elif flag.startswith("-DRMW_UXRCE_MAX_SUBSCRIPTIONS="):
            flags[i] = "-DRMW_UXRCE_MAX_SUBSCRIPTIONS=4"
    meta.write_text(json.dumps(configuration, indent=4) + "\n")
    cmake = component / "CMakeLists.txt"
    cmake.write_text(cmake.read_text().replace("add_dependencies(libmicroros-prebuilt libmicroros_project)",
                                               'if(NOT EXISTS "${COMPONENT_DIR}/libmicroros.a")\n'
                                               '    message(FATAL_ERROR "micro-ROS library build failed")\n'
                                               "endif()"))
    print(destination)


if __name__ == "__main__":
    main()
