"""Check the camera/drive screen through GTK and a local simulated robot.

Run separately from unit tests, with other simulation windows closed.
"""

import argparse
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic
import traceback

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage

from lyo_robot.desktop.toolkit import Gdk, GLib, Gtk
from lyo_robot.desktop.window import ControlWindow
from lyo_robot.simulation import SIM_DOMAIN


def run(work):
    report = work / "checks/camera-drive"
    report.mkdir(parents=True, exist_ok=True)
    state = Path(mkdtemp(prefix="camera-ui-", dir=report))
    app = Gtk.Application(application_id="org.lyorobot.CameraDriveAudit")
    failures, completed = [], []

    def activate(application):
        control = ControlWindow(application, work, state, SIM_DOMAIN, "sim", True)
        control.show_all()
        control.present()
        control.change_view("drive")

        def checks():
            def wait(predicate, label, seconds=12):
                deadline = monotonic() + seconds
                while not predicate():
                    if monotonic() > deadline:
                        raise RuntimeError(f"{label}: {control.runtime.errors}; "
                                           f"{control.joy_status.get_text()}")
                    yield

            link = control.drive_link
            yield from wait(lambda: control.frame and link.available(monotonic()), "camera and board")
            for size in ((1160, 760), (1024, 768)):
                control.resize(*size)
                settle = monotonic() + .8
                yield from wait(lambda: monotonic() > settle, "layout settle", 2)
                assert control.preview.get_mapped() and control.drive_panel.get_mapped()
                assert control.manual_speed.get_mapped()
                assert control.preview.get_allocated_width() >= 300
                assert (control.drive_panel.get_allocation().width
                        <= control.tool_panel.get_allocation().width)
                window = control.get_window()
                image = Gdk.pixbuf_get_from_window(window, 0, 0, window.get_width(), window.get_height())
                assert image is not None
                image.savev(str(report / f"camera-drive-{size[0]}.png"), "png", [], [])
                print("PASS camera and controls visible", size, flush=True)

            yield from wait(lambda: link.available(monotonic()), "ready")
            control.drive_enable.set_active(True)
            yield from wait(lambda: link.can_move(monotonic()), "arm")
            before = control.frame_stamp
            control.press_joy((0, .5, 0))
            yield from wait(lambda: link.status["moving"] and control.frame_stamp > before,
                            "camera while driving")
            print("PASS video continues while driving", flush=True)

            control.runtime.stop_job("sim-camera")
            yield from wait(lambda: not link.lease and not control.drive_enable.get_active(),
                            "stop after video loss", 3)
            yield from wait(lambda: not link.status["moving"], "zero acknowledged", 2)
            assert "mất hình" in control.manual_stop_reason
            print("PASS video loss stops and disarms; no automatic resume", flush=True)
            yield from wait(lambda: "sim-camera" not in control.runtime.jobs, "bridge stopped", 15)
            settle = monotonic() + .4
            yield from wait(lambda: monotonic() > settle, "stale frame settling", 2)

            # Valid JPEGs must not refresh the video timeout when their source
            # timestamps are old or implausibly ahead of the workstation clock.
            old = control.frame_time
            jpeg = cv2.imencode(".jpg", np.full((24, 32, 3), 127, dtype=np.uint8))[1].tobytes()
            message = CompressedImage(format="jpeg", data=jpeg)
            now = control.node.get_clock().now().seconds_nanoseconds()[0]
            for stamp in (now - 5, now + 3):
                message.header.stamp.sec = stamp
                assert not control.preview_frame(message) and control.frame_time == old

            control.runtime.start_job("sim-camera", "simulation",
                                      control.runtime.command("sim-camera", "bridge"))
            yield from wait(lambda: control.manual_camera_ready(monotonic()), "camera restored")
            assert not link.lease and not control.drive_enable.get_active()
            print("PASS stale images rejected; video recovery leaves controls locked", flush=True)

            control.drive_enable.set_active(True)
            yield from wait(lambda: link.can_move(monotonic()), "re-arm")
            control.press_joy((0, .5, 0))
            control.chat_toggle.set_active(True)
            assert not link.lease and control.joy_axes is None
            print("PASS opening chat stops manual driving", flush=True)

        phases = checks()

        def tick():
            try:
                next(phases)
                return True
            except StopIteration:
                completed.append(True)
            except Exception as exc:
                traceback.print_exc()
                failures.append(str(exc))
            control.finish_close()
            return False

        GLib.timeout_add(60, tick)

    app.connect("activate", activate)
    status = app.run([])
    return int(bool(status or failures or not completed))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, required=True)
    options = parser.parse_args()
    raise SystemExit(run(options.work_dir.expanduser().resolve()))
