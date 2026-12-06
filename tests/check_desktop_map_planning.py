"""Check save-to-planning through GTK, SLAM and Nav2 in the local simulation.

Run separately with other simulation windows closed. No robot motion is requested.
"""

import argparse
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic
import traceback

from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data

from lyo_robot.desktop.toolkit import Gdk, GLib, Gtk
from lyo_robot.desktop.window import ControlWindow
from lyo_robot.simulation import SIM_DOMAIN


def run(work):
    report = work / "checks/map-planning"
    report.mkdir(parents=True, exist_ok=True)
    state = Path(mkdtemp(prefix="run-", dir=report))
    app = Gtk.Application(application_id="org.lyorobot.MapPlanningAudit")
    failures, completed, motions = [], [], []

    def activate(application):
        control = ControlWindow(application, work, state, SIM_DOMAIN, "sim", True)
        control.show_all()
        control.present()
        room_map = control.map_path

        def observe_motion(message):
            if any((message.linear.x, message.linear.y, message.angular.z)):
                motions.append(message)

        for node in (control.node, control.nav_node):
            node.create_subscription(Twist, "/cmd_vel", observe_motion, qos_profile_sensor_data)

        def checks():
            def wait(predicate, label, seconds=30):
                deadline = monotonic() + seconds
                while not predicate():
                    if monotonic() > deadline:
                        raise RuntimeError(f"{label}: {control.runtime.errors}; {control.notice.get_text()}")
                    yield

            yield from wait(lambda: control.fresh("odom") and control.fresh("lidar"), "sensors")
            control.change_view("map2d")
            control.rows["mapping2d"][1].clicked()
            yield from wait(lambda: control.fresh("map") and control.save.get_sensitive(), "SLAM")
            assert not control.plan_saved_map.get_visible()

            target = state / "maps/nha-vua-quet.yaml"

            class SaveDialog:
                def set_current_folder(self, _): pass
                def set_current_name(self, _): pass
                def run(self): return Gtk.ResponseType.ACCEPT
                def get_filename(self): return str(target)
                def destroy(self): pass

            # Exercise the real save handler and ROS save-scan process, replacing
            # only the native file chooser's user response with a fixed test path.
            original = Gtk.FileChooserNative.new
            Gtk.FileChooserNative.new = lambda *_: SaveDialog()
            try:
                control.save.clicked()
            finally:
                Gtk.FileChooserNative.new = original
            yield from wait(lambda: control.last_saved_map == target and not control.new_map_phase,
                            "explicit save")
            assert all(target.with_suffix(suffix).is_file() for suffix in (".png", ".posegraph", ".data"))
            assert control.plan_saved_map.get_visible() and control.plan_saved_map.get_sensitive()
            print("PASS successful save exposes the planning shortcut", flush=True)

            # A broken image must be rejected before stopping the running SLAM.
            png = target.with_suffix(".png")
            held = png.with_suffix(".held")
            png.rename(held)
            try:
                control.plan_saved_map.clicked()
                assert control.runtime.owned("mapping2d") and not control.map_plan_pending
                assert not control.runtime.owned("navigation")
                assert "Không mở được" in control.notice.get_text()
            finally:
                held.rename(png)
            control.notice.set_text(f"Đã lưu {target.name}. Bấm nút bên phải để tính đường.")
            for width, height in ((1160, 760), (1024, 768)):
                control.resize(width, height)
                settle = monotonic() + .8
                yield from wait(lambda: monotonic() > settle, "layout settle", 2)
                native = control.get_window()
                image = Gdk.pixbuf_get_from_window(native, 0, 0, native.get_width(), native.get_height())
                image.savev(str(report / f"saved-map-{width}.png"), "png", [], [])
            print("PASS damaged map leaves the SLAM session running", flush=True)

            control.plan_saved_map.clicked()
            pending = control.map_plan_pending
            control.plan_saved_map.clicked()
            assert control.map_plan_pending is pending and control.mode == "plan"
            yield from wait(lambda: control.planner_ready() and not control.map_plan_pending
                            and not control.runtime.owned("mapping2d"), "automatic Nav2 startup", 45)
            assert control.map_path == target
            assert not control.plan_points and not control.plan_path
            assert control.nav_position_set_at is None and not control.drive_link.lease
            assert control.grids["plan"][0].info.width == control.grids["archive"][0].info.width
            first_nav = control.runtime.jobs["nav2"][1].pid
            print("PASS one click stops SLAM and starts Nav2 using the saved file; no motion", flush=True)

            # Switch again with an existing Nav2 session and a stale route.
            control.plan_points = [(0., 0.), (.1, .1)]
            control.plan_path = list(control.plan_points)
            assert control.load_saved_map(room_map)
            control.plan_saved_map.clicked()
            assert not control.plan_points and not control.plan_path
            yield from wait(lambda: control.planner_ready() and not control.map_plan_pending
                            and control.runtime.jobs["nav2"][1].pid != first_nav,
                            "replace previous Nav2 map", 45)
            assert control.map_path == room_map
            yield from wait(lambda: control.grids["plan"][0].info.width == 96, "new map received")
            print("PASS previous Nav2 session restarts with the selected archive; stale route cleared", flush=True)

            assert control.load_saved_map(target)
            control.plan_saved_map.clicked()
            assert control.map_plan_pending
            control.stop_all.clicked()
            assert control.map_plan_pending is None
            yield from wait(lambda: not control.runtime.owned("navigation"), "cancel transition")
            settle = monotonic() + .5
            yield from wait(lambda: monotonic() > settle, "cancel settles", 2)
            assert not control.runtime.owned("navigation") and not motions
            print("PASS Stop All cancels pending startup; zero nonzero cmd_vel messages", flush=True)

            control.change_view("map2d")
            control.rows["mapping2d"][1].clicked()
            yield from wait(lambda: control.runtime.owned("mapping2d") and control.fresh("map"),
                            "new SLAM session")
            assert not control.last_saved_map
            control.rows["mapping2d"][1].clicked()
            yield from wait(lambda: control.last_saved_map and not control.new_map_phase
                            and not control.runtime.owned("mapping2d"), "Stop and Save checkpoint")
            assert control.last_saved_map == control.checkpoint_map
            control.refresh()
            assert control.plan_saved_map.get_visible()
            control.plan_saved_map.clicked()
            yield from wait(lambda: control.planner_ready() and not control.map_plan_pending,
                            "plan from automatic checkpoint", 45)
            assert control.map_path == control.checkpoint_map and not motions
            print("PASS Stop and Save also offers the shortcut and loads its checkpoint without motion", flush=True)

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

        GLib.timeout_add(70, tick)

    app.connect("activate", activate)
    status = app.run([])
    return int(bool(status or failures or not completed))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, required=True)
    options = parser.parse_args()
    raise SystemExit(run(options.work_dir.expanduser().resolve()))
