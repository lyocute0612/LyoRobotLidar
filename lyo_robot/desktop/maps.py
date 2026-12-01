"""Desktop map selection, save, restart and resume actions."""

import math
from pathlib import Path

import numpy as np
from nav_msgs.msg import OccupancyGrid

from ..mapping_2d import saved_graph_base
from .toolkit import GdkPixbuf, GLib, Gtk

class MapFilesMixin:
    """Link map files and scan sessions to the desktop controls."""

    def choose_saved_map(self, title):
        dialog = Gtk.FileChooserNative.new(title, self,
                                           Gtk.FileChooserAction.OPEN, "Chọn", "Hủy")
        file_type = Gtk.FileFilter()
        file_type.set_name("Bản đồ YAML")
        file_type.add_pattern("*.yaml")
        file_type.add_pattern("*.yml")
        dialog.add_filter(file_type)
        maps = self.state / "maps"
        archives = sorted(self.archive_dir.glob("ban-do-*/map.yaml"))
        path = self.archived_map or (archives[-1] if archives else None)
        if path and path.is_file():
            dialog.set_filename(str(path))
        elif maps.is_dir():
            dialog.set_current_folder(str(maps))
        selected = dialog.get_filename() if dialog.run() == Gtk.ResponseType.ACCEPT else None
        dialog.destroy()
        return Path(selected) if selected else None

    def select_map(self, _):
        path = self.choose_saved_map("Chọn bản đồ Nav2 (.yaml)")
        if path:
            self.map_path = path
            self.map_name.set_text(path.name)
            self.notice.set_text("Khởi động lại nhóm AMCL và Nav2 để nạp bản đồ đã chọn.")

    def open_saved_map(self, _):
        path = self.choose_saved_map("Mở bản đồ đã lưu")
        if path:
            self.load_saved_map(path)

    def load_saved_map(self, path):
        import yaml

        try:
            data = yaml.safe_load(path.read_text())
            if not isinstance(data, dict) or not isinstance(data.get("image"), str) or not data["image"]:
                raise ValueError("Thiếu đường dẫn đến ảnh bản đồ.")
            resolution = float(data.get("resolution", 0))
            if not math.isfinite(resolution) or resolution <= 0:
                raise ValueError("Độ phân giải bản đồ không hợp lệ.")
            x, y, yaw = map(float, data["origin"])
            free = float(data.get("free_thresh", .25))
            occupied = float(data.get("occupied_thresh", .65))
            if not all(map(math.isfinite, (x, y, yaw))) or not 0 <= free < occupied <= 1:
                raise ValueError("Vị trí gốc hoặc ngưỡng bản đồ không hợp lệ.")
            image = GdkPixbuf.Pixbuf.new_from_file(str(path.parent / data["image"]))
            width, height = image.get_width(), image.get_height()
            pixels = np.ndarray((height, width, 3), dtype=np.uint8, buffer=image.get_pixels(),
                                strides=(image.get_rowstride(), image.get_n_channels(), 1))
            gray = pixels.mean(axis=2)
            negate = int(data.get("negate", 0))
            if data.get("mode", "trinary") == "trinary" and not negate:
                if np.isin(gray, (0, 205, 254)).all():
                    free = min(free, .196)
            likelihood = gray / 255 if negate else 1 - gray / 255
        except (OSError, GLib.Error, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            self.notice.set_text(f"Không mở được bản đồ. {exc}")
            return False
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.width, grid.info.height = width, height
        grid.info.resolution = resolution
        grid.info.origin.position.x, grid.info.origin.position.y = x, y
        grid.info.origin.orientation.z, grid.info.origin.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        grid.data = np.where(likelihood < free, 0, np.where(likelihood > occupied, 100, -1))[::-1].ravel().tolist()
        self.pose_tool = self.pose_drag = self.resume_selection = None
        self.notice.set_text("")
        self.grids["archive"] = grid, image
        self.opened_map = path
        self.map_zoom["archive"] = 1.0
        self.map_pan["archive"] = (0., 0.)
        self.views.set_active_id("archive")
        self.preview.queue_draw()
        return True

    def choose_resume_map(self, _):
        path = self.choose_saved_map("Quét tiếp bản đồ đã lưu")
        if path is None:
            return
        graph = saved_graph_base(path)
        if graph is None:
            self.notice.set_text("Hãy chọn bản đồ đã lưu kèm dữ liệu SLAM để quét tiếp.")
            return
        if self.load_saved_map(path):
            self.resume_selection = graph
            self.pose_tool = "resume"
            self.notice.set_text("Kéo mũi tên từ vị trí hiện tại của xe để chỉ hướng đầu xe.")

    def new_map(self, _):
        self.begin_map_change(None)

    def begin_map_change(self, continuation):
        slam_job = self.runtime.jobs.get("slam")
        if self.new_map_phase or not slam_job or slam_job[2] is not None or not self.fresh("map", 30):
            self.notice.set_text("Khởi động nhóm Quét bản đồ và chờ bản đồ 2D sẵn sàng.")
            return
        self.slam_resume = continuation
        self.new_map_phase = "backup"
        self.notice.set_text("Đang sao lưu bản đồ 2D hiện tại…")
        self.refresh()

        def archived(ok, text):
            path = Path(text) if ok else None
            if path is None or not path.is_file():
                self.new_map_phase = None
                self.slam_resume = None
                self.notice.set_text(f"Vẫn đang dùng bản đồ hiện tại. {text}")
                return
            self.archived_map = path
            self.new_map_phase = "stopping"
            self.notice.set_text("Đã sao lưu. Đang nạp phiên quét đã lưu…" if self.slam_resume
                                 else "Đã sao lưu. Đang bắt đầu phiên quét 2D mới…")
            self.runtime.stop_job("slam")

        self.background(self.runtime.command("map-archive", "archive-map", self.archive_dir), 35, archived)

    def advance_new_map(self, now):
        if self.new_map_phase == "stopping" and "slam" not in self.runtime.jobs:
            command = self.runtime.specs("mapping", self.map_path)["slam"]
            if self.slam_resume:
                graph, pose = self.slam_resume
                command.extend(("--posegraph", str(graph), "--start-pose", *map(str, pose)))
            if not self.runtime.start_job("slam", "mapping", command):
                self.new_map_phase = None
                self.slam_resume = None
                self.notice.set_text("Đã lưu bản đồ cũ. SLAM 2D chưa khởi động được, xem Nhật ký.")
                return
            self.grids.pop("map2d", None)
            self.last.pop("map", None)
            self.new_map_after = self.node.get_clock().now().nanoseconds
            self.new_map_phase = "waiting"
            self.new_map_deadline = now + 30
            self.views.set_active_id("map2d")
            self.reset_map_view(None)
        elif self.new_map_phase == "waiting" and ("slam" not in self.runtime.jobs or now > self.new_map_deadline):
            self.new_map_phase = None
            self.slam_resume = None
            self.notice.set_text("Đã lưu bản đồ cũ. Chưa nhận bản đồ mới từ SLAM 2D.")

    def save_map(self, _):
        if self.new_map_phase:
            return
        path = self.state / "maps"
        path.mkdir(exist_ok=True)
        dialog = Gtk.FileChooserNative.new("Lưu bản đồ 2D", self, Gtk.FileChooserAction.SAVE, "Lưu", "Hủy")
        dialog.set_current_folder(str(path))
        dialog.set_current_name("ban-do.yaml")
        if dialog.run() == Gtk.ResponseType.ACCEPT:
            target = Path(dialog.get_filename())
            if target.suffix.lower() in (".yaml", ".yml", ".png"):
                target = target.with_suffix("")
            replace = True
            if any(Path(f"{target}.{suffix}").exists() for suffix in ("yaml", "png", "posegraph", "data")):
                confirm = Gtk.MessageDialog(transient_for=self, modal=True, message_type=Gtk.MessageType.QUESTION,
                                            buttons=Gtk.ButtonsType.YES_NO, text="Ghi đè bản đồ cùng tên?")
                confirm.format_secondary_text(str(target))
                replace = confirm.run() == Gtk.ResponseType.YES
                confirm.destroy()
            if replace:
                self.new_map_phase = "saving"
                self.notice.set_text("Đang lưu bản đồ…")
                self.refresh()

                def saved(ok, text):
                    self.new_map_phase = None
                    self.notice.set_text(f"Đã lưu {target}.yaml cùng dữ liệu quét tiếp." if ok else text)

                self.background(self.runtime.command("map-save", "save-scan", target), 35, saved)
        dialog.destroy()
