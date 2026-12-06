"""Desktop map selection, save, restart and resume actions."""

import math
from pathlib import Path
from time import monotonic

import numpy as np
from nav_msgs.msg import OccupancyGrid

from ..mapping_2d import latest_scan_checkpoint, saved_graph_base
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
        if self.map_plan_pending:
            self.notice.set_text("Đang chuyển bản đồ vừa lưu sang tính đường…")
            return
        path = self.choose_saved_map("Chọn bản đồ Nav2 (.yaml)")
        if path:
            self.map_path = path
            self.map_name.set_text(path.name)
            self.map_name.set_tooltip_text(str(path))
            self.notice.set_text("Khởi động lại nhóm AMCL và Nav2 để nạp bản đồ đã chọn.")

    def saved_navigation_map(self):
        return self.opened_map if self.mode == "archive" else self.last_saved_map

    def use_saved_map_for_planning(self, _):
        if self.closing or self.new_map_phase or self.map_plan_pending:
            return
        path = self.saved_navigation_map()
        if path is None or not path.is_file():
            self.notice.set_text("Lưu hoặc mở một bản đồ 2D trước khi chuyển sang tính đường.")
            return
        normal = set(self.node.get_node_names())
        # Recently stopped jobs may remain in DDS discovery briefly. Wait for
        # those endpoints in the transition rather than calling them external.
        now = monotonic()
        if any(not self.runtime.owned(group) and self.external(group, normal)
               and now - self.map_stop_times.get(group, -100.) > 25.
               for group in ("mapping2d", "navigation")):
            self.notice.set_text("Dừng phiên quét hoặc Nav2 đang chạy ngoài Lyo trước khi chuyển bản đồ.")
            return
        # Reuse the archive reader to validate both YAML and its image before
        # ending a live session. A missing or damaged map leaves SLAM running.
        if not self.load_saved_map(path):
            return
        self.stop_manual_drive()
        self.map_path = path
        self.map_name.set_text(path.name)
        self.map_name.set_tooltip_text(str(path))
        self.plan_points.clear()
        self.plan_path.clear()
        self.plan_pending = False
        self.plan_generation += 1
        self.plan_status = ""
        self.amcl_pose = self.pose_tool = self.pose_drag = None
        self.last.pop("amcl", None)
        if self.nav_drive_available:
            self.nav_position_set_at = None
        self.grids["plan"] = self.grids["archive"]
        self.map_zoom["plan"] = 1.0
        self.map_pan["plan"] = (0., 0.)
        self.map_plan_pending = path, monotonic() + 25.
        self.stop_running_groups("navigation")
        # This action explicitly finishes mapping using the saved snapshot.
        self.stop_running_groups("mapping2d")
        self.change_view("plan")
        self.notice.set_text(f"Đang mở {path.name} để tính đường…")
        self.refresh()
        GLib.timeout_add(150, self.advance_saved_map_planning)

    def advance_saved_map_planning(self):
        pending = self.map_plan_pending
        if pending is None or self.closing:
            self.map_plan_pending = None
            return False
        path, deadline = pending
        if monotonic() >= deadline:
            self.map_plan_pending = None
            self.notice.set_text("Chưa dừng xong phiên cũ. Bấm Chạy Nav2 khi phiên cũ đã dừng.")
            return False
        normal = set(self.node.get_node_names())
        if any(self.runtime.owned(group) or self.external(group, normal)
               for group in ("mapping2d", "navigation")):
            return True
        self.map_plan_pending = None
        self.start_group("navigation")
        if self.runtime.owned("navigation"):
            self.notice.set_text(f"Đã dùng {path.name}. Chờ Nav2 sẵn sàng rồi đặt vị trí AMCL và chọn đích.")
        return False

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
        self.grids["archive"] = grid, self.grid_image(grid)
        self.opened_map = path
        self.map_zoom["archive"] = 1.0
        self.map_pan["archive"] = (0., 0.)
        self.change_view("archive")
        self.preview.queue_draw()
        return True

    def choose_resume_map(self, _):
        path = self.choose_saved_map("Quét tiếp bản đồ đã lưu")
        if path is not None:
            self.prepare_resume_map(path)

    def open_recent_scan(self, _):
        self.checkpoint_map = latest_scan_checkpoint(self.checkpoint_dir)
        if self.checkpoint_map:
            self.prepare_resume_map(self.checkpoint_map)
        else:
            self.notice.set_text("Chưa tìm thấy phiên quét tự lưu.")

    def prepare_resume_map(self, path):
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
        if continuation and not slam_job and not self.new_map_phase:
            self.start_group("mapping2d", continuation=continuation)
            return
        if self.new_map_phase or not slam_job or slam_job[2] is not None or not self.fresh("map", 30):
            self.notice.set_text("Khởi động Quét bản đồ 2D và chờ bản đồ sẵn sàng.")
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

    def checkpoint_before_stop(self, proceed):
        slam_job = self.runtime.jobs.get("slam")
        if not slam_job or slam_job[2] is not None or "map" not in self.last:
            return False
        self.new_map_phase = "checkpoint"
        self.notice.set_text("Đang tự lưu phiên quét 2D…")
        self.refresh()

        def saved(ok, text):
            path = Path(text) if ok else None
            if path and path.is_file():
                self.checkpoint_map = path
                self.last_saved_map = path
                self.notice.set_text("Đã tự lưu phiên quét 2D gần nhất.")
                stop = True
            else:
                detail = text or "Không tạo được bản sao lưu."
                self.notice.set_text(f"Chưa lưu được phiên 2D. {detail}")
                dialog = Gtk.MessageDialog(transient_for=self, modal=True, message_type=Gtk.MessageType.WARNING,
                                            text="Chưa lưu được phiên quét 2D")
                dialog.format_secondary_text(detail)
                dialog.add_button("Giữ phiên quét", Gtk.ResponseType.CANCEL)
                dialog.add_button("Dừng không lưu", Gtk.ResponseType.ACCEPT)
                dialog.set_default_response(Gtk.ResponseType.CANCEL)
                stop = dialog.run() == Gtk.ResponseType.ACCEPT
                dialog.destroy()
            self.new_map_phase = None
            if stop:
                proceed()
            else:
                self.refresh()

        self.background(self.runtime.command("map-checkpoint", "archive-map", self.checkpoint_dir), 35, saved)
        return True

    def launch_scan(self, continuation=None, *, changing=False):
        command = self.runtime.specs("mapping2d", self.map_path)["slam"]
        self.slam_resume = continuation
        if continuation:
            graph, pose = continuation
            command.extend(("--posegraph", str(graph), "--start-pose", *map(str, pose)))
        self.runtime.errors.pop("mapping2d", None)
        if not self.runtime.start_job("slam", "mapping2d", command):
            self.new_map_phase = None
            self.notice.set_text("SLAM 2D chưa khởi động được. Xem Nhật ký hoặc bấm Thử lại.")
            return
        self.grids.pop("map2d", None)
        self.last_saved_map = None
        self.last.pop("map", None)
        self.new_map_after = self.node.get_clock().now().nanoseconds
        if changing or continuation:
            self.new_map_phase = "waiting"
            self.new_map_deadline = monotonic() + 30
            self.change_view("map2d")
            self.reset_map_view(None)

    def advance_new_map(self, now):
        if self.new_map_phase == "starting":
            if not self.runtime.stopping("lidar"):
                self.new_map_phase = None
                self.notice.set_text("")
                self.start_group("mapping2d", continuation=self.slam_resume)
            elif now > self.new_map_deadline:
                self.new_map_phase = None
                message = "LiDAR chưa dừng xong. Xem Nhật ký hoặc bấm Thử lại."
                self.runtime.errors["mapping2d"] = message
                self.notice.set_text(message)
        elif self.new_map_phase == "stopping" and "slam" not in self.runtime.jobs:
            self.launch_scan(self.slam_resume, changing=True)
        elif self.new_map_phase == "waiting" and ("slam" not in self.runtime.jobs or now > self.new_map_deadline):
            self.new_map_phase = None
            self.notice.set_text("Chưa nhận bản đồ mới từ SLAM 2D. Xem Nhật ký.")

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
                    if ok:
                        self.last_saved_map = Path(f"{target}.yaml")
                    self.notice.set_text(f"Đã lưu {target.name}.yaml. Bạn có thể chuyển sang tính đường." if ok else text)
                    self.refresh()

                self.background(self.runtime.command("map-save", "save-scan", target), 35, saved)
        dialog.destroy()

    def receive_odom_info(self, message):
        self.odometry_info = (message.lost, message.features)
        self.mark("rgbd_info")

    def receive_localization(self, _):
        if self.runtime.saved_3d_map:
            self.mark("localized_3d")

    def receive_3d_map_info(self, message):
        if message.ref_id > 0 and message.ref_id != self.map3d_node_id:
            self.map3d_node_id = message.ref_id
            self.mark("map3d_update")

    def choose_saved_3d(self, _):
        dialog = Gtk.FileChooserNative.new("Định vị trên bản đồ 3D đã lưu", self, Gtk.FileChooserAction.OPEN,
                                           "Mở", "Hủy")
        folder = self.state / "maps"
        folder.mkdir(exist_ok=True)
        dialog.set_current_folder(str(folder))
        db_filter = Gtk.FileFilter()
        db_filter.set_name("Bản đồ RTAB-Map (.db)")
        db_filter.add_pattern("*.db")
        dialog.add_filter(db_filter)
        try:
            if dialog.run() == Gtk.ResponseType.ACCEPT:
                self.change_3d_source(Path(dialog.get_filename()))
        finally:
            dialog.destroy()

    def use_live_3d(self, _):
        self.change_3d_source(None)

    def change_3d_source(self, path):
        if self.runtime.owned("mapping3d"):
            self.notice.set_text("Dừng nhóm Quét và định vị 3D trước khi đổi bản đồ.")
            return
        if self.external("mapping3d", set(self.node.get_node_names())):
            self.notice.set_text("Một phiên 3D đang chạy ngoài Lyo.")
            return
        self.runtime.saved_3d_map = path
        self.cloud = None
        self.dense_cloud_at = -100.
        self.start_group("mapping3d")
        self.preview.queue_draw()

    def map3d_status(self):
        saved = self.runtime.saved_3d_map
        if not self.fresh("rgbd_info"):
            if self.cloud is not None:
                return "Đang xem bản đồ 3D gần nhất · chưa nhận vị trí từ camera"
            return "Đang chờ bản đồ và dữ liệu camera 3D"
        lost, features = self.odometry_info
        if lost:
            reason = "Camera thiếu chi tiết hoặc thiếu sáng" if features < 15 else "Hãy di chuyển camera chậm hơn"
            view = " · đang xem bản đồ gần nhất" if self.cloud is not None else ""
            return f"Mất theo dõi · {reason}{view}"
        if saved:
            return ("Đã nhận vị trí trên bản đồ 3D" if self.fresh("localized_3d", 20)
                    else "Camera đang theo dõi · đang tìm vị trí trên bản đồ đã lưu")
        if self.fresh("map3d_update", 8):
            return "Đang quét 3D · bản đồ vừa cập nhật"
        return "Đang theo dõi camera · chưa có bản đồ mới"
