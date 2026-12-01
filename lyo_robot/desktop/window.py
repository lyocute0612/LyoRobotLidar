"""GTK window, ROS subscriptions, status and app lifecycle."""

from collections import deque
import json
import subprocess
from threading import Thread
from time import monotonic
from urllib.request import ProxyHandler, build_opener

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Joy, LaserScan
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

from ..ros_runtime import LAUNCHER_PATH
from ..topics import JOY, JOY_VELOCITY, RGB, VISION, VISION_MODES, YOLO_DETECTIONS
from . import DESKTOP_GROUPS, DESKTOP_ID, DESKTOP_NAME, DESKTOP_VIEWS, MAP_VIEWS
from .jobs import DesktopJobs
from .maps import MapFilesMixin
from .navigation import NavigationMixin
from .preview import PreviewMixin
from .toolkit import Gdk, GLib, Gtk

class ControlWindow(PreviewMixin, MapFilesMixin, NavigationMixin, Gtk.ApplicationWindow):
    def __init__(self, application, work, state, domain):
        super().__init__(application=application, title=DESKTOP_NAME)
        self.set_default_size(1080, 720)
        self.state = state
        self.runtime = DesktopJobs(work, state, domain)
        self.map_path = LAUNCHER_PATH.with_name("x3-slam-test.yaml")
        self.archive_dir = state / "maps" / "luu-tru"
        self.archived_map = None
        self.opened_map = None
        self.resume_selection = None
        self.slam_resume = None
        self.new_map_phase = None
        self.new_map_after = 0
        self.new_map_deadline = 0
        self.last = {}
        self.values = {}
        self.rows = {}
        self.frame = self.image_zone = self.drag = None
        self.camera_zoom = 1.0
        self.grids = {}
        self.scan = self.cloud = self.cloud_feed = None
        self.scan_feed = self.tf_buffer = self.tf_listener = None
        self.map_zone = self.map_drag = None
        self.pose_drag = self.pose_tool = self.amcl_pose = None
        self.map_zoom = dict.fromkeys(MAP_VIEWS, 1.0)
        self.map_pan = dict.fromkeys(MAP_VIEWS, (0.0, 0.0))
        self.cloud_rotation = (-0.38, 0.68)
        self.plan_points = []
        self.plan_path = []
        self.plan_pending = False
        self.plan_generation = 0
        self.plan_deadline = 0
        self.plan_status = ""
        self.joy_axes = None
        self.last_joy = 0
        self.frame_time = 0
        self.frame_stamp = 0
        self.rendered_stamp = None
        self.render_times = deque(maxlen=90)
        self.fast_frame_time = -100000.0
        self.camera_feeds = []
        self.preview_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.mode = "camera"
        self.closing = False
        self.started_at = monotonic()
        self.http_up = False
        self.probing = False
        self.last_refresh = 0
        self.last_probe = 0
        self.source_context, self.nav_context = Context(), Context()
        rclpy.init(context=self.source_context, domain_id=domain)
        rclpy.init(context=self.nav_context, domain_id=self.runtime.nav_domain)
        self.node = rclpy.create_node("lyo_desktop", context=self.source_context)
        self.nav_node = rclpy.create_node("lyo_desktop_nav", context=self.nav_context)
        self.planner = ActionClient(self.nav_node, ComputePathToPose, "/compute_path_to_pose")
        self.initial_pose = self.nav_node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.amcl_update = self.nav_node.create_client(Empty, "/request_nomotion_update")
        self.virtual_joy = self.nav_node.create_publisher(Joy, JOY, 2)
        self.executors = []
        for node in (self.node, self.nav_node):
            executor = SingleThreadedExecutor(context=node.context)
            executor.add_node(node)
            self.executors.append(executor)
        self.roi = self.node.create_publisher(Int32MultiArray, f"{VISION}/kcf/roi", 3)
        self.map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for msg, topic, key, qos in (
            (LaserScan, "/scan", "lidar", qos_profile_sensor_data),
            (Odometry, "/odom", "odom", qos_profile_sensor_data),
            (Odometry, "/x3_rgbd/odom", "rgbd", qos_profile_sensor_data),
            (CompressedImage, f"{RGB}/compressed", "camera", qos_profile_sensor_data),
        ):
            self.node.create_subscription(msg, topic, lambda _, k=key: self.mark(k), qos)
        self.node.create_subscription(OccupancyGrid, "/map", lambda msg: self.receive_grid("map2d", msg),
                                      self.map_qos)
        self.nav_node.create_subscription(OccupancyGrid, "/map", lambda msg: self.receive_grid("plan", msg),
                                          self.map_qos)
        self.nav_node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.receive_amcl_pose,
                                          self.map_qos)
        self.nav_node.create_subscription(Twist, JOY_VELOCITY, self.receive_joy, 3)
        self.nav_node.create_subscription(TFMessage, "/tf", self.nav_tf, qos_profile_sensor_data)
        for key in (*VISION_MODES, "yolo"):
            topic = YOLO_DETECTIONS if key == "yolo" else f"{VISION}/{key}"
            self.node.create_subscription(String, topic, lambda msg, k=key: self.observation(k, msg),
                                          qos_profile_sensor_data)
        self.build()
        self.change_view(self.views)
        GLib.timeout_add(18, self.tick)
        self.connect("delete-event", self.close_requested)
        self.connect("destroy", self.release_ros)
        self.connect("focus-out-event", lambda *_: self.release_joy())

    def button(self, title, action, style=None):
        button = Gtk.Button(label=title)
        button.connect("clicked", action)
        if style:
            button.get_style_context().add_class(style)
        return button

    def build(self):
        header = Gtk.HeaderBar(title=DESKTOP_NAME, show_close_button=True)
        header.pack_end(self.button("Nhật ký", self.open_logs))
        self.set_titlebar(header)
        body = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=20, margin=20)
        self.add(body)
        left = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12, width_request=330)
        right = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10, hexpand=True, vexpand=True)
        body.pack_start(left, False, False, 0)
        body.pack_start(right, True, True, 0)
        self.sensors = Gtk.Label(xalign=0, wrap=True)
        left.pack_start(self.sensors, False, False, 0)
        row = Gtk.Box(spacing=8)
        self.start_all = self.button("Khởi động tất cả", lambda _: self.start_groups(), "suggested-action")
        row.pack_start(self.start_all, True, True, 0)
        self.stop_all = self.button("Dừng tất cả", lambda _: self.stop_groups())
        row.pack_start(self.stop_all, True, True, 0)
        left.pack_start(row, False, False, 0)
        for group, title in DESKTOP_GROUPS.items():
            frame = Gtk.Frame()
            contents = Gtk.Box(spacing=6, margin=9)
            labels = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=3, hexpand=True)
            labels.pack_start(Gtk.Label(label=title, xalign=0), False, False, 0)
            status = Gtk.Label(label="Đã dừng", xalign=0, wrap=True)
            status.get_style_context().add_class("dim-label")
            labels.pack_start(status, False, False, 0)
            control = self.button("Chạy", lambda _, g=group: self.toggle(g))
            contents.pack_start(labels, True, True, 0)
            contents.pack_end(control, False, False, 0)
            frame.add(contents)
            left.pack_start(frame, False, False, 0)
            self.rows[group] = (status, control)
        maps = Gtk.Box(spacing=8)
        self.save = self.button("Lưu bản đồ 2D", self.save_map)
        maps.pack_start(self.save, True, True, 0)
        maps.pack_start(self.button("Chọn bản đồ Nav2", self.select_map), True, True, 0)
        left.pack_start(maps, False, False, 0)
        scans = Gtk.Box(spacing=8)
        self.new_scan = self.button("Quét bản đồ mới", self.new_map, "suggested-action")
        self.new_scan.set_tooltip_text("Tự lưu bản đồ 2D hiện tại trước khi bắt đầu quét lại.")
        scans.pack_start(self.new_scan, True, True, 0)
        scans.pack_start(self.button("Mở bản đồ đã lưu", self.open_saved_map), True, True, 0)
        left.pack_start(scans, False, False, 0)
        self.resume_scan = self.button("Quét tiếp bản đồ đã lưu", self.choose_resume_map)
        left.pack_start(self.resume_scan, False, False, 0)
        self.map_name = Gtk.Label(label=self.map_path.name, xalign=0, ellipsize=3)
        self.map_name.get_style_context().add_class("dim-label")
        left.pack_start(self.map_name, False, False, 0)
        self.notice = Gtk.Label(xalign=0, wrap=True, selectable=True)
        left.pack_start(self.notice, False, False, 0)
        self.views = Gtk.ComboBoxText()
        for key, title in DESKTOP_VIEWS.items():
            self.views.append(key, title)
        self.views.set_active_id("camera")
        self.views.connect("changed", self.change_view)
        shortcuts = Gtk.Box(spacing=6)
        for mode, title in (("camera", "Camera"), ("map2d", "Bản đồ 2D"), ("map3d", "Bản đồ 3D"),
                            ("plan", "Tính đường"), ("drive", "Điều khiển thử")):
            control = self.button(title, lambda _, key=mode: self.views.set_active_id(key))
            shortcuts.pack_start(control, True, True, 0)
        right.pack_start(shortcuts, False, False, 0)
        view_bar = Gtk.Box(spacing=10)
        self.preview_rate = Gtk.Label()
        self.preview_rate.get_style_context().add_class("dim-label")
        view_bar.pack_start(self.views, True, True, 0)
        view_bar.pack_end(self.preview_rate, False, False, 0)
        self.reset_view = self.button("Căn lại", self.reset_map_view)
        self.reset_view.set_no_show_all(True)
        view_bar.pack_end(self.reset_view, False, False, 0)
        self.zoom_in = self.button("+", lambda _: self.zoom_camera(1.25))
        self.zoom_out = self.button("−", lambda _: self.zoom_camera(0.8))
        for button, name in ((self.zoom_in, "Phóng to camera"), (self.zoom_out, "Thu nhỏ camera")):
            button.set_no_show_all(True)
            button.set_tooltip_text(name)
            button.get_accessible().set_name(name)
            view_bar.pack_end(button, False, False, 0)
        self.amcl_place = self.button("Đặt vị trí AMCL", self.select_amcl_pose)
        self.amcl_place.set_no_show_all(True)
        view_bar.pack_end(self.amcl_place, False, False, 0)
        right.pack_start(view_bar, False, False, 0)
        self.preview = Gtk.DrawingArea(height_request=270, vexpand=True)
        self.preview.add_events(Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON_RELEASE_MASK
                                | Gdk.EventMask.BUTTON1_MOTION_MASK | Gdk.EventMask.SCROLL_MASK
                                | Gdk.EventMask.SMOOTH_SCROLL_MASK)
        self.preview.connect("draw", self.draw_preview)
        self.preview.connect("button-press-event", self.drag_start)
        self.preview.connect("motion-notify-event", self.drag_move)
        self.preview.connect("button-release-event", self.drag_stop)
        self.preview.connect("scroll-event", self.zoom_map)
        self.viewer = Gtk.Stack(vexpand=True)
        self.viewer.add_named(self.preview, "visual")
        self.viewer.add_named(self.drive_controls(), "drive")
        right.pack_start(self.viewer, True, True, 0)
        self.result = Gtk.Label(xalign=0, wrap=True, selectable=True)
        right.pack_start(self.result, False, False, 0)
        ask_row = Gtk.Box(spacing=8)
        self.question = Gtk.Entry(placeholder_text="Hỏi Lyo về LiDAR, camera hoặc bản đồ…", hexpand=True)
        self.question.connect("activate", self.ask)
        self.ask_button = self.button("Hỏi Lyo", self.ask)
        ask_row.pack_start(self.question, True, True, 0)
        ask_row.pack_end(self.ask_button, False, False, 0)
        right.pack_start(ask_row, False, False, 0)
        scroll = Gtk.ScrolledWindow(min_content_height=102)
        self.answer = Gtk.TextView(editable=False, wrap_mode=Gtk.WrapMode.WORD_CHAR,
                                   left_margin=10, right_margin=10, top_margin=8)
        scroll.add(self.answer)
        right.pack_start(scroll, False, True, 0)

    def mark(self, key):
        self.last[key] = monotonic()

    def observation(self, key, message):
        try:
            payload = json.loads(message.data)
        except ValueError:
            return
        if isinstance(payload, dict):
            self.values[key] = payload
            self.mark(key)

    def fresh(self, key, period=3):
        return monotonic() - self.last.get(key, -100000) < period

    def open_logs(self, _):
        Gtk.show_uri_on_window(self, self.runtime.log_dir.as_uri(), Gdk.CURRENT_TIME)

    def external(self, group):
        normal = set(self.node.get_node_names())
        if group == "mapping":
            return bool(normal & {"x3_scan_stable", "CLaserOdometry2DNode", "slam_toolbox", "rtabmap"})
        if group == "vision":
            return bool(normal & {"x3_yolo", *(f"x3_vision_{mode}" for mode in VISION_MODES)})
        if group == "navigation":
            return bool(set(self.nav_node.get_node_names()) & {"amcl", "planner_server", "x3_gamepad_teleop"})
        return self.http_up

    def start_groups(self, groups=DESKTOP_GROUPS):
        outside = []
        for group in groups:
            if group == "mapping" and self.new_map_phase:
                continue
            if any(value[0] == group for value in self.runtime.jobs.values()):
                continue
            if self.external(group):
                outside.append(DESKTOP_GROUPS[group])
                continue
            if group == "navigation" and not self.map_path.is_file():
                self.notice.set_text("Chọn một bản đồ 2D cho Nav2.")
                continue
            self.runtime.start(group, self.map_path)
        if outside:
            self.notice.set_text("Đang chạy ngoài ứng dụng · " + ", ".join(outside))

    def toggle(self, group):
        if any(value[0] == group for value in self.runtime.jobs.values()):
            self.stop_groups(group)
        else:
            self.start_groups((group,))

    def stop_groups(self, group=None):
        if self.new_map_phase and group in (None, "mapping"):
            return
        self.runtime.stop(group)

    def result_text(self):
        mode = self.mode
        if self.pose_tool:
            return "Kéo từ vị trí của xe theo hướng đầu xe."
        if mode == "map2d":
            if "map2d" not in self.grids:
                return "Chạy nhóm Bản đồ 2D và 3D để bắt đầu."
            return "Điểm cam là LiDAR · cuộn để phóng và kéo để dịch bản đồ"
        if mode == "map3d":
            if self.cloud is None:
                return "Đang chờ đám mây điểm từ Orbbec."
            return f"{self.cloud[0]:,} điểm · kéo để xoay · cuộn để phóng"
        if mode == "archive":
            return (f"{self.opened_map.parent.name} / {self.opened_map.name} · cuộn để phóng"
                    if self.opened_map else "Bấm Mở bản đồ đã lưu để chọn bản đồ.")
        if mode == "plan":
            return self.plan_status or "Bấm vào ô trống để chọn điểm đầu, sau đó chọn điểm đích."
        if mode == "drive":
            return "Tín hiệu thử dùng kênh riêng trên Ubuntu."
        if mode == "camera":
            return ""
        if not self.fresh(mode):
            return "Đang chờ kết quả"
        result = self.values[mode]
        if mode == "qr":
            codes = result.get("codes", [])
            return "\n".join(str(code)[:200] for code in codes[:4]) if codes else "Chưa thấy mã QR"
        if mode == "kcf":
            return {"tracking": "Đang theo dõi · kéo để chọn lại",
                    "lost": "Đã mất mục tiêu · kéo để chọn lại"}.get(result.get("state"),
                                                                   "Kéo chuột trên ảnh để chọn mục tiêu")
        if mode == "yolo":
            return ", ".join(item["label"] for item in result.get("detections", [])[:8]) or "Chưa thấy vật thể"
        if not result.get("found"):
            return "Chưa thấy mục tiêu"
        detail = result.get("count")
        if detail is not None:
            return f"Số mục tiêu  {detail}"
        if result.get("distance_m") is not None:
            return f'Khoảng cách  {result["distance_m"]:.2f} m'
        return "Đã thấy mục tiêu"

    def probe_llm(self):
        def probe():
            try:
                with build_opener(ProxyHandler({})).open("http://127.0.0.1:8080/health", timeout=1) as reply:
                    ok = json.load(reply).get("status") == "ok"
            except (OSError, ValueError):
                ok = False

            def done():
                self.http_up, self.probing = ok, False
            GLib.idle_add(done)
        self.probing = True
        Thread(target=probe, daemon=True).start()

    def refresh(self):
        lidar = "Có dữ liệu" if self.fresh("lidar") else "Đang chờ Pi"
        camera = "Có ảnh" if self.fresh("camera") else "Đang chờ Pi"
        self.sensors.set_text(f"LiDAR  {lidar}     ·     Orbbec  {camera}")
        map_2d_ready = self.fresh("odom") and self.fresh("map", 30)
        map_3d_ready = self.fresh("rgbd") and self.node.count_publishers("/x3_rgbd/cloud_map") > 0
        ready = {
            "mapping": map_2d_ready and map_3d_ready,
            "vision": all(self.fresh(key) for key in (*VISION_MODES, "yolo")),
            "navigation": self.fresh("navigation"),
            "llm": self.http_up,
        }
        discovering = monotonic() - self.started_at < 2
        self.start_all.set_sensitive(not discovering and not self.closing)
        self.stop_all.set_sensitive(not self.new_map_phase)
        for group, (status, button) in self.rows.items():
            group_jobs = [item for item in self.runtime.jobs.values() if item[0] == group]
            owned = bool(group_jobs)
            outside = not owned and self.external(group)
            stopping = any(item[2] is not None for item in group_jobs)
            if group in self.runtime.errors:
                label = self.runtime.errors[group]
            elif stopping:
                label = "Đang dừng…"
            elif owned or outside:
                label = "Đang nhận dữ liệu" if ready[group] else "Đang chờ dữ liệu…"
                if group == "mapping" and map_2d_ready != map_3d_ready:
                    label = ("2D đang nhận · 3D chưa sẵn sàng" if map_2d_ready
                             else "2D chưa sẵn sàng · 3D đang nhận")
                if outside:
                    label += " · ngoài ứng dụng"
            else:
                label = "Đã dừng"
            status.set_text(label)
            button.set_label("Dừng" if owned else "Chạy")
            changing_map = group == "mapping" and self.new_map_phase
            button.set_sensitive(not (stopping or outside or discovering or self.closing or changing_map))
        self.save.set_sensitive(self.fresh("map", 30) and not self.new_map_phase)
        slam_job = self.runtime.jobs.get("slam")
        can_scan = bool(slam_job and slam_job[2] is None and self.fresh("map", 30)
                        and not self.new_map_phase and not self.closing)
        self.new_scan.set_sensitive(can_scan)
        self.resume_scan.set_sensitive(can_scan)
        self.result.set_text(self.result_text())
        now = monotonic()
        while self.render_times and now - self.render_times[0] > 2:
            self.render_times.popleft()
        rate = 0
        if len(self.render_times) > 2:
            rate = (len(self.render_times) - 1) / (self.render_times[-1] - self.render_times[0])
        camera_view = self.mode not in (*MAP_VIEWS, "drive")
        preview_status = []
        if camera_view and self.camera_zoom > 1:
            preview_status.append(f"{self.camera_zoom:.2g}×")
        if camera_view and rate:
            preview_status.append(f"{rate:.0f} hình/giây")
        self.preview_rate.set_text(" · ".join(preview_status))
        if not self.probing and monotonic() - self.last_probe > 3:
            self.last_probe = monotonic()
            self.probe_llm()

    def tick(self):
        for executor in self.executors:
            for _ in range(6):
                executor.spin_once(timeout_sec=0)
        now = monotonic()
        if self.joy_axes is not None and now - self.last_joy >= .10:
            self.send_joy(self.joy_axes, True)
        if self.plan_pending and now > self.plan_deadline:
            self.plan_generation += 1
            self.plan_pending = False
            self.plan_status = "Hết thời gian tính đường. Hãy thử lại."
        self.runtime.poll()
        self.advance_new_map(now)
        if self.closing and not self.runtime.jobs:
            self.destroy()
            return False
        if monotonic() - self.last_refresh > 0.65:
            self.last_refresh = monotonic()
            self.refresh()
            self.preview.queue_draw()
        return True

    def ask(self, _):
        text = self.question.get_text().strip()
        if not text or not self.ask_button.get_sensitive():
            return
        if not self.http_up:
            self.answer.get_buffer().set_text("Khởi động nhóm Hỏi đáp trên máy và chờ mô hình sẵn sàng.")
            return
        self.ask_button.set_sensitive(False)
        self.answer.get_buffer().set_text("Lyo đang đọc dữ liệu và trả lời…")

        def done(ok, response):
            self.answer.get_buffer().set_text(response)
            self.ask_button.set_sensitive(True)

        self.background(self.runtime.command("ask", "llm", "--", text), 70, done)

    def background(self, command, timeout, callback):
        def task():
            try:
                result = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
                ok = not result.returncode
                info = result.stdout if ok else result.stderr or result.stdout
            except (OSError, subprocess.TimeoutExpired) as exc:
                ok, info = False, str(exc)
            GLib.idle_add(lambda: callback(ok, info.strip()) if not self.closing else None)
        Thread(target=task, daemon=True).start()

    def close_requested(self, *_):
        if self.new_map_phase:
            self.notice.set_text("Đang chuyển phiên quét. Hãy chờ một lát rồi đóng Lyo.")
            return True
        self.closing = True
        self.release_joy()
        self.runtime.stop()
        if self.runtime.jobs:
            self.notice.set_text("Đang dừng các chức năng và ghi dữ liệu…")
            return True
        return False

    def release_ros(self, *_):
        for executor in self.executors:
            executor.shutdown()
        for node in (self.node, self.nav_node):
            context = node.context
            node.destroy_node()
            context.try_shutdown()


def desktop_app(work, state, domain):
    app = Gtk.Application(application_id=DESKTOP_ID)

    def activate(application):
        window = application.get_active_window()
        if window is None:
            window = ControlWindow(application, work, state, domain)
            window.show_all()
        window.present()

    app.connect("activate", activate)
    return app.run([])
