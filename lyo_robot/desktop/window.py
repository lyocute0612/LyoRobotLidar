"""GTK window, ROS subscriptions, status and app lifecycle."""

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
from rtabmap_msgs.msg import Info, OdomInfo
from rtabmap_msgs.srv import PublishMap
from sensor_msgs.msg import CompressedImage, Joy, LaserScan
from std_msgs.msg import Float32MultiArray, Int32MultiArray, String
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

from ..camera import FrameRate
from ..ros_runtime import LAUNCHER_PATH
from ..topics import CAMERA_RATES, JOY, JOY_VELOCITY, RGB, VISION, YOLO_DETECTIONS
from . import AI_VIEWS, DESKTOP_GROUPS, DESKTOP_ID, DESKTOP_NAME, DESKTOP_VIEWS, MAP_VIEWS
from .jobs import DesktopJobs
from .maps import MapFilesMixin
from .navigation import NavigationMixin
from .preview import PreviewMixin
from .toolkit import Gdk, GLib, Gtk
from .vision import VisionMixin


class ControlWindow(PreviewMixin, MapFilesMixin, NavigationMixin, VisionMixin, Gtk.ApplicationWindow):
    def __init__(self, application, work, state, domain):
        super().__init__(application=application, title=DESKTOP_NAME)
        self.set_default_size(1080, 720)
        self.state = state
        self.runtime = DesktopJobs(work, state, domain)
        self.prepare_vision()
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
        self.odometry_info = None
        self.map3d_node_id = None
        self.next_map_request = 0.0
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
        self.pi_camera_rates = None
        self.preview_in, self.render_rate = FrameRate(), FrameRate()
        self.pairs_in = FrameRate()
        self.pair_stamps = ({}, {})
        self.depth_feed = None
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
        self.publish_3d = self.node.create_client(PublishMap, "/x3_rgbd/rtabmap/publish_map")
        self.map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for msg, topic, key, qos in (
            (LaserScan, "/scan", "lidar", qos_profile_sensor_data),
            (Odometry, "/odom", "odom", qos_profile_sensor_data),
        ):
            self.node.create_subscription(msg, topic, lambda _, k=key: self.mark(k), qos)
        self.node.create_subscription(CompressedImage, f"{RGB}/compressed", self.receive_color,
                                      self.preview_qos)
        self.node.create_subscription(Float32MultiArray, CAMERA_RATES, self.receive_camera_rates, self.preview_qos)
        self.node.create_subscription(OdomInfo, "/x3_rgbd/odom_info", self.receive_odom_info, self.preview_qos)
        self.node.create_subscription(Info, "/x3_rgbd/info", self.receive_3d_map_info, self.preview_qos)
        self.node.create_subscription(PoseWithCovarianceStamped, "/x3_rgbd/localization_pose",
                                      self.receive_localization, self.preview_qos)
        self.node.create_subscription(OccupancyGrid, "/map", lambda msg: self.receive_grid("map2d", msg),
                                      self.map_qos)
        self.nav_node.create_subscription(OccupancyGrid, "/map", lambda msg: self.receive_grid("plan", msg),
                                          self.map_qos)
        self.nav_node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.receive_amcl_pose,
                                          self.map_qos)
        self.nav_node.create_subscription(Twist, JOY_VELOCITY, self.receive_joy, 3)
        self.nav_node.create_subscription(TFMessage, "/tf", self.nav_tf, qos_profile_sensor_data)
        for key in AI_VIEWS:
            topic = YOLO_DETECTIONS if key == "yolo" else f"{VISION}/{key}"
            self.node.create_subscription(String, topic, lambda msg, k=key: self.observation(k, msg),
                                          qos_profile_sensor_data)
        self.build()
        self.change_view(self.views)
        self.tick_source = GLib.timeout_add(18, self.tick)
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
        self.start_current = self.button("Chạy chế độ đang xem", self.start_view, "suggested-action")
        row.pack_start(self.start_current, True, True, 0)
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
        self.camera_status = Gtk.Label(xalign=0, wrap=True)
        self.camera_status.set_no_show_all(True)
        right.pack_start(self.camera_status, False, False, 0)
        self.line_tools = Gtk.Box(spacing=8)
        self.line_tools.set_no_show_all(True)
        self.calibrate_line = self.button("Chọn màu vạch", self.toggle_line_calibration)
        self.reset_line = self.button("Dùng màu mặc định", lambda _: self.save_line_profile(None))
        for button in (self.calibrate_line, self.reset_line):
            button.show()
            self.line_tools.pack_start(button, False, False, 0)
        right.pack_start(self.line_tools, False, False, 0)
        self.map3d_tools = Gtk.Box(spacing=8)
        self.map3d_tools.set_no_show_all(True)
        self.open_3d = self.button("Định vị trên bản đồ 3D đã lưu", self.choose_saved_3d)
        self.live_3d = self.button("Quay về quét 3D", self.use_live_3d)
        for button in (self.open_3d, self.live_3d):
            button.show()
            self.map3d_tools.pack_start(button, False, False, 0)
        right.pack_start(self.map3d_tools, False, False, 0)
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

    def external(self, group, normal):
        if group == "mapping2d":
            return "slam_toolbox" in normal
        if group == "mapping3d":
            return "rtabmap" in normal or "x3_rgbd_local" in normal
        if group == "vision":
            name = "x3_yolo" if self.mode == "yolo" else f"x3_vision_{self.mode}"
            return name in normal
        if group == "navigation":
            return bool(set(self.nav_node.get_node_names()) & {"amcl", "planner_server", "x3_gamepad_teleop"})
        return self.http_up

    def start_inputs(self, normal):
        topics = {"scan": "x3_scan_stable", "odometry": "CLaserOdometry2DNode"}
        for key, cmd in self.runtime.specs("lidar", self.map_path).items():
            if topics[key] not in normal and key not in self.runtime.jobs:
                if not self.runtime.start_job(key, "lidar", cmd):
                    return False
        return True

    def start_group(self, group):
        if self.runtime.owned(group) or self.closing:
            return
        if group == "vision":
            self.vision_enabled = True
            self.runtime.errors.pop("vision", None)
            if self.mode not in AI_VIEWS:
                self.views.set_active_id("line")
            self.select_vision()
            return
        normal = set(self.node.get_node_names())
        if self.external(group, normal):
            self.notice.set_text(f"{DESKTOP_GROUPS[group]} đang chạy ngoài Lyo.")
            return
        if group == "navigation" and not self.map_path.is_file():
            self.notice.set_text("Chọn một bản đồ 2D cho Nav2.")
            return
        if group in ("mapping2d", "navigation"):
            self.runtime.errors.pop("lidar", None)
            if not self.start_inputs(normal):
                self.notice.set_text("Không khởi động được LiDAR hoặc odometry. Xem Nhật ký.")
                return
        if group == "mapping3d":
            self.odometry_info = None
            self.map3d_node_id = None
            self.last.pop("rgbd_info", None)
            self.last.pop("localized_3d", None)
            self.last.pop("map3d_update", None)
            self.next_map_request = 0.0
        self.runtime.start(group, self.map_path)

    def viewed_group(self):
        if self.mode in AI_VIEWS:
            return "vision"
        return {"map2d": "mapping2d", "map3d": "mapping3d",
                "plan": "navigation", "drive": "navigation"}.get(self.mode)

    def start_view(self, _):
        group = self.viewed_group()
        if group:
            self.start_group(group)

    def toggle(self, group):
        if any(value[0] == group for value in self.runtime.jobs.values()):
            self.stop_groups(group)
        else:
            self.start_group(group)

    def stop_groups(self, group=None):
        if self.new_map_phase and group in (None, "mapping2d"):
            return
        if group in (None, "vision"):
            self.vision_enabled = False
            self.select_vision()
        if group is None:
            for key in ("mapping2d", "mapping3d", "vision", "navigation", "llm"):
                self.runtime.stop(key)
        else:
            self.runtime.stop(group)

    def result_text(self):
        mode = self.mode
        if self.pose_tool:
            return "Kéo từ vị trí của xe theo hướng đầu xe."
        if mode == "map2d":
            if "map2d" not in self.grids:
                return "Chạy Quét bản đồ 2D để bắt đầu."
            return "Điểm cam là LiDAR · cuộn để phóng và kéo để dịch bản đồ"
        if mode == "map3d":
            current = self.runtime.saved_3d_map
            result = [f"Bản đồ đã lưu · {current.name}" if current else self.map3d_status()]
            if current:
                result.append(self.map3d_status())
            if self.cloud is not None:
                result.append(f"{self.cloud[0]:,} điểm · kéo để xoay · cuộn để phóng")
            return "\n".join(result)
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
            return "Bấm Chạy để bắt đầu." if not self.vision_enabled else "Đang chờ kết quả"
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
        if mode == "line" and result.get("found"):
            heading = result.get("heading_deg")
            return f"Đã thấy vạch · góc {heading:+.1f}°" if heading is not None else "Đã thấy vạch"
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
        normal = set(self.node.get_node_names())
        lidar = "Có dữ liệu" if self.fresh("lidar") else "Đang chờ Pi"
        camera = "Có ảnh" if self.fresh("camera") else "Đang chờ Pi"
        self.sensors.set_text(f"LiDAR  {lidar}     ·     Orbbec  {camera}")
        ready = {
            "mapping2d": self.fresh("odom") and self.fresh("map", 30),
            "mapping3d": self.fresh("rgbd_info"),
            "vision": self.mode in AI_VIEWS and self.fresh(self.mode),
            "navigation": self.fresh("navigation"),
            "llm": self.http_up,
        }
        discovering = monotonic() - self.started_at < 2
        group = self.viewed_group()
        self.start_current.set_sensitive(bool(group) and not discovering and not self.closing
                                         and not self.runtime.owned(group)
                                         and not self.external(group, normal))
        self.stop_all.set_sensitive(not self.new_map_phase)
        for group, (status, button) in self.rows.items():
            group_jobs = [item for item in self.runtime.jobs.values() if item[0] == group]
            owned = bool(group_jobs)
            outside = not owned and self.external(group, normal)
            stopping = any(item[2] is not None for item in group_jobs)
            if group in self.runtime.errors:
                label = self.runtime.errors[group]
            elif owned and group in ("mapping2d", "navigation") and "lidar" in self.runtime.errors:
                label = self.runtime.errors["lidar"]
            elif stopping:
                label = "Đang dừng…"
            elif owned or outside:
                label = "Đang nhận dữ liệu" if ready[group] else "Đang chờ dữ liệu…"
                if group == "mapping3d":
                    label = self.map3d_status()
                elif group == "vision" and self.vision_target:
                    label = f"{DESKTOP_VIEWS[self.vision_target]} · {label}"
                if outside:
                    label += " · ngoài ứng dụng"
            else:
                label = "Đã dừng"
            status.set_text(label)
            button.set_label("Dừng" if owned else "Chạy")
            changing_map = group == "mapping2d" and self.new_map_phase
            button.set_sensitive(not (stopping or outside or discovering or self.closing or changing_map))
        self.save.set_sensitive(self.fresh("map", 30) and not self.new_map_phase)
        slam_job = self.runtime.jobs.get("slam")
        can_scan = bool(slam_job and slam_job[2] is None and self.fresh("map", 30)
                        and not self.new_map_phase and not self.closing)
        self.new_scan.set_sensitive(can_scan)
        self.resume_scan.set_sensitive(can_scan)
        can_change_3d = not (discovering or self.closing or self.runtime.owned("mapping3d")
                             or self.external("mapping3d", normal))
        self.open_3d.set_sensitive(can_change_3d)
        self.live_3d.set_sensitive(can_change_3d and self.runtime.saved_3d_map is not None)
        self.calibrate_line.set_sensitive(self.frame is not None and monotonic() - self.frame_time < 3)
        self.reset_line.set_sensitive(self.runtime.line_hsv is not None)
        self.result.set_text(self.result_text())
        now = monotonic()
        rate = self.render_rate.rate(now)
        camera_view = self.mode not in (*MAP_VIEWS, "drive")
        preview_status = []
        if camera_view and self.camera_zoom > 1:
            preview_status.append(f"{self.camera_zoom:.2g}×")
        if camera_view and rate:
            preview_status.append(f"{rate:.0f} hình/giây")
        self.preview_rate.set_text(" · ".join(preview_status))
        self.camera_status.set_visible(self.mode == "camera")
        if self.mode == "camera":
            on_pi = "Pi 5: đang chờ số liệu"
            if self.fresh("pi_rates"):
                raw, sent, rgbd = self.pi_camera_rates
                on_pi = f"Pi 5: cảm biến {raw:.1f} · gửi xem nhanh {sent:.1f} · gửi RGB-D {rgbd:.1f}"
            self.camera_status.set_text(f"{on_pi}\nUbuntu: nhận xem nhanh {self.preview_in.rate(now):.1f} · "
                                        f"hiển thị {rate:.1f} · nhận RGB-D {self.pairs_in.rate(now):.1f} hình/giây")
        if not self.closing:
            self.advance_vision()
            if self.runtime.owned("mapping2d") or self.runtime.owned("navigation"):
                if "lidar" not in self.runtime.errors:
                    self.start_inputs(normal)
            else:
                self.runtime.stop("lidar")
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
        if (self.mode == "map3d" and self.cloud is None and now >= self.next_map_request
                and self.publish_3d.service_is_ready()):
            self.next_map_request = now + 4
            self.publish_3d.call_async(PublishMap.Request(global_map=True, optimized=True))
        if self.closing and not self.runtime.jobs:
            self.destroy()
            return False
        if monotonic() - self.last_refresh > 0.65:
            self.last_refresh = monotonic()
            self.refresh()
            if self.mode != "map3d":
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
        self.closing = True
        GLib.source_remove(self.tick_source)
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
