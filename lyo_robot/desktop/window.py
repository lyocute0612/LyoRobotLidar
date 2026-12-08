"""GTK window, ROS subscriptions, status and app lifecycle."""

import json
import os
import subprocess
import sys
from threading import Thread
from time import monotonic
from urllib.request import ProxyHandler, build_opener

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info, OdomInfo
from rtabmap_msgs.srv import PublishMap
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Float32MultiArray, Int32MultiArray, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

from ..camera import FrameRate
from ..lidar import has_scan_returns, load_laser_mount, save_laser_mount
from ..mapping_2d import latest_scan_checkpoint
from ..ros_runtime import LAUNCHER_PATH
from ..simulation import write_room_map
from ..topics import CAMERA_RATES, JOY_VELOCITY, RGB, VISION, YOLO_DETECTIONS
from . import AI_VIEWS, DESKTOP_GROUPS, DESKTOP_ID, DESKTOP_NAME, DESKTOP_VIEWS, MAP_VIEWS
from .autonomy import AutonomyMixin
from .drive import DriveLink
from .jobs import DesktopJobs
from .layout import GROUP_CONTROLS, LayoutMixin, set_class
from .maps import MapFilesMixin
from .microros import BoardPanel
from .navigation import NavigationMixin
from .pi_link import PiLink
from .preview import PreviewMixin
from .toolkit import Gdk, GLib, Gtk
from .vision import VisionMixin


class ControlWindow(LayoutMixin, PreviewMixin, MapFilesMixin, NavigationMixin, AutonomyMixin,
                    VisionMixin, Gtk.ApplicationWindow):
    def __init__(self, application, work, state, domain, drive_mode=None, simulation=False, sim_image=None,
                 *, odom_source="rf2o", laser_mount=None):
        super().__init__(application=application, title=f"{DESKTOP_NAME} · Giả lập" if simulation else DESKTOP_NAME)
        self.set_default_size(1160, 760)
        self.state = state
        self.laser_mount_path = state / "laser-mount.json"
        self.laser_mount_override = laser_mount is not None
        self.restart_board_odom = False
        if odom_source == "microros" and laser_mount is None:
            laser_mount = load_laser_mount(self.laser_mount_path)
        self.runtime = DesktopJobs(work, state, domain, simulation, odom_source=odom_source,
                                   laser_mount=laser_mount, drive_mode=drive_mode)
        self.prepare_vision()
        self.map_path = write_room_map(state) if simulation else LAUNCHER_PATH.with_name("x3-slam-test.yaml")
        self.sim_image = sim_image
        self.archive_dir = state / "maps" / "luu-tru"
        self.checkpoint_dir = state / "maps" / "tu-dong"
        self.checkpoint_map = latest_scan_checkpoint(self.checkpoint_dir)
        self.last_saved_map = self.checkpoint_map
        self.map_plan_pending = None
        self.map_stop_times = {}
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
        self.color_map_request = None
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
        self.mode = None
        self.closing = False
        self.started_at = monotonic()
        self.http_up = False
        self.ask_pending = False
        self.probing = False
        self.last_refresh = 0
        self.last_probe = 0
        self.source_context, self.nav_context = Context(), Context()
        rclpy.init(context=self.source_context, domain_id=domain)
        rclpy.init(context=self.nav_context, domain_id=self.runtime.nav_domain)
        self.node = rclpy.create_node("lyo_desktop", context=self.source_context)
        self.laser_mount_buffer = Buffer() if self.runtime.microros_odom else None
        self.laser_mount_listener = (TransformListener(self.laser_mount_buffer, self.node, spin_thread=False)
                                     if self.laser_mount_buffer is not None else None)
        self.drive_link = DriveLink(self.node, drive_mode) if drive_mode else None
        self.board_panel = BoardPanel(self.node) if simulation else None
        self.nav_node = rclpy.create_node("lyo_desktop_nav", context=self.nav_context)
        self.planner = ActionClient(self.nav_node, ComputePathToPose, "/compute_path_to_pose")
        self.prepare_autonomy()
        self.nav_drive_available = bool(simulation or (drive_mode == "microros" and self.runtime.microros_odom))
        if self.nav_drive_available:
            self.prepare_sim_navigation()
        if self.nav_drive_available and not simulation:
            self.nav_node.create_subscription(Twist, "/cmd_vel", self.receive_nav_velocity, qos_profile_sensor_data)
        self.planner_lifecycle = self.nav_node.create_client(GetState, "/planner_server/get_state")
        self.planner_probe = None
        self.planner_probe_at = self.planner_active_until = 0.0
        self.nav_start_deadline = None
        self.initial_pose = self.nav_node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.amcl_update = self.nav_node.create_client(Empty, "/request_nomotion_update")
        self.drive_preview_pub = self.nav_node.create_publisher(Twist, JOY_VELOCITY, 2)
        self.executors = []
        for node in (self.node, self.nav_node):
            executor = SingleThreadedExecutor(context=node.context)
            executor.add_node(node)
            self.executors.append(executor)
        self.roi = self.node.create_publisher(Int32MultiArray, f"{VISION}/kcf/roi", 3)
        self.publish_3d = self.node.create_client(PublishMap, "/x3_rgbd/rtabmap/publish_map")
        self.map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(LaserScan, "/scan", self.observe_lidar, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/odom", self.observe_odometry, qos_profile_sensor_data)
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
        for key in AI_VIEWS:
            topic = YOLO_DETECTIONS if key == "yolo" else f"{VISION}/{key}"
            self.node.create_subscription(String, topic, lambda msg, k=key: self.observation(k, msg),
                                          qos_profile_sensor_data)
        self.pi_link = PiLink(self) if not simulation else None
        self.build()
        self.change_view("camera")
        if simulation:
            self.runtime.start_simulation(sim_image)
        elif self.runtime.microros_odom:
            self.runtime.start("board-odom", None)
        self.tick_source = GLib.timeout_add(18, self.tick)
        self.connect("delete-event", self.close_requested)
        self.connect("destroy", self.release_ros)
        self.connect("focus-out-event", lambda *_: self.stop_manual_drive())
        if self.pi_link:
            GLib.idle_add(self.pi_link.connect, None, False)

    def mark(self, key):
        self.last[key] = monotonic()

    def observe_lidar(self, message):
        if has_scan_returns(message):
            self.mark("lidar")
            self.auto_scan = message, monotonic()
        else:
            self.mark("lidar_empty")
            self.auto_scan = None

    def observe_odometry(self, message):
        if (not self.runtime.microros_odom
                or (message.header.frame_id, message.child_frame_id) == ("odom", self.runtime.base_frame)):
            self.mark("odom")
            self.observe_auto_odometry(message)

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

    def external_laser_mount(self):
        return (self.laser_mount_buffer is not None and self.laser_mount_buffer.can_transform(
            self.runtime.base_frame, "laser_frame", Time()))

    def laser_mount_needed(self):
        return self.runtime.microros_odom and self.runtime.laser_mount is None and not self.external_laser_mount()

    def apply_laser_mount(self, mount):
        if self.laser_mount_override:
            return "Phiên này dùng vị trí từ dòng lệnh. Mở Lyo bằng biểu tượng để chỉnh vị trí đã lưu."
        if self.runtime.laser_mount is None and self.external_laser_mount():
            return "Robot đã gửi vị trí LiDAR. Hãy chỉnh vị trí trong cấu hình robot."
        normal = set(self.node.get_node_names())
        if (self.closing or self.new_map_phase or (self.drive_link and self.drive_link.lease)
                or any(self.runtime.owned(group) or self.external(group, normal)
                       for group in ("mapping2d", "navigation"))):
            return "Dừng lái, SLAM 2D và Nav2 trước khi đổi vị trí LiDAR."
        if mount != self.runtime.laser_mount:
            try:
                save_laser_mount(self.laser_mount_path, mount)
            except OSError:
                return "Không lưu được vị trí. Kiểm tra quyền ghi thư mục làm việc rồi thử lại."
            self.runtime.laser_mount = mount
            self.last.pop("odom", None)
            self.restart_board_odom = True
            self.runtime.stop("board-odom")
        self.notice.set_text("Đã lưu vị trí LiDAR.")
        return None

    def open_logs(self, _):
        Gtk.show_uri_on_window(self, self.runtime.log_dir.as_uri(), Gdk.CURRENT_TIME)

    def open_simulation(self, _):
        self.stop_manual_drive()
        command = [sys.executable, str(LAUNCHER_PATH), "app", "--simulate-world",
                   "--work-dir", str(self.runtime.work)]
        try:
            with (self.runtime.log_dir / "simulation-ui.log").open("a") as log:
                subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as exc:
            self.notice.set_text(f"Không mở được Lyo giả lập. {exc}")

    def external(self, group, normal):
        if group == "mapping2d":
            return "slam_toolbox" in normal
        if group == "mapping3d":
            return "rtabmap" in normal or ("x3_rgbd_local" in normal and not self.runtime.owned("orbslam2"))
        if group == "vision":
            name = "x3_yolo" if self.mode == "yolo" else f"x3_vision_{self.mode}"
            return name in normal
        if group == "navigation":
            return bool(set(self.nav_node.get_node_names()) & {"amcl", "planner_server"})
        return self.http_up

    def start_inputs(self, normal):
        if self.runtime.simulation:
            if not self.runtime.owned("simulation"):
                return self.runtime.start_simulation(self.sim_image)
            return True
        topics = {"scan": "x3_scan_stable", "odometry": "CLaserOdometry2DNode"}
        if self.runtime.stopping("lidar"):
            return False
        commands = {key: cmd for key, cmd in self.runtime.specs("lidar", self.map_path).items()
                    if topics[key] not in normal and key not in self.runtime.jobs}
        return self.runtime.start_commands("lidar", commands)

    def retry_inputs(self, _):
        if self.runtime.microros_odom and "board-odom" in self.runtime.errors:
            self.runtime.start("board-odom", None)
        if self.runtime.owned("mapping2d") or self.runtime.owned("navigation"):
            self.start_inputs(set(self.node.get_node_names()))

    def start_group(self, group, *, continuation=None):
        if self.runtime.owned(group) or self.closing:
            return
        if group in ("mapping2d", "navigation") and self.map_plan_pending:
            self.notice.set_text("Đang chuyển bản đồ vừa lưu sang tính đường…")
            return
        if group == "vision":
            self.vision_enabled = True
            self.runtime.errors.pop("vision", None)
            if self.mode not in AI_VIEWS:
                self.change_view(self.vision_modes.get_active_id())
            self.select_vision()
            return
        normal = set(self.node.get_node_names())
        if self.external(group, normal):
            self.notice.set_text(f"{DESKTOP_GROUPS[group]} đang chạy ngoài Lyo.")
            return
        if group in ("mapping2d", "navigation"):
            if self.laser_mount_needed():
                self.notice.set_text("Nhập vị trí LiDAR để dùng odometry MicroROS với bản đồ.")
                self.pi_link.open_mount_editor()
                return
            if self.restart_board_odom:
                self.notice.set_text("Đang áp dụng vị trí LiDAR. Hãy thử lại sau vài giây.")
                return
        if group == "navigation" and not self.map_path.is_file():
            self.notice.set_text("Chọn một bản đồ 2D cho Nav2.")
            return
        if group == "mapping2d":
            if continuation is None and group in self.runtime.errors:
                continuation = self.slam_resume
            self.slam_resume = continuation
            if self.runtime.stopping("lidar"):
                self.new_map_phase = "starting"
                self.new_map_deadline = monotonic() + 14
                self.notice.set_text("Đang chuẩn bị LiDAR để quét…")
                return
        if group in ("mapping2d", "navigation"):
            if not self.start_inputs(normal):
                self.runtime.errors[group] = self.runtime.errors.get("lidar", "Đang dừng LiDAR. Hãy thử lại.")
                return
        if group == "mapping2d":
            self.launch_scan(continuation)
            return
        if group == "navigation":
            self.clear_planner_state()
            if self.nav_drive_available:
                self.nav_position_set_at = None
        if group == "mapping3d":
            if self.runtime.owned("orbslam2"):
                self.notice.set_text("Dừng ORB-SLAM2 trước khi mở RTAB-Map.")
                return
            self.odometry_info = None
            self.map3d_node_id = None
            self.last.pop("rgbd_info", None)
            self.last.pop("localized_3d", None)
            self.last.pop("map3d_update", None)
            self.next_map_request = 0.0
            self.dense_cloud_at = -100.
        started = self.runtime.start(group, self.map_path)
        if group == "navigation" and started:
            self.nav_start_deadline = monotonic() + 30

    def toggle(self, group):
        if any(value[0] == group for value in self.runtime.jobs.values()):
            self.stop_groups(group)
        else:
            self.start_group(group)

    def toggle_orbslam(self, _):
        if self.runtime.owned("orbslam2"):
            self.runtime.stop("orbslam2")
            self.notice.set_text("Đang lưu bản đồ ORB-SLAM2…")
            return
        if self.runtime.owned("mapping3d") or self.external("mapping3d", set(self.node.get_node_names())):
            self.notice.set_text("Dừng RTAB-Map trước khi quét bằng ORB-SLAM2.")
            return
        try:
            commands = self.runtime.specs("orbslam2", self.map_path)
        except (OSError, ValueError) as error:
            self.notice.set_text(str(error))
            return
        self.cloud = None
        if self.runtime.start_commands("orbslam2", commands):
            self.notice.set_text(f"Đang tạo bản đồ ORB-SLAM2 trong {self.runtime.orb_map}.")

    def stop_groups(self, group=None):
        if group in (None, "navigation"):
            self.map_plan_pending = None
        if group is None or (self.auto_mode and group in ("mapping2d", "vision", "navigation")):
            self.stop_autonomy()
        if group in (None, "navigation"):
            self.stop_manual_drive()
        if group is None and self.pi_link:
            self.pi_link.pause()
        if self.new_map_phase and group in (None, "mapping2d"):
            return
        if group in (None, "mapping2d") and self.checkpoint_before_stop(lambda: self.stop_running_groups(group)):
            return
        self.stop_running_groups(group)

    def stop_running_groups(self, group):
        for name in ("mapping2d", "navigation"):
            if group in (None, name) and self.runtime.owned(name):
                self.map_stop_times[name] = monotonic()
        if group in (None, "navigation"):
            if self.nav_drive_available:
                self.cancel_sim_navigation()
            self.nav_start_deadline = None
            self.clear_planner_state()
        if group in (None, "vision"):
            self.vision_enabled = False
            self.select_vision()
        if group is None:
            for key in ("mapping2d", "mapping3d", "orbslam2", "vision", "navigation", "llm"):
                self.runtime.stop(key)
        else:
            self.runtime.stop(group)

    def result_text(self):
        mode = self.mode
        if self.auto_mode and mode != "plan":
            return self.auto_status
        if self.pose_tool:
            return ""
        if mode == "map2d":
            if "map2d" not in self.grids:
                return ""
            return "Điểm cam là LiDAR · cuộn để phóng và kéo để dịch bản đồ"
        if mode == "map3d":
            if self.runtime.owned("orbslam2"):
                if self.runtime.stopping("orbslam2"):
                    return "Đang lưu bản đồ ORB-SLAM2…"
                return (f"{self.cloud[0]:,} điểm · lưu PCD và OctoMap khi dừng" if self.cloud is not None
                        else "Đang chờ ảnh RGB-D có đủ chi tiết cho ORB-SLAM2.")
            if "orbslam2" in self.runtime.errors:
                return self.runtime.errors["orbslam2"]
            current = self.runtime.saved_3d_map
            result = [f"Bản đồ đã lưu · {current.name}" if current else self.map3d_status()]
            if current:
                result.append(self.map3d_status())
            if self.cloud is not None:
                color = "màu RGB camera" if getattr(self, "cloud_has_rgb", False) else "nguồn không có màu RGB"
                result.append(f"{self.cloud[0]:,} điểm · {color} · kéo để xoay · cuộn để phóng")
            return "\n".join(result)
        if mode == "archive":
            return (f"{self.opened_map.parent.name} / {self.opened_map.name} · cuộn để phóng"
                    if self.opened_map else "")
        if mode == "plan":
            if self.nav_drive_available and self.sim_goal_status:
                return self.sim_goal_status
            return self.plan_status or "Bấm vào ô trống để chọn điểm đầu, sau đó chọn điểm đích."
        if mode == "drive":
            if not self.drive_link:
                return "Tín hiệu thử dùng kênh riêng trên Ubuntu."
            return "Đang dùng bo giả lập." if self.drive_link.mode == "sim" else ""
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
        if mode == "hands":
            gestures = [item["gesture"] for item in result.get("detections", []) if item.get("gesture")]
            if gestures:
                return " · ".join(gestures)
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
                with build_opener(ProxyHandler({})).open(f"{self.runtime.llm_url}/health", timeout=1) as reply:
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
        if self.pi_link:
            self.pi_link.refresh()
        self.update_sensor_status(self.lidar_status, "LiDAR", self.fresh("lidar"))
        if not self.fresh("lidar") and self.fresh("lidar_empty"):
            self.lidar_status.set_text("LiDAR · không có điểm đo")
        self.update_sensor_status(self.orbbec_status, "Orbbec", self.fresh("camera"))
        board_error = "board-odom" in self.runtime.errors
        if self.runtime.microros_odom:
            ready_odom = self.fresh("odom")
            self.odom_status.set_text("Odom · lỗi" if board_error else
                                      "Odom · MicroROS" if ready_odom else "Odom · chờ bo")
            self.odom_status.set_tooltip_text(self.runtime.errors.get("board-odom"))
            set_class(self.odom_status, "online", ready_odom)
            set_class(self.odom_status, "waiting", not ready_odom)
        ready = {
            "mapping2d": self.fresh("odom") and self.fresh("map", 30),
            "mapping3d": self.fresh("rgbd_info"),
            "vision": self.mode in AI_VIEWS and self.fresh(self.mode),
            "navigation": self.planner_ready(),
            "llm": self.http_up,
        }
        discovering = monotonic() - self.started_at < 2
        armed = bool(self.drive_link and self.drive_link.lease)
        self.stop_all.set_sensitive(armed or (not self.new_map_phase and not self.closing
                                             and bool(self.runtime.jobs or self.vision_target or self.map_plan_pending)))
        shared_inputs = bool(self.map_plan_pending) or self.runtime.owned("mapping2d") or self.runtime.owned("navigation")
        self.retry_lidar.set_visible(board_error or (shared_inputs and "lidar" in self.runtime.errors))
        self.retry_lidar.set_label("Thử lại cảm biến" if board_error else "Thử lại LiDAR")
        self.retry_lidar.set_sensitive(not self.runtime.owned("board-odom" if board_error else "lidar"))
        needs_mount = self.laser_mount_needed()
        for group, (status, button) in self.rows.items():
            group_jobs = [item for item in self.runtime.jobs.values() if item[0] == group]
            owned = bool(group_jobs)
            outside = not owned and self.external(group, normal)
            stopping = any(item[2] is not None for item in group_jobs)
            if stopping:
                label = "Đang dừng…"
                if group in self.runtime.errors:
                    label += f" {self.runtime.errors[group]}"
            elif group in self.runtime.errors:
                label = self.runtime.errors[group]
            elif owned and group in ("mapping2d", "navigation") and "lidar" in self.runtime.errors:
                label = self.runtime.errors["lidar"]
            elif owned or outside:
                label = "Đang nhận dữ liệu" if ready[group] else "Đang chờ dữ liệu…"
                if group == "mapping3d":
                    label = self.map3d_status()
                elif group == "navigation":
                    label = "Sẵn sàng tính đường" if ready[group] else "Đang chờ bộ lập đường Nav2…"
                elif group == "vision" and self.vision_target:
                    label = f"{DESKTOP_VIEWS[self.vision_target]} · {label}"
                if outside:
                    label += " · ngoài ứng dụng"
            else:
                label = ("Chưa đặt vị trí LiDAR" if needs_mount and group in ("mapping2d", "navigation")
                         else "Đã dừng")
            status.set_text(label)
            problem = group in self.runtime.errors or (owned and group in ("mapping2d", "navigation")
                                                        and "lidar" in self.runtime.errors)
            set_class(status, "problem", problem)
            start, stop = GROUP_CONTROLS[group]
            if group == "mapping2d" and "map" in self.last:
                stop = "Dừng và lưu"
            caption = stop if owned else ("Thử lại" if group in self.runtime.errors else start)
            button.set_label("Đang dừng…" if stopping else caption)
            changing_map = group == "mapping2d" and self.new_map_phase
            if changing_map == "checkpoint":
                button.set_label("Đang lưu…")
            elif changing_map == "starting":
                button.set_label("Đang chuẩn bị…")
            opening_map = group == "navigation" and self.map_plan_pending is not None
            if opening_map:
                button.set_label("Đang mở bản đồ…")
            other_mapper = group == "mapping3d" and self.runtime.owned("orbslam2")
            button.set_sensitive(not (stopping or outside or discovering or self.closing or changing_map
                                      or other_mapper or opening_map))
        for page, groups in (("map", ("mapping2d", "mapping3d", "orbslam2", "lidar")),
                             ("vision", ("vision",)), ("navigation", ("navigation", "lidar"))):
            self.page_errors[page].set_visible(any(group in self.runtime.errors for group in groups))
        self.save.set_sensitive(self.fresh("map", 30) and not self.new_map_phase and not self.closing)
        self.plan_saved_map.set_sensitive(not (self.new_map_phase or self.map_plan_pending or self.closing))
        slam_job = self.runtime.jobs.get("slam")
        can_scan = bool(slam_job and slam_job[2] is None and self.fresh("map", 30)
                        and not self.new_map_phase and not self.closing)
        self.new_scan.set_sensitive(can_scan)
        can_resume = can_scan or (not slam_job and not self.new_map_phase and not self.closing
                                  and not self.external("mapping2d", normal))
        self.resume_scan.set_sensitive(can_resume)
        self.resume_recent.set_sensitive(bool(self.checkpoint_map) and not self.new_map_phase and not self.closing)
        can_change_3d = not (discovering or self.closing or self.runtime.owned("mapping3d")
                             or self.runtime.owned("orbslam2") or self.external("mapping3d", normal))
        self.open_3d.set_sensitive(can_change_3d)
        self.live_3d.set_sensitive(can_change_3d and self.runtime.saved_3d_map is not None)
        self.orb_scan.set_label("Dừng và lưu ORB-SLAM2" if self.runtime.owned("orbslam2") else "Quét ORB-SLAM2")
        self.orb_scan.set_sensitive(not self.closing and not self.runtime.stopping("orbslam2"))
        self.calibrate_line.set_sensitive(self.frame is not None and monotonic() - self.frame_time < 3)
        self.reset_line.set_sensitive(self.runtime.line_hsv is not None)
        self.result.set_text(self.result_text())
        now = monotonic()
        self.refresh_manual_drive(now)
        if self.nav_drive_available:
            self.refresh_sim_navigation()
        self.refresh_assist_buttons()
        rate = self.render_rate.rate(now)
        camera_view = self.mode not in MAP_VIEWS
        preview_status = []
        if camera_view and self.camera_zoom > 1:
            preview_status.append(f"{self.camera_zoom:.2g}×")
        if camera_view and rate:
            preview_status.append(f"{rate:.0f} hình/giây")
        self.preview_rate.set_text(" · ".join(preview_status))
        self.update_visible_commands()
        self.ask_button.set_sensitive(self.http_up and not self.ask_pending and not self.closing)
        if self.mode == "camera":
            source = "Giả lập" if self.runtime.simulation else "Pi 5"
            on_pi = f"{source}: đang chờ số liệu"
            if self.fresh("pi_rates"):
                raw, sent, rgbd = self.pi_camera_rates
                on_pi = f"{source}: cảm biến {raw:.1f} · gửi xem nhanh {sent:.1f} · gửi RGB-D {rgbd:.1f}"
            self.camera_status.set_text(f"{on_pi}\nUbuntu: nhận xem nhanh {self.preview_in.rate(now):.1f} · "
                                        f"hiển thị {rate:.1f} · nhận RGB-D {self.pairs_in.rate(now):.1f} hình/giây")
        if not self.closing:
            self.advance_vision()
            self.refresh_planner_state()
            if shared_inputs:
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
        if self.auto_mode:
            self.tick_autonomy(now)
        else:
            self.tick_manual_drive(now)
        self.refresh_encoder_counts(now)
        if self.plan_pending and now > self.plan_deadline:
            self.plan_generation += 1
            self.plan_pending = False
            self.plan_status = "Hết thời gian tính đường. Hãy thử lại."
        previous_orb_map = self.runtime.saved_orb_map
        self.runtime.poll()
        if self.runtime.saved_orb_map != previous_orb_map:
            self.notice.set_text(f"Đã lưu PCD và OctoMap trong {self.runtime.saved_orb_map}.")
        if self.restart_board_odom and not self.closing and not self.runtime.owned("board-odom"):
            self.restart_board_odom = False
            self.runtime.start("board-odom", None)
        if self.nav_start_deadline is not None:
            if self.planner_ready() or not self.runtime.owned("navigation"):
                self.nav_start_deadline = None
            elif now >= self.nav_start_deadline:
                self.runtime.errors.setdefault("navigation", "Nav2 chưa sẵn sàng sau 30 giây. Xem Nhật ký.")
                self.stop_running_groups("navigation")
        self.advance_new_map(now)
        needs_color_map = self.runtime.owned("mapping3d") and getattr(self, "dense_cloud_at", -100.) < 0.
        map_request_ready = self.color_map_request is None or self.color_map_request.done()
        if (self.mode == "map3d" and (self.cloud is None or needs_color_map) and now >= self.next_map_request
                and map_request_ready
                and self.publish_3d.service_is_ready()):
            self.next_map_request = now + 4
            self.color_map_request = self.publish_3d.call_async(PublishMap.Request(global_map=True, optimized=True))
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
        if not text or self.ask_pending or self.closing:
            return
        if not self.http_up:
            self.answer.get_buffer().set_text("Bấm Bật Hỏi Lyo và chờ mô hình sẵn sàng.")
            return
        self.ask_pending = True
        self.ask_button.set_sensitive(False)
        self.answer.get_buffer().set_text("Lyo đang đọc dữ liệu và trả lời…")

        def done(ok, response):
            self.answer.get_buffer().set_text(response)
            self.ask_pending = False
            self.ask_button.set_sensitive(self.http_up)

        endpoint = f"{self.runtime.llm_url}/v1/chat/completions"
        self.background(self.runtime.command("ask", "llm", "--endpoint", endpoint, "--", text), 70, done)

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
        if self.closing:
            return True
        self.stop_manual_drive()
        if self.new_map_phase:
            self.notice.set_text("Đang tự lưu phiên quét 2D…" if self.new_map_phase == "checkpoint"
                                 else "Đang xử lý phiên quét. Hãy chờ một lát rồi đóng Lyo.")
            return True
        if not self.checkpoint_before_stop(self.finish_close):
            self.finish_close()
        return True

    def finish_close(self):
        self.closing = True
        self.stop_manual_drive()
        if self.nav_drive_available:
            self.cancel_sim_navigation()
        self.runtime.stop()
        self.notice.set_text("Đang dừng các chức năng…")

    def reopen_for_network(self):
        self.get_application().reopen_pi_panel = True
        self.finish_close()

    def release_ros(self, *_):
        self.closing = True
        self.stop_manual_drive()
        GLib.source_remove(self.tick_source)
        for executor in self.executors:
            executor.shutdown()
        if self.laser_mount_listener:
            self.laser_mount_listener.unregister()
        for node in (self.node, self.nav_node):
            context = node.context
            node.destroy_node()
            context.try_shutdown()


def desktop_app(work, state, domain, drive_mode=None, simulation=False, sim_image=None,
                *, odom_source="rf2o", laser_mount=None):
    app = Gtk.Application(application_id=f"{DESKTOP_ID}.Simulation" if simulation else DESKTOP_ID)
    open_pi_panel = os.environ.pop("LYO_OPEN_PI_PANEL", "") == "1" and not simulation

    def activate(application):
        window = application.get_active_window()
        if window is None:
            window = ControlWindow(application, work, state, domain, drive_mode, simulation, sim_image,
                                   odom_source=odom_source, laser_mount=laser_mount)
            window.show_all()
            if open_pi_panel:
                GLib.idle_add(window.pi_link.connect, None)
        window.present()

    app.connect("activate", activate)
    status = app.run([])
    if getattr(app, "reopen_pi_panel", False):
        os.environ["LYO_OPEN_PI_PANEL"] = "1"
        os.execv(sys.executable, [sys.executable, "-B", str(LAUNCHER_PATH), *sys.argv[1:]])
    return status
