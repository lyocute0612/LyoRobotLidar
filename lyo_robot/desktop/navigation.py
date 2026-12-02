"""Map pose and route selection and the test drive controls."""

import math
from time import monotonic

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from sensor_msgs.msg import Joy
from std_srvs.srv import Empty

from ..ros_runtime import stamp_ns
from .geometry import orientation_yaw
from .toolkit import GLib, Gtk

class NavigationMixin:
    """Handle AMCL, Nav2 planning and test drive events."""

    def drive_controls(self):
        panel = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=14, margin=20,
                        valign=Gtk.Align.CENTER, halign=Gtk.Align.CENTER)
        grid = Gtk.Grid(row_spacing=8, column_spacing=8, halign=Gtk.Align.CENTER)
        for label, col, row, axes in (
            ("Tiến", 1, 0, (0, 0.5, 0)), ("Lùi", 1, 2, (0, -0.5, 0)),
            ("Sang trái", 0, 1, (0.5, 0, 0)), ("Sang phải", 2, 1, (-0.5, 0, 0)),
            ("Xoay trái", 0, 0, (0, 0, 0.4)), ("Xoay phải", 2, 0, (0, 0, -0.4)),
        ):
            button = Gtk.Button(label=label, width_request=100, height_request=52)
            button.get_style_context().add_class("lyo-action")
            button.connect("pressed", lambda _, value=axes: self.press_joy(value))
            button.connect("released", lambda _: self.release_joy())
            grid.attach(button, col, row, 1, 1)
        grid.attach(self.button("Dừng", lambda _: self.release_joy(), "destructive-action"), 1, 1, 1, 1)
        panel.pack_start(grid, False, False, 0)
        self.joy_status = Gtk.Label(label="Giữ một nút để thử tín hiệu.")
        panel.pack_start(self.joy_status, False, False, 0)
        return panel

    def press_joy(self, axes):
        if not self.virtual_joy.get_subscription_count():
            self.joy_status.set_text("Khởi động nhóm AMCL và Nav2 thử tại chỗ.")
            return
        self.joy_axes = axes
        self.send_joy(axes, True)

    def send_joy(self, axes, enabled):
        self.last_joy = monotonic()
        self.virtual_joy.publish(Joy(axes=[*map(float, axes), 0., 0., 0.],
                                     buttons=[0] * 9 + [int(enabled)] + [0] * 5))

    def release_joy(self):
        if self.joy_axes is not None:
            self.joy_axes = None
            self.send_joy((0., 0., 0.), False)
        return False

    def receive_joy(self, msg):
        self.joy_status.set_text(f"Tiến/lùi {msg.linear.x:.2f} m/s    Ngang {msg.linear.y:.2f} m/s"
                                 f"    Xoay {msg.angular.z:.2f} rad/s")

    def receive_amcl_pose(self, message):
        self.amcl_pose = message
        if self.mode == "plan":
            self.preview.queue_draw()

    def clear_planner_state(self):
        if self.planner_probe is not None:
            self.planner_lifecycle.remove_pending_request(self.planner_probe)
            self.planner_probe = None
        self.planner_active_until = 0.0

    def refresh_planner_state(self):
        if (not self.planner.server_is_ready() or not self.planner_lifecycle.service_is_ready()
                or any(group == "navigation" and deadline is not None
                       for group, _, deadline in self.runtime.jobs.values())):
            self.clear_planner_state()
            return
        now = monotonic()
        if self.planner_probe is not None:
            if now - self.planner_probe_at < 2:
                return
            self.clear_planner_state()
        self.planner_probe_at = now
        self.planner_probe = self.planner_lifecycle.call_async(GetState.Request())

        def received(future):
            if future is not self.planner_probe:
                return
            self.planner_probe = None
            try:
                state = future.result().current_state.id
            except (AttributeError, RuntimeError):
                state = State.PRIMARY_STATE_UNKNOWN
            self.planner_active_until = monotonic() + 2 if state == State.PRIMARY_STATE_ACTIVE else 0.0

        self.planner_probe.add_done_callback(received)

    def planner_ready(self):
        return monotonic() < self.planner_active_until and self.planner.server_is_ready()

    def select_amcl_pose(self, _):
        if "plan" not in self.grids or not self.initial_pose.get_subscription_count():
            self.notice.set_text("Khởi động AMCL và chờ bản đồ Nav2.")
            return
        self.pose_tool = None if self.pose_tool == "amcl" else "amcl"
        self.pose_drag = None
        self.notice.set_text("Kéo mũi tên từ vị trí xe để chỉ hướng đầu xe." if self.pose_tool else "")

    def finish_pose(self, x, y):
        start_x, start_y, _, _, point = self.pose_drag
        self.pose_drag = None
        self.preview.queue_draw()
        if math.hypot(x - start_x, y - start_y) < 8:
            self.notice.set_text("Kéo mũi tên để chỉ hướng đầu xe.")
            return
        message, _ = self.grids[self.mode]
        yaw = orientation_yaw(message.info.origin.orientation) + math.atan2(start_y - y, x - start_x)
        yaw = math.remainder(yaw, math.tau)
        tool, self.pose_tool = self.pose_tool, None
        if tool == "resume":
            selection, self.resume_selection = self.resume_selection, None
            self.begin_map_change((selection, (*point, yaw)))
            return
        if not self.initial_pose.get_subscription_count():
            self.notice.set_text("AMCL chưa sẵn sàng nhận vị trí.")
            return
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = message.header.frame_id
        initial.header.stamp = self.nav_node.get_clock().now().to_msg()
        initial.pose.pose.position.x, initial.pose.pose.position.y = point
        initial.pose.pose.orientation.z = math.sin(yaw / 2)
        initial.pose.pose.orientation.w = math.cos(yaw / 2)
        initial.pose.covariance[0] = initial.pose.covariance[7] = .25 ** 2
        initial.pose.covariance[35] = math.radians(15) ** 2
        self.initial_pose.publish(initial)
        self.notice.set_text("Đã gửi vị trí và hướng ban đầu cho AMCL.")

        def update_at_rest():
            if (not self.closing and self.amcl_update.service_is_ready()
                    and (self.amcl_pose is None or stamp_ns(self.amcl_pose.header) < stamp_ns(initial.header))):
                self.amcl_update.call_async(Empty.Request())
            return False

        GLib.timeout_add(500, update_at_rest)

    def pick_plan_point(self, x, y):
        if self.plan_pending:
            return
        point = self.map_point(x, y)
        if point is None:
            return
        if not self.planner_ready():
            self.plan_status = "Đang chờ bộ lập đường Nav2 hoạt động. Hãy thử lại khi nhóm báo sẵn sàng."
            return
        message, _ = self.grids["plan"]
        if len(self.plan_points) == 2:
            self.plan_points.clear()
            self.plan_path.clear()
        self.plan_points.append(point)
        self.plan_status = "Chọn điểm đích." if len(self.plan_points) == 1 else ""
        if len(self.plan_points) == 2:
            self.compute_plan(message.header.frame_id)
        self.preview.queue_draw()

    def compute_plan(self, frame):
        if not self.planner_ready():
            self.plan_status = "Đang chờ bộ lập đường Nav2 hoạt động."
            return
        request = ComputePathToPose.Goal()
        request.use_start = True
        now = self.nav_node.get_clock().now().to_msg()
        for pose, (x, y) in zip((request.start, request.goal), self.plan_points):
            pose.header.frame_id = frame
            pose.header.stamp = now
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.
        self.plan_pending = True
        self.plan_status = "Đang tính đường…"
        self.plan_deadline = monotonic() + 10
        self.plan_generation += 1
        generation = self.plan_generation

        def unsuccessful():
            self.plan_pending = False
            self.plan_status = "Nav2 chưa tìm được đường. Chọn hai điểm khác."

        def received(future):
            if generation != self.plan_generation:
                return
            try:
                reply = future.result()
                poses = reply.result.path.poses
                if reply.status != GoalStatus.STATUS_SUCCEEDED or len(poses) < 2:
                    unsuccessful()
                    return
                self.plan_path = [(item.pose.position.x, item.pose.position.y) for item in poses]
                length = sum(math.dist(a, b) for a, b in zip(self.plan_path, self.plan_path[1:]))
                self.plan_status = f"Đường thử dài {length:.2f} m · {len(poses)} điểm"
                self.plan_pending = False
                self.preview.queue_draw()
            except (RuntimeError, AttributeError):
                unsuccessful()

        def accepted(future):
            if generation != self.plan_generation:
                return
            try:
                handle = future.result()
                if handle is not None and handle.accepted:
                    handle.get_result_async().add_done_callback(received)
                else:
                    unsuccessful()
            except RuntimeError:
                unsuccessful()

        self.planner.send_goal_async(request).add_done_callback(accepted)
