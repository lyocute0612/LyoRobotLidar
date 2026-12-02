"""Map pose and route selection and the test drive controls."""

import math
from time import monotonic

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from sensor_msgs.msg import Joy
from std_srvs.srv import Empty

from ..ros_runtime import stamp_ns
from ..teleop import joy_velocity
from ..yahboom import STOP
from .drive import STATUS_TIMEOUT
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
            button.connect("grab-broken-event", lambda *_: self.stop_manual_drive())
            grid.attach(button, col, row, 1, 1)
        grid.attach(self.button("Dừng", lambda _: self.stop_manual_drive(), "destructive-action"), 1, 1, 1, 1)
        panel.pack_start(grid, False, False, 0)
        self.joy_status = Gtk.Label(label="Giữ một nút để thử tín hiệu.", wrap=True, max_width_chars=38)
        panel.pack_start(self.joy_status, False, False, 0)
        if self.drive_link:
            label = {"sim": "Bật lái giả lập", "microros": "Cho phép lái bo MicroROS",
                     "hardware": "Cho phép lái bo Yahboom"}[self.drive_link.mode]
            self.drive_enable = Gtk.ToggleButton(label=label)
            self.drive_enable.get_style_context().add_class("lyo-action")
            self.drive_enable.set_sensitive(False)
            self.drive_enable.connect("toggled", self.toggle_manual_drive)
            panel.pack_start(self.drive_enable, False, False, 0)
            self.encoder_status = None
            if self.drive_link.mode != "microros":
                self.encoder_status = Gtk.Label()
                panel.pack_start(self.encoder_status, False, False, 0)
        return panel

    def press_joy(self, axes):
        if self.drive_link:
            now = monotonic()
            if self.drive_link.can_move(now):
                self.joy_axes = axes
                self.drive_link.send(joy_velocity(axes), now)
            return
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
            if self.drive_link:
                if self.drive_link.lease:
                    self.drive_link.send(STOP, monotonic())
            else:
                self.send_joy(STOP, False)
        return False

    def receive_joy(self, msg):
        if not self.drive_link:
            self.joy_status.set_text(f"Tiến/lùi {msg.linear.x:.2f} m/s    Ngang {msg.linear.y:.2f} m/s"
                                     f"    Xoay {msg.angular.z:.2f} rad/s")

    def toggle_manual_drive(self, toggle):
        if not toggle.get_active():
            self.joy_axes = None
            self.drive_link.disarm()
        elif self.mode != "drive" or not self.drive_link.arm():
            toggle.set_active(False)
        else:
            if self.runtime.simulation:
                self.cancel_sim_navigation()
            self.stop_all.set_sensitive(True)

    def stop_manual_drive(self):
        if self.drive_link:
            self.joy_axes = None
            self.drive_link.disarm()
            self.drive_enable.set_active(False)
        else:
            self.release_joy()
        return False

    def tick_manual_drive(self, now):
        link = self.drive_link
        if not link:
            if self.joy_axes is not None and now - self.last_joy >= .10:
                self.send_joy(self.joy_axes, True)
            return
        velocity = joy_velocity(self.joy_axes) if self.joy_axes is not None else STOP
        if not link.tick(now, velocity) and self.drive_enable.get_active():
            self.stop_manual_drive()

    def refresh_manual_drive(self, now):
        link = self.drive_link
        if not link:
            return
        self.drive_enable.set_sensitive(bool(link.lease) or link.available(now))
        if now - link.status_at >= STATUS_TIMEOUT:
            status = "Đang chờ kết nối với bo."
        elif not link.connected(now):
            status = ("Đang chờ odometry từ MicroROS." if link.mode == "microros"
                      else "Đang chờ dữ liệu encoder.")
        elif link.can_move(now):
            if link.status.get("blocked"):
                status = "Xe giả lập đã chạm vật cản. Nhả nút để chọn hướng khác."
            else:
                status = ("Đang gửi lệnh lái. Nhả nút để dừng." if link.status.get("moving")
                          else "Giữ một nút hướng để lái.")
        elif link.lease:
            status = "Đang chờ bo xác nhận."
        elif link.status["owner"]:
            status = "Bo đang được điều khiển từ một phiên khác."
        else:
            status = "Đã kết nối. Bật lái để bắt đầu."
        self.joy_status.set_text(status)
        if self.encoder_status is not None:
            counts = " / ".join(map(str, link.counts)) if now - link.encoder_at < STATUS_TIMEOUT else "đang chờ"
            self.encoder_status.set_text(f"Encoder M1–M4 · {counts}")

    def prepare_sim_navigation(self):
        self.sim_navigator = ActionClient(self.nav_node, NavigateToPose, "/navigate_to_pose")
        self.sim_nav_state = self.nav_node.create_client(GetState, "/bt_navigator/get_state")
        self.sim_nav_probe = None
        self.sim_nav_probe_at = 0.0
        self.sim_nav_active_until = 0.0
        self.sim_goal = None
        self.sim_goal_ticket = 0
        self.sim_goal_pending = False
        self.sim_goal_status = ""

    def refresh_sim_navigation(self):
        now = monotonic()
        probe_ready = self.planner_ready() and self.sim_nav_state.service_is_ready()
        if not probe_ready:
            self.sim_nav_active_until = 0.0
        if self.sim_nav_probe is not None and (not probe_ready or now - self.sim_nav_probe_at >= 1.5):
            self.sim_nav_state.remove_pending_request(self.sim_nav_probe)
            self.sim_nav_probe = None
        if probe_ready and self.sim_nav_probe is None:
            self.sim_nav_probe_at = now
            self.sim_nav_probe = self.sim_nav_state.call_async(GetState.Request())

            def state_received(future):
                if future is not self.sim_nav_probe:
                    return
                self.sim_nav_probe = None
                try:
                    active = future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                except (AttributeError, RuntimeError):
                    active = False
                self.sim_nav_active_until = monotonic() + 1.5 if active else 0.0

            self.sim_nav_probe.add_done_callback(state_received)
        active = self.sim_goal_pending or self.sim_goal is not None
        self.sim_go.set_label("Hủy chạy giả lập" if active else "Chạy tới đích giả lập")
        self.sim_go.set_sensitive(active or (bool(self.plan_points) and not self.plan_pending
                                              and not self.drive_link.lease and self.sim_navigation_ready()))

    def sim_navigation_ready(self):
        return (self.planner_ready() and monotonic() < self.sim_nav_active_until
                and self.sim_navigator.server_is_ready())

    def cancel_sim_navigation(self):
        self.sim_goal_ticket += 1
        if self.sim_goal_pending or self.sim_goal is not None:
            self.sim_goal_status = "Đã hủy lượt chạy giả lập."
        if self.sim_goal is not None:
            self.sim_goal.cancel_goal_async()
            self.sim_goal = None
        self.sim_goal_pending = False

    def run_sim_navigation(self, _):
        if self.sim_goal_pending or self.sim_goal is not None:
            self.cancel_sim_navigation()
            return
        if (self.drive_link.lease or not self.plan_points or "plan" not in self.grids
                or not self.sim_navigation_ready()):
            return
        grid, _ = self.grids["plan"]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = grid.header.frame_id
        goal.pose.header.stamp = self.nav_node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.plan_points[-1]
        goal.pose.pose.orientation.w = 1.0
        self.sim_goal_ticket += 1
        ticket = self.sim_goal_ticket
        self.sim_goal_pending = True
        self.sim_goal_status = "Đang gửi đích tới Nav2 giả lập…"

        def completed(future):
            if ticket != self.sim_goal_ticket:
                return
            self.sim_goal = None
            try:
                reached = future.result().status == GoalStatus.STATUS_SUCCEEDED
            except (AttributeError, RuntimeError):
                reached = False
            self.sim_goal_status = ("Xe giả lập đã tới đích." if reached
                                    else "Nav2 kết thúc lượt chạy trước khi tới đích.")

        def accepted(future):
            try:
                handle = future.result()
            except RuntimeError:
                handle = None
            if ticket != self.sim_goal_ticket:
                if handle and handle.accepted:
                    handle.cancel_goal_async()
                return
            self.sim_goal_pending = False
            if handle and handle.accepted:
                self.sim_goal = handle
                self.sim_goal_status = "Nav2 đang điều khiển xe giả lập."
                handle.get_result_async().add_done_callback(completed)
            else:
                self.sim_goal_status = "Nav2 chưa chấp nhận đích giả lập."

        self.sim_navigator.send_goal_async(goal).add_done_callback(accepted)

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
        if self.runtime.simulation and self.sim_goal is None and not self.sim_goal_pending:
            self.sim_goal_status = ""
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
