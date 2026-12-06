"""Run one explicitly selected assisted drive mode through the normal drive lease."""

from math import hypot
from threading import Thread
from time import monotonic

from rclpy.time import Time
from tf2_ros import TransformException

from ..autonomy import (MIN_CLEARANCE, avoid_velocity, follow_velocity, frontier_step, guard_velocity,
                        lidar_target, number, patrol_path, patrol_velocity, sectors, vision_velocity,
                        waypoint_velocity)
from ..yahboom import STOP
from .drive import STATUS_TIMEOUT
from .geometry import grid_to_world, orientation_yaw, world_to_grid
from .toolkit import GLib

VISION_FOLLOW = ("line", "color", "kcf")


class AutonomyMixin:
    def prepare_autonomy(self):
        self.auto_mode = None
        self.auto_started = 0.
        self.auto_scan = None
        self.auto_status = ""
        self.auto_nav_sample = None
        self.explore_goal = None
        self.explore_recheck_at = 0.
        self.explore_plan = None
        self.auto_odom = None
        self.patrol_route = []
        self.patrol_point = 0
        self.patrol_loop = False

    def can_auto_drive(self, now):
        link = self.drive_link
        return bool(link and (self.runtime.simulation or
                             (link.mode == "microros" and self.runtime.microros_odom and not self.laser_mount_needed()
                              and now - link.encoder_at < STATUS_TIMEOUT))
                    and not self.new_map_phase and self.fresh("odom", .55)
                    and self.auto_scan and now - self.auto_scan[1] < .5)

    def begin_autonomy(self, mode):
        now = monotonic()
        if self.auto_mode or not self.can_auto_drive(now) or self.drive_link.lease or not self.drive_link.arm():
            self.auto_status = "Cần LiDAR, odometry và kết nối lái sẵn sàng."
            return False
        self.auto_mode = mode
        self.auto_started = now
        self.auto_nav_sample = self.explore_goal = None
        self.explore_recheck_at = 0.
        self.explore_plan = None
        self.auto_status = "Đã bật chế độ tự lái. Bấm Dừng để khóa lái."
        return True

    def stop_autonomy(self, message="Đã dừng chế độ tự lái."):
        if self.auto_mode:
            navigating = self.auto_mode == "nav"
            self.auto_mode = None
            self.drive_link.disarm()
            self.auto_nav_sample = self.explore_goal = None
            self.explore_plan = None
            self.auto_status = message
            self.notice.set_text(message)
            if navigating:
                self.cancel_sim_navigation()

    def select_assist(self, mode):
        if self.auto_mode:
            self.stop_autonomy()
        elif self.nav_drive_available and (self.sim_goal_pending or self.sim_goal is not None):
            self.auto_status = "Hủy phiên Nav2 đang chạy trước khi đổi chế độ."
        elif mode == "explore" and (not self.runtime.owned("mapping2d") or self.explore_pose() is None):
            self.auto_status = "Bắt đầu phiên quét 2D và chờ vị trí trên bản đồ."
        elif mode in VISION_FOLLOW and self.vision_movement(mode) is None:
            self.auto_status = "Chờ camera nhận được mục tiêu. Chế độ bám vật thể cần ảnh độ sâu."
        elif mode == "patrol" and self.auto_odom is None:
            self.auto_status = "Chờ tọa độ hợp lệ từ odometry."
        elif self.begin_autonomy(mode) and mode == "patrol":
            self.patrol_route = patrol_path(self.patrol_shape.get_active_id(), self.patrol_size.get_value(),
                                            self.auto_odom)
            self.patrol_point = 0
            self.patrol_loop = self.patrol_repeat.get_active()
        self.notice.set_text(self.auto_status)

    def observe_auto_odometry(self, message):
        pose = message.pose.pose
        values = (pose.position.x, pose.position.y, orientation_yaw(pose.orientation))
        self.auto_odom = values if all(map(number, values)) else None

    def patrol_movement(self):
        if self.auto_odom is None:
            return None
        target = self.patrol_route[self.patrol_point]
        if hypot(target[0] - self.auto_odom[0], target[1] - self.auto_odom[1]) <= .06:
            self.patrol_point += 1
            if self.patrol_point >= len(self.patrol_route):
                if not self.patrol_loop:
                    self.stop_autonomy("Đã hoàn thành vòng tuần tra.")
                    return None
                self.patrol_point = 0
            target = self.patrol_route[self.patrol_point]
        return patrol_velocity(self.auto_odom, target)

    def receive_nav_velocity(self, message):
        if self.auto_mode == "nav" and self.sim_goal is not None:
            self.auto_nav_sample = ((message.linear.x, message.linear.y, message.angular.z), monotonic())

    def vision_movement(self, mode):
        if self.fresh(mode, .45):
            return vision_velocity(mode, self.values.get(mode, {}))
        return None

    def scan_mount(self, message):
        if self.runtime.base_frame == message.header.frame_id:
            return 0., 0., 0.
        if self.runtime.laser_mount is not None and message.header.frame_id == "laser_frame":
            x, y, _, yaw = self.runtime.laser_mount
            return x, y, yaw
        if self.laser_mount_buffer is not None:
            try:
                transform = self.laser_mount_buffer.lookup_transform(self.runtime.base_frame,
                                                                    message.header.frame_id, Time())
                t = transform.transform
                return t.translation.x, t.translation.y, orientation_yaw(t.rotation)
            except TransformException:
                pass
        return None

    def explore_pose(self):
        current = self.grids.get("map2d")
        if not current or self.tf_buffer is None:
            return None
        grid = current[0]
        try:
            transform = self.tf_buffer.lookup_transform(grid.header.frame_id, self.runtime.base_frame, Time())
        except TransformException:
            return None
        translation = transform.transform.translation
        return grid, (translation.x, translation.y, orientation_yaw(transform.transform.rotation))

    def plan_exploration(self, grid, position):
        plan = self.explore_plan = object()

        def receive(goal, error):
            if self.explore_plan is plan:
                self.explore_plan = None
                if error:
                    self.stop_autonomy(f"Đã dừng vì không đọc được bản đồ quét. {error}")
                elif goal is None:
                    self.stop_autonomy("Đã dừng. Không còn vùng chưa quét có đường tiếp cận trong bản đồ hiện tại.")
                else:
                    self.explore_goal = goal

        def compute():
            try:
                import numpy as np

                info = grid.info
                col, row = world_to_grid(info, *position)
                image = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)[::-1]
                target = (frontier_step(image, (int(col), int(row)), info.resolution)
                          if 0 <= col < info.width and 0 <= row < info.height else None)
                goal = grid_to_world(info, target[0] + .5, target[1] + .5) if target is not None else None
            except Exception as error:
                GLib.idle_add(receive, None, str(error))
            else:
                GLib.idle_add(receive, goal, None)

        Thread(target=compute, daemon=True).start()

    def explore_velocity(self, now):
        current = self.explore_pose()
        if current is None or not self.runtime.owned("mapping2d") or self.new_map_phase or not self.fresh("map", 7.):
            self.stop_autonomy("Đã dừng vì phiên SLAM 2D chưa sẵn sàng.")
            return None
        grid, pose = current
        if self.explore_goal is not None and hypot(self.explore_goal[0] - pose[0],
                                                  self.explore_goal[1] - pose[1]) < .085:
            self.explore_recheck_at = 0.
        if self.explore_plan is None and (self.explore_goal is None or now >= self.explore_recheck_at):
            self.explore_recheck_at = now + 2.
            self.plan_exploration(grid, pose[:2])
        if self.explore_goal is not None:
            return waypoint_velocity(pose, self.explore_goal)
        return STOP

    def tick_autonomy(self, now):
        if not self.auto_mode:
            return
        if not self.can_auto_drive(now) or not self.drive_link.lease:
            self.stop_autonomy("Đã khóa lái vì mất dữ liệu hoặc mất kết nối.")
            return
        if not self.drive_link.can_move(now):
            if now - self.auto_started >= .28:
                self.stop_autonomy("Đã khóa lái vì bo chưa xác nhận.")
            else:
                self.drive_link.tick(now, STOP)
            return
        scan = self.auto_scan[0]
        mount = self.scan_mount(scan)
        if mount is None:
            self.stop_autonomy("Đã khóa lái vì chưa xác định được hướng LiDAR.")
            return
        x, y, yaw = mount
        clearance = sectors(scan, yaw, x, y)
        mode = self.auto_mode
        if mode in VISION_FOLLOW:
            command = self.vision_movement(mode)
        elif mode == "lidar-follow":
            command = follow_velocity(lidar_target(scan, yaw))
        elif mode == "lidar-avoid":
            command = avoid_velocity(clearance)
        elif mode == "explore":
            command = self.explore_velocity(now)
        elif mode == "patrol":
            command = self.patrol_movement()
        else:
            sample = self.auto_nav_sample
            command = sample[0] if sample and now - sample[1] < .30 else STOP
            if (sample and now - sample[1] > .8 or not sample and now - self.auto_started > 8.):
                command = None
        if command is None:
            self.stop_autonomy("Đã khóa lái vì mất mục tiêu hoặc lệnh điều hướng.")
        elif self.auto_mode:
            guarded = guard_velocity(command, clearance)
            self.drive_link.tick(now, guarded)
            self.auto_status = ("Đang giữ khoảng cách với vật cản." if guarded != command and guarded == STOP
                                else "Đang chạy tự động. Bấm Dừng để khóa lái.")

    def lidar_guard_text(self):
        if not self.auto_scan or monotonic() - self.auto_scan[1] > .5:
            return "Cảnh giới LiDAR · đang chờ điểm đo"
        scan = self.auto_scan[0]
        mount = self.scan_mount(scan)
        if mount is None:
            return "Cảnh giới LiDAR · đang chờ vị trí cảm biến"
        x, y, yaw = mount
        values = [value for value in sectors(scan, yaw, x, y) if value is not None]
        if not values:
            return "Cảnh giới LiDAR · không có khoảng cách hợp lệ"
        distance = min(values)
        state = "vật cản gần" if distance <= MIN_CLEARANCE else "khoảng cách gần nhất"
        return f"Cảnh giới LiDAR · {state} {distance:.2f} m"

    def refresh_assist_buttons(self):
        self.lidar_guard.set_text(self.lidar_guard_text())
        ready = self.can_auto_drive(monotonic())
        for key, (button, label) in self.assist_buttons.items():
            button.set_label("Dừng tự lái" if self.auto_mode == key else label)
            button.set_sensitive(self.auto_mode == key or (ready and not self.auto_mode and not self.drive_link.lease))
        if "patrol" in self.assist_buttons:
            for setting in (self.patrol_shape, self.patrol_size, self.patrol_repeat):
                setting.set_sensitive(self.auto_mode != "patrol")
