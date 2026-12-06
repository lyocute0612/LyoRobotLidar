"""Camera preview and interactive 2D and 3D map rendering."""

import math
from time import monotonic

import cairo
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan, PointCloud2
from std_msgs.msg import Int32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from ..camera import FrameRate
from ..ros_runtime import stamp_ns
from ..topics import DEPTH, RGB, RGB_PREVIEW, STABLE_SCAN
from ..vision.color_line import sample_hsv
from . import MAP_VIEWS
from .geometry import (cloud_pixels, grid_to_world, map_pixels, map_scale_bar, orientation_yaw,
                       preview_paths, sample_cloud, world_to_grid)
from .toolkit import Gdk, GdkPixbuf, GLib, Pango, PangoCairo

class PreviewMixin:
    """Draw and interact with the shared preview area."""

    def receive_grid(self, key, message):
        width, height = message.info.width, message.info.height
        if not width or not height or len(message.data) != width * height or message.info.resolution <= 0:
            return
        if key == "map2d":
            if self.new_map_phase == "stopping" or stamp_ns(message.header) < self.new_map_after:
                return
            self.mark("map")
            if self.new_map_phase == "waiting":
                self.new_map_phase = None
                if self.slam_resume:
                    self.notice.set_text("Đang quét tiếp bản đồ đã chọn.")
                else:
                    self.notice.set_text(f"Đang quét bản đồ mới. Đã lưu bản đồ cũ vào {self.archived_map.parent.name}.")
                self.slam_resume = None
        elif key in self.grids and self.grids[key][0].info.map_load_time != message.info.map_load_time:
            if self.nav_drive_available:
                self.cancel_sim_navigation()
                self.nav_position_set_at = None
            self.plan_points.clear()
            self.plan_path.clear()
            self.amcl_pose = self.pose_tool = self.pose_drag = None
            self.plan_pending = False
            self.plan_generation += 1
            self.plan_status = ""
        previous = self.grids.get(key)
        if previous and previous[0].info == message.info and previous[0].data == message.data:
            return
        self.grids[key] = (message, self.grid_image(message))
        if self.mode == key:
            self.preview.queue_draw()

    @staticmethod
    def grid_image(grid):
        width, height = grid.info.width, grid.info.height
        pixels = GLib.Bytes.new(map_pixels(grid))
        return GdkPixbuf.Pixbuf.new_from_bytes(pixels, GdkPixbuf.Colorspace.RGB, False, 8, width, height, width * 3)

    def receive_scan(self, message):
        self.scan = (message, monotonic())
        if self.mode == "map2d":
            self.preview.queue_draw()

    def receive_cloud(self, message):
        if message.header.frame_id == "lyo_orb_map" and not message.width:
            self.cloud = None
            self.preview.queue_draw()
            return
        try:
            count, points, colors = sample_cloud(message)
        except (AssertionError, AttributeError, KeyError, ValueError, TypeError):
            return
        if count:
            low, high = np.percentile(points, (2, 98), axis=0)
            self.cloud = (count, points - (low + high) / 2, colors, max(float(np.linalg.norm(high - low)), .4))
            self.cloud_has_rgb = any(field.name in ("rgb", "rgba") for field in message.fields)
            self.preview.queue_draw()

    def receive_grid_cloud(self, message):
        # Keep compatibility with ORB-SLAM2 and older external RTAB-Map sessions.
        if (message.header.frame_id == "lyo_orb_map"
                or monotonic() - getattr(self, "dense_cloud_at", -100.) > 5.):
            self.receive_cloud(message)

    def receive_dense_cloud(self, message):
        if message.width and not self.runtime.owned("orbslam2"):
            self.receive_cloud(message)
            self.dense_cloud_at = monotonic()

    def change_view(self, mode):
        if not mode or mode == self.mode:
            return
        self.stop_manual_drive()
        self.mode = mode
        self.line_calibrating = False
        self.line_sample = None
        self.drag = self.image_zone = self.map_zone = self.map_drag = None
        self.pose_drag = None
        if (self.pose_tool == "amcl" and self.mode != "plan"
                or self.pose_tool == "resume" and self.mode != "archive"):
            self.pose_tool = None
            self.resume_selection = None
            self.notice.set_text("")
        camera_view = self.mode not in MAP_VIEWS
        if self.mode != "camera":
            self.camera_status.set_text("")
        self.preview_rate.set_text("")
        self.update_view_layout()
        self.watch_camera_pairs(self.mode == "camera")
        self.calibrate_line.set_label("Chọn màu vạch")
        if camera_view and not self.camera_feeds:
            self.fast_frame_time = -100000.0
            self.camera_feeds = [
                self.node.create_subscription(CompressedImage, RGB_PREVIEW, self.fast_preview, self.preview_qos),
                self.node.create_subscription(CompressedImage, f"{RGB}/compressed", self.preview_fallback,
                                              self.preview_qos),
            ]
        elif not camera_view and self.camera_feeds:
            for subscription in self.camera_feeds:
                self.node.destroy_subscription(subscription)
            self.camera_feeds.clear()
        if self.mode == "map2d" and self.scan_feed is None:
            self.tf_buffer = Buffer()
            tf_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.tf_listener = TransformListener(self.tf_buffer, self.node, qos=tf_qos)
            self.scan_feed = self.node.create_subscription(LaserScan, STABLE_SCAN, self.receive_scan,
                                                           self.preview_qos)
        elif self.mode != "map2d" and self.scan_feed is not None:
            self.node.destroy_subscription(self.scan_feed)
            self.tf_listener.unregister()
            self.scan_feed = self.tf_listener = self.tf_buffer = self.scan = None
        if self.mode == "map3d" and self.cloud_feed is None:
            self.dense_cloud_at = -100.
            self.cloud_feed = [
                self.node.create_subscription(PointCloud2, "/x3_rgbd/cloud_map",
                                              self.receive_grid_cloud, self.map_qos),
                self.node.create_subscription(PointCloud2, "/x3_rgbd/cloud_rgb",
                                              self.receive_dense_cloud, self.map_qos),
            ]
            self.next_map_request = 0.0
        elif self.mode != "map3d" and self.cloud_feed is not None:
            for feed in self.cloud_feed:
                self.node.destroy_subscription(feed)
            self.cloud_feed = None
        self.select_vision()
        self.preview.queue_draw()

    def receive_color(self, message):
        self.mark("camera")
        if self.depth_feed is not None:
            self.receive_pair_half(message, 0)

    def receive_pair_half(self, message, index):
        stamp = stamp_ns(message.header)
        if not stamp:
            return
        key = (stamp, message.header.frame_id)
        current, other = self.pair_stamps[index], self.pair_stamps[1 - index]
        if key in other:
            del other[key]
            self.pairs_in.record(monotonic())
        else:
            current[key] = None
            if len(current) > 12:
                del current[next(iter(current))]

    def watch_camera_pairs(self, enabled):
        if enabled and self.depth_feed is None:
            self.depth_feed = self.node.create_subscription(
                CompressedImage, f"{DEPTH}/compressedDepth", lambda msg: self.receive_pair_half(msg, 1),
                qos_profile_sensor_data)
        elif not enabled and self.depth_feed is not None:
            self.node.destroy_subscription(self.depth_feed)
            self.depth_feed = None
            self.pair_stamps = ({}, {})
            self.pairs_in = FrameRate()

    def receive_camera_rates(self, message):
        if len(message.data) == 3 and all(math.isfinite(x) and x >= 0 for x in message.data):
            self.pi_camera_rates = tuple(message.data)
            self.mark("pi_rates")

    def fast_preview(self, message):
        self.preview_in.record(monotonic())
        if self.preview_frame(message):
            self.fast_frame_time = monotonic()
            self.mark("camera_preview")

    def preview_fallback(self, message):
        if monotonic() - self.fast_frame_time > 0.7:
            self.preview_frame(message)

    def preview_frame(self, message):
        if self.mode in MAP_VIEWS:
            return False
        now = monotonic()
        stamp = stamp_ns(message.header)
        age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
        if not stamp or not -.25 <= age <= .8:
            return False
        if stamp <= self.frame_stamp and now - self.frame_time < 1:
            return False
        try:
            loader = GdkPixbuf.PixbufLoader.new_with_type("jpeg")
            loader.write(bytes(message.data))
            loader.close()
            frame = loader.get_pixbuf()
        except (GLib.Error, TypeError, ValueError):
            return False
        if frame is None:
            return False
        self.frame = frame
        self.frame_time = now
        self.frame_stamp = stamp
        self.preview.queue_draw()
        return True

    def draw_preview(self, widget, context):
        width, height = widget.get_allocated_width(), widget.get_allocated_height()
        context.set_source_rgb(0.06, 0.106, 0.157)
        context.paint()
        if self.mode in MAP_VIEWS:
            if self.mode == "map3d":
                self.draw_cloud(context, width, height)
            else:
                self.draw_grid(context, width, height)
            return
        frame = self.line_sample or self.frame
        timeout = .8 if self.mode == "drive" else 3.
        if frame is None or (self.line_sample is None and monotonic() - self.frame_time > timeout):
            self.image_zone = None
            self.draw_placeholder(context, width, height, "Đang chờ ảnh")
            return
        image_w, image_h = frame.get_width(), frame.get_height()
        scale = min(width / image_w, height / image_h) * self.camera_zoom
        self.image_zone = ((width - image_w * scale) / 2, (height - image_h * scale) / 2, scale)
        x, y, scale = self.image_zone
        context.save()
        context.translate(x, y)
        context.scale(scale, scale)
        Gdk.cairo_set_source_pixbuf(context, frame, 0, 0)
        context.paint()
        if self.line_sample is None and self.rendered_stamp != self.frame_stamp:
            self.rendered_stamp = self.frame_stamp
            self.render_rate.record(monotonic())
        if not self.line_calibrating:
            self.draw_overlay(context, image_w, image_h, scale)
        context.restore()
        if self.drag:
            x1, y1, x2, y2 = self.drag
            context.set_source_rgb(0.18, 0.89, 0.73)
            context.set_line_width(2)
            context.rectangle(min(x1, x2), min(y1, y2), abs(x2-x1), abs(y2-y1))
            context.stroke()

    @staticmethod
    def draw_placeholder(context, width, height, text, light=False):
        context.set_source_rgb(*((0.29, 0.40, 0.38) if light else (0.82, 0.88, 0.94)))
        layout = PangoCairo.create_layout(context)
        layout.set_font_description(Pango.FontDescription.from_string("Ubuntu 11"))
        layout.set_text(text, -1)
        layout.set_width(max(1, width - 48) * Pango.SCALE)
        layout.set_alignment(Pango.Alignment.CENTER)
        layout.set_wrap(Pango.WrapMode.WORD_CHAR)
        _, text_height = layout.get_pixel_size()
        context.move_to(24, (height - text_height) / 2)
        PangoCairo.show_layout(context, layout)

    def draw_grid(self, context, width, height):
        context.set_source_rgb(0.91, 0.94, 0.92)
        context.paint()
        context.set_source_rgb(0.85, 0.90, 0.87)
        context.set_line_width(1)
        for x in range(16, width, 32):
            context.move_to(x + 0.5, 0)
            context.line_to(x + 0.5, height)
        for y in range(16, height, 32):
            context.move_to(0, y + 0.5)
            context.line_to(width, y + 0.5)
        context.stroke()
        item = self.grids.get(self.mode)
        if item is None:
            self.map_zone = None
            if self.mode == "archive":
                hint = "Bấm Mở tệp bản đồ để xem bản đồ đã lưu."
            elif self.mode == "plan":
                hint = "Chạy Nav2 để nạp bản đồ tính đường."
            elif self.runtime.owned("mapping2d"):
                hint = "Đang chờ dữ liệu bản đồ 2D…"
            else:
                hint = "Bấm Bắt đầu quét để xem bản đồ 2D."
            self.draw_placeholder(context, width, height, hint, light=True)
            return
        message, image = item
        info = message.info
        scale = 0.92 * min(width / info.width, height / info.height) * self.map_zoom[self.mode]
        pan_x, pan_y = self.map_pan[self.mode]
        origin_x = (width - info.width * scale) / 2 + pan_x
        origin_y = (height - info.height * scale) / 2 + pan_y
        self.map_zone = origin_x, origin_y, scale
        context.save()
        context.translate(origin_x, origin_y)
        context.scale(scale, scale)
        Gdk.cairo_set_source_pixbuf(context, image, 0, 0)
        context.get_source().set_filter(cairo.FILTER_NEAREST)
        context.paint()
        if self.mode == "map2d":
            self.draw_scan(context, message, scale)
        elif self.mode == "plan":
            self.draw_plan(context, message, scale)
        context.restore()
        context.set_source_rgb(0.44, 0.56, 0.52)
        context.set_line_width(1)
        context.rectangle(origin_x, origin_y, info.width * scale, info.height * scale)
        context.stroke()
        if self.pose_drag:
            x1, y1, x2, y2, _ = self.pose_drag
            self.draw_pose_arrow(context, x1, y1, math.atan2(y2 - y1, x2 - x1),
                                 max(12, math.hypot(x2 - x1, y2 - y1)), 2.5)
        self.draw_map_scale(context, width, height, info.resolution, scale)

    @staticmethod
    def draw_map_scale(context, width, height, resolution, scale):
        measure = map_scale_bar(resolution, scale, min(112, width - 60))
        if measure is None:
            return
        meters, pixels = measure
        value, unit = (meters, "m") if meters >= 1 else (100 * meters, "cm")
        label = f"{value:g}".replace(".", ",") + f" {unit}"
        context.save()
        context.select_font_face("Ubuntu Mono")
        context.set_font_size(13)
        label_width = context.text_extents(label).width
        left, baseline = 24, height - 26
        context.rectangle(left - 10, baseline - 24, max(pixels, label_width) + 20, 40)
        context.set_source_rgb(1, 1, 1)
        context.fill_preserve()
        context.set_source_rgb(0.59, 0.68, 0.64)
        context.set_line_width(1)
        context.stroke()
        context.set_source_rgb(0.09, 0.20, 0.20)
        context.move_to(left, baseline - 10)
        context.show_text(label)
        context.set_line_width(2)
        context.move_to(left, baseline - 3)
        context.line_to(left, baseline + 4)
        context.line_to(left + pixels, baseline + 4)
        context.line_to(left + pixels, baseline - 3)
        context.stroke()
        context.restore()

    @staticmethod
    def draw_pose_arrow(context, x, y, heading, length, thickness):
        context.save()
        context.translate(x, y)
        context.rotate(heading)
        context.set_source_rgb(0.15, 0.63, 1)
        context.set_line_width(thickness)
        context.move_to(0, 0)
        context.line_to(length, 0)
        context.line_to(length - 4 * thickness, -2.5 * thickness)
        context.move_to(length, 0)
        context.line_to(length - 4 * thickness, 2.5 * thickness)
        context.stroke()
        context.restore()

    def draw_scan(self, context, message, scale):
        if self.tf_buffer is None or not self.scan or monotonic() - self.scan[1] > 2:
            return
        scan, _ = self.scan
        try:
            transform = self.tf_buffer.lookup_transform(message.header.frame_id, scan.header.frame_id,
                                                        Time.from_msg(scan.header.stamp))
        except TransformException:
            try:
                transform = self.tf_buffer.lookup_transform(message.header.frame_id, scan.header.frame_id, Time())
            except TransformException:
                return
            if abs(stamp_ns(scan.header) - stamp_ns(transform.header)) > 400_000_000:
                return
        pose = transform.transform.translation
        yaw = orientation_yaw(transform.transform.rotation)
        values = np.asarray(scan.ranges)
        good = np.flatnonzero(np.isfinite(values) & (scan.range_min <= values) & (values <= scan.range_max))
        angles = scan.angle_min + good * scan.angle_increment + yaw
        coords = world_to_grid(message.info, pose.x + values[good] * np.cos(angles),
                               pose.y + values[good] * np.sin(angles))
        context.set_source_rgb(1, 0.55, 0.24)
        size = 2.5 / scale
        for x, y in zip(*coords):
            context.rectangle(x, y, size, size)
        context.fill()
        x, y = world_to_grid(message.info, pose.x, pose.y)
        context.save()
        context.translate(x, y)
        context.rotate(orientation_yaw(message.info.origin.orientation) - yaw)
        context.set_source_rgb(0.10, 0.68, 0.60)
        size = 9 / scale
        context.move_to(size, 0)
        context.line_to(-0.65 * size, -0.65 * size)
        context.line_to(-0.4 * size, 0)
        context.line_to(-0.65 * size, 0.65 * size)
        context.close_path()
        context.fill()
        context.restore()

    def draw_plan(self, context, message, scale):
        if self.amcl_pose and self.amcl_pose.header.frame_id == message.header.frame_id:
            pose = self.amcl_pose.pose.pose
            x, y = world_to_grid(message.info, pose.position.x, pose.position.y)
            yaw = orientation_yaw(message.info.origin.orientation) - orientation_yaw(pose.orientation)
            self.draw_pose_arrow(context, x, y, yaw, 19 / scale, 2 / scale)
        context.set_line_width(3.5 / scale)
        context.set_source_rgb(0.03, 0.65, 0.58)
        if self.plan_path:
            points = [world_to_grid(message.info, x, y) for x, y in self.plan_path]
            context.move_to(*points[0])
            for point in points[1:]:
                context.line_to(*point)
            context.stroke()
        for index, (x, y) in enumerate(self.plan_points):
            color = (0.03, 0.55, 0.5) if index == 0 else (0.95, 0.39, 0.20)
            context.set_source_rgb(*color)
            context.arc(*world_to_grid(message.info, x, y), 6 / scale, 0, math.tau)
            context.fill()

    def draw_cloud(self, context, width, height):
        if self.cloud is None:
            self.draw_placeholder(context, width, height, "Đang chờ bản đồ RGB-D")
            return
        _, points, colors, extent = self.cloud
        scale = 0.92 * min(width, height) / extent * self.map_zoom["map3d"]
        key = (id(points), width, height, self.cloud_rotation, scale, self.map_pan["map3d"])
        if getattr(self, "cloud_render_key", None) != key:
            pixels = cloud_pixels(points, colors, self.cloud_rotation, width, height, scale,
                                  self.map_pan["map3d"])
            self.cloud_surface = cairo.ImageSurface.create_for_data(pixels, cairo.FORMAT_ARGB32,
                                                                   width, height, pixels.strides[0])
            self.cloud_render_key = key
        context.set_source_surface(self.cloud_surface, 0, 0)
        context.paint()

    def draw_overlay(self, context, width, height, scale):
        observation = self.values.get(self.mode)
        if not observation or not self.fresh(self.mode, 0.5):
            return
        stamp = observation.get("stamp_ns")
        if not isinstance(stamp, int) or not -70_000_000 <= self.frame_stamp - stamp <= 410_000_000:
            return
        try:
            paths = preview_paths(self.mode, observation, width, height)
            context.rectangle(0, 0, width, height)
            context.clip()
            context.set_source_rgb(0.18, 0.89, 0.73)
            context.set_line_width(2 / scale)
            for path in paths:
                if len(path) > 1:
                    context.move_to(*path[0])
                    for point in path[1:]:
                        context.line_to(*point)
            context.stroke()
        except (IndexError, TypeError, ValueError):
            context.new_path()

    def drag_start(self, _, event):
        if event.button == 1 and self.pose_tool:
            point = self.map_point(event.x, event.y)
            if point is not None:
                self.pose_drag = (event.x, event.y, event.x, event.y, point)
            return True
        if self.mode in MAP_VIEWS and event.button == 1:
            self.map_drag = (event.x, event.y, event.x, event.y)
            return True
        if not (self.mode == "kcf" or self.line_calibrating) or not self.image_zone or event.button != 1:
            return False
        if self.line_calibrating:
            self.line_sample = self.frame
        self.drag = (event.x, event.y, event.x, event.y)
        return True

    def drag_move(self, _, event):
        if self.pose_drag:
            x, y, _, _, point = self.pose_drag
            self.pose_drag = (x, y, event.x, event.y, point)
            self.preview.queue_draw()
            return
        if self.map_drag:
            x, y, last_x, last_y = self.map_drag
            dx, dy = event.x - last_x, event.y - last_y
            if self.mode == "map3d":
                yaw, pitch = self.cloud_rotation
                self.cloud_rotation = (yaw + dx * 0.009, max(-1.4, min(1.4, pitch + dy * 0.009)))
            else:
                pan_x, pan_y = self.map_pan[self.mode]
                self.map_pan[self.mode] = pan_x + dx, pan_y + dy
            self.map_drag = x, y, event.x, event.y
            self.preview.queue_draw()
            return
        if self.drag:
            self.drag = (*self.drag[:2], event.x, event.y)
            self.preview.queue_draw()

    def drag_stop(self, _, event):
        if self.pose_drag:
            self.finish_pose(event.x, event.y)
            return
        if self.map_drag:
            x, y, _, _ = self.map_drag
            self.map_drag = None
            if self.mode == "plan" and math.hypot(event.x - x, event.y - y) < 6:
                self.pick_plan_point(event.x, event.y)
            return
        if event.button != 1:
            return
        if not self.drag or not self.image_zone:
            self.drag = None
            self.line_sample = None
            return
        x1, y1, _, _ = self.drag
        self.drag = None
        x, y, scale = self.image_zone
        frame = self.line_sample or self.frame
        self.line_sample = None
        w, h = frame.get_width(), frame.get_height()
        left = max(0, min(w, math.floor((min(x1, event.x) - x) / scale)))
        right = max(0, min(w, math.ceil((max(x1, event.x) - x) / scale)))
        top = max(0, min(h, math.floor((min(y1, event.y) - y) / scale)))
        bottom = max(0, min(h, math.ceil((max(y1, event.y) - y) / scale)))
        if right-left >= 8 and bottom-top >= 8:
            if self.line_calibrating:
                stride, channels = frame.get_rowstride(), frame.get_n_channels()
                pixels = np.ndarray((h, w, 3), dtype=np.uint8, buffer=frame.get_pixels(),
                                    strides=(stride, channels, 1))
                try:
                    self.save_line_profile(sample_hsv(pixels[top:bottom, left:right]))
                except ValueError as exc:
                    self.notice.set_text(str(exc))
            else:
                self.roi.publish(Int32MultiArray(data=[left, top, right-left, bottom-top]))
        elif self.line_calibrating:
            self.notice.set_text("Kéo để chọn một vùng lớn hơn trong vạch.")
        self.preview.queue_draw()

    def zoom_map(self, _, event):
        if event.direction == Gdk.ScrollDirection.SMOOTH:
            _, _, dy = event.get_scroll_deltas()
            amount = -dy
        elif event.direction in (Gdk.ScrollDirection.UP, Gdk.ScrollDirection.DOWN):
            amount = 1 if event.direction == Gdk.ScrollDirection.UP else -1
        else:
            return False
        self.zoom_view(1.17 ** amount)
        return True

    def zoom_view(self, factor):
        if self.mode not in MAP_VIEWS:
            self.zoom_camera(factor)
            return
        current = self.map_zoom[self.mode]
        self.map_zoom[self.mode] = max(.3, min(9.0, current * factor))
        self.preview.queue_draw()

    def zoom_camera(self, factor):
        self.camera_zoom = min(4.0, max(1.0, self.camera_zoom * factor))
        self.preview.queue_draw()

    def reset_map_view(self, _):
        if self.mode not in MAP_VIEWS:
            self.zoom_camera(1 / self.camera_zoom)
            return
        self.map_pan[self.mode] = (0., 0.)
        self.map_zoom[self.mode] = 1.0
        if self.mode == "map3d":
            self.cloud_rotation = (-0.38, 0.68)
        self.preview.queue_draw()

    def map_point(self, x, y):
        if not self.map_zone or self.mode not in self.grids:
            return None
        message, _ = self.grids[self.mode]
        origin_x, origin_y, scale = self.map_zone
        column = math.floor((x - origin_x) / scale)
        row = message.info.height - 1 - math.floor((y - origin_y) / scale)
        width, height = message.info.width, message.info.height
        if not (0 <= row < height and 0 <= column < width) or len(message.data) != width * height:
            return None
        if not 0 <= message.data[row * width + column] < 50:
            self.notice.set_text("Chọn một ô trống màu sáng trên bản đồ.")
            return None
        return grid_to_world(message.info, column + .5, height - row - .5)
