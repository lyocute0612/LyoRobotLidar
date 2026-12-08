"""Check the Pi's network address and ROS data without remote login."""

import json
import os
import subprocess
from pathlib import Path
from ipaddress import IPv4Address
from threading import Thread
from time import monotonic

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

from ..microros_odometry import NODE_NAME as MICROROS_ODOM_NODE
from ..drive import drive_topic
from ..connection import ConnectionRetry
from ..ros_runtime import stamp_ns
from .lidar_mount import MountEditor
from .toolkit import Gtk, GLib

DEMO_LINKS = {"10.42.51.1": "10.42.51.2", "192.168.77.1": "192.168.77.2"}
PRE_DEMO_WIFI = "LYO_PRE_DEMO_WIFI"


def pi_addresses(assigned):
    configured = os.environ.get("LYO_PI_HOST", "").strip()
    candidates = [peer for own, peer in DEMO_LINKS.items() if own in assigned]
    return list(dict.fromkeys(candidate for candidate in (*candidates, configured, "raspi.local") if candidate))


def ipv4_addresses():
    try:
        result = subprocess.run(["ip", "-j", "-4", "address", "show", "up"], capture_output=True,
                                check=True, timeout=1.5, text=True)
        return {info["local"] for link in json.loads(result.stdout)
                for info in link.get("addr_info", ()) if "local" in info}
    except (OSError, ValueError, subprocess.SubprocessError):
        return set()


def find_pi(assigned):
    for host in pi_addresses(assigned):
        try:
            resolved = subprocess.run(["getent", "ahostsv4", host], capture_output=True,
                                      timeout=1.2, check=True, text=True)
            address = str(IPv4Address(resolved.stdout.split(maxsplit=1)[0]))
            ping = subprocess.run(["ping", "-n", "-c", "1", "-W", "1", "--", address],
                                  capture_output=True, timeout=1.3)
            if ping.returncode == 0:
                return address
        except (IndexError, ValueError, OSError, subprocess.SubprocessError):
            continue
    return None


def wifi_profiles():
    try:
        result = subprocess.run(["nmcli", "-t", "-e", "no", "-f", "TYPE,NAME,DEVICE", "connection", "show"],
                                capture_output=True, check=True, timeout=1.5, text=True)
    except (OSError, subprocess.SubprocessError):
        return False, None
    available, active = False, None
    for line in result.stdout.splitlines():
        if not line.startswith("802-11-wireless:"):
            continue
        name, device = line.removeprefix("802-11-wireless:").rsplit(":", 1)
        if name == "Lyo-Demo":
            available = True
        elif device and device != "--":
            active = name
    return available, active


class PiLink:
    def __init__(self, parent):
        self.parent = parent
        self.result = None
        self.deadline = 0.
        self.hotspot_on = False
        self.active_wifi = None
        self.switching = False
        self.drive_requested = False
        self.drive_error = None
        self.drive_retry = ConnectionRetry(3.)
        self.odom_retry = ConnectionRetry(3.)
        self.next_network_check = 0.
        self.checking_network = False
        self.clock_age = None
        self.clock_at = -100.
        if parent.runtime.microros_odom:
            parent.node.create_subscription(Odometry, '/odom_raw', self.observe_clock,
                                            qos_profile_sensor_data)
        self.button = parent.button("Kết nối Pi 5", self.connect)
        self.button.set_tooltip_text("Kết nối Pi 5, cảm biến và đầu nối lái MicroROS")
        self.panel = Gtk.Popover.new(self.button)
        self.panel.set_position(Gtk.PositionType.BOTTOM)
        content = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8, margin=16, width_request=325)
        self.headline = Gtk.Label(xalign=0, wrap=True)
        self.headline.get_style_context().add_class("lyo-panel-title")
        content.pack_start(self.headline, False, False, 0)
        self.rows = Gtk.Label(xalign=0, wrap=True, max_width_chars=40)
        content.pack_start(self.rows, False, False, 0)
        self.hint = Gtk.Label(xalign=0, wrap=True, max_width_chars=40)
        content.pack_start(self.hint, False, False, 0)
        self.mount_editor = MountEditor(parent) if parent.runtime.microros_odom else None
        if self.mount_editor:
            content.pack_start(parent.button("Vị trí LiDAR", lambda _: self.mount_editor.open()), False, False, 0)
            content.pack_start(self.mount_editor.revealer, False, False, 0)
        self.hotspot = parent.button("Bật mạng Lyo-Demo", self.switch_network)
        self.hotspot.set_no_show_all(True)
        content.pack_start(self.hotspot, False, False, 4)
        self.hotspot_note = Gtk.Label(xalign=0, wrap=True, max_width_chars=40)
        self.hotspot_note.set_no_show_all(True)
        content.pack_start(self.hotspot_note, False, False, 0)
        self.panel.add(content)

    def open_mount_editor(self):
        self.connect(None)
        self.mount_editor.open()

    def observe_clock(self, message):
        if stamp_ns(message.header) > 0:
            self.clock_age = (self.parent.node.get_clock().now().nanoseconds - stamp_ns(message.header)) / 1e9
            self.clock_at = monotonic()

    def pause(self):
        self.drive_retry.pause()
        self.odom_retry.pause()
        self.drive_requested = False
        self.drive_error = None
        self.parent.runtime.stop('drive-connector')
        self.parent.runtime.stop('board-odom')

    def connect(self, _, show=True):
        self.drive_retry.request()
        self.odom_retry.request()
        self.drive_error = None
        self.check_network()
        self.refresh()
        if show:
            self.panel.show_all()
            self.panel.popup()
        return False

    def check_network(self):
        if self.checking_network or self.parent.closing:
            return
        self.checking_network = True
        self.next_network_check = monotonic() + 8.
        self.result = None
        self.deadline = monotonic() + 6.
        self.drive_requested = bool(self.parent.runtime.microros_odom and self.parent.drive_link
                                    and self.parent.drive_link.mode == "microros")
        if self.drive_requested:
            self.parent.runtime.errors.pop("drive-connector", None)
        deadline = self.deadline

        def check():
            try:
                # Only starts an installed, unprivileged, read-only clock server.
                service = Path.home() / '.config/systemd/user/lyo-clock.service'
                if service.is_file():
                    subprocess.run(['systemctl', '--user', 'start', 'lyo-clock.service'],
                                   capture_output=True, timeout=3)
                assigned = ipv4_addresses()
                available, active_wifi = wifi_profiles()
                active = "10.42.51.1" in assigned
                address = find_pi(assigned)
                GLib.idle_add(self.receive, deadline, address, available, active, active_wifi)
            except (OSError, subprocess.SubprocessError):
                pass
            finally:
                GLib.idle_add(self.finish_network_check)

        Thread(target=check, daemon=True).start()

    def finish_network_check(self):
        self.checking_network = False
        return False

    def receive(self, deadline, address, demo_available, active, active_wifi):
        if deadline == self.deadline and not self.parent.closing:
            self.result = address
            self.hotspot_on = active
            self.active_wifi = active_wifi
            self.hotspot.set_visible(demo_available)
            self.hotspot_note.set_visible(demo_available)
            self.hotspot.set_label("Tắt mạng Lyo-Demo" if active else "Bật mạng Lyo-Demo")
            self.hotspot_note.set_text("Bật Pi sau khi mạng Lyo-Demo sẵn sàng." if active else
                                       "Bật mạng riêng sẽ ngắt Wi‑Fi hiện tại của Ubuntu.")
            self.refresh()
        return False

    def switch_network(self, _):
        if self.switching:
            return
        if self.parent.drive_link and self.parent.drive_link.lease:
            self.hotspot_note.set_text("Bấm Dừng để khóa lái trước khi đổi mạng.")
            return
        if self.parent.new_map_phase or any(job[0] not in ("board-odom", "drive-connector")
                                            for job in self.parent.runtime.jobs.values()):
            self.hotspot_note.set_text("Dừng phiên đang chạy trong Lyo trước khi đổi mạng.")
            return
        self.switching = True
        self.hotspot.set_sensitive(False)
        self.hotspot_note.set_text("Đang đổi mạng…")
        previous_wifi = os.environ.get(PRE_DEMO_WIFI)
        if self.hotspot_on and previous_wifi:
            action, profile = "up", previous_wifi
        elif self.hotspot_on:
            action, profile = "down", "Lyo-Demo"
        else:
            action, profile = "up", "Lyo-Demo"

        def finished(ok, info):
            self.switching = False
            self.hotspot.set_sensitive(True)
            if ok:
                if self.hotspot_on:
                    os.environ.pop(PRE_DEMO_WIFI, None)
                elif self.active_wifi:
                    os.environ[PRE_DEMO_WIFI] = self.active_wifi
                self.parent.reopen_for_network()
            else:
                self.hotspot_note.set_text("Chưa đổi được mạng Lyo-Demo. Kiểm tra Wi‑Fi rồi thử lại.")
                self.hotspot_note.set_tooltip_text(info)

        self.parent.background(["nmcli", "--wait", "20", "connection", action, "id", profile], 23, finished)

    def refresh(self):
        if self.parent.closing:
            return
        lidar = self.parent.fresh("lidar")
        camera = self.parent.fresh("camera") or self.parent.fresh("camera_preview")
        odometry = self.parent.fresh("odom")
        link = self.parent.drive_link
        runtime = self.parent.runtime
        now = monotonic()
        clock_wait = (now - self.clock_at < 2. and self.clock_age is not None
                      and not -.25 <= self.clock_age <= .4)
        if self.drive_retry.enabled and not self.switching and not (link and link.lease):
            if now >= self.next_network_check:
                self.check_network()
            if (runtime.microros_odom and not runtime.owned('board-odom')
                    and not self.parent.node.count_publishers('/odom')
                    and self.odom_retry.due(now, busy=runtime.stopping('board-odom'))):
                runtime.start('board-odom', None)
        drive_text = "chưa bật"
        if link and link.mode == "microros":
            if link.connected(now):
                self.drive_error = None
                drive_text = "đang sử dụng" if link.lease else "sẵn sàng · bật Cho phép lái để chạy"
                self.drive_requested = False
            elif self.drive_retry.enabled:
                if self.drive_retry.due(now, busy=(runtime.owned('drive-connector')
                                                  or runtime.stopping('drive-connector'))):
                    existing = self.parent.node.count_publishers(drive_topic("microros", "status"))
                    if not existing and odometry:
                        if self.parent.node.count_publishers("/cmd_vel"):
                            self.drive_error = "Có đầu phát lệnh lái khác. Dừng đầu phát đó rồi kết nối lại."
                        elif not runtime.start("drive-connector", None):
                            self.drive_error = runtime.errors.get("drive-connector", "Không mở được đầu nối lái.")
                        else:
                            self.drive_error = None
                drive_text = "đang chờ · tự kết nối khi bo sẵn sàng"
                if clock_wait:
                    drive_text = "đợi đồng bộ giờ với Ubuntu"
            if self.drive_error:
                drive_text = self.drive_error
            elif not link.connected(now) and not self.drive_retry.enabled:
                drive_text = "đã tạm dừng · bấm Kết nối Pi 5 để nối lại"
        sources = self.parent.node.get_publishers_info_by_topic("/odom")
        configured = "MicroROS" if self.parent.runtime.microros_odom else "RF2O trên Ubuntu"
        if len(sources) > 1:
            odom_text = "trùng nguồn · kiểm tra cài đặt"
        elif sources:
            source = {MICROROS_ODOM_NODE: "bo MicroROS", "CLaserOdometry2DNode": "RF2O trên Ubuntu"}.get(
                sources[0].node_name, "nguồn ROS khác")
            odom_text = f"{source} · {'có dữ liệu' if odometry else 'đang chờ'}"
        else:
            odom_text = f"{configured} · đang chờ"
        lidar_text = "có điểm đo" if lidar else (
            "không có điểm đo" if self.parent.fresh("lidar_empty") else "đang chờ")
        self.rows.set_text(f"LiDAR · {lidar_text}\n"
                           f"Orbbec · {'có hình' if camera else 'đang chờ'}\n"
                           f"Odometry · {odom_text}\n"
                           f"Lái MicroROS · {drive_text}")
        if clock_wait:
            self.rows.set_text(self.rows.get_text() + f"\nGiờ cảm biến · lệch {self.clock_age:+.2f} giây, đang chờ đồng bộ")
        if self.result or odometry:
            self.headline.set_text(f"Pi 5 phản hồi mạng · {self.result}" if self.result
                                   else "Đã nhận odometry từ Pi 5")
            waiting = not (lidar and camera and odometry) or len(sources) != 1
            self.hint.set_text("Lyo sẽ tự nối lại khi Pi sẵn sàng. Kiểm tra hai máy cùng mạng." if waiting else "")
        elif monotonic() < self.deadline:
            self.headline.set_text("Đang tìm Pi 5…")
            self.hint.set_text("")
        else:
            self.headline.set_text("Chưa xác nhận Pi 5 trên mạng")
            self.hint.set_text("Kiểm tra nguồn Pi và mạng Lyo-Demo hoặc dây LAN, rồi bấm lại.")
