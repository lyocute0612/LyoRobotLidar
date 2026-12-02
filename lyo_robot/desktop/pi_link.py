"""Check the Pi's network address and ROS data without remote login."""

import json
import os
import socket
import subprocess
from threading import Thread
from time import monotonic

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
            # Check port reachability without a login or an SSH command.
            with socket.create_connection((host, 22), timeout=.8) as connection:
                return connection.getpeername()[0]
        except OSError:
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
        self.button = parent.button("Kết nối Pi 5", self.connect)
        self.button.set_tooltip_text("Kiểm tra mạng, LiDAR, camera và odometry của Pi 5")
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
        self.hotspot = parent.button("Bật mạng Lyo-Demo", self.switch_network)
        self.hotspot.set_no_show_all(True)
        content.pack_start(self.hotspot, False, False, 4)
        self.hotspot_note = Gtk.Label(xalign=0, wrap=True, max_width_chars=40)
        self.hotspot_note.set_no_show_all(True)
        content.pack_start(self.hotspot_note, False, False, 0)
        self.panel.add(content)

    def connect(self, _):
        self.result = None
        self.deadline = monotonic() + 6.
        self.refresh()
        self.panel.show_all()
        self.panel.popup()
        deadline = self.deadline

        def check():
            assigned = ipv4_addresses()
            available, active_wifi = wifi_profiles()
            active = "10.42.51.1" in assigned
            GLib.idle_add(self.receive, deadline, None, available, active, active_wifi)
            address = find_pi(assigned)
            if address:
                GLib.idle_add(self.receive, deadline, address, available, active, active_wifi)

        Thread(target=check, daemon=True).start()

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
        if self.parent.new_map_phase or any(job[0] != "board-odom" for job in self.parent.runtime.jobs.values()):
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
        lidar = self.parent.fresh("lidar")
        camera = self.parent.fresh("camera")
        odometry = self.parent.fresh("odom")
        lidar_text = "có điểm đo" if lidar else (
            "không có điểm đo" if self.parent.fresh("lidar_empty") else "đang chờ")
        self.rows.set_text(f"LiDAR · {lidar_text}\n"
                           f"Orbbec · {'có hình' if camera else 'đang chờ'}\n"
                           f"Odometry · {'có dữ liệu' if odometry else 'đang chờ'}")
        if lidar or camera or odometry:
            self.headline.set_text("Đã nhận dữ liệu từ Pi 5")
            self.hint.set_text(f"Địa chỉ Pi 5 · {self.result}" if self.result else "ROS đang truyền dữ liệu qua mạng.")
        elif self.result:
            self.headline.set_text("Đã thấy Pi 5 trên mạng")
            self.hint.set_text(f"Địa chỉ {self.result} · đang chờ ROS.")
        elif monotonic() < self.deadline:
            self.headline.set_text("Đang tìm Pi 5…")
            self.hint.set_text("Đang kiểm tra mạng và dữ liệu cảm biến.")
        else:
            self.headline.set_text("Chưa thấy Pi 5")
            self.hint.set_text("Kiểm tra nguồn Pi và mạng Lyo-Demo hoặc dây LAN, rồi bấm lại.")
