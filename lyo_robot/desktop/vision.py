"""Run the selected vision worker and retain the line-color calibration."""

import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import monotonic

from ..vision.color_line import valid_hsv
from . import AI_VIEWS
from .toolkit import Gtk


class VisionMixin:
    def create_qr_image(self, _):
        dialog = Gtk.Dialog(title="Tạo mã QR", transient_for=self, modal=True)
        dialog.add_button("Hủy", Gtk.ResponseType.CANCEL)
        dialog.add_button("Chọn nơi lưu", Gtk.ResponseType.OK)
        entry = Gtk.Entry(placeholder_text="Nội dung hoặc liên kết", activates_default=True)
        entry.get_accessible().set_name("Nội dung mã QR")
        box = dialog.get_content_area()
        box.set_border_width(12)
        box.add(entry)
        dialog.set_default_response(Gtk.ResponseType.OK)
        entry.show()
        response = dialog.run()
        text = entry.get_text()
        dialog.destroy()
        if response != Gtk.ResponseType.OK or not text.strip():
            return
        chooser = Gtk.FileChooserNative.new("Lưu mã QR", self, Gtk.FileChooserAction.SAVE, "Lưu PNG", "Hủy")
        chooser.set_current_name("lyo-qr.png")
        chooser.set_do_overwrite_confirmation(True)
        filename = chooser.get_filename() if chooser.run() == Gtk.ResponseType.ACCEPT else None
        chooser.destroy()
        if filename:
            command = self.runtime.command("qr-file", "make-qr", filename, "--", text,
                                           python=self.runtime.work / "x3-vision/advanced-venv/bin/python")
            self.background(command, 8, lambda ok, error: self.notice.set_text(
                "Đã lưu mã QR." if ok else f"Không tạo được mã QR. {error}"))

    def prepare_vision(self):
        self.line_profile = self.state / "line-hsv.json"
        try:
            saved_hsv = json.loads(self.line_profile.read_text())
            if valid_hsv(saved_hsv):
                self.runtime.line_hsv = saved_hsv
        except (OSError, ValueError):
            pass
        self.line_calibrating = False
        self.line_sample = None
        self.vision_enabled = True
        self.vision_target = None

    def select_vision(self):
        target = self.mode if self.vision_enabled and self.mode in AI_VIEWS and not self.closing else None
        if target != self.vision_target:
            self.vision_target = target
            self.runtime.errors.pop("vision", None)
        for key, (group, _, _) in tuple(self.runtime.jobs.items()):
            if group == "vision" and key != target:
                self.runtime.stop_job(key)

    def advance_vision(self):
        if (not self.vision_target or self.runtime.owned("vision") or "vision" in self.runtime.errors
                or monotonic() - self.started_at < 2):
            return
        if self.external("vision", set(self.node.get_node_names())):
            return
        key = self.vision_target
        self.values.pop(key, None)
        self.last.pop(key, None)
        self.runtime.start_job(key, "vision", self.runtime.specs("vision", self.map_path)[key])

    def toggle_line_calibration(self, _):
        self.line_calibrating = not self.line_calibrating
        self.line_sample = self.drag = None
        self.calibrate_line.set_label("Hủy chọn màu" if self.line_calibrating else "Chọn màu vạch")
        self.notice.set_text("Kéo một vùng nằm hoàn toàn trong vạch trên ảnh camera."
                             if self.line_calibrating else "")
        self.preview.queue_draw()

    def save_line_profile(self, hsv):
        try:
            if hsv is None:
                self.line_profile.unlink(missing_ok=True)
            else:
                with NamedTemporaryFile(mode="w", dir=self.state, delete=False) as output:
                    temporary = Path(output.name)
                    try:
                        json.dump(hsv, output)
                        output.flush()
                        os.replace(temporary, self.line_profile)
                    finally:
                        temporary.unlink(missing_ok=True)
        except OSError as exc:
            self.notice.set_text(f"Không lưu được màu vạch. {exc}")
            return
        self.runtime.line_hsv = hsv
        self.line_calibrating = False
        self.line_sample = self.drag = None
        self.calibrate_line.set_label("Chọn màu vạch")
        self.notice.set_text("Đã lưu màu vạch." if hsv else "Đã chọn lại màu vạch mặc định.")
        self.runtime.errors.pop("vision", None)
        self.runtime.stop_job("line")
        self.preview.queue_draw()
