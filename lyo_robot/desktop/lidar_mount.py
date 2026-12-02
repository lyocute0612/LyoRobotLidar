"""Edit the measured laser mount from the Pi connection panel."""

from math import degrees

from ..lidar import parse_laser_mount
from .toolkit import Gtk


class MountEditor:
    def __init__(self, parent):
        self.parent = parent
        self.revealer = Gtk.Revealer(transition_type=Gtk.RevealerTransitionType.SLIDE_DOWN)
        grid = Gtk.Grid(row_spacing=7, column_spacing=12)
        self.revealer.add(grid)
        help_text = Gtk.Label(label="Lấy tâm xe trên sàn làm mốc. Đo tới tâm mặt quét LiDAR.",
                              xalign=0, wrap=True, max_width_chars=39)
        grid.attach(help_text, 0, 0, 2, 1)
        self.fields = []
        for row, label_text in enumerate(("X · trước (+), sau (−), cm",
                                          "Y · trái (+), phải (−), cm",
                                          "Z · cao từ sàn, cm",
                                          "Góc 0° LiDAR · lệch trái (+), độ"), 1):
            label = Gtk.Label(label=label_text, xalign=0)
            field = Gtk.Entry(width_chars=8, max_length=18, input_purpose=Gtk.InputPurpose.NUMBER)
            field.get_accessible().set_name(label_text)
            field.connect("activate", self.save)
            self.fields.append(field)
            grid.attach(label, 0, row, 1, 1)
            grid.attach(field, 1, row, 1, 1)
        actions = Gtk.Box(spacing=8, halign=Gtk.Align.END)
        actions.add(parent.button("Hủy", lambda _: self.revealer.set_reveal_child(False)))
        actions.add(parent.button("Lưu vị trí", self.save, "suggested-action"))
        grid.attach(actions, 0, 5, 2, 1)
        self.message = Gtk.Label(xalign=0, wrap=True, max_width_chars=39)
        grid.attach(self.message, 0, 6, 2, 1)

    def open(self):
        if not self.revealer.get_reveal_child():
            mount = self.parent.runtime.laser_mount
            values = [value * 100 for value in mount[:3]] + [degrees(mount[3])] if mount else [None] * 4
            for field, value in zip(self.fields, values):
                field.set_text(f"{value:.8g}" if value is not None else "")
            self.message.set_text("")
            self.revealer.set_reveal_child(True)
        self.fields[0].grab_focus()

    def save(self, _):
        try:
            mount = parse_laser_mount(field.get_text() for field in self.fields)
        except ValueError:
            self.message.set_text("Nhập đủ bốn số. Z từ 0 trở lên và góc từ −180 đến 180 độ.")
            return
        error = self.parent.apply_laser_mount(mount)
        if error:
            self.message.set_text(error)
        else:
            self.revealer.set_reveal_child(False)
