"""GTK layout and visual state for the Lyo desktop."""

from . import AI_VIEWS, DESKTOP_NAME, DESKTOP_VIEWS
from .theme import STYLE
from .toolkit import Gdk, Gtk, Pango


PAGES = {
    "camera": ("Camera", "camera-photo-symbolic", ("camera",)),
    "map": ("Bản đồ", "find-location-symbolic", ("map2d", "map3d", "archive")),
    "vision": ("Nhận diện", "edit-find-symbolic", AI_VIEWS),
    "navigation": ("Điều hướng", "mark-location-symbolic", ("plan", "drive")),
}

GROUP_CONTROLS = {
    "mapping2d": ("Bắt đầu quét", "Dừng quét"),
    "mapping3d": ("Quét 3D", "Dừng 3D"),
    "vision": ("Bật nhận diện", "Dừng nhận diện"),
    "navigation": ("Chạy Nav2", "Dừng Nav2"),
    "llm": ("Bật Hỏi Lyo", "Dừng Hỏi Lyo"),
}

PAGE_TITLES = {
    "camera": "Camera Orbbec", "map2d": "Bản đồ 2D", "map3d": "Bản đồ 3D",
    "archive": "Bản đồ đã lưu", "plan": "Tính đường", "drive": "Camera và lái xe",
}

TOOL_TITLES = {
    "camera": "Thông số camera", "map2d": "Phiên quét 2D", "map3d": "Phiên quét 3D",
    "archive": "Tệp bản đồ", "plan": "Thiết lập Nav2", "drive": "Bảng lái",
}


def styled(widget, *classes):
    style = widget.get_style_context()
    for name in classes:
        style.add_class(name)
    return widget


def set_class(widget, name, active):
    style = widget.get_style_context()
    if active:
        style.add_class(name)
    else:
        style.remove_class(name)


class LayoutMixin:
    def button(self, title, action, style=None):
        button = Gtk.Button(label=title)
        button.connect("clicked", action)
        return styled(button, *(("lyo-action", style) if style else ("lyo-action",)))

    def build(self):
        self.set_name("lyo-window")
        self.get_accessible().set_name(DESKTOP_NAME)
        theme = Gtk.CssProvider()
        theme.load_from_data(STYLE)
        Gtk.StyleContext.add_provider_for_screen(self.get_screen(), theme, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        self.build_header()
        self.view_buttons = {}
        shell = Gtk.Box()
        self.add(shell)
        shell.pack_start(self.build_navigation(), False, False, 0)
        workspace = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12, margin=16)
        shell.pack_start(workspace, True, True, 0)
        self.page_title = styled(Gtk.Label(xalign=0, wrap=True), "lyo-title")
        workspace.pack_start(self.page_title, False, False, 0)
        stage = Gtk.Box(spacing=12)
        workspace.pack_start(stage, True, True, 0)
        canvas = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        stage.pack_start(canvas, True, True, 0)
        toolbar = Gtk.Box(spacing=8)
        toolbar.pack_start(self.build_mode_tabs(), False, False, 0)
        toolbar.pack_end(self.build_display_tools(), False, False, 0)
        canvas.pack_start(toolbar, False, False, 0)
        canvas.pack_start(self.build_viewer(), True, True, 0)
        self.result = self.feedback_label("lyo-muted")
        canvas.pack_start(self.result, False, False, 0)
        self.notice = self.feedback_label("lyo-notice")
        canvas.pack_start(self.notice, False, False, 0)

        self.make_group_controls()
        self.tool_panel = styled(Gtk.Stack(width_request=252, hexpand=False, vhomogeneous=False), "lyo-panel")
        self.tool_panel.add_named(self.build_task_panel(), "tasks")
        self.tool_panel.add_named(self.build_chat(), "chat")
        stage.pack_end(self.tool_panel, False, True, 0)

    def build_header(self):
        header = styled(Gtk.HeaderBar(title=DESKTOP_NAME, show_close_button=True), "lyo-top")
        brand = Gtk.Box(spacing=8)
        mark = styled(Gtk.Image.new_from_icon_name("find-location-symbolic", Gtk.IconSize.MENU), "lyo-mark")
        mark.set_valign(Gtk.Align.CENTER)
        brand.pack_start(mark, False, False, 0)
        title = f"{DESKTOP_NAME} · Giả lập" if self.runtime.simulation else DESKTOP_NAME
        brand.pack_start(styled(Gtk.Label(label=title), "lyo-brand"), False, False, 0)
        header.pack_start(brand)
        header.set_custom_title(Gtk.Box())
        header.pack_end(self.build_sensor_status())
        if not self.runtime.simulation:
            header.pack_end(self.button("Giả lập", self.open_simulation))
            header.pack_end(self.pi_link.button)
        else:
            header.pack_end(self.button("Bo MicroROS", lambda _: self.board_panel.open(self)))
        self.set_titlebar(header)
        self.set_title(title)

    def build_navigation(self):
        rail = styled(Gtk.Box(orientation=Gtk.Orientation.VERTICAL), "lyo-rail")
        links = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6, margin=8)
        links.set_size_request(132, -1)
        rail.pack_start(links, True, True, 0)
        self.page_buttons = {}
        self.page_errors = {}
        for page, (name, icon, modes) in PAGES.items():
            button = self.view_button(
                lambda key=page, default=modes[0]: self.vision_modes.get_active_id() if key == "vision" else default,
                "lyo-nav-item",
            )
            row = Gtk.Box(spacing=7)
            row.pack_start(Gtk.Image.new_from_icon_name(icon, Gtk.IconSize.MENU), False, False, 0)
            row.pack_start(Gtk.Label(label=name), False, False, 0)
            badge = styled(Gtk.Label(label="Lỗi"), "lyo-nav-error")
            badge.set_no_show_all(True)
            row.pack_end(badge, False, False, 0)
            button.add(row)
            button.get_accessible().set_name(name)
            links.pack_start(button, False, False, 0)
            self.page_buttons[page], self.page_errors[page] = button, badge
        links.pack_start(Gtk.Separator(), False, False, 4)
        self.chat_toggle = styled(Gtk.ToggleButton(label="Hỏi Lyo"), "lyo-chat-toggle")
        self.chat_toggle.connect("toggled", self.toggle_chat)
        links.pack_start(self.chat_toggle, False, False, 0)
        logs = self.button("Nhật ký", self.open_logs, "lyo-nav-item")
        for button, icon in ((self.chat_toggle, "help-browser-symbolic"), (logs, "text-x-generic-symbolic")):
            image = Gtk.Image.new_from_icon_name(icon, Gtk.IconSize.MENU)
            image.set_margin_end(6)
            button.set_image(image)
            button.set_always_show_image(True)
            button.get_child().set_halign(Gtk.Align.START)
        self.stop_all = self.button("Dừng tất cả", lambda _: self.stop_groups(), "destructive-action")
        links.pack_end(self.stop_all, False, False, 0)
        links.pack_end(logs, False, False, 0)
        return rail

    def view_button(self, mode, style, label=None):
        button = styled(Gtk.ToggleButton(), "lyo-action", style)
        if label is not None:
            button.set_label(label)

        def select(widget):
            if widget.get_active():
                self.change_view(mode())
            else:
                self.select_view_button(widget, True)

        self.view_buttons[button] = button.connect("toggled", select)
        return button

    def select_view_button(self, button, active):
        with button.handler_block(self.view_buttons[button]):
            button.set_active(active)

    def build_sensor_status(self):
        sensors = Gtk.Box(spacing=8, valign=Gtk.Align.CENTER)
        self.lidar_status = styled(Gtk.Label(), "lyo-sensor")
        self.orbbec_status = styled(Gtk.Label(), "lyo-sensor")
        self.update_sensor_status(self.lidar_status, "LiDAR", False)
        self.update_sensor_status(self.orbbec_status, "Orbbec", False)
        sensors.pack_start(self.lidar_status, False, False, 0)
        sensors.pack_start(self.orbbec_status, False, False, 0)
        if self.runtime.microros_odom:
            self.odom_status = styled(Gtk.Label(label="Odom · chờ bo"), "lyo-sensor", "waiting")
            sensors.pack_start(self.odom_status, False, False, 0)
        self.retry_lidar = self.button("Thử lại LiDAR", self.retry_inputs)
        self.retry_lidar.set_no_show_all(True)
        sensors.pack_start(self.retry_lidar, False, False, 0)
        return sensors

    def build_task_panel(self):
        controls = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12, margin=12)
        self.tool_title = styled(Gtk.Label(xalign=0, wrap=True), "lyo-panel-title")
        controls.pack_start(self.tool_title, False, False, 0)
        self.page_status = Gtk.Stack(hhomogeneous=False, vhomogeneous=False)
        self.page_status.add_named(Gtk.Box(), "empty")
        for group, (status, _) in self.rows.items():
            if group != "llm":
                self.page_status.add_named(status, group)
        controls.pack_start(self.page_status, False, False, 0)
        self.drive_panel = self.drive_controls()
        self.drive_panel.set_no_show_all(True)
        for child in self.drive_panel.get_children():
            child.show_all()
        controls.pack_start(self.drive_panel, False, False, 0)
        controls.pack_start(self.build_commands(), False, False, 0)
        self.camera_status = self.feedback_label("lyo-camera-tools")
        self.camera_status.set_max_width_chars(28)
        controls.pack_start(self.camera_status, False, False, 0)
        self.map_details = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        self.map_details.set_no_show_all(True)
        self.map_details.pack_start(Gtk.Separator(), False, False, 5)
        self.map_size = self.add_map_detail("Khung bản đồ")
        self.map_resolution = self.add_map_detail("Kích thước ô")
        self.map_details.pack_start(Gtk.Separator(), False, False, 4)
        for kind, label in (("free", "Vùng trống"), ("occupied", "Vật cản"), ("unknown", "Chưa quét")):
            row = Gtk.Box(spacing=8)
            swatch = styled(Gtk.Box(width_request=14, height_request=14, valign=Gtk.Align.CENTER),
                            "lyo-swatch", kind)
            row.pack_start(swatch, False, False, 0)
            row.pack_start(styled(Gtk.Label(label=label, xalign=0), "lyo-muted"), False, False, 0)
            self.map_details.pack_start(row, False, False, 0)
        for child in self.map_details.get_children():
            child.show_all()
        controls.pack_start(self.map_details, False, False, 0)
        scroll = Gtk.ScrolledWindow(hscrollbar_policy=Gtk.PolicyType.NEVER,
                                    vscrollbar_policy=Gtk.PolicyType.AUTOMATIC)
        scroll.add(controls)
        return scroll

    def add_map_detail(self, caption):
        row = Gtk.Box(spacing=8)
        row.pack_start(styled(Gtk.Label(label=caption, xalign=0), "lyo-muted"), False, False, 0)
        value = styled(Gtk.Label(xalign=1), "lyo-map-value")
        row.pack_end(value, True, True, 0)
        self.map_details.pack_start(row, False, False, 0)
        return value

    def update_map_details(self):
        grid = self.grids.get(self.mode)
        self.map_details.set_visible(grid is not None)
        if grid is None:
            return
        info = grid[0].info
        width = f"{info.width * info.resolution:.2f}".replace(".", ",")
        height = f"{info.height * info.resolution:.2f}".replace(".", ",")
        cell = f"{info.resolution * 100:g}".replace(".", ",")
        self.map_size.set_text(f"{width} × {height} m")
        self.map_resolution.set_text(f"{cell} cm")

    def make_group_controls(self):
        for group, (start, _) in GROUP_CONTROLS.items():
            status = styled(Gtk.Label(label="Đã dừng", xalign=0, wrap=True, max_width_chars=28), "lyo-page-status")
            status.set_line_wrap_mode(Pango.WrapMode.WORD_CHAR)
            button = self.button(start, lambda _, key=group: self.toggle(key), "suggested-action")
            self.rows[group] = (status, button)

    def build_mode_tabs(self):
        strip = Gtk.Stack(hhomogeneous=False, vhomogeneous=False)
        strip.add_named(Gtk.Box(), "camera")
        self.tabs = {}
        pages = {
            "map": (("map2d", "2D"), ("map3d", "3D"), ("archive", "Đã lưu")),
            "navigation": (("plan", "Tính đường"), ("drive", "Camera + lái")),
        }
        for page, entries in pages.items():
            group = styled(Gtk.Box(spacing=4), "lyo-tabs")
            for mode, label in entries:
                button = self.view_button(lambda key=mode: key, "lyo-tab", label)
                group.pack_start(button, False, False, 0)
                self.tabs[mode] = button
            strip.add_named(group, page)
        self.vision_modes = styled(Gtk.ComboBoxText(), "lyo-combo")
        self.vision_modes.get_accessible().set_name("Chế độ nhận diện")
        for mode in AI_VIEWS:
            self.vision_modes.append(mode, DESKTOP_VIEWS[mode])
        self.vision_modes.set_active_id("line")
        self.vision_modes.connect("changed", lambda combo: self.change_view(combo.get_active_id()))
        chooser = Gtk.Box()
        chooser.pack_start(self.vision_modes, False, False, 0)
        strip.add_named(chooser, "vision")
        self.mode_tabs = strip
        return strip

    def build_commands(self):
        actions = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=7)
        self.commands = []

        def command(widget, *modes):
            widget.set_no_show_all(True)
            actions.pack_start(widget, False, False, 0)
            self.commands.append((widget, modes))

        command(self.button("Lái xe với camera", lambda _: self.change_view("drive"), "suggested-action"), "camera")
        command(self.rows["mapping2d"][1], "map2d")
        command(self.button("Mở tệp bản đồ", self.open_saved_map, "suggested-action"), "archive")
        self.resume_recent = self.button("Mở phiên quét gần nhất", self.open_recent_scan)
        command(self.resume_recent, "map2d", "archive")
        self.save = self.button("Lưu bản đồ 2D", self.save_map)
        command(self.save, "map2d")
        self.plan_saved_map = self.button("Tính đường với bản đồ này", self.use_saved_map_for_planning,
                                          "suggested-action")
        self.plan_saved_map.set_tooltip_text("Dùng bản đồ đã lưu, kết thúc phiên quét và mở AMCL/Nav2 để tính đường.")
        command(self.plan_saved_map, "map2d", "archive")
        self.new_scan = self.button("Quét bản đồ mới", self.new_map)
        self.new_scan.set_tooltip_text("Lyo sao lưu phiên quét hiện tại trước khi quét mới.")
        command(self.new_scan, "map2d")
        self.resume_scan = self.button("Quét tiếp từ tệp", self.choose_resume_map)
        command(self.resume_scan, "map2d", "archive")

        self.assist_buttons = {}
        if self.drive_link:
            self.patrol_shape = styled(Gtk.ComboBoxText(), "lyo-combo")
            for shape, name in (("triangle", "Tam giác"), ("square", "Hình vuông"),
                                ("parallelogram", "Hình bình hành"), ("circle", "Vòng tròn")):
                self.patrol_shape.append(shape, name)
            self.patrol_shape.set_active_id("square")
            self.patrol_size = Gtk.SpinButton.new_with_range(.5, 2., .1)
            self.patrol_size.set_digits(1)
            self.patrol_size.set_value(.6)
            self.patrol_size.get_accessible().set_name("Cạnh hoặc đường kính tuần tra (m)")
            self.patrol_repeat = Gtk.CheckButton(label="Lặp vòng")
            for key, label, view in (("explore", "Tự khám phá", "map2d"),
                                     ("line", "Bám vạch", "line"),
                                     ("color", "Bám mục tiêu màu", "color"),
                                     ("kcf", "Bám vật thể đã chọn", "kcf"),
                                     ("lidar-follow", "Bám mục tiêu LiDAR", "drive"),
                                     ("lidar-avoid", "Tự tránh vật cản", "drive")):
                button = self.button(label, lambda _, mode=key: self.select_assist(mode))
                self.assist_buttons[key] = button, label
                command(button, view)
            dimension = Gtk.Box(spacing=8)
            dimension.pack_start(Gtk.Label(label="Kích thước (m)", xalign=0), True, True, 0)
            dimension.pack_end(self.patrol_size, False, False, 0)
            dimension.show_all()
            for setting in (self.patrol_shape, dimension, self.patrol_repeat):
                command(setting, "drive")
            patrol = self.button("Tuần tra theo hình", lambda _: self.select_assist("patrol"))
            self.assist_buttons["patrol"] = patrol, "Tuần tra theo hình"
            command(patrol, "drive")
        self.lidar_guard = styled(Gtk.Label(xalign=0, wrap=True, max_width_chars=28), "lyo-muted")
        command(self.lidar_guard, "drive")

        command(self.rows["mapping3d"][1], "map3d")
        self.open_3d = self.button("Định vị trên bản đồ đã lưu", self.choose_saved_3d)
        self.live_3d = self.button("Quay về quét 3D", self.use_live_3d)
        command(self.open_3d, "map3d")
        command(self.live_3d, "map3d")
        self.orb_scan = self.button("Quét ORB-SLAM2", self.toggle_orbslam)
        command(self.orb_scan, "map3d")

        command(self.rows["navigation"][1], "plan", "drive")
        if self.nav_drive_available:
            self.sim_go = self.button("Chạy tới đích giả lập" if self.runtime.simulation else "Chạy tới đích",
                                      self.run_sim_navigation)
            self.sim_go.set_sensitive(False)
            command(self.sim_go, "plan")
            self.waypoint_toggle = Gtk.ToggleButton(label="Chọn nhiều điểm")
            self.waypoint_toggle.connect("toggled", self.toggle_waypoints)
            command(self.waypoint_toggle, "plan")
        command(self.button("Chọn bản đồ Nav2", self.select_map), "plan")
        self.amcl_place = self.button("Đặt vị trí AMCL", self.select_amcl_pose)
        command(self.amcl_place, "plan")
        self.map_name = styled(Gtk.Label(label=self.map_path.name, xalign=0, ellipsize=3, max_width_chars=28),
                               "lyo-muted")
        self.map_name.set_tooltip_text(str(self.map_path))
        command(self.map_name, "plan")

        command(self.rows["vision"][1], *AI_VIEWS)
        command(self.button("Tạo mã QR", self.create_qr_image), "qr")
        self.calibrate_line = self.button("Chọn màu vạch", self.toggle_line_calibration)
        self.reset_line = self.button("Dùng màu mặc định", lambda _: self.save_line_profile(None))
        command(self.calibrate_line, "line")
        command(self.reset_line, "line")
        return actions

    def build_display_tools(self):
        self.display_tools = styled(Gtk.Box(spacing=4, valign=Gtk.Align.CENTER), "lyo-display-tools")
        self.display_tools.set_no_show_all(True)
        self.preview_rate = styled(Gtk.Label(xalign=0), "lyo-rate")
        self.preview_rate.set_no_show_all(True)
        self.display_tools.pack_start(self.preview_rate, False, False, 4)
        for label, name, factor in (("−", "Thu nhỏ khung xem", 0.8), ("+", "Phóng to khung xem", 1.25)):
            button = self.button(label, lambda _, ratio=factor: self.zoom_view(ratio))
            button.set_tooltip_text(name)
            button.get_accessible().set_name(name)
            self.display_tools.pack_start(button, False, False, 0)
            button.show()
        reset = self.button("Căn lại", self.reset_map_view)
        self.display_tools.pack_start(reset, False, False, 0)
        reset.show()
        return self.display_tools

    def build_viewer(self):
        self.preview = Gtk.DrawingArea(height_request=225, vexpand=True)
        self.preview.get_accessible().set_name("Khung xem camera và bản đồ")
        self.preview.add_events(Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON_RELEASE_MASK
                                | Gdk.EventMask.BUTTON1_MOTION_MASK | Gdk.EventMask.SCROLL_MASK
                                | Gdk.EventMask.SMOOTH_SCROLL_MASK)
        for signal, handler in (("draw", self.draw_preview), ("button-press-event", self.drag_start),
                                ("button-release-event", self.drag_stop), ("motion-notify-event", self.drag_move),
                                ("scroll-event", self.zoom_map)):
            self.preview.connect(signal, handler)
        self.viewer = styled(Gtk.Stack(vexpand=True), "lyo-viewer")
        self.viewer.add_named(self.preview, "visual")
        return self.viewer

    def build_chat(self):
        panel = styled(Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10, margin=12), "lyo-chat")
        title = Gtk.Box(spacing=8)
        title.pack_start(styled(Gtk.Label(label="Hỏi Lyo", xalign=0), "lyo-panel-title"), True, True, 0)
        close = self.button("Đóng", lambda _: self.chat_toggle.set_active(False))
        close.get_accessible().set_name("Đóng bảng Hỏi Lyo")
        title.pack_end(close, False, False, 0)
        panel.pack_start(title, False, False, 0)
        status, control = self.rows["llm"]
        panel.pack_start(status, False, False, 0)
        control.set_halign(Gtk.Align.START)
        panel.pack_start(control, False, False, 0)
        scroll = Gtk.ScrolledWindow(vexpand=True, min_content_height=90)
        self.answer = Gtk.TextView(editable=False, wrap_mode=Gtk.WrapMode.WORD_CHAR,
                                   left_margin=10, right_margin=10, top_margin=8)
        self.answer.get_accessible().set_name("Trả lời của Lyo")
        self.answer.get_buffer().set_text("Ví dụ câu hỏi\n“LiDAR đo được gì phía trước?”")
        scroll.add(self.answer)
        panel.pack_start(scroll, True, True, 0)
        prompt = styled(Gtk.Label(label="Câu hỏi cho Lyo", xalign=0), "lyo-muted")
        self.question = Gtk.Entry(width_chars=15, hexpand=True)
        self.question.get_accessible().set_name("Câu hỏi cho Lyo")
        prompt.set_mnemonic_widget(self.question)
        self.question.connect("activate", self.ask)
        panel.pack_start(prompt, False, False, 0)
        panel.pack_start(self.question, False, False, 0)
        self.ask_button = self.button("Gửi câu hỏi", self.ask, "suggested-action")
        self.ask_button.set_halign(Gtk.Align.END)
        panel.pack_start(self.ask_button, False, False, 0)
        self.connect("key-press-event", self.dismiss_chat)
        return panel

    def toggle_chat(self, toggle):
        visible = toggle.get_active()
        if visible:
            self.stop_manual_drive()
        self.tool_panel.set_visible_child_name("chat" if visible else "tasks")
        if visible:
            self.question.grab_focus()
        else:
            toggle.grab_focus()

    def dismiss_chat(self, _, event):
        if event.keyval == Gdk.KEY_Escape and self.chat_toggle.get_active():
            self.chat_toggle.set_active(False)
            return True
        return False

    def feedback_label(self, style):
        label = styled(Gtk.Label(xalign=0, wrap=True, selectable=True), style)
        label.set_line_wrap_mode(Pango.WrapMode.WORD_CHAR)
        label.set_no_show_all(True)
        label.connect("notify::label", lambda widget, _: widget.set_visible(bool(widget.get_text())))
        return label

    def update_view_layout(self):
        mode = self.mode
        page = next(key for key, (_, _, modes) in PAGES.items() if mode in modes)
        self.page_title.set_text(PAGE_TITLES.get(mode, "Nhận diện"))
        self.tool_title.set_text(TOOL_TITLES.get(mode, "Chế độ nhận diện"))
        groups = {"map2d": "mapping2d", "map3d": "mapping3d", "plan": "navigation"}
        self.page_status.set_visible_child_name("vision" if page == "vision" else groups.get(mode, "empty"))
        self.mode_tabs.set_visible_child_name(page)
        for key, button in self.page_buttons.items():
            self.select_view_button(button, key == page)
        for key, button in self.tabs.items():
            self.select_view_button(button, key == mode)
        self.viewer.set_visible_child_name("visual")
        self.drive_panel.set_visible(mode == "drive")
        self.tool_panel.set_size_request(374 if mode == "drive" else 252, -1)
        self.display_tools.set_visible(True)
        self.update_visible_commands()

    def update_visible_commands(self):
        for widget, modes in self.commands:
            available = widget is not self.resume_recent or bool(self.checkpoint_map)
            if widget is self.plan_saved_map:
                path = self.saved_navigation_map()
                available = path is not None and path.is_file()
                if available:
                    widget.set_tooltip_text(f"Dùng {path.name}, kết thúc phiên quét và mở AMCL/Nav2. Xe chưa chạy.")
            widget.set_visible(available and self.mode in modes)
        self.preview_rate.set_visible(bool(self.preview_rate.get_text()))
        self.update_map_details()

    def update_sensor_status(self, item, name, ready):
        waiting = "chờ giả lập" if self.runtime.simulation else "chờ Pi"
        item.set_text(f"{name} · {'có dữ liệu' if ready else waiting}")
        set_class(item, "online", ready)
        set_class(item, "waiting", not ready)
