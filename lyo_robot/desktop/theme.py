"""GTK theme and occupancy colors for the Lyo desktop."""

MAP_PALETTE = {
    "free": (255, 253, 246),
    "occupied": (35, 57, 54),
    "unknown": (173, 189, 181),
}

_MAP_COLORS = "\n".join(
    f"@define-color map_{kind} #{r:02x}{g:02x}{b:02x};"
    for kind, (r, g, b) in MAP_PALETTE.items()
)

STYLE = (_MAP_COLORS + """
@define-color ink #173332;
@define-color muted #4c6662;
@define-color paper #ffffff;
@define-color workspace #f5f8f6;
@define-color rail #edf4ef;
@define-color line #cddbd4;
@define-color mint #d9efe5;
@define-color teal #0f766e;
@define-color teal_dark #095a54;
@define-color red #992e3e;
@define-color red_surface #fcebee;

#lyo-window {
    background: @workspace;
    color: @ink;
    font-family: Ubuntu, "DejaVu Sans", sans-serif;
    font-size: 14px;
}
#lyo-window label { text-shadow: none; }

#lyo-window headerbar.lyo-top {
    background: @paper;
    color: @ink;
    border-bottom: 1px solid @line;
    box-shadow: none;
    padding: 7px 14px;
}
#lyo-window headerbar.lyo-top button.titlebutton { color: @muted; text-shadow: none; }
#lyo-window .lyo-brand { font-size: 17px; font-weight: 700; }
#lyo-window .lyo-mark {
    background: @teal;
    color: @paper;
    border-radius: 9px;
    padding: 8px;
}

#lyo-window .lyo-rail { background: @rail; border-right: 1px solid @line; }
#lyo-window .lyo-rail separator, #lyo-window .lyo-panel separator { background: @line; }
#lyo-window .lyo-nav-error { color: @red; font-size: 12px; font-weight: 700; }
#lyo-window .lyo-title { font-size: 29px; font-weight: 700; }
#lyo-window .lyo-panel-title { font-size: 19px; font-weight: 700; }
#lyo-window .lyo-muted, #lyo-window .lyo-rate { color: @muted; }
#lyo-window .lyo-page-status, #lyo-window .lyo-camera-tools {
    background: @rail;
    color: @muted;
    border: 1px solid @line;
    border-radius: 7px;
    padding: 8px 10px;
}
#lyo-window .lyo-page-status.problem {
    background: @red_surface;
    border-color: #e8b6bf;
    color: @red;
}
#lyo-window .lyo-notice {
    background: #e2f2ee;
    border: 1px solid #bddacf;
    border-radius: 7px;
    color: @ink;
    padding: 8px 12px;
}
#lyo-window .lyo-action, #lyo-window .lyo-chat-toggle, #lyo-window .lyo-combo button {
    background: @paper;
    color: @ink;
    border: 1px solid #bacdc3;
    border-radius: 7px;
    min-height: 24px;
    padding: 5px 10px;
    box-shadow: none;
    text-shadow: none;
}
#lyo-window .lyo-action:hover, #lyo-window .lyo-chat-toggle:hover, #lyo-window .lyo-combo button:hover {
    background: @rail;
    border-color: #8eaba0;
}
#lyo-window .lyo-action:active, #lyo-window .lyo-chat-toggle:active,
#lyo-window .lyo-combo button:active { background: @mint; }
#lyo-window .lyo-action:focus, #lyo-window .lyo-chat-toggle:focus,
#lyo-window .lyo-combo button:focus, #lyo-window .lyo-chat entry:focus {
    outline-style: solid;
    outline-width: 2px;
    outline-color: @teal_dark;
    outline-offset: 2px;
}
#lyo-window .lyo-action.suggested-action {
    background: @teal;
    border-color: @teal;
    color: @paper;
    font-weight: 700;
    min-height: 29px;
}
#lyo-window .lyo-action.suggested-action:hover,
#lyo-window .lyo-action.suggested-action:active {
    background: @teal_dark;
    border-color: @teal_dark;
}
#lyo-window .lyo-action.destructive-action {
    background: @paper;
    border-color: #d3a6ae;
    color: @red;
}
#lyo-window .lyo-action.destructive-action:hover,
#lyo-window .lyo-action.destructive-action:active { background: @red_surface; }
#lyo-window .lyo-action:disabled {
    background: #f2f6f3;
    border-color: #d8e2dc;
    color: #5c726b;
}
#lyo-window .lyo-nav-item, #lyo-window .lyo-tab, #lyo-window .lyo-chat-toggle {
    background: transparent;
    border-color: transparent;
}
#lyo-window .lyo-nav-item, #lyo-window .lyo-chat-toggle { min-height: 30px; }
#lyo-window .lyo-nav-item:hover, #lyo-window .lyo-chat-toggle:hover { background: @paper; }
#lyo-window .lyo-nav-item:checked, #lyo-window .lyo-tab:checked, #lyo-window .lyo-chat-toggle:checked {
    background: @mint;
    border-color: #8dbfb0;
    color: #134e49;
    font-weight: 700;
}
#lyo-window .lyo-tabs {
    background: @rail;
    border: 1px solid @line;
    border-radius: 9px;
    padding: 3px;
}
#lyo-window .lyo-tab { min-height: 22px; }
#lyo-window .lyo-display-tools .lyo-action { min-width: 14px; }
#lyo-window .lyo-rate, #lyo-window .lyo-map-value { font-feature-settings: "tnum"; }

#lyo-window .lyo-viewer, #lyo-window .lyo-panel {
    background: @paper;
    border: 1px solid @line;
    border-radius: 9px;
}
#lyo-window .lyo-panel viewport { background: transparent; }
#lyo-window .lyo-map-value { font-weight: 700; color: @ink; }
#lyo-window .lyo-swatch { border: 1px solid #687f77; border-radius: 3px; }
#lyo-window .lyo-swatch.free { background: @map_free; }
#lyo-window .lyo-swatch.occupied { background: @map_occupied; }
#lyo-window .lyo-swatch.unknown { background: @map_unknown; }

#lyo-window .lyo-sensor {
    padding: 4px 9px;
    border: 1px solid @line;
    border-radius: 6px;
    color: @muted;
}
#lyo-window .lyo-sensor.online { background: #e3f3e9; color: #205b40; }
#lyo-window .lyo-sensor.waiting { background: #fbf3e6; color: #795020; border-color: #e6d5bd; }

#lyo-window .lyo-chat textview, #lyo-window .lyo-chat textview text { background: @workspace; color: @ink; }
#lyo-window .lyo-chat entry {
    background: @paper;
    color: @ink;
    border: 1px solid #bacdc3;
    min-height: 32px;
    box-shadow: none;
    border-radius: 7px;
}
""").encode()
