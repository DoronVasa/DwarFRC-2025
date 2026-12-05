"""
The robot's state values, all of them reachable.

One flat grid outgrew the window once the scoring end arrived, and the
bottom rows fell off the screen. So the values are grouped into tabs by
what they are about, each tab scrolls if it still does not fit, and the
three things that must never be out of sight - the robot's state, the
routine running, and an elevator fault - sit in a header above the tabs.

A key may appear on more than one tab; every copy is updated.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QGridLayout, QGroupBox, QLabel, QScrollArea, QTabWidget, QVBoxLayout,
    QWidget
)

HEADER = ("robot_state", "routine", "elevator_fault")

TABS = (
    ("Robot", (
        "status_led", "activity", "enabled", "failsafe", "link_ok", "at_pose",
        "elevator_homed", "gripper_override", "intake_mode", "cradle_flag",
        "field_oriented", "battery_v", "mcp_ok", "ina_ok", "mag_ok",
        "corals_accepted", "actions_held",
    )),
    ("Scoring", (
        "at_pose", "elevator_homed", "elevator_mode", "elevator_pos",
        "elevator_target", "elevator_speed", "elevator_current",
        "elevator_skipped", "ina_ok", "ina_clipped", "ina_error",
        "arm_angle", "arm_target", "gripper_duty", "gripper_override",
    )),
    ("Coral path", (
        "intake_mode", "intake_duty", "cradle_flag", "cradle_drop",
        "cradle_dark", "cradle_count", "cradle_raw", "cradle_ambient",
        "cradle_line",
    )),
    ("Drive", (
        "field_oriented", "field_frame_active", "field_forward_deg",
        "heading_rel_deg", "mag_ok", "mag_field", "speed_match",
        "wheel_duty", "drive",
    )),
    ("System", (
        "link_ok", "wifi", "wifi_rssi", "wifi_clients", "battery_v", "loop_hz", "ctl_seq",
        "ctl_age_ms", "loop_overruns", "free_mem", "wdt_trips", "mcp_ok",
        "mcp_errors", "commands_running", "actions_held", "rx",
    )),
)

# Booleans where TRUE is the bad case (red) or not a fault at all (amber).
_TRUE_IS_BAD = ("failsafe", "cradle_dark", "ina_clipped")
_AMBER_WHEN_TRUE = ("cradle_flag", "speed_match", "gripper_override")


def button_label(name):
    """'dpad_down' -> 'D-pad down', 'r1' -> 'R1', 'l2_button' -> 'L2'."""
    if not name:
        return "the home button"
    if name.startswith("dpad_"):
        return "D-pad " + name[5:]
    name = name.replace("_button", "")
    return name.upper() if len(name) <= 2 else name.capitalize()


class StateView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.indicators = {}            # key -> [QLabel, ...]
        self.home_hint = "the home button"

        box = QGroupBox("State")
        outer = QVBoxLayout(box)

        header = QGridLayout()
        for row, key in enumerate(HEADER):
            header.addWidget(self._name(key), row, 0)
            header.addWidget(self._value(key, big=True), row, 1)
        header.setColumnStretch(1, 1)
        outer.addLayout(header)

        self.tabs = QTabWidget()
        for title, keys in TABS:
            self.tabs.addTab(self._page(keys), title)
        outer.addWidget(self.tabs, 1)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(box)

    # ------------------------------------------------------------- build
    def _name(self, key):
        label = QLabel(key)
        label.setStyleSheet("color:#999;")
        return label

    def _value(self, key, big=False):
        value = QLabel("-")
        value.setTextFormat(Qt.TextFormat.RichText)
        value.setWordWrap(True)
        if big:
            value.setStyleSheet("font-size:15px;")
        self.indicators.setdefault(key, []).append(value)
        return value

    def _page(self, keys):
        inner = QWidget()
        grid = QGridLayout(inner)
        grid.setAlignment(Qt.AlignmentFlag.AlignTop)
        for i, key in enumerate(keys):
            row, col = i // 2, (i % 2) * 2
            grid.addWidget(self._name(key), row, col)
            grid.addWidget(self._value(key), row, col + 1)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        scroll.setWidget(inner)
        return scroll

    def set_home_button(self, button):
        """Which physical button homes (from bindings.json), for the fault
        hint - so the hint stays right when the binding changes."""
        self.home_hint = button_label(button)

    # ------------------------------------------------------------ update
    def apply(self, msg: dict):
        merged = dict(msg)
        merged.update(msg.get("state", {}))
        for key, widgets in self.indicators.items():
            if key not in merged:
                continue
            text = self._render(key, merged[key])
            for widget in widgets:
                widget.setText(text)

    def _render(self, key, value):
        if isinstance(value, bool):
            colour = "#7fc36b" if value else "#c25b5b"
            if key in _TRUE_IS_BAD:
                colour = "#c25b5b" if value else "#7fc36b"
            if key in _AMBER_WHEN_TRUE:
                colour = "#e0a33e" if value else "#7a9ac2"
            return '<b style="color:%s;">%s</b>' % (colour, str(value).upper())
        if key == "status_led" and isinstance(value, dict):
            # A swatch in the LEDs' colour, then the pattern's name.
            rgb = value.get("rgb")
            if value.get("rainbow_ms"):
                swatch = "".join('<span style="color:%s;">&#9632;</span>' % c for c in (
                    "#ff0000", "#ffff00", "#00ff00", "#00ffff", "#0000ff", "#ff00ff"))
            elif rgb:
                swatch = '<span style="color:rgb(%d,%d,%d);">&#9632;</span>' % tuple(rgb)
            else:
                swatch = ""
            hz = value.get("hz") or 0
            return "%s %s%s" % (swatch, value.get("name", "?"),
                                " %g Hz" % hz if hz else "")
        if isinstance(value, dict):
            if not value:
                return '<span style="color:#666;">-</span>'
            return ", ".join("%s=%s" % (k, v) for k, v in value.items())
        if isinstance(value, list):
            return ", ".join(str(v) for v in value) if value else \
                '<span style="color:#666;">-</span>'
        if key == "elevator_fault":
            # None is the good case, and a fault must be impossible to
            # miss: it waits for the operator to home.
            if value is None:
                return '<b style="color:#7fc36b;">NONE</b>'
            return '<b style="color:#c25b5b;">%s - press %s</b>' % (
                value, self.home_hint)
        if value is None:
            return '<span style="color:#666;">n/a</span>'
        return str(value)
