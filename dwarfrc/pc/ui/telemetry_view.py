"""
Live telemetry.

pyqtgraph rather than matplotlib: these are scrolling plots updated at
10Hz for hours, and matplotlib's per-frame redraw cost shows up as UI
stutter long before the data becomes interesting.

Ring buffers are fixed-length so a long session cannot grow without
bound - a driver station that runs out of memory mid-match is worse than
one that forgets what happened ten minutes ago.
"""

from collections import deque

import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QGridLayout, QGroupBox, QLabel, QVBoxLayout, QWidget
)

HISTORY = 600          # 60s at 10Hz

pg.setConfigOptions(antialias=True, background=None, foreground="#bbb")


class _Series:
    def __init__(self, plot, colour, name):
        self.t = deque(maxlen=HISTORY)
        self.v = deque(maxlen=HISTORY)
        self.curve = plot.plot(pen=pg.mkPen(colour, width=2), name=name)

    def add(self, t_s, value):
        if value is None:
            return
        self.t.append(t_s)
        self.v.append(float(value))
        self.curve.setData(list(self.t), list(self.v))


class TelemetryView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)

        self.plot_loop = self._make_plot("Loop rate (Hz)")
        self.plot_loop.setYRange(0, 60)
        self.plot_battery = self._make_plot("Battery (V)")
        self.plot_heading = self._make_plot("Heading (deg, field-relative)")
        # Cradle tuning: a coral is flagged when "light" stays under "line"
        # for CRADLE_DROP_MS. Ambient is the running baseline the line
        # hangs off. See constants.py "cradle".
        self.plot_cradle = self._make_plot(
            "Cradle light (white) / ambient (green) / drop line (red)")
        # Elevator tuning: homing ends when this holds above
        # HOMING_CURRENT_A for HOMING_CURRENT_MS; anything else above
        # SAFETY_CURRENT_A for SAFETY_CURRENT_MS faults the elevator.
        self.plot_elevator = self._make_plot(
            "Elevator servo current (A, orange) / position (counts, blue)")

        self.s_loop = _Series(self.plot_loop, "#4aa3df", "loop_hz")
        self.s_battery = _Series(self.plot_battery, "#e0a33e", "battery_v")
        self.s_heading = _Series(self.plot_heading, "#7fc36b", "heading_rel_deg")
        self.s_cradle = _Series(self.plot_cradle, "#e8e8e8", "cradle_raw")
        self.s_ambient = _Series(self.plot_cradle, "#7fc36b", "cradle_ambient")
        self.s_line = _Series(self.plot_cradle, "#c25b5b", "cradle_line")
        self.s_current = _Series(self.plot_elevator, "#e0a33e", "elevator_current")
        # Position shares the plot on a second axis: counts and amps differ
        # by two orders of magnitude.
        self._pos_view = pg.ViewBox()
        self.plot_elevator.showAxis("right")
        self.plot_elevator.scene().addItem(self._pos_view)
        self.plot_elevator.getAxis("right").linkToView(self._pos_view)
        self._pos_view.setXLink(self.plot_elevator)
        self.plot_elevator.getViewBox().sigResized.connect(
            lambda: self._pos_view.setGeometry(
                self.plot_elevator.getViewBox().sceneBoundingRect()))
        self._pos_curve = pg.PlotCurveItem(pen=pg.mkPen("#4aa3df", width=2))
        self._pos_view.addItem(self._pos_curve)
        self._pos_t = deque(maxlen=HISTORY)
        self._pos_v = deque(maxlen=HISTORY)

        plots = QVBoxLayout()
        plots.addWidget(self.plot_loop)
        plots.addWidget(self.plot_battery)
        plots.addWidget(self.plot_heading)
        plots.addWidget(self.plot_cradle)
        plots.addWidget(self.plot_elevator)

        self.indicators = {}
        grid_box = QGroupBox("State")
        self.grid = QGridLayout(grid_box)
        for i, key in enumerate((
            "enabled", "failsafe", "link_ok", "wifi", "wifi_rssi",
            "robot_state", "routine", "at_pose", "intake_mode",
            "elevator_homed", "elevator_fault", "elevator_pos",
            "elevator_target", "elevator_current", "ina_ok", "ina_clipped",
            "arm_angle", "gripper_duty",
            "cradle_flag", "cradle_drop", "cradle_dark", "cradle_count",
            "field_oriented", "field_frame_active",
            "field_forward_deg", "heading_rel_deg",
            "mag_ok", "mag_field", "mcp_ok", "mcp_errors",
            "speed_match", "wheel_duty",
            "ctl_seq", "ctl_age_ms", "loop_overruns", "free_mem",
            "wdt_trips", "commands_running", "drive", "rx",
            "actions_held",
        )):
            label = QLabel(key)
            label.setStyleSheet("color:#999;")
            value = QLabel("-")
            value.setTextFormat(Qt.TextFormat.RichText)
            value.setWordWrap(True)
            self.grid.addWidget(label, i // 2, (i % 2) * 2)
            self.grid.addWidget(value, i // 2, (i % 2) * 2 + 1)
            self.indicators[key] = value

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(plots, 3)
        layout.addWidget(grid_box, 1)

    def _make_plot(self, title):
        plot = pg.PlotWidget(title=title)
        plot.showGrid(x=True, y=True, alpha=0.2)
        plot.setMinimumHeight(110)
        plot.setMouseEnabled(x=False, y=False)
        return plot

    # ------------------------------------------------------------- update
    def apply(self, msg: dict):
        t_s = msg.get("t_ms", 0) / 1000.0
        self.s_loop.add(t_s, msg.get("loop_hz"))
        self.s_battery.add(t_s, msg.get("battery_v"))
        # Plot heading relative to the captured forward, not absolute:
        # "how far off my field reference am I" is the operator question.
        self.s_heading.add(
            t_s, msg.get("heading_rel_deg") if msg.get("mag_ok") else None)
        self.s_cradle.add(t_s, msg.get("cradle_raw"))
        self.s_ambient.add(t_s, msg.get("cradle_ambient"))
        self.s_line.add(t_s, msg.get("cradle_line"))
        self.s_current.add(t_s, msg.get("elevator_current"))
        if msg.get("elevator_pos") is not None:
            self._pos_t.append(t_s)
            self._pos_v.append(float(msg["elevator_pos"]))
            self._pos_curve.setData(list(self._pos_t), list(self._pos_v))

        merged = dict(msg)
        merged.update(msg.get("state", {}))
        for key, widget in self.indicators.items():
            if key not in merged:
                continue
            widget.setText(self._render(key, merged[key]))

    @staticmethod
    def _render(key, value):
        if isinstance(value, bool):
            colour = "#7fc36b" if value else "#c25b5b"
            if key in ("failsafe", "cradle_dark", "ina_clipped"):
                colour = "#c25b5b" if value else "#7fc36b"
            if key == "cradle_flag":
                # A coral, not a fault: amber while one is in the cradle.
                colour = "#e0a33e" if value else "#7a9ac2"
            if key == "speed_match":
                # Not a fault either way - it is a configuration state.
                colour = "#e0a33e" if value else "#7a9ac2"
            return '<b style="color:%s;">%s</b>' % (colour, str(value).upper())
        if isinstance(value, dict):
            if not value:
                return '<span style="color:#666;">-</span>'
            return ", ".join("%s=%s" % (k, v) for k, v in value.items())
        if isinstance(value, list):
            return ", ".join(str(v) for v in value) if value else \
                '<span style="color:#666;">-</span>'
        if key == "elevator_fault":
            # None is the good case here, and a fault must be impossible
            # to miss: it waits for D-pad up.
            if value is None:
                return '<b style="color:#7fc36b;">NONE</b>'
            return '<b style="color:#c25b5b;">%s - D-pad up</b>' % value
        if value is None:
            return '<span style="color:#666;">n/a</span>'
        return str(value)
