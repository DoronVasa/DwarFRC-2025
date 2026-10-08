"""
Live telemetry plots. The state values are in ui/state_view.py.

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
from PySide6.QtWidgets import QVBoxLayout, QWidget

HISTORY = 600          # 60s at 10Hz

pg.setConfigOptions(antialias=True, background=None, foreground="#bbb")


class _Series:
    def __init__(self, plot, colour, name, width=2):
        self.t = deque(maxlen=HISTORY)
        self.v = deque(maxlen=HISTORY)
        self.curve = plot.plot(pen=pg.mkPen(colour, width=width), name=name)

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
        # The target and the commanded speed show what the closed loop is
        # doing: a position past the target, then a negative speed, is an
        # overshoot being pulled back.
        self.plot_elevator = self._make_plot(
            "Elevator: current (A, orange) / commanded speed (-1..1, purple) / "
            "position (counts, blue) / target (counts, dashed)")

        self.s_loop = _Series(self.plot_loop, "#4aa3df", "loop_hz")
        self.s_battery = _Series(self.plot_battery, "#e0a33e", "battery_v")
        self.s_heading = _Series(self.plot_heading, "#7fc36b", "heading_rel_deg")
        self.s_cradle = _Series(self.plot_cradle, "#e8e8e8", "cradle_raw")
        self.s_ambient = _Series(self.plot_cradle, "#7fc36b", "cradle_ambient")
        self.s_line = _Series(self.plot_cradle, "#c25b5b", "cradle_line")
        self.s_current = _Series(self.plot_elevator, "#e0a33e", "elevator_current")
        self.s_speed = _Series(self.plot_elevator, "#b07fd8", "elevator_speed", width=1)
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
        # The target, on the position axis. No target (idle, homing) is a
        # gap in the line, not a drop to zero.
        self._target_curve = pg.PlotCurveItem(
            pen=pg.mkPen("#4aa3df", width=1, style=Qt.PenStyle.DashLine),
            connect="finite")
        self._pos_view.addItem(self._target_curve)
        self._target_t = deque(maxlen=HISTORY)
        self._target_v = deque(maxlen=HISTORY)

        plots = QVBoxLayout()
        plots.addWidget(self.plot_loop)
        plots.addWidget(self.plot_battery)
        plots.addWidget(self.plot_heading)
        plots.addWidget(self.plot_cradle)
        plots.addWidget(self.plot_elevator)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(plots)

    def _make_plot(self, title):
        plot = pg.PlotWidget(title=title)
        plot.showGrid(x=True, y=True, alpha=0.2)
        plot.setMinimumHeight(90)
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
        self.s_speed.add(t_s, msg.get("elevator_speed"))
        if msg.get("elevator_pos") is not None:
            self._pos_t.append(t_s)
            self._pos_v.append(float(msg["elevator_pos"]))
            self._pos_curve.setData(list(self._pos_t), list(self._pos_v))
        if "elevator_target" in msg:
            target = msg["elevator_target"]
            self._target_t.append(t_s)
            self._target_v.append(float("nan") if target is None else float(target))
            self._target_curve.setData(list(self._target_t), list(self._target_v))
