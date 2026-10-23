"""
Live telemetry plots: the battery and the cradle. The state values are in
ui/state_view.py; everything else is in Export to PlotJuggler.

Two plots, redrawn twice a second. They used to be five, redrawn at the
telemetry rate with antialiasing, and drawing them was the biggest thing
holding up the 50 Hz control tick - input lag (ARCHITECTURE.md section
25). Samples are still kept at the full 10 Hz; only the drawing is slow.

Ring buffers are fixed-length so a long session cannot grow without
bound - a driver station that runs out of memory mid-match is worse than
one that forgets what happened a minute ago.
"""

from collections import deque

import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QVBoxLayout, QWidget

HISTORY = 600          # 60s at 10Hz
REDRAW_MS = 500        # how often the plots are redrawn

pg.setConfigOptions(antialias=False, background=None, foreground="#bbb")


class _Series:
    def __init__(self, plot, colour, name, width=2):
        self.t = deque(maxlen=HISTORY)
        self.v = deque(maxlen=HISTORY)
        self.curve = plot.plot(pen=pg.mkPen(colour, width=width), name=name)
        self.dirty = False

    def add(self, t_s, value):
        if value is None:
            return
        self.t.append(t_s)
        self.v.append(float(value))
        self.dirty = True

    def draw(self):
        if self.dirty:
            self.curve.setData(list(self.t), list(self.v))
            self.dirty = False


class TelemetryView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)

        self.plot_battery = self._make_plot("Battery (V)")
        # Cradle tuning: a coral is flagged when "light" stays under "line"
        # for CRADLE_DROP_MS. Ambient is the running baseline the line
        # hangs off. See constants.py "cradle".
        self.plot_cradle = self._make_plot(
            "Cradle light (white) / ambient (green) / drop line (red)")

        self.s_battery = _Series(self.plot_battery, "#e0a33e", "battery_v")
        self.s_cradle = _Series(self.plot_cradle, "#e8e8e8", "cradle_raw")
        self.s_ambient = _Series(self.plot_cradle, "#7fc36b", "cradle_ambient")
        self.s_line = _Series(self.plot_cradle, "#c25b5b", "cradle_line")
        self.series = (self.s_battery, self.s_cradle, self.s_ambient, self.s_line)

        plots = QVBoxLayout()
        plots.addWidget(self.plot_battery)
        plots.addWidget(self.plot_cradle)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(plots)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self.redraw)
        self._timer.start(REDRAW_MS)

    def _make_plot(self, title):
        plot = pg.PlotWidget(title=title)
        plot.showGrid(x=True, y=True, alpha=0.2)
        plot.setMinimumHeight(90)
        plot.setMouseEnabled(x=False, y=False)
        return plot

    # ------------------------------------------------------------- update
    def apply(self, msg: dict):
        """Keep the samples; drawing waits for redraw()."""
        t_s = msg.get("t_ms", 0) / 1000.0
        self.s_battery.add(t_s, msg.get("battery_v"))
        self.s_cradle.add(t_s, msg.get("cradle_raw"))
        self.s_ambient.add(t_s, msg.get("cradle_ambient"))
        self.s_line.add(t_s, msg.get("cradle_line"))

    def redraw(self):
        if not self.isVisible():
            return
        for s in self.series:
            s.draw()
