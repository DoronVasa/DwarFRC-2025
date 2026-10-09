"""
Log scrollback.

Capped buffer (maximumBlockCount) so a long session cannot exhaust
memory. Autoscroll defers to the operator: if you have scrolled up to
read something, incoming lines do not yank you back to the bottom.

Timestamps are Pico-boot-relative, matching the protocol. The PC's own
clock is deliberately not used, so a line in the log and a point on a
plot always share an x-axis.
"""

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QGroupBox, QHBoxLayout, QPlainTextEdit,
    QPushButton, QVBoxLayout, QWidget
)

LEVELS = ("DEBUG", "INFO", "WARN", "ERROR")
COLOURS = {
    "DEBUG": "#7a7a7a",
    "INFO": "#c8c8c8",
    "WARN": "#e0a33e",
    "ERROR": "#e06c6c",
}
MAX_LINES = 5000


class LogView(QWidget):
    # Every driver-station message, before the level filter - for the
    # recording that "Export to PlotJuggler" writes.
    localMessage = Signal(str, str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._min_level = 1        # INFO

        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setMaximumBlockCount(MAX_LINES)
        self.text.setStyleSheet("background:#141414; color:#c8c8c8;")
        font = QFont("Consolas")
        font.setStyleHint(QFont.StyleHint.Monospace)
        font.setPointSize(9)
        self.text.setFont(font)

        self.level_box = QComboBox()
        self.level_box.addItems(LEVELS)
        self.level_box.setCurrentIndex(1)
        self.level_box.currentIndexChanged.connect(self._set_level)

        self.autoscroll = QCheckBox("Autoscroll")
        self.autoscroll.setChecked(True)

        clear = QPushButton("Clear")
        clear.clicked.connect(self.text.clear)

        controls = QHBoxLayout()
        controls.addWidget(self.level_box)
        controls.addWidget(self.autoscroll)
        controls.addStretch(1)
        controls.addWidget(clear)

        box = QGroupBox("Log")
        inner = QVBoxLayout(box)
        inner.addLayout(controls)
        inner.addWidget(self.text)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(box)

    def _set_level(self, index):
        self._min_level = index

    def append(self, level, t_ms, text):
        try:
            if LEVELS.index(level) < self._min_level:
                return
        except ValueError:
            level = "INFO"

        at_bottom = (
            self.text.verticalScrollBar().value()
            >= self.text.verticalScrollBar().maximum() - 4
        )
        colour = COLOURS.get(level, "#c8c8c8")
        self.text.appendHtml(
            '<span style="color:#666;">[%8d]</span> '
            '<span style="color:%s;"><b>%-5s</b> %s</span>'
            % (t_ms, colour, level, _escape(text))
        )
        if self.autoscroll.isChecked() and at_bottom:
            self.text.verticalScrollBar().setValue(
                self.text.verticalScrollBar().maximum())

    def append_local(self, level, text):
        """A message from the driver station itself, not the robot."""
        self.localMessage.emit(level, text)
        self.append(level, 0, "[ds] " + text)


def _escape(text):
    return (str(text).replace("&", "&amp;").replace("<", "&lt;")
            .replace(">", "&gt;"))
