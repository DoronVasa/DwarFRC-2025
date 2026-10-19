"""
The battery box: pack and cell voltage, and the warnings battery.py
decides on - orange LOW, flashing red CRITICAL, green STORAGE.

A view only. It never disables the robot (the human's rule); the alarm
sound is played by the driver station (app.py), from the same monitor.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGroupBox, QLabel, QVBoxLayout

import battery as b

FLASH_MS = 250                    # CRITICAL flashes at 2 Hz

_BANNER = {
    b.LOW: ("BATTERY LOW - finish up, about a minute left",
            "background:#c77700; color:black;"),
    b.CRITICAL: ("BATTERY CRITICAL - STOP NOW, the pack is being damaged",
                 "background:#c21b1b; color:white;"),
}
_BANNER_OFF = "background:#3a0d0d; color:#c21b1b;"     # CRITICAL's dark half
_BANNER_STYLE = "font-size:15px; font-weight:bold; padding:6px; border-radius:3px; "


class BatteryView(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("Battery", parent)
        self._shown = None

        self.voltage = QLabel()
        self.voltage.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.banner = QLabel()
        self.banner.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.banner.setWordWrap(True)
        self.note = QLabel()
        self.note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.note.setWordWrap(True)

        layout = QVBoxLayout(self)
        layout.addWidget(self.voltage)
        layout.addWidget(self.banner)
        layout.addWidget(self.note)

    def refresh(self, monitor, now_ms):
        """Every tick; widgets are touched only when something changed."""
        level = monitor.level
        if monitor.pack_v is None:
            voltage = '<span style="color:#666;">no reading</span>'
        else:
            colour = {b.LOW: "#e0a33e", b.CRITICAL: "#e06c6c"}.get(level, "#d0d0d0")
            voltage = ('<span style="font-size:22px; font-weight:bold; color:%s;">'
                       '%.2f V/cell</span>&nbsp;&nbsp;<span style="color:#999;">'
                       'pack %.2f V</span>' % (colour, monitor.cell_v, monitor.pack_v))

        banner = None
        if level in _BANNER:
            text, style = _BANNER[level]
            if level == b.CRITICAL and (now_ms // FLASH_MS) % 2:
                style = _BANNER_OFF
            banner = (text, style)

        storage = monitor.storage(now_ms)
        if storage == "yes":
            note = ('<b style="color:#7fc36b;">Storage voltage</b> - '
                    'safe to store for weeks')
        elif storage == "check":
            note = ('<span style="color:#7a9ac2;">In the storage range - stay '
                    'disabled %ds to confirm</span>' % b.REST_S)
        elif level == b.UNKNOWN and monitor.pack_v is not None:
            note = '<span style="color:#666;">measuring...</span>'
        else:
            note = ""

        state = (voltage, banner, note)
        if state == self._shown:
            return
        self._shown = state
        self.voltage.setText(voltage)
        self.banner.setVisible(banner is not None)
        if banner:
            self.banner.setText(banner[0])
            self.banner.setStyleSheet(_BANNER_STYLE + banner[1])
        self.note.setText(note)
        self.note.setVisible(bool(note))
