"""
Connection status.

Shows discovery state, link state, and the manual IP override that exists
because phone hotspots sometimes drop broadcast traffic between clients,
which would otherwise leave the beacon silently ineffective with no way
out except editing code.
"""

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPushButton,
    QVBoxLayout, QWidget
)


def _dot(colour, text):
    return '<span style="color:%s;">&#9679;</span> %s' % (colour, text)


class ConnectionStatus(QWidget):
    manualIpChanged = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)

        self.lbl_discovery = QLabel(_dot("#8c1c1c", "no beacon"))
        self.lbl_target = QLabel("-")
        self.lbl_link = QLabel(_dot("#8c1c1c", "no telemetry"))
        self.lbl_age = QLabel("-")
        self.lbl_rssi = QLabel("-")
        self.lbl_rates = QLabel("-")
        self.lbl_controller = QLabel(_dot("#8c1c1c", "none"))
        for lbl in (self.lbl_discovery, self.lbl_link, self.lbl_controller):
            lbl.setTextFormat(Qt.TextFormat.RichText)

        form = QFormLayout()
        form.addRow("Discovery", self.lbl_discovery)
        form.addRow("Pico address", self.lbl_target)
        form.addRow("Telemetry", self.lbl_link)
        form.addRow("Last packet", self.lbl_age)
        form.addRow("Pico RSSI", self.lbl_rssi)
        form.addRow("TX / RX", self.lbl_rates)
        form.addRow("Controller", self.lbl_controller)

        self.manual_edit = QLineEdit()
        self.manual_edit.setPlaceholderText("manual IP override (leave blank for auto)")
        self.manual_apply = QPushButton("Apply")
        self.manual_apply.clicked.connect(
            lambda: self.manualIpChanged.emit(self.manual_edit.text()))
        self.manual_edit.returnPressed.connect(self.manual_apply.click)

        manual_row = QHBoxLayout()
        manual_row.addWidget(self.manual_edit)
        manual_row.addWidget(self.manual_apply)

        box = QGroupBox("Connection")
        inner = QVBoxLayout(box)
        inner.addLayout(form)
        inner.addLayout(manual_row)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(box)

    # --------------------------------------------------------------- setters
    def set_beacon_age(self, age_ms, fresh):
        if age_ms is None:
            self.lbl_discovery.setText(_dot("#8c1c1c", "no beacon received"))
        elif fresh:
            self.lbl_discovery.setText(_dot("#1b7f3a", "beacon %dms ago" % age_ms))
        else:
            self.lbl_discovery.setText(_dot("#b58900", "stale (%dms)" % age_ms))

    def set_target(self, ip, manual):
        if not ip:
            self.lbl_target.setText("-")
        else:
            self.lbl_target.setText("%s%s" % (ip, "  (manual)" if manual else ""))

    def set_link(self, ok, age_ms):
        if ok:
            self.lbl_link.setText(_dot("#1b7f3a", "receiving"))
        else:
            self.lbl_link.setText(_dot("#8c1c1c", "no telemetry"))
        self.lbl_age.setText("-" if age_ms is None else "%d ms" % age_ms)

    def set_rssi(self, rssi):
        self.lbl_rssi.setText("-" if rssi is None else "%d dBm" % rssi)

    def set_counters(self, sent, received, errors):
        self.lbl_rates.setText("%d sent / %d recv / %d err" % (sent, received, errors))

    def set_controller(self, connected, name, backend):
        if connected:
            self.lbl_controller.setText(
                _dot("#1b7f3a", "%s <span style='color:#888;'>(%s)</span>"
                     % (name, backend)))
        else:
            self.lbl_controller.setText(_dot("#8c1c1c", "not detected"))
