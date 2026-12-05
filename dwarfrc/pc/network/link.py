"""
Control uplink and telemetry downlink.

Uses Qt's own QUdpSocket rather than bridging asyncio into the Qt event
loop: one event loop, fewer moving parts, and the outgoing frame is
driven by a QTimer the UI already owns.

"Connected" here is purely a UI concept. The PC never drives motors, so
nothing about robot safety depends on this class being right - the Pico's
watchdog is the safety mechanism.
"""

from PySide6.QtCore import QObject, QTimer, Signal
from PySide6.QtNetwork import QHostAddress, QUdpSocket

import protocol


class Link(QObject):
    telemetryReceived = Signal(dict)
    logReceived = Signal(dict)
    traceReceived = Signal(dict)          # latency diagnostics, recorded only
    linkStateChanged = Signal(bool)       # True = telemetry flowing

    def __init__(self, parent=None):
        super().__init__(parent)
        self.target_ip = None
        self.seq = 0
        self.link_ok = False
        self.last_telemetry_ms = None
        self.telemetry_count = 0
        self.log_count = 0
        self.trace_count = 0
        self.sent_count = 0
        self.send_errors = 0
        self.edges = protocol.EdgeEvents()

        self._sock = QUdpSocket(self)
        bound = self._sock.bind(
            QHostAddress.SpecialAddress.AnyIPv4,
            protocol.TELEMETRY_PORT,
            QUdpSocket.BindFlag.ShareAddress
            | QUdpSocket.BindFlag.ReuseAddressHint,
        )
        self.bind_error = None if bound else self._sock.errorString()
        self._sock.readyRead.connect(self._on_ready)

        self._watch = QTimer(self)
        self._watch.timeout.connect(self._check_link)
        self._watch.start(200)

    # ------------------------------------------------------------ target
    def set_target(self, ip):
        if ip != self.target_ip:
            self.target_ip = ip
            # Sequence restarts are tolerated by the Pico (see
            # ControlState.apply), but resetting here keeps the numbers
            # meaningful per-connection.
            self.seq = 0

    # -------------------------------------------------------------- send
    def send_control(self, enabled, vx, vy, omega, held, pressed, released):
        if not self.target_ip:
            return False
        now = protocol.pc_now_ms()
        self.edges.add(pressed, released, now)
        self.seq += 1
        msg = protocol.make_control(
            self.seq, enabled, vx, vy, omega, held, self.edges.take(now)
        )
        written = self._sock.writeDatagram(
            protocol.encode(msg),
            QHostAddress(self.target_ip),
            protocol.CONTROL_PORT,
        )
        if written < 0:
            self.send_errors += 1
            return False
        self.sent_count += 1
        return True

    # ----------------------------------------------------------- receive
    def _on_ready(self):
        while self._sock.hasPendingDatagrams():
            datagram = self._sock.receiveDatagram()
            for msg in protocol.decode(bytes(datagram.data())):
                kind = msg.get("type")
                if kind == protocol.MSG_TELEMETRY:
                    self.last_telemetry_ms = protocol.pc_now_ms()
                    self.telemetry_count += 1
                    self._set_link(True)
                    self.telemetryReceived.emit(msg)
                elif kind == protocol.MSG_LOG:
                    self.log_count += 1
                    self.logReceived.emit(msg)
                elif kind == protocol.MSG_TRACE:
                    self.trace_count += 1
                    self.traceReceived.emit(msg)

    def _check_link(self):
        if self.last_telemetry_ms is None:
            self._set_link(False)
            return
        age = protocol.pc_now_ms() - self.last_telemetry_ms
        self._set_link(age < protocol.LINK_LOST_MS)

    def _set_link(self, ok):
        if ok != self.link_ok:
            self.link_ok = ok
            self.linkStateChanged.emit(ok)

    def telemetry_age_ms(self):
        if self.last_telemetry_ms is None:
            return None
        return protocol.pc_now_ms() - self.last_telemetry_ms
