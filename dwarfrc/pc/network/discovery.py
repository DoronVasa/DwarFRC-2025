"""
Discovery beacon listener.

A phone hotspot's DHCP server can hand the Pico a different address on
every reconnect, so the PC never assumes an IP - it learns one and
re-learns it silently when it changes.

Caveat worth knowing: some phone hotspots (and most "client isolation"
enabled APs) drop subnet broadcast traffic between clients. If beacons
never arrive, that is the likely reason, and the manual IP override in
the connection panel is the escape hatch. See docs/SETUP.md.
"""

from PySide6.QtCore import QObject, QTimer, Signal
from PySide6.QtNetwork import QHostAddress, QUdpSocket

import protocol


class Discovery(QObject):
    picoAddressChanged = Signal(str)      # new IP
    beaconAgeChanged = Signal(object)     # ms since last beacon, or None
    protocolMismatch = Signal(int)        # the robot speaks another protocol version

    def __init__(self, parent=None):
        super().__init__(parent)
        self.pico_ip = None
        self.manual_ip = None
        self.last_beacon_ms = None
        self.beacons_seen = 0
        self.robot_proto = None

        self._sock = QUdpSocket(self)
        bound = self._sock.bind(
            QHostAddress.SpecialAddress.AnyIPv4,
            protocol.DISCOVERY_PORT,
            QUdpSocket.BindFlag.ShareAddress
            | QUdpSocket.BindFlag.ReuseAddressHint,
        )
        self.bind_error = None if bound else self._sock.errorString()
        self._sock.readyRead.connect(self._on_ready)

        self._age_timer = QTimer(self)
        self._age_timer.timeout.connect(self._emit_age)
        self._age_timer.start(500)

    # ------------------------------------------------------------ inbound
    def _on_ready(self):
        while self._sock.hasPendingDatagrams():
            datagram = self._sock.receiveDatagram()
            for msg in protocol.decode(bytes(datagram.data())):
                if not protocol.is_our_beacon(msg):
                    continue
                self.beacons_seen += 1
                self.last_beacon_ms = protocol.pc_now_ms()
                proto = protocol.beacon_proto(msg)
                if proto != self.robot_proto:
                    self.robot_proto = proto
                    if proto is not None and proto != protocol.PROTOCOL_VERSION:
                        self.protocolMismatch.emit(proto)
                # Trust the sender address over the self-reported IP: if
                # the two disagree, the packet actually came from the
                # former, which is where replies must go.
                sender = datagram.senderAddress().toString()
                if sender.startswith("::ffff:"):
                    sender = sender[7:]
                ip = sender or msg["ip"]
                if ip != self.pico_ip:
                    self.pico_ip = ip
                    if self.manual_ip is None:
                        self.picoAddressChanged.emit(ip)

    def _emit_age(self):
        if self.last_beacon_ms is None:
            self.beaconAgeChanged.emit(None)
        else:
            self.beaconAgeChanged.emit(protocol.pc_now_ms() - self.last_beacon_ms)

    # ------------------------------------------------------------ manual
    def set_manual_ip(self, ip):
        """Override discovery. Pass None or '' to return to automatic."""
        ip = (ip or "").strip() or None
        self.manual_ip = ip
        target = ip or self.pico_ip
        if target:
            self.picoAddressChanged.emit(target)

    def target_ip(self):
        return self.manual_ip or self.pico_ip

    def beacon_fresh(self):
        if self.last_beacon_ms is None:
            return False
        return protocol.pc_now_ms() - self.last_beacon_ms < protocol.BEACON_LOST_MS
