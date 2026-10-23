"""
DwarFRC driver station.

Run:  python pc/app.py

One QTimer at 50Hz drives everything on the outbound side: poll the
controller, shape the axes, translate to logical actions, send one
control frame. Inbound is signal-driven off QUdpSocket. One event loop,
no asyncio bridge.

Safety posture on this side is intentionally modest: the PC cannot make
the robot safe, only the Pico can. What the PC guarantees is that it
never *asks* for enabled without a link and a controller, and that it
returns to DISABLED on every transition that could have changed the
world underneath it.
"""

import os
import platform
import sys
import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QAction, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication, QHBoxLayout, QMainWindow, QPushButton, QSplitter,
    QVBoxLayout, QWidget
)

import battery
import protocol
from input.bindings import Bindings
from input.controller import ControllerReader
from input.feedback import ControllerFeedback
from game.controller import GameController
from game.sounds import Sounds
from network.discovery import Discovery
from network.link import Link
from recording.recorder import Recorder
from ui.connection_status import ConnectionStatus
from ui.battery_view import BatteryView
from ui.enable_toggle import EnableToggle
from ui.export_dialog import ExportDialog
from ui.game_panel import GamePanel
from ui.log_view import LogView
from ui.state_view import StateView
from ui.telemetry_view import TelemetryView

DARK = """
QWidget { background:#1e1e1e; color:#d0d0d0; }
QGroupBox { border:1px solid #3a3a3a; margin-top:8px; padding-top:8px; }
QGroupBox::title { subcontrol-origin:margin; left:8px; color:#8a8a8a; }
QLineEdit { background:#262626; border:1px solid #3a3a3a; padding:4px; }
QPushButton { background:#2d2d2d; border:1px solid #3a3a3a; padding:6px; }
QPushButton:hover { background:#383838; }
QComboBox { background:#262626; border:1px solid #3a3a3a; padding:3px; }
"""


def _local_ms():
    return int(time.monotonic() * 1000)


class DriverStation(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("DwarFRC Driver Station")
        self.setWindowFlag(Qt.WindowType.WindowStaysOnTopHint, True)
        self.resize(980, 720)

        self.bindings = Bindings()
        self.controller = ControllerReader(self.bindings)
        self.feedback = ControllerFeedback(self.controller,
                                           self.bindings.data.get("feedback"))
        self.link = Link(self)
        self.discovery = Discovery(self)
        # Everything below is also recorded, for "Export to PlotJuggler".
        self.recorder = Recorder()

        self.enable_toggle = EnableToggle()
        self.status = ConnectionStatus()
        self.telemetry_view = TelemetryView()
        self.state_view = StateView()
        self.log_view = LogView()
        self.log_view.localMessage.connect(
            lambda level, text: self.recorder.ds_log(level, text, protocol.pc_now_ms()))
        self.export_dialog = ExportDialog(
            self.recorder, log=self.log_view.append_local, parent=self)
        sounds_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                  "Game Sounds")
        # The Game option: a simulated FRC match (game/).
        self.game = GameController(
            self.enable_toggle,
            Sounds(sounds_dir, log=self.log_view.append_local),
            log=self.log_view.append_local)
        # The pack's state (battery.py). Warns and sounds the alarm; never
        # disables the robot.
        self.battery = battery.BatteryMonitor()
        self.battery_view = BatteryView()
        self.battery_sounds = Sounds(sounds_dir, log=self.log_view.append_local,
                                     names={"alarm": battery.ALARM_SOUND})
        self.battery_sounds.load()
        self._alarm_on = False
        # The driver station's own latency trace (ARCHITECTURE.md section
        # 24): one row per tick, recorded in batches of TRACE_BATCH.
        self._trace_rows = []
        self._last_tick_ms = None
        self._handler_ms = 0.0        # time in telemetry/log/trace handlers since the last tick
        self._battery_level = None
        self.game_panel = GamePanel(self.game, _local_ms)
        self._update_home_hint()

        self._build_layout()
        self._wire()

        # Precise: on Windows the default (coarse) timer lands on a ~16 ms
        # grid, so a "20 ms" tick came at 16 or 31 ms (ARCHITECTURE.md 25).
        self.tick_timer = QTimer(self)
        self.tick_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.tick_timer.timeout.connect(self.tick)
        self.tick_timer.start(protocol.CONTROL_PERIOD_MS)

        self._report_startup()

    # ------------------------------------------------------------- layout
    def _build_layout(self):
        # Left: enable, connection, and the state values (tabbed and
        # scrollable, so none fall off the screen). Right: plots over the
        # log, with a draggable divider between them.
        left = QVBoxLayout()
        left.addWidget(self.enable_toggle)
        left.addWidget(self.battery_view)
        left.addWidget(self.game_panel)
        left.addWidget(self.status)
        left.addWidget(self.state_view, 1)

        split = QSplitter(Qt.Orientation.Vertical)
        split.addWidget(self.telemetry_view)
        split.addWidget(self.log_view)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 1)
        split.setSizes([420, 580])
        split.setChildrenCollapsible(False)

        # Never takes focus (like the Game button): Space and Enter are
        # kill keys and must never press it.
        export = QPushButton("Export to PlotJuggler...")
        export.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        export.clicked.connect(self._show_export)
        tools = QHBoxLayout()
        tools.addStretch(1)
        tools.addWidget(export)

        right = QVBoxLayout()
        right.addLayout(tools)
        right.addWidget(split, 1)

        row = QHBoxLayout()
        row.addLayout(left, 1)
        row.addLayout(right, 2)

        central = QWidget()
        central.setLayout(row)
        self.setCentralWidget(central)

        # Space and Enter always disable, from anywhere in the window -
        # Enter as in the FRC Driver Station (both Enter keys).
        for key, name in ((Qt.Key.Key_Space, "spacebar"),
                          (Qt.Key.Key_Return, "Enter"),
                          (Qt.Key.Key_Enter, "Enter")):
            kill = QShortcut(QKeySequence(key), self)
            kill.setContext(Qt.ShortcutContext.ApplicationShortcut)
            kill.activated.connect(
                lambda name=name: self._kill_key(name))

        reload_action = QAction("Reload bindings", self)
        reload_action.setShortcut(QKeySequence("Ctrl+R"))
        reload_action.triggered.connect(self._reload_bindings)
        self.addAction(reload_action)

    def _show_export(self):
        self.export_dialog.show()
        self.export_dialog.raise_()
        self.export_dialog.activateWindow()

    def _kill_key(self, name):
        self.enable_toggle.force_disable(name)
        # Enter in the address field still applies the address too (which
        # disables anyway): the shortcut would otherwise swallow it.
        if name == "Enter" and self.status.manual_edit.hasFocus():
            self.status.manual_apply.click()

    def _update_home_hint(self):
        home = [b for b, a in self.bindings.action_map().items()
                if a == "home_elevator"]
        self.state_view.set_home_button(home[0] if home else None)

    def _timed(self, handler):
        """Wrap an inbound handler so its run time is counted against the
        next tick: plotting that holds the event loop delays the 50 Hz
        control frame, and that delay is input lag."""
        def run(msg):
            start = protocol.pc_now_ms_precise()
            try:
                handler(msg)
            finally:
                self._handler_ms += protocol.pc_now_ms_precise() - start
        return run

    def _wire(self):
        self.link.telemetryReceived.connect(self._timed(self._on_telemetry))
        self.link.logReceived.connect(self._timed(self._on_log))
        self.link.traceReceived.connect(self._timed(self._on_trace))
        self.link.linkStateChanged.connect(self._on_link_state)
        self.discovery.picoAddressChanged.connect(self._on_address)
        self.discovery.beaconAgeChanged.connect(self._on_beacon_age)
        self.discovery.protocolMismatch.connect(self._on_protocol_mismatch)
        self.status.manualIpChanged.connect(self._on_manual_ip)
        self.enable_toggle.disableRequested.connect(self.game.on_operator_disable)

    def _report_startup(self):
        self.log_view.append_local("INFO", "driver station started, DISABLED")
        if self.link.bind_error:
            self.log_view.append_local(
                "ERROR", "cannot bind telemetry port %d: %s"
                % (protocol.TELEMETRY_PORT, self.link.bind_error))
        if self.discovery.bind_error:
            self.log_view.append_local(
                "ERROR", "cannot bind discovery port %d: %s"
                % (protocol.DISCOVERY_PORT, self.discovery.bind_error))
        if self.bindings.error:
            self.log_view.append_local("WARN", self.bindings.error)
        self.log_view.append_local(
            "INFO", "listening: telemetry %d, discovery %d; sending control to %d"
            % (protocol.TELEMETRY_PORT, protocol.DISCOVERY_PORT,
               protocol.CONTROL_PORT))

    # -------------------------------------------------------------- slots
    def _on_address(self, ip):
        # A changed address means the Pico rebooted or DHCP moved it.
        # Neither is a safe moment to still be enabled.
        self.enable_toggle.force_disable("robot address changed")
        self.link.set_target(ip)
        self.status.set_target(ip, self.discovery.manual_ip is not None)
        self.log_view.append_local("INFO", "robot at %s" % ip)

    def _on_manual_ip(self, text):
        self.enable_toggle.force_disable("manual address change")
        self.discovery.set_manual_ip(text)
        target = self.discovery.target_ip()
        self.link.set_target(target)
        self.status.set_target(target, self.discovery.manual_ip is not None)
        self.log_view.append_local(
            "INFO", "manual address %s" % (self.discovery.manual_ip or "cleared"))

    def _on_protocol_mismatch(self, proto):
        self.log_view.append_local(
            "ERROR", "the robot's firmware speaks protocol %d and this driver station %d - "
            "upload the firmware from this same version of the repo (buttons will "
            "not work until then)" % (proto, protocol.PROTOCOL_VERSION))

    def _on_beacon_age(self, age):
        self.status.set_beacon_age(age, self.discovery.beacon_fresh())

    def _on_link_state(self, ok):
        self.enable_toggle.set_link_ok(ok)
        self.log_view.append_local(
            "INFO" if ok else "WARN",
            "telemetry link %s" % ("up" if ok else "lost"))

    def _on_telemetry(self, msg):
        self.recorder.telemetry(msg, protocol.pc_now_ms())
        self.battery.update(protocol.pc_now_ms(), msg.get("battery_v"),
                            msg.get("state", {}).get("enabled"))
        self.telemetry_view.apply(msg)
        self.state_view.apply(msg)
        self.feedback.on_telemetry(msg, _local_ms())
        self.game.on_telemetry(msg)
        self.status.set_rssi(msg.get("state", {}).get("wifi_rssi"))

    def _on_trace(self, msg):
        """The robot's latency trace: recorded for the export, shown nowhere."""
        self.recorder.robot_trace(msg, protocol.pc_now_ms())

    def _on_log(self, msg):
        self.recorder.robot_log(msg, protocol.pc_now_ms())
        self.log_view.append(
            msg.get("level", "INFO"), msg.get("t_ms", 0), msg.get("msg", ""))

    def _reload_bindings(self):
        error = self.bindings.load()
        self.bindings.clear_edges()
        self._update_home_hint()
        self.feedback.configure(self.bindings.data.get("feedback"))
        self.log_view.append_local(
            "WARN" if error else "INFO", error or "bindings reloaded")

    # --------------------------------------------------------------- tick
    TRACE_COLS = ("ds_ms", "interval_ms", "dur_ms", "poll_ms", "handler_ms",
                  "seq", "sent", "enabled", "left_x", "left_y", "right_x",
                  "right_y", "l2", "r2", "vx", "vy", "omega")
    TRACE_BATCH = 10

    def tick(self):
        tick_start = protocol.pc_now_ms_precise()
        snapshot = self.controller.poll()
        poll_ms = protocol.pc_now_ms_precise() - tick_start
        self.feedback.tick(_local_ms())
        self.enable_toggle.set_controller_ok(snapshot.connected)
        self.status.set_controller(
            snapshot.connected, snapshot.name, snapshot.backend)

        if snapshot.connected:
            vx, vy, omega = self.bindings.drive_from(snapshot)
            held, pressed, released = self.bindings.actions_from(snapshot)
        else:
            # No controller: transmit neutral rather than the last known
            # sticks. The Pico would failsafe anyway if we stopped sending,
            # but stopping is not the message we mean here.
            self.bindings.clear_edges()
            vx = vy = omega = 0.0
            held = pressed = released = []

        # The game first: it may enable or disable the robot on this very
        # tick, and the frame below carries that - with the sticks as they
        # are held now, so a stick held through the countdown moves the
        # robot the moment it enables.
        now = _local_ms()
        pressed = list(pressed) + self.game.tick(now)
        self.game_panel.refresh(now)
        self._battery_tick(protocol.pc_now_ms())

        enabled = self.enable_toggle.is_enabled()
        if not enabled:
            vx = vy = omega = 0.0

        sent = self.link.send_control(enabled, vx, vy, omega, held, pressed, released)
        self._trace_tick(tick_start, poll_ms, sent, enabled, snapshot, vx, vy, omega)
        self.recorder.ds(self._ds_sample(
            enabled, vx, vy, omega, held, snapshot.connected, now),
            protocol.pc_now_ms())

        self.status.set_link(self.link.link_ok, self.link.telemetry_age_ms())
        self.status.set_counters(
            self.link.sent_count, self.link.telemetry_count,
            self.link.send_errors)

    def _trace_tick(self, start, poll_ms, sent, enabled, snapshot, vx, vy, omega):
        """One row of the driver station's trace: when this tick ran, the
        gap since the last (the 50 Hz timer's real rate), how long it took
        up to the send, the controller poll's share, time the event loop
        spent in handlers since the last tick, the frame sent, the raw
        sticks and what they became."""
        interval = None if self._last_tick_ms is None else start - self._last_tick_ms
        self._last_tick_ms = start
        axes = snapshot.axes
        r = lambda v: round(v, 3)
        self._trace_rows.append(
            [r(start), None if interval is None else r(interval),
             r(protocol.pc_now_ms_precise() - start), r(poll_ms), r(self._handler_ms),
             self.link.seq, 1 if sent else 0, 1 if enabled else 0]
            + [r(axes.get(a, 0.0)) for a in ("left_x", "left_y", "right_x", "right_y", "l2", "r2")]
            + [r(vx), r(vy), r(omega)])
        self._handler_ms = 0.0
        if len(self._trace_rows) >= self.TRACE_BATCH:
            self.recorder.ds_trace(self._trace_rows, self.TRACE_COLS, protocol.pc_now_ms())
            self._trace_rows = []

    def _battery_tick(self, now):
        """Warnings and the alarm. Deliberately nothing else: the robot is
        never disabled for a low battery (the human's rule)."""
        self.battery.tick(now)
        self.battery_view.refresh(self.battery, now)
        alarm = self.battery.alarm()
        if alarm != self._alarm_on:
            self._alarm_on = alarm
            if alarm:
                self.battery_sounds.play("alarm", loops=-1)
                self.log_view.append_local(
                    "ERROR", "battery CRITICAL: %.2f V/cell - stop now"
                    % (self.battery.judged_v / battery.CELLS))
            else:
                self.battery_sounds.stop("alarm")
        level = self.battery.level
        if level != self._battery_level:
            if level == battery.LOW:
                self.log_view.append_local(
                    "WARN", "battery LOW: %.2f V/cell - about a minute left"
                    % (self.battery.judged_v / battery.CELLS))
            self._battery_level = level

    def _ds_sample(self, enabled, vx, vy, omega, held, controller_ok, now):
        """The driver station's own values, recorded every tick (only
        changes are kept) and exported as ds/... columns.

        A value the driver station shows or sends that the robot does not
        echo back goes here, and is exported with no other change. The
        robot's telemetry needs nothing: every key in it is exported.
        Left out on purpose: counters and ages that tick every frame
        (sent, received, beacon age) - they would defeat the change-only
        recording, and the rows themselves carry them - and the raw
        controller axes, which the robot never sees (ds/drive is what the
        sticks became after bindings.json).
        """
        left, endgame = self.game.match.clock(now)
        return {
            "enabled": enabled,               # what the DS asked for
            "drive": {"vx": vx, "vy": vy, "omega": omega},
            "actions_held": list(held),
            "controller_ok": controller_ok,
            "link_ok": self.link.link_ok,
            "beacon_fresh": self.discovery.beacon_fresh(),
            "robot_ip": self.link.target_ip,
            "send_errors": self.link.send_errors,
            "game": {"phase": self.game.match.phase, "clock_s": left,
                     "endgame": endgame},
            "battery": self.battery.snapshot(protocol.pc_now_ms()),
            # Fixed for the session; there so an export says where it ran.
            "host": platform.platform(),
            "timer": self.tick_timer.timerType().name,
            "control_period_ms": protocol.CONTROL_PERIOD_MS,
        }

    # -------------------------------------------------------------- close
    def closeEvent(self, event):
        # Send a final DISABLED frame as a courtesy. The robot does not
        # depend on it arriving - that is the entire point of the Pico's
        # watchdog - but arriving is faster than timing out.
        self.enable_toggle.force_disable("app closing")
        for _ in range(3):
            self.link.send_control(False, 0, 0, 0, [], [], [])
        self.battery_sounds.stop("alarm")
        self.controller.close()
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    app.setStyleSheet(DARK)
    window = DriverStation()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
