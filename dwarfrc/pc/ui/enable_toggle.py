"""
ENABLED / DISABLED control.

Rules this widget enforces, not merely displays:
  - It starts DISABLED and returns to DISABLED on every connect,
    reconnect, IP change, link loss, and controller disconnect.
  - Enabling is a deliberate two-condition act: there must be a link and
    a controller. You cannot arm a robot you cannot see or steer.
  - Disabling is always possible, always immediate, and never blocked by
    any precondition.

Space and Enter are global kills, mirroring the FRC Driver Station's habit
of having keys that always disable regardless of focus within the app.

During a Game (game/controller.py) the game enables and disables the
robot through game_set_enabled(), and enabling by hand is locked out.
Disabling is never locked: every disable the game did not ask for - a
kill key, a click, the link or the controller lost - is announced on
disableRequested, and ends the game.
"""

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QFrame, QLabel, QPushButton, QVBoxLayout, QHBoxLayout, QWidget
)

STYLE_ENABLED = """
QPushButton { background:#1b7f3a; color:white; font-size:20px;
              font-weight:bold; border:2px solid #0f4d22; padding:14px; }
QPushButton:hover { background:#229847; }
"""
STYLE_DISABLED = """
QPushButton { background:#8c1c1c; color:white; font-size:20px;
              font-weight:bold; border:2px solid #5a0f0f; padding:14px; }
QPushButton:hover { background:#a82626; }
"""
STYLE_BLOCKED = """
QPushButton { background:#4a4a4a; color:#bbbbbb; font-size:20px;
              font-weight:bold; border:2px solid #333; padding:14px; }
"""


class EnableToggle(QWidget):
    enabledChanged = Signal(bool)
    disableRequested = Signal(str)    # every non-game disable, even a no-op

    def __init__(self, parent=None):
        super().__init__(parent)
        self._enabled = False
        self._link_ok = False
        self._controller_ok = False
        self._game_lock = False

        self.button = QPushButton("DISABLED")
        self.button.setMinimumHeight(64)
        self.button.clicked.connect(self.toggle)

        self.hint = QLabel("")
        self.hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.hint.setStyleSheet("color:#999; font-size:11px;")

        self.kill = QPushButton("DISABLE  (Space / Enter)")
        self.kill.setStyleSheet(
            "background:#2b2b2b; color:#ddd; padding:6px; font-weight:bold;")
        self.kill.clicked.connect(lambda: self.set_enabled(False, "kill button"))

        frame = QFrame()
        frame.setFrameShape(QFrame.Shape.StyledPanel)
        inner = QVBoxLayout(frame)
        inner.addWidget(self.button)
        row = QHBoxLayout()
        row.addWidget(self.kill)
        inner.addLayout(row)
        inner.addWidget(self.hint)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(frame)
        self._refresh()

    # -------------------------------------------------------------- state
    def is_enabled(self):
        return self._enabled

    def can_enable(self):
        return self._link_ok and self._controller_ok

    def why_not(self):
        missing = []
        if not self._link_ok:
            missing.append("no link")
        if not self._controller_ok:
            missing.append("no controller")
        return ", ".join(missing)

    def set_game_lock(self, locked):
        """While a game runs, only the game enables."""
        self._game_lock = bool(locked)
        self._refresh()

    def game_set_enabled(self, value, reason):
        """The game's own enable / disable: not locked out, not announced on
        disableRequested. False if it could not enable."""
        self._apply(value, reason)
        return self._enabled == bool(value)

    def set_link_ok(self, ok):
        self._link_ok = ok
        if not ok and self._enabled:
            self.set_enabled(False, "link lost")
        self._refresh()

    def set_controller_ok(self, ok):
        self._controller_ok = ok
        if not ok and self._enabled:
            self.set_enabled(False, "controller disconnected")
        self._refresh()

    def force_disable(self, reason="safety"):
        self.set_enabled(False, reason)

    def toggle(self):
        self.set_enabled(not self._enabled, "operator")

    def set_enabled(self, value, reason=""):
        """The operator's and the safety paths' enable / disable."""
        if not value:
            self.disableRequested.emit(reason)
        elif self._game_lock:
            self._refresh()
            self.hint.setText("the game enables the robot - abort the game to drive freely")
            return
        self._apply(value, reason)

    def _apply(self, value, reason):
        value = bool(value) and (self.can_enable() or not value)
        if value and not self.can_enable():
            self._refresh()
            return
        if value == self._enabled:
            self._refresh()
            return
        self._enabled = value
        self.enabledChanged.emit(value)
        self._refresh(reason)

    # --------------------------------------------------------------- view
    def _refresh(self, reason=""):
        if self._enabled:
            self.button.setText("ENABLED")
            self.button.setStyleSheet(STYLE_ENABLED)
        elif self._game_lock:
            self.button.setText("DISABLED\ngame in progress")
            self.button.setStyleSheet(STYLE_BLOCKED)
        elif self.can_enable():
            self.button.setText("DISABLED\nclick to enable")
            self.button.setStyleSheet(STYLE_DISABLED)
        else:
            missing = []
            if not self._link_ok:
                missing.append("no link")
            if not self._controller_ok:
                missing.append("no controller")
            self.button.setText("DISABLED\n" + ", ".join(missing))
            self.button.setStyleSheet(STYLE_BLOCKED)
        # Only a change (or a refusal) rewrites the hint: _refresh() also
        # runs every tick with no reason, which must not wipe it.
        if reason:
            self.hint.setText("last change: " + reason)
