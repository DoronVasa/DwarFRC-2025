"""
The Game option: Start / Abort / Restart, and the match clock.

A view only - the match runs in game/controller.py. The button never takes
keyboard focus, so Space and Enter (the kill keys) can never start a game.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGroupBox, QLabel, QPushButton, QVBoxLayout

from game import match as m

_PHASE_TEXT = {
    m.IDLE: ("PRACTICE", "#999999"),
    m.COUNTDOWN: ("GET READY", "#e0a33e"),
    m.AUTO: ("AUTONOMOUS", "#4aa3df"),
    m.PAUSE: ("DISABLED", "#c25b5b"),
    m.TELEOP: ("TELEOP", "#7fc36b"),
    m.OVER: ("MATCH OVER", "#c25b5b"),
    m.ABORTED: ("GAME ABORTED", "#c25b5b"),
}


class GamePanel(QGroupBox):
    def __init__(self, game, clock, parent=None):
        """game: GameController. clock: () -> ms, the DS's tick clock."""
        super().__init__("Game", parent)
        self.game = game
        self._clock = clock
        self._shown = None

        self.phase = QLabel()
        self.phase.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.time = QLabel()
        self.time.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.note = QLabel()
        self.note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.note.setWordWrap(True)
        self.note.setStyleSheet("color:#999; font-size:11px;")
        self.button = QPushButton()
        self.button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.button.clicked.connect(self._clicked)

        layout = QVBoxLayout(self)
        layout.addWidget(self.phase)
        layout.addWidget(self.time)
        layout.addWidget(self.button)
        layout.addWidget(self.note)
        self.refresh(clock())

    def _clicked(self):
        if self.game.match.running:
            self.game.abort("aborted by the operator")
        else:
            self.game.start(self._clock())
        self.refresh(self._clock())

    def refresh(self, now_ms):
        """Every tick; widgets are touched only when something changed."""
        match = self.game.match
        why = None
        left, endgame = match.clock(now_ms)
        title, colour = _PHASE_TEXT[match.phase]
        if match.phase == m.TELEOP and endgame:
            title, colour = "ENDGAME", "#e0a33e"
        if left is None:
            clock = "-:--"
        elif match.phase == m.COUNTDOWN:
            clock = str(left)
        else:
            clock = m.mmss(left)
        if match.running:
            button = "Abort game"
            note = "Space / Enter / DISABLE also end the game"
        else:
            button = "Start game" if match.phase == m.IDLE else "Restart game"
            why = self.game.why_not_start()
            note = (match.reason or "") if match.phase == m.ABORTED else ""
            if why:
                note = (note + " - " if note else "") + "can't start: " + why
            else:
                # Which state the robot preloads to (GAME_PRELOAD_STATE in
                # pico/constants.py), so it is no surprise at Start.
                note = (note + " - " if note else "") + "starts in " + self.game.preload_state
        state = (title, colour, clock, button, note, match.running or not why)
        if state == self._shown:
            return
        self._shown = state
        self.phase.setText(title)
        self.phase.setStyleSheet("font-size:16px; font-weight:bold; color:%s;" % colour)
        self.time.setText(clock)
        self.time.setStyleSheet("font-size:40px; font-weight:bold; color:%s;" % colour)
        self.button.setText(button)
        self.button.setEnabled(state[5])
        self.note.setText(note)
