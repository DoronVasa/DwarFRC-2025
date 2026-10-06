"""
The match timeline of the driver station's Game option: a simulated FRC
match. Pure - no Qt, no pygame, no sockets - so the host tests can run a
whole match on a fake clock.

    Start pressed       COUNTDOWN   5 s, robot DISABLED, Count Down.wav at
                                    1, 2, 3 and 4 s
    + 5 s               AUTO        Auto Start Sound.wav, robot ENABLED.
                                    "Autonomous" is the driver driving: this
                                    robot never runs autonomous code.
    + 15 s              PAUSE       Auto End And Game End.wav, DISABLED
    + 5 s               TELEOP      TeleOp Start Sound.wav, ENABLED, 2:15
    20 s left           (ENDGAME)   Endgame Alert.wav
    0:00                OVER        Auto End And Game End.wav, DISABLED

The countdown: one sound on every second of the five, the fifth being the
auto start sound - so 4 beeps and then the start (the human's spec).

The timings are FRC's; change them here.
"""

COUNTDOWN_S = 5
AUTO_S = 15
PAUSE_S = 5
TELEOP_S = 135
ENDGAME_S = 20            # seconds left in TELEOP when the endgame alert plays

IDLE = "IDLE"
COUNTDOWN = "COUNTDOWN"
AUTO = "AUTO"
PAUSE = "PAUSE"
TELEOP = "TELEOP"
OVER = "OVER"
ABORTED = "ABORTED"
RUNNING = (COUNTDOWN, AUTO, PAUSE, TELEOP)

# sound key -> file in pc/Game Sounds
SOUNDS = {
    "countdown": "Count Down.wav",
    "auto_start": "Auto Start Sound.wav",
    "auto_end": "Auto End And Game End.wav",
    "teleop_start": "TeleOp Start Sound.wav",
    "endgame": "Endgame Alert.wav",
    "game_end": "Auto End And Game End.wav",
}


def schedule():
    """[(ms after Start, kind, arg)] in order. kind: phase / enable /
    disable / sound. At one moment the robot's enable state changes first,
    then the phase, then the sound."""
    ev = [(0, "phase", COUNTDOWN)]
    for s in range(1, COUNTDOWN_S):
        ev.append((s * 1000, "sound", "countdown"))
    t = COUNTDOWN_S * 1000
    ev += [(t, "enable", AUTO), (t, "phase", AUTO), (t, "sound", "auto_start")]
    t += AUTO_S * 1000
    ev += [(t, "disable", PAUSE), (t, "phase", PAUSE), (t, "sound", "auto_end")]
    t += PAUSE_S * 1000
    ev += [(t, "enable", TELEOP), (t, "phase", TELEOP), (t, "sound", "teleop_start")]
    ev.append((t + (TELEOP_S - ENDGAME_S) * 1000, "sound", "endgame"))
    t += TELEOP_S * 1000
    ev += [(t, "disable", OVER), (t, "phase", OVER), (t, "sound", "game_end")]
    return ev


def _ceil_s(ms):
    return max(0, -(-ms // 1000))


class Match:
    def __init__(self):
        self.phase = IDLE
        self.reason = None            # why it was aborted
        self.start_ms = None
        self._events = schedule()
        self._next = 0

    @property
    def running(self):
        return self.phase in RUNNING

    def start(self, now_ms):
        self._events = schedule()
        self._next = 0
        self.start_ms = now_ms
        self.reason = None
        self.phase = COUNTDOWN

    def abort(self, reason):
        if self.running:
            self.phase = ABORTED
            self.reason = reason

    def update(self, now_ms):
        """Every event that has come due since the last call, in order -
        each exactly once, even after a stall."""
        due = []
        if not self.running:
            return due
        elapsed = now_ms - self.start_ms
        while self._next < len(self._events) and self._events[self._next][0] <= elapsed:
            _, kind, arg = self._events[self._next]
            self._next += 1
            if kind == "phase":
                self.phase = arg
            due.append((kind, arg))
        return due

    def clock(self, now_ms):
        """(seconds left in this phase, or None; in the endgame?)"""
        if self.phase in (IDLE, ABORTED):
            return None, False
        if self.phase == OVER:
            return 0, False
        elapsed = now_ms - self.start_ms
        end = COUNTDOWN_S * 1000
        if self.phase == COUNTDOWN:
            return _ceil_s(end - elapsed), False
        end += AUTO_S * 1000
        if self.phase == AUTO:
            return _ceil_s(end - elapsed), False
        end += PAUSE_S * 1000
        if self.phase == PAUSE:
            return _ceil_s(end - elapsed), False
        left = _ceil_s(end + TELEOP_S * 1000 - elapsed)
        return left, left <= ENDGAME_S


def mmss(seconds):
    return "%d:%02d" % (seconds // 60, seconds % 60)
