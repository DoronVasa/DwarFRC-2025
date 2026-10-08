"""
Runs a match (game/match.py) against the driver station: enables and
disables the robot when the match says, plays the sounds, and tells the
robot at the start that a coral is preloaded in its cradle. No Qt: the
enable switch, the sounds and the log are passed in, so the host tests
drive a whole match with fakes.

Safety rules, all of them deliberate:

- **Any disable the game did not ask for ends the game** - Space, Enter,
  the DISABLE button, clicking ENABLED, the link or the controller lost.
  It is never "paused": the game would otherwise re-enable the robot at
  teleop on its own, after the operator had stopped it.
- **While a game runs, only the game enables.** The enable button is
  locked; disabling is never locked.
- **The game cannot start** without a link and a controller (the same
  rule as the enable button), or with the elevator's safety latch set:
  only the home button clears that, and a match must not start on it.
- If the robot cannot be enabled when a period starts (link or controller
  gone meanwhile), the game ends there.

The preloaded coral: `game_preload_coral` is sent - like a button press -
at Start and every PRELOAD_RESEND_MS during the countdown until telemetry
shows the robot in the state the robot says it preloads to
(`game_preload_state`: GAME_PRELOAD_STATE in pico/constants.py -
CORAL_IN_GRIPPER, or HANDOFF for a coral in the cradle), because one UDP
frame can be lost. The robot is disabled then; it homes on the auto
enable, and from HANDOFF runs the handoff.
"""

from game import match as m

PRELOAD_ACTION = "game_preload_coral"
PRELOAD_RESEND_MS = 250
# Firmware from before GAME_PRELOAD_STATE does not say: it preloads HANDOFF.
DEFAULT_PRELOAD_STATE = "HANDOFF"


class GameController:
    def __init__(self, enable, sounds, log=None):
        """enable: can_enable(), why_not(), is_enabled(),
        game_set_enabled(value, reason) -> bool, set_game_lock(bool)."""
        self.enable = enable
        self.sounds = sounds
        self._log = log
        self.match = m.Match()
        self.robot_state = None
        self.preload_state = DEFAULT_PRELOAD_STATE
        self.elevator_fault = None
        self.preload_pending = False
        self.preload_confirmed = False
        self._preload_sent = None
        self._changing = False        # the game itself is enabling/disabling

    # ------------------------------------------------------------ inputs
    def on_telemetry(self, msg):
        self.robot_state = msg.get("robot_state", self.robot_state)
        self.preload_state = msg.get("game_preload_state") or DEFAULT_PRELOAD_STATE
        self.elevator_fault = msg.get("elevator_fault")
        if (self.preload_pending and self._preload_sent is not None
                and self.robot_state == self.preload_state):
            self.preload_pending = False
            self.preload_confirmed = True
            self.log("INFO", "game: the robot has its preloaded coral (%s)"
                     % self.preload_state)

    def on_operator_disable(self, reason):
        """Every disable the game did not ask for."""
        if self._changing or not self.match.running:
            return
        self.abort("disabled (%s)" % (reason or "operator"))

    # ----------------------------------------------------------- control
    def why_not_start(self):
        if self.match.running:
            return "a game is running"
        if not self.enable.can_enable():
            return self.enable.why_not()
        if self.elevator_fault:
            return "elevator fault - press home first"
        return None

    def start(self, now_ms):
        why = self.why_not_start()
        if why:
            self.log("WARN", "game not started: %s" % why)
            return False
        self.sounds.load()
        self._set_enabled(False, "game: countdown")
        self.enable.set_game_lock(True)
        self.match.start(now_ms)
        self.preload_pending = True
        self.preload_confirmed = False
        self._preload_sent = None
        self.log("INFO", "game: countdown")
        return True

    def abort(self, reason):
        if not self.match.running:
            return
        self.match.abort(reason)
        self._set_enabled(False, "game ended")
        self.enable.set_game_lock(False)
        self.preload_pending = False
        self.log("WARN", "game ended: %s" % reason)

    def tick(self, now_ms):
        """Every driver-station tick, before the control frame is built.
        Returns actions to add to that frame's presses."""
        for kind, arg in self.match.update(now_ms):
            if kind == "enable":
                if not self._set_enabled(True, "game: %s" % arg.lower()):
                    self.abort("could not enable for %s: %s"
                               % (arg.lower(), self.enable.why_not()))
                    break
            elif kind == "disable":
                self._set_enabled(False, "game: %s" % arg.lower())
            elif kind == "sound":
                self.sounds.play(arg)
            elif kind == "phase":
                self._entered(arg)
        if (self.preload_pending and self.match.phase == m.COUNTDOWN
                and (self._preload_sent is None
                     or now_ms - self._preload_sent >= PRELOAD_RESEND_MS)):
            self._preload_sent = now_ms
            return [PRELOAD_ACTION]
        return []

    # ---------------------------------------------------------- internals
    def _entered(self, phase):
        if phase == m.AUTO and self.preload_pending:
            self.preload_pending = False
            self.log("WARN", "game: the robot never confirmed the preloaded "
                             "coral - it starts in %s" % (self.robot_state or
                                                          "an unknown state"))
        if phase == m.OVER:
            self.enable.set_game_lock(False)
            self.log("INFO", "game over")
        elif phase != m.COUNTDOWN:
            self.log("INFO", "game: %s" % {m.AUTO: "autonomous (driver controlled)",
                                           m.PAUSE: "disabled between periods",
                                           m.TELEOP: "teleop"}.get(phase, phase))

    def _set_enabled(self, value, reason):
        self._changing = True
        try:
            return self.enable.game_set_enabled(value, reason)
        finally:
            self._changing = False

    def log(self, level, text):
        if self._log:
            self._log(level, text)
