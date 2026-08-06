"""
RobotContainer - where logical actions meet commands.

The PC sends logical action names ("intake_toggle"), never physical
button indices. Remapping which physical button does what is a PC-side
JSON edit; this file only ever deals in names that mean something.

No bindings are configured yet because no mechanisms exist. The plumbing
is here and tested by the Phase 1 smoke test (an unbound action is
counted and reported in telemetry, not silently dropped).
"""

HELD = "held"
PRESSED = "pressed"
TOGGLE = "toggle"


class RobotContainer:
    def __init__(self, scheduler, state):
        self.scheduler = scheduler
        self.state = state
        self._bindings = {}          # action -> (mode, command)
        self._held_active = {}       # action -> command currently running
        self._toggled = set()
        self.unbound_actions = {}    # action -> count, surfaced in telemetry
        self.configure_bindings()

    # ------------------------------------------------------------ binding
    def bind_held(self, action, command):
        """Run while the action is held, cancel on release (whileTrue)."""
        self._bindings[action] = (HELD, command)

    def bind_pressed(self, action, command):
        """Schedule once on the press edge (onTrue)."""
        self._bindings[action] = (PRESSED, command)

    def bind_toggle(self, action, command):
        """Press to start, press again to cancel (toggleOnTrue)."""
        self._bindings[action] = (TOGGLE, command)

    def configure_bindings(self):
        """Bind logical actions to commands here.

        Phase 2 example, once a drivebase exists:

            self.bind_held("precision_mode", PrecisionDriveCommand(self.drive))
            self.bind_pressed("reset_heading", InstantCommand(
                self.drive.zero_heading, (self.drive,), name="ZeroHeading"))
        """
        pass

    # --------------------------------------------------------------- tick
    def poll(self, enabled):
        """Translate the current action state into scheduler activity.

        Edges are drained every tick regardless of enabled state, so a
        press that happened while disabled cannot fire late on enable.
        """
        pressed, released = self.state.take_edges()
        held = set(self.state.actions_held)

        if not enabled:
            for action, command in list(self._held_active.items()):
                self.scheduler.cancel(command)
                del self._held_active[action]
            self._toggled.clear()
            return

        for action in pressed:
            binding = self._bindings.get(action)
            if binding is None:
                self._note_unbound(action)
                continue
            mode, command = binding
            if mode == PRESSED:
                self.scheduler.schedule(command)
            elif mode == TOGGLE:
                if action in self._toggled:
                    self.scheduler.cancel(command)
                    self._toggled.discard(action)
                else:
                    if self.scheduler.schedule(command):
                        self._toggled.add(action)

        for action, binding in self._bindings.items():
            mode, command = binding
            if mode != HELD:
                continue
            if action in held and action not in self._held_active:
                if self.scheduler.schedule(command):
                    self._held_active[action] = command
            elif action not in held and action in self._held_active:
                self.scheduler.cancel(command)
                del self._held_active[action]

        for action in released:
            if action not in self._bindings:
                self._note_unbound(action)

        # A toggled command that ended on its own should re-arm.
        for action in list(self._toggled):
            _, command = self._bindings[action]
            if not self.scheduler.is_scheduled(command):
                self._toggled.discard(action)

    def _note_unbound(self, action):
        self.unbound_actions[action] = self.unbound_actions.get(action, 0) + 1

    def telemetry(self):
        return {
            "actions_held": list(self.state.actions_held),
            "actions_bound": len(self._bindings),
            "actions_unbound": self.unbound_actions,
        }
