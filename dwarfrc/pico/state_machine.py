"""
The robot's state machine: where the coral is, and (from step 2) where
it is going.

    EMPTY --cradle flags a coral--> HANDOFF --handoff done--> CORAL_IN_GRIPPER
      ^                                                         |
      |                                          L1 / L2 / L3 / L4 (step 2)
      |                                                         |
      +---- D-pad down: from ANY state, at any time ------------+

Seven states, decided with the human (2026-10). The six they proposed -
EMPTY, CORAL_IN_GRIPPER, L1-L4 - plus HANDOFF. HANDOFF is not a resting
state: it means "a coral is in the cradle and the handoff to the gripper
is pending or running". It exists because nothing else can remember that
the coral is there: the cradle flags a coral once, on arrival, and the
gripper has no sensor. If the handoff is interrupted - the robot disabled
mid-routine, a grab that missed - this state is the only record left.

## What step 1 implements

- EMPTY -> HANDOFF when the cradle flags a coral. The pickup reverse runs
  on EVERY flag, whatever the state, to spit out a possible second coral.
- R2 intake is allowed only in EMPTY (can_intake()).
- reset(): D-pad down, back to EMPTY from anywhere, cancelling anything
  this machine started.

HANDOFF -> CORAL_IN_GRIPPER and the L1-L4 transitions arrive with the
gripper, arm and elevator in step 2, as does restarting the handoff when
the robot is re-enabled in HANDOFF. Until then a flagged coral leaves the
robot in HANDOFF, and D-pad down is how it gets back to EMPTY.

The state survives disable on purpose: disabling the robot does not move
the coral, so it must not change what the robot believes about it.
"""

from clock import now_ms
from commands.coral_commands import PickupReverseCommand

EMPTY = "EMPTY"
HANDOFF = "HANDOFF"
CORAL_IN_GRIPPER = "CORAL_IN_GRIPPER"
L1 = "L1"
L2 = "L2"
L3 = "L3"
L4 = "L4"
STATES = (EMPTY, HANDOFF, CORAL_IN_GRIPPER, L1, L2, L3, L4)


class RobotStateMachine:
    def __init__(self, scheduler, intake, telemetry=None):
        self.scheduler = scheduler
        self._telemetry = telemetry
        self.state = EMPTY
        self.since_ms = now_ms()
        self.transitions = 0

        self.pickup_reverse = PickupReverseCommand(intake)
        # Every command this machine starts. reset() cancels all of them,
        # so EMPTY after a reset really means "nothing in progress".
        self._owned = [self.pickup_reverse]

    def _log(self, level, msg):
        if self._telemetry:
            self._telemetry.log(level, msg)

    # ------------------------------------------------------------ queries
    def can_intake(self):
        """R2 does nothing unless the robot is EMPTY: one coral at a time."""
        return self.state == EMPTY

    # ------------------------------------------------------------- events
    def coral_detected(self):
        """The cradle flagged a coral. Only called while enabled."""
        # Always, whatever the state: if two coral came in together, the
        # first stays in the cradle and the second goes back out.
        self.scheduler.schedule(self.pickup_reverse)

        if self.state == EMPTY:
            self._go(HANDOFF, "cradle flagged a coral")
            self._start_handoff()
        else:
            self._log("WARN", "cradle flagged a coral while %s - a second "
                              "coral? reversing" % self.state)

    def _start_handoff(self):
        # Step 2 schedules the gripper handoff routine here.
        self._log("INFO", "no handoff routine yet (step 2) - "
                          "D-pad down returns to EMPTY")

    def reset(self):
        """D-pad down. Works from any state, at any time, enabled or not."""
        for command in self._owned:
            self.scheduler.cancel(command)
        self._go(EMPTY, "reset by the operator")

    def _go(self, new_state, reason):
        old = self.state
        self.state = new_state
        self.since_ms = now_ms()
        self.transitions += 1
        self._log("INFO", "state %s -> %s (%s)" % (old, new_state, reason))

    # ------------------------------------------------------------ telemetry
    def telemetry(self):
        return {
            "robot_state": self.state,
            "robot_state_ms": now_ms() - self.since_ms,
        }
