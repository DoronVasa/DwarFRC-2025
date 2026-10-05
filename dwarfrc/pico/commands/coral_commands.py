"""
Coral path commands: intake (L2), unjam (L1), the automatic pickup
reverse, and the state machine reset (force EMPTY, D-pad left).

## Who wins when they collide

All three motor commands require the Intake subsystem, so the scheduler
lets only one run at a time. The rules, and how they are enforced:

- **The pickup reverse beats L2.** It is scheduled the moment the cradle
  flags a coral and interrupts an intake in progress. It is not
  interruptible, so pressing L2 during it does nothing.
- **L2 held through the reverse does not resume intake.** A held binding
  that was interrupted stays "used" until the button is released
  (WPILib whileTrue semantics, robot_container.poll). And once a coral is
  flagged the robot is no longer EMPTY, so even a fresh press is ignored:
  IntakeCoralCommand only runs while the state machine says EMPTY.
- **L1 beats L2.** Unjam is not interruptible, so L2 cannot cut it off.
  If L1 is pressed during the pickup reverse it waits for the reverse to
  finish, then takes over - both are pushing coral out anyway.
- **Force EMPTY always works.** The reset requires nothing, so nothing can
  block it, and it runs while disabled because it moves nothing.

A scoring-end routine whose steps name `intake` or `straightinator` also
requires the Intake (commands/routine.py) and so interrupts all of the
above while it runs. None of the shipped routines does.
"""

import constants
from clock import now_ms
from command_based.command import Command


class IntakeCoralCommand(Command):
    """L2 held: pull a coral in - but only while the robot is EMPTY. In any
    other state it ends at once without moving, which is how "ignore L2
    unless EMPTY" is enforced."""

    def __init__(self, intake, state_machine):
        Command.__init__(self, (intake,), name="IntakeCoral")
        self.intake = intake
        self.state_machine = state_machine

    def execute(self):
        if self.state_machine.can_intake():
            self.intake.take_in()

    def isFinished(self):
        return not self.state_machine.can_intake()

    def end(self, interrupted):
        self.intake.stop()


class UnjamCommand(Command):
    """L1 held: run both backwards to clear a jam. Works in every state."""

    def __init__(self, intake):
        Command.__init__(self, (intake,), name="Unjam")
        self.intake = intake

    def execute(self):
        self.intake.push_out(constants.UNJAM_INTAKE_SPEED,
                             constants.UNJAM_STRAIGHTINATOR_SPEED, "unjam")

    def end(self, interrupted):
        self.intake.stop()

    def isInterruptible(self):
        return False


class PickupReverseCommand(Command):
    """Scheduled by the state machine when the cradle flags a coral: both
    motors backwards for PICKUP_REVERSE_MS, so a second coral that came
    in with the first is spat back out."""

    def __init__(self, intake):
        Command.__init__(self, (intake,), name="PickupReverse")
        self.intake = intake
        self._start = 0

    def initialize(self):
        self._start = now_ms()

    def execute(self):
        self.intake.push_out(constants.PICKUP_REVERSE_INTAKE_SPEED,
                             constants.PICKUP_REVERSE_STRAIGHTINATOR_SPEED,
                             "pickup_reverse")

    def isFinished(self):
        return now_ms() - self._start >= constants.PICKUP_REVERSE_MS

    def end(self, interrupted):
        self.intake.stop()

    def isInterruptible(self):
        return False


class ResetStateCommand(Command):
    """Force EMPTY (D-pad left): put the state machine back to EMPTY, whatever it is
    doing. The escape hatch for a coral that fell out, a false detection,
    or any state the software got wrong."""

    def __init__(self, state_machine):
        Command.__init__(self, (), name="ResetState")
        self.state_machine = state_machine

    def initialize(self):
        self.state_machine.reset()

    def isFinished(self):
        return True

    def runsWhenDisabled(self):
        return True
