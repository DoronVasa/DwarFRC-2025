"""
Commands for the scoring end (elevator + arm + gripper) that are not
routines: homing, holding, and the buttons that make requests of the state
machine.

Every command that moves the scoring end requires all three subsystems, so
exactly one of them is in charge at any moment: a routine, homing, a pose
move, or - when none of those is running - HoldCommand, the default.
"""

import constants
from clock import now_ms
from command_based.command import Command


class HomeCommand(Command):
    """The elevator down at HOMING_SPEED until the current spike says it is
    on the bottom stop; that spot becomes count 0. The arm swings to its
    homing angle AT THE SAME TIME - the human's call (2026-10): the time
    saved is worth the risk of the arm meeting something on the way down.
    A homing that never sees its spike within HOMING_TIMEOUT_MS faults the
    elevator rather than drive on."""

    def __init__(self, elevator, arm, gripper, with_coral, on_done=None):
        Command.__init__(self, (elevator, arm, gripper), name="Home")
        self.elevator = elevator
        self.arm = arm
        self.gripper = gripper
        self.with_coral = with_coral
        self.on_done = on_done
        self.result = None
        self._down_since = 0

    def initialize(self):
        self.result = None
        self._down_since = now_ms()
        # The gripper is set, not left as the last routine had it: after a
        # scoring routine it would still be spinning outward.
        if self.with_coral:
            self.arm.set_target(constants.HOMING_ARM_ANGLE_WITH_CORAL)
            self.gripper.set(constants.GRIPPER_HOLD_SPEED)
        else:
            self.arm.set_target(constants.HOMING_ARM_ANGLE)
            self.gripper.set(0.0)
        if not self.elevator.start_homing():
            self.result = "fault"     # no current sensor: tripped already

    def execute(self):
        if self.result is not None:
            return
        now = now_ms()
        self.arm.control(now)
        if self.elevator.fault is not None:
            self.result = "fault"
        elif self.elevator.contact:
            self.elevator.finish_homing()
            self.result = "done"
        elif now - self._down_since > constants.HOMING_TIMEOUT_MS:
            self.elevator.trip("homing timed out: no current spike in %d ms"
                               % constants.HOMING_TIMEOUT_MS)
            self.result = "fault"
        else:
            self.elevator.drive_homing()

    def isFinished(self):
        return self.result is not None

    def end(self, interrupted):
        if self.elevator.mode == "homing":
            self.elevator.stop()      # cut short: not homed
        if self.on_done is not None:
            self.on_done(self, "interrupted" if self.result is None
                         else self.result)

    def progress(self):
        return "homing"


class HoldCommand(Command):
    """The scoring end's default command: keep the elevator on its target
    and the arm on its angle whenever nothing else owns them. Holding is the
    same closed loop as moving, so a carriage that sags is pushed back.

    While the elevator is faulted the arm is frozen where it is, not
    allowed to finish a move: after a fault nothing on the scoring end
    moves until the operator presses the home button."""

    def __init__(self, elevator, arm, gripper):
        Command.__init__(self, (elevator, arm, gripper), name="Hold")
        self.elevator = elevator
        self.arm = arm

    def execute(self):
        if self.elevator.fault is not None:
            self.arm.stop()
            return
        self.elevator.control()
        self.arm.control()


class GripperOverrideCommand(Command):
    """Held: the gripper runs one way in any state, whatever the state
    machine thinks. It requires nothing, so it never interrupts the
    routine, homing or Hold that owns the scoring end (and is never
    blocked by one): it overrides only the gripper's output, re-asserted
    every tick in case a command stopped the gripper meanwhile. Released,
    the gripper goes back to what that command asked for. The state does
    not change. Subclasses say which way and how fast."""

    direction = 1
    speed_constant = None

    def __init__(self, gripper, name):
        Command.__init__(self, (), name=name)
        self.gripper = gripper

    def execute(self):
        # Read every tick, so a constant patched at the REPL takes effect.
        speed = max(0.0, min(1.0, getattr(constants, self.speed_constant)))
        self.gripper.set_override(self.direction * speed, self.name)

    def end(self, interrupted):
        self.gripper.set_override(None, self.name)


class ReverseGripperCommand(GripperOverrideCommand):
    """R1 held: the gripper runs OUT at GRIPPER_EJECT_SPEED - for a coral
    the state machine does not know is there."""

    direction = -1
    speed_constant = "GRIPPER_EJECT_SPEED"

    def __init__(self, gripper):
        GripperOverrideCommand.__init__(self, gripper, "ReverseGripper")


class ForwardGripperCommand(GripperOverrideCommand):
    """L3 held: the gripper runs IN - its normal direction, the way the
    handoff turns it - at GRIPPER_FORWARD_SPEED, whatever a routine or
    pose is asking for (the human, 2026-11)."""

    direction = 1
    speed_constant = "GRIPPER_FORWARD_SPEED"

    def __init__(self, gripper):
        GripperOverrideCommand.__init__(self, gripper, "ForwardGripper")


class RequestCommand(Command):
    """A button that asks the state machine for something - a level, a
    score, a re-home. It requires nothing, so it can never be blocked; the
    state machine decides whether the request is allowed right now."""

    def __init__(self, name, fn, arg=None, when_disabled=False):
        Command.__init__(self, (), name=name)
        self._fn = fn
        self._arg = arg
        self._when_disabled = when_disabled

    def initialize(self):
        if self._arg is None:
            self._fn()
        else:
            self._fn(self._arg)

    def isFinished(self):
        return True

    def runsWhenDisabled(self):
        return self._when_disabled
