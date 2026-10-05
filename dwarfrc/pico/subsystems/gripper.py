"""
Gripper: the roller motor on GRIPPER TB6612 channel A.

Speeds are SIGNED: + pulls a coral in, - pushes it out (scoring). That is
the one place in the coral path where the sign carries meaning, because a
routine has to say which way. MECHANISM_INVERTED["gripper"] makes the
wiring agree with it.

The override (R1 held, ReverseGripperCommand) wins over whatever speed the
command in charge asked for, without taking the subsystem away from it:
a routine, homing or Hold keeps running and keeps the elevator and arm
where they are, and when the override lets go the gripper returns to the
speed that command last set. stop() clears both.
"""

from command_based.subsystem import Subsystem
from hal.tb6612 import build_mechanism_motors


def _clamp(speed):
    return max(-1.0, min(1.0, float(speed)))


class Gripper(Subsystem):
    def __init__(self, expander=None):
        Subsystem.__init__(self, "Gripper")
        self.expander = expander
        self.motor = None
        self.speed = 0.0              # what the command in charge asked for
        self.override = None          # R1's speed while it is held

    def setup(self):
        self.motor = build_mechanism_motors(("gripper",), self.expander)["gripper"]
        self.stop()

    def set(self, speed):
        self.speed = _clamp(speed)
        self._apply()

    def set_override(self, speed):
        """A speed that wins over set() until cleared with None."""
        self.override = None if speed is None else _clamp(speed)
        self._apply()

    def _apply(self):
        if self.motor is not None:
            self.motor.set(self.speed if self.override is None
                           else self.override)

    def stop(self):
        self.speed = 0.0
        self.override = None
        if self.motor is not None:
            self.motor.stop()

    def telemetry(self):
        return {"gripper_duty": (round(self.motor.duty(), 3)
                                 if self.motor is not None else None),
                "gripper_override": self.override is not None}
