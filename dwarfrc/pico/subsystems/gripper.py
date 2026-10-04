"""
Gripper: the roller motor on GRIPPER TB6612 channel A.

Speeds are SIGNED: + pulls a coral in, - pushes it out (scoring). That is
the one place in the coral path where the sign carries meaning, because a
routine has to say which way. MECHANISM_INVERTED["gripper"] makes the
wiring agree with it.
"""

from command_based.subsystem import Subsystem
from hal.tb6612 import build_mechanism_motors


class Gripper(Subsystem):
    def __init__(self, expander=None):
        Subsystem.__init__(self, "Gripper")
        self.expander = expander
        self.motor = None
        self.speed = 0.0

    def setup(self):
        self.motor = build_mechanism_motors(("gripper",), self.expander)["gripper"]
        self.stop()

    def set(self, speed):
        self.speed = max(-1.0, min(1.0, float(speed)))
        if self.motor is not None:
            self.motor.set(self.speed)

    def stop(self):
        self.speed = 0.0
        if self.motor is not None:
            self.motor.stop()

    def telemetry(self):
        return {"gripper_duty": (round(self.motor.duty(), 3)
                                 if self.motor is not None else None)}
