"""
Intake + straightinator: the front of the coral path.

One subsystem, two motors, because they always run together - when the
intake spins, so does the straightinator. Making them a single subsystem
turns "together" into a structural fact: the scheduler hands both motors
to one command at a time, so no command can ever drive one without
deciding what the other does.

Direction convention: positive pulls coral IN (toward the cradle).
MECHANISM_INVERTED in constants.py is where a motor that turns the wrong
way is fixed - never here, and never with a negative speed.

This file only knows how to run the motors. When they run, and in which
state, is decided by the commands in commands/coral_commands.py and the
state machine in state_machine.py.
"""

import constants
from command_based.subsystem import Subsystem
from hal.tb6612 import build_mechanism_motors

MOTOR_NAMES = ("intake", "straightinator")


def fraction(value):
    """A tuning speed as a 0..1 magnitude. Out-of-range values are clamped
    here and reported at boot by constants.check_fractions()."""
    value = float(value)
    if value < 0.0:
        return 0.0
    if value > 1.0:
        return 1.0
    return value


class Intake(Subsystem):
    def __init__(self, expander=None):
        Subsystem.__init__(self, "Intake")
        self.expander = expander
        self.motors = {}
        self.mode = "stopped"         # stopped / intake / pickup_reverse / unjam

    def setup(self):
        """Construct hardware. Separate from __init__ so nothing touches a
        pin until the boot sequence says so."""
        self.motors = build_mechanism_motors(MOTOR_NAMES, self.expander)
        self.stop()

    # ------------------------------------------------------------ actions
    def take_in(self):
        """L2: pull coral in at the INTAKE speeds."""
        self._run(fraction(constants.INTAKE_SPEED),
                  fraction(constants.STRAIGHTINATOR_SPEED), "intake")

    def push_out(self, intake_speed, straightinator_speed, mode):
        """Run both backwards. Speeds are 0..1 magnitudes; this method
        supplies the direction."""
        self._run(-fraction(intake_speed),
                  -fraction(straightinator_speed), mode)

    def run(self, intake, straightinator, mode="routine"):
        """Signed speeds, -1..1, + pulls coral in. For routines that drive
        the coral path; the buttons use take_in() / push_out()."""
        self._run(intake, straightinator, mode)

    def _run(self, intake, straightinator, mode):
        self.mode = mode
        self.motors["intake"].set(intake)
        self.motors["straightinator"].set(straightinator)

    def stop(self):
        """Failsafe hook: called every tick while disabled or failsafed."""
        self.mode = "stopped"
        for motor in self.motors.values():
            motor.stop()

    # ------------------------------------------------------------ telemetry
    def telemetry(self):
        return {
            "intake_mode": self.mode,
            "intake_duty": dict(
                (name, round(m.duty(), 3)) for name, m in self.motors.items()),
        }
