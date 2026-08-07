"""
Drivetrain commands.

`DriveCommand` is the drivetrain's default command: it runs whenever the
robot is enabled and nothing else has claimed the drivetrain, which is
exactly the FRC teleop model.

The three utility commands deliberately declare *no* requirements. None
of them moves a motor, and declaring the drivetrain would displace
DriveCommand for a tick, producing a visible stutter every time you press
the re-zero button.
"""

from command_based.command import Command


class DriveCommand(Command):
    """Reads operator intent from the shared control state and drives.

    Note what this does not do: touch the network, or decide whether it is
    safe to run. It only ever runs when the scheduler is enabled, and the
    scheduler is only enabled when the watchdog is happy.
    """

    def __init__(self, drivetrain, control_state):
        Command.__init__(self, (drivetrain,), name="DriveCommand")
        self.drivetrain = drivetrain
        self.state = control_state

    def initialize(self):
        self.drivetrain.stop()

    def execute(self):
        self.drivetrain.drive(self.state.vx, self.state.vy, self.state.omega)

    def end(self, interrupted):
        self.drivetrain.stop()


class ResetFieldForwardCommand(Command):
    """Re-zero the field-oriented reference to the current heading."""

    def __init__(self, drivetrain):
        Command.__init__(self, (), name="ResetFieldForward")
        self.drivetrain = drivetrain

    def initialize(self):
        self.drivetrain.reset_field_forward()

    def isFinished(self):
        return True


class ToggleFieldOrientedCommand(Command):
    def __init__(self, drivetrain):
        Command.__init__(self, (), name="ToggleFieldOriented")
        self.drivetrain = drivetrain

    def initialize(self):
        self.drivetrain.toggle_field_oriented()

    def isFinished(self):
        return True


class CalibrateHeadingCommand(Command):
    """Hard-iron calibration. Hold the binding and spin the robot slowly
    through at least two full turns, then release.

    Runs while disabled on purpose: you calibrate by turning the robot by
    hand on the bench, which is not a moment to have the drivetrain armed.
    """

    def __init__(self, drivetrain, telemetry=None):
        Command.__init__(self, (), name="CalibrateHeading")
        self.drivetrain = drivetrain
        self.telemetry = telemetry

    def _log(self, level, msg):
        if self.telemetry:
            self.telemetry.log(level, msg)

    def initialize(self):
        if not self.drivetrain.mag.present:
            self._log("WARN", "calibration skipped - no magnetometer")
            return
        self.drivetrain.mag.start_calibration()
        self._log("INFO", "calibrating: spin the robot slowly, 2+ full turns")

    def end(self, interrupted):
        result = self.drivetrain.mag.finish_calibration()
        if result is None:
            self._log("WARN", "calibration discarded - not enough rotation. "
                              "Spin further and hold the button longer.")
            return
        self._log("INFO", "calibration done, %d samples" % result["samples"])
        self._log("INFO", "MAG_HARD_IRON = %r" % (result["hard_iron"],))
        self._log("INFO", "MAG_SOFT_IRON = %r" % (result["soft_iron"],))
        self._log("INFO", "paste both into pico/constants.py and redeploy")

    def runsWhenDisabled(self):
        return True
