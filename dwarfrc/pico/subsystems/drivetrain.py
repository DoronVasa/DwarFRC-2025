"""
Mecanum drivetrain.

Convention throughout (WPILib's, so it transfers):
  +vx    = forward, away from the driver
  +vy    = left
  +omega = counter-clockwise
  heading increases counter-clockwise

## Field-oriented control

"Forward on the stick means the robot moves away from the driver,
whatever direction the robot is pointing." Implemented by rotating the
translation vector from the field frame into the robot frame by the
robot's current heading, before the kinematics run. Rotation (omega) is
never transformed - spinning is spinning in either frame.

The reference heading ("forward") is captured once, from the first
trustworthy magnetometer reading after power-on, and can be re-captured
at any time from a controller binding. Re-zeroing is the standard fix for
accumulated heading error: point the robot away from yourself, press the
button, carry on.

If the magnetometer is absent or unhealthy, this falls back to
robot-oriented automatically and says so in telemetry. A robot steered in
a frame that is silently wrong is worse than one steered in an honest
one.
"""

import math

import constants
from command_based.subsystem import Subsystem
from hal.mag3110 import MAG3110, wrap_pi
from hal.tb6612 import build_drive_motors

# Wheel order used everywhere in this module.
WHEELS = ("front_left", "front_right", "back_left", "back_right")


def field_to_robot(vx, vy, heading_rad):
    """Rotate a field-frame translation vector into the robot frame.

    Rotating by -heading, because the robot's frame is rotated by
    +heading relative to the field.
    """
    c = math.cos(heading_rad)
    s = math.sin(heading_rad)
    return vx * c + vy * s, -vx * s + vy * c


def mecanum_wheel_speeds(vx, vy, omega):
    """Normalized inverse kinematics for an X-roller mecanum base.

    Returns {wheel: speed} with every value in [-1, 1], desaturated
    together so the *ratios* survive - scaling wheels independently would
    change the direction of travel, not just the speed.

    Uses the normalized form rather than the m/s form because track width
    and wheelbase have not been measured. The cost is that omega is in
    arbitrary units rather than rad/s, which only matters for odometry -
    and there is no odometry without encoders anyway.
    """
    speeds = {
        "front_left": vx - vy - omega,
        "front_right": vx + vy + omega,
        "back_left": vx + vy - omega,
        "back_right": vx - vy + omega,
    }
    peak = max(abs(v) for v in speeds.values())
    if peak > 1.0:
        for name in speeds:
            speeds[name] /= peak
    return speeds


class Drivetrain(Subsystem):
    def __init__(self, telemetry=None, i2c=None, expander=None):
        """`i2c` is the shared bus (the magnetometer is on it) and
        `expander` the MCP23017 carrying the wheels' direction pins. Both
        are built once by RobotContainer, because neither belongs to the
        drivetrain alone."""
        Subsystem.__init__(self, "Drivetrain")
        self._telemetry = telemetry
        self.motors = {}
        self.mag = MAG3110()
        self.i2c = i2c
        self.expander = expander
        self._direction_ok = None          # last expander health logged

        self.field_oriented = constants.FIELD_ORIENTED_DEFAULT
        self.field_forward_rad = None      # None = not captured yet
        self.forward_captured_ms = None

        self._commanded = (0.0, 0.0, 0.0)
        self._wheel_speeds = dict((w, 0.0) for w in WHEELS)
        self._using_field_frame = False

    def _log(self, level, msg):
        if self._telemetry:
            self._telemetry.log(level, msg)

    # ----------------------------------------------------------------- setup
    def setup(self):
        """Construct hardware. Separate from __init__ so nothing touches a
        pin until the boot sequence says so."""
        self.motors = build_drive_motors(self.expander)
        self.stop()
        if self.expander is not None:
            self._direction_ok = self.expander.healthy

        scales = ", ".join(
            "%s=%.3f" % (n, m.speed_scale) for n, m in sorted(self.motors.items()))
        if constants.SPEED_MATCH_ENABLED:
            slowest = min(constants.MOTOR_FREE_RPM.values())
            self._log("INFO", "speed match ON, all wheels capped to %.0f RPM (%s)"
                      % (slowest, scales))
        else:
            self._log("WARN", "speed match OFF - wheels will not track straight "
                              "unless all four motors are geared alike")

        if not constants.MAG_ENABLED:
            self._log("WARN", "magnetometer disabled in constants; "
                              "robot-oriented drive only")
            self.field_oriented = False
            return

        if self.mag.init(self.i2c):
            self._log("INFO", "MAG3110 online; capturing forward on first "
                              "trustworthy reading")
        else:
            self._log("ERROR", "MAG3110 init failed (%s) - falling back to "
                               "robot-oriented drive" % self.mag.error)

    # -------------------------------------------------------------- periodic
    def periodic(self):
        """Sensor reads only. Runs every tick, enabled or not, so heading is
        already settled and 'forward' already captured before the robot is
        ever armed."""
        self.mag.update()
        self._watch_direction_control()

        if self.field_forward_rad is None and self.mag.healthy:
            self._capture_forward("power-on")

    def _watch_direction_control(self):
        """Log the edges of expander health. While it is down, every wheel
        refuses to drive (see hal/tb6612.py), and the operator should
        hear why rather than find a robot that silently will not move."""
        if self.expander is None or self.expander.healthy == self._direction_ok:
            return
        self._direction_ok = self.expander.healthy
        if self._direction_ok:
            self._log("INFO", "MCP23017 answering again - wheels can drive")
        else:
            self._log("ERROR", "MCP23017 lost (%s) - wheels held stopped "
                               "until it answers" % self.expander.error)

    # -------------------------------------------------------------- heading
    def _capture_forward(self, reason):
        self.field_forward_rad = self.mag.heading_rad
        self.forward_captured_ms = self.mag.age_ms()
        self._log("INFO", "field forward set to %.1f deg (%s)"
                  % (math.degrees(self.field_forward_rad), reason))

    def reset_field_forward(self):
        """Re-zero: whatever the robot is pointing at right now becomes
        'away from the driver'."""
        if not self.mag.healthy:
            self._log("WARN", "cannot reset forward - magnetometer unhealthy")
            return False
        self._capture_forward("operator reset")
        return True

    def heading_rel_rad(self):
        """Heading relative to the captured forward, wrapped to +/-pi."""
        if self.field_forward_rad is None or not self.mag.healthy:
            return 0.0
        return wrap_pi(self.mag.heading_rad - self.field_forward_rad)

    def field_frame_available(self):
        return (self.field_oriented
                and self.mag.healthy
                and self.field_forward_rad is not None)

    def set_field_oriented(self, value):
        self.field_oriented = bool(value)
        self._log("INFO", "drive frame -> %s"
                  % ("field-oriented" if value else "robot-oriented"))

    def toggle_field_oriented(self):
        self.set_field_oriented(not self.field_oriented)

    # ----------------------------------------------------------------- drive
    def drive(self, vx, vy, omega):
        """Command the base. Inputs are field-frame if field-oriented is
        active and the heading is trustworthy, robot-frame otherwise."""
        self._commanded = (vx, vy, omega)

        use_field = self.field_frame_available()
        self._using_field_frame = use_field
        if use_field:
            vx, vy = field_to_robot(vx, vy, self.heading_rel_rad())

        speeds = mecanum_wheel_speeds(vx, vy, omega)
        self._wheel_speeds = speeds
        for name, speed in speeds.items():
            self.motors[name].set(speed)

    def stop(self):
        """Failsafe hook. Called every tick while disabled or failsafed."""
        self._commanded = (0.0, 0.0, 0.0)
        for name in self._wheel_speeds:
            self._wheel_speeds[name] = 0.0
        for motor in self.motors.values():
            motor.stop()

    # ------------------------------------------------------------- telemetry
    def telemetry(self):
        data = {
            "field_oriented": self.field_oriented,
            "field_frame_active": self._using_field_frame,
            "field_forward_deg": (
                None if self.field_forward_rad is None
                else round(math.degrees(self.field_forward_rad), 1)),
            "heading_deg": (
                round(self.mag.heading_deg(), 1) if self.mag.healthy else None),
            "heading_rel_deg": round(math.degrees(self.heading_rel_rad()), 1),
            "speed_match": constants.SPEED_MATCH_ENABLED,
            "wheel_speeds": dict(
                (w, round(self._wheel_speeds.get(w, 0.0), 3)) for w in WHEELS),
            "wheel_duty": dict(
                (w, round(self.motors[w].duty(), 3)) for w in WHEELS
            ) if self.motors else {},
        }
        data.update(self.mag.telemetry())
        return data
