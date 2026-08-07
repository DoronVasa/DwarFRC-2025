"""
MAG3110 3-axis magnetometer over I2C.

Only the horizontal plane is used: heading comes from atan2 of two axes,
so the robot must be roughly level. There is no accelerometer to tilt-
compensate with, and on a 1kg mecanum base that stays on the floor, that
is a fair trade.

## Read this before trusting the heading

A magnetometer bolted to a chassis with four motors is in a hostile
place. Three separate effects, in rough order of how much trouble they
cause:

1. **Hard iron** - the steel and permanent magnets in the motors add a
   fixed offset to the field vector in the body frame. This is by far the
   largest error and it is correctable: that is what MAG_HARD_IRON is
   for, and why the calibration routine exists. Uncalibrated, heading
   error of tens of degrees is normal, not a fault.
2. **Current-dependent distortion** - the field from motor current is not
   fixed, it scales with throttle. Calibration cannot remove it because
   it is not constant. This shows up as heading drifting while driving
   hard and settling when you stop. Mounting the sensor as far from the
   motors and their leads as the chassis allows is the only real fix.
3. **The environment** - a steel table, a laptop, a phone. The magnitude
   check below catches the gross cases and marks the reading unhealthy
   rather than quietly returning a wrong number.

The drivetrain reacts to `healthy` going False by falling back to
robot-oriented driving, because a robot steered in a frame that is
silently wrong is worse than one steered in an honest one.
"""

import math

from machine import I2C, Pin

import constants
from clock import now_ms

# Registers
_DR_STATUS = 0x00
_OUT_X_MSB = 0x01
_WHO_AM_I = 0x07
_CTRL_REG1 = 0x10
_CTRL_REG2 = 0x11

# CTRL_REG1: DR=000 + OS=00 -> 80Hz output, 16x oversampling; AC=1 active.
_CTRL_REG1_ACTIVE = 0x01
# CTRL_REG2: AUTO_MRST_EN (degauss each read) | RAW (skip the chip's own
# offset registers - hard-iron correction is done here instead, where it
# is visible and testable).
_CTRL_REG2_CONFIG = 0xA0


def _signed16(hi, lo):
    value = (hi << 8) | lo
    return value - 65536 if value & 0x8000 else value


def wrap_pi(angle):
    """Wrap radians to (-pi, pi]. Used anywhere two headings are subtracted."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


class MAG3110:
    def __init__(self, i2c=None, address=None):
        self.address = address or constants.MAG3110_ADDR
        self.i2c = i2c
        self.present = False
        self.healthy = False
        self.error = None

        self.raw = (0, 0, 0)
        self.corrected = (0.0, 0.0)
        self.magnitude = 0.0
        self.heading_rad = 0.0

        self._fx = None            # filtered unit vector, wrap-safe
        self._fy = None
        self._last_good_ms = None
        self._last_read_ms = 0
        self.reads_ok = 0
        self.reads_failed = 0
        self.rejected_magnitude = 0

        self._cal_active = False
        self._cal = None

    # ----------------------------------------------------------------- setup
    def init(self, i2c=None):
        """Bring the sensor up. Returns True on success; never raises, so a
        missing sensor degrades the robot to robot-oriented driving rather
        than preventing it from booting."""
        try:
            if i2c is not None:
                self.i2c = i2c
            if self.i2c is None:
                self.i2c = I2C(
                    0,
                    sda=Pin(constants.I2C0_SDA),
                    scl=Pin(constants.I2C0_SCL),
                    freq=constants.I2C0_FREQ,
                )

            who = self.i2c.readfrom_mem(self.address, _WHO_AM_I, 1)[0]
            if who != constants.MAG_WHO_AM_I:
                self.error = "WHO_AM_I 0x%02X (expected 0x%02X)" % (
                    who, constants.MAG_WHO_AM_I)
                return False

            # Must be in standby to write CTRL_REG2.
            self.i2c.writeto_mem(self.address, _CTRL_REG1, bytes([0x00]))
            self.i2c.writeto_mem(self.address, _CTRL_REG2,
                                 bytes([_CTRL_REG2_CONFIG]))
            self.i2c.writeto_mem(self.address, _CTRL_REG1,
                                 bytes([_CTRL_REG1_ACTIVE]))
            self.present = True
            self.error = None
            return True
        except Exception as exc:
            self.error = repr(exc)
            self.present = False
            return False

    # ------------------------------------------------------------------ read
    def update(self, now=None):
        """Poll once. Cheap enough for the 50Hz control tick (~200us at
        400kHz). Returns True if a good sample was taken."""
        if not self.present:
            self.healthy = False
            return False

        t = now_ms() if now is None else now
        if t - self._last_read_ms < constants.MAG_READ_PERIOD_MS:
            return False
        self._last_read_ms = t

        try:
            data = self.i2c.readfrom_mem(self.address, _OUT_X_MSB, 6)
        except Exception as exc:
            self.reads_failed += 1
            self.error = repr(exc)
            self._check_stale(t)
            return False

        x = _signed16(data[0], data[1])
        y = _signed16(data[2], data[3])
        z = _signed16(data[4], data[5])
        self.raw = (x, y, z)
        self.reads_ok += 1

        if self._cal_active:
            self._cal_accumulate(x, y)

        cx = (x - constants.MAG_HARD_IRON["x"]) * constants.MAG_SOFT_IRON["x"]
        cy = (y - constants.MAG_HARD_IRON["y"]) * constants.MAG_SOFT_IRON["y"]
        self.corrected = (cx, cy)

        magnitude = math.sqrt(cx * cx + cy * cy)
        self.magnitude = magnitude

        # Reject swamped or dead readings instead of turning them into a
        # confident wrong heading.
        if (magnitude < constants.MAG_FIELD_MIN_LSB
                or magnitude > constants.MAG_FIELD_MAX_LSB):
            self.rejected_magnitude += 1
            self._check_stale(t)
            return False

        ux, uy = cx / magnitude, cy / magnitude
        alpha = constants.MAG_FILTER_ALPHA
        if self._fx is None:
            self._fx, self._fy = ux, uy
        else:
            # Filter the unit vector, not the angle: averaging degrees
            # across the +/-180 seam produces a heading pointing backwards.
            self._fx += alpha * (ux - self._fx)
            self._fy += alpha * (uy - self._fy)

        raw_angle = math.atan2(self._fy, self._fx)
        self.heading_rad = wrap_pi(
            constants.MAG_HEADING_SIGN * raw_angle
            + math.radians(constants.MAG_HEADING_OFFSET_DEG))

        self._last_good_ms = t
        self.healthy = True
        self.error = None
        return True

    def _check_stale(self, t):
        if (self._last_good_ms is None
                or t - self._last_good_ms > constants.MAG_STALE_MS):
            self.healthy = False

    def heading_deg(self):
        return math.degrees(self.heading_rad)

    def age_ms(self, now=None):
        if self._last_good_ms is None:
            return None
        return (now_ms() if now is None else now) - self._last_good_ms

    # ----------------------------------------------------------- calibration
    def start_calibration(self):
        """Begin accumulating hard-iron min/max. Spin the robot slowly
        through at least two full turns while this runs."""
        self._cal = {"xmin": 1e9, "xmax": -1e9, "ymin": 1e9, "ymax": -1e9,
                     "n": 0}
        self._cal_active = True

    def _cal_accumulate(self, x, y):
        c = self._cal
        if x < c["xmin"]:
            c["xmin"] = x
        if x > c["xmax"]:
            c["xmax"] = x
        if y < c["ymin"]:
            c["ymin"] = y
        if y > c["ymax"]:
            c["ymax"] = y
        c["n"] += 1

    def finish_calibration(self):
        """Stop and return the computed constants, or None if the spin was
        too short to be meaningful."""
        self._cal_active = False
        c = self._cal
        if not c or c["n"] < 100:
            return None

        span_x = c["xmax"] - c["xmin"]
        span_y = c["ymax"] - c["ymin"]
        if span_x < 50 or span_y < 50:
            # The robot did not actually turn far enough for the field
            # vector to sweep a circle; the numbers would be garbage.
            return None

        offset_x = (c["xmax"] + c["xmin"]) / 2.0
        offset_y = (c["ymax"] + c["ymin"]) / 2.0
        mean_span = (span_x + span_y) / 2.0
        return {
            "hard_iron": {"x": round(offset_x, 1), "y": round(offset_y, 1)},
            "soft_iron": {"x": round(mean_span / span_x, 4),
                          "y": round(mean_span / span_y, 4)},
            "samples": c["n"],
        }

    @property
    def calibrating(self):
        return self._cal_active

    # ------------------------------------------------------------- telemetry
    def telemetry(self):
        return {
            "mag_ok": self.healthy,
            "mag_present": self.present,
            "mag_heading_deg": round(self.heading_deg(), 1),
            "mag_field": round(self.magnitude, 0),
            "mag_reads": self.reads_ok,
            "mag_failed": self.reads_failed,
            "mag_rejected": self.rejected_magnitude,
            "mag_calibrating": self._cal_active,
            "mag_error": self.error,
        }
