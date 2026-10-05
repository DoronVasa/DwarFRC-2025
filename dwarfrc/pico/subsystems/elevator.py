"""
Elevator: two continuous-rotation servos, a quadrature encoder for
position, and the INA226 on the servos' feed for contact.

Three modes:

    idle      servos at stop. Power-on, disabled, faulted, between moves.
    position  closed loop to `target` (counts from home) - the bench
              sketch's controller: arrived within ELEVATOR_TOLERANCE_COUNTS,
              speed ramping down over ELEVATOR_PROP_BAND_COUNTS, never
              below ELEVATOR_MIN_DRIVE. Holding is the same loop.
    homing    open loop DOWN at HOMING_SPEED until the current says the
              carriage is on the bottom stop.

Like every subsystem, periodic() only senses; nothing here moves unless
the command that owns the elevator calls control() / drive_homing(), and
commands only run while the robot is enabled.

## The safety latch

Outside homing, current at or above SAFETY_CURRENT_A for SAFETY_CURRENT_MS
means something is jammed or over-travelled. trip() stops the servos,
forgets home, and latches `fault`. Nothing clears it automatically - not a
re-enable, not a timeout. Only clear_fault() does, and the only caller is
the home button, which re-homes straight after. The same latch catches a lost
current sensor while moving (ARCHITECTURE.md section 14 item 7: losing the
bus must mean "elevator disabled", never "limits that never trip") and a
move that takes too long.
"""

import constants
from clock import now_ms
from command_based.subsystem import Subsystem
from hal.quadrature import QuadratureEncoder
from hal.servo import ContinuousServo

IDLE = "idle"
POSITION = "position"
HOMING = "homing"


def fraction(value):
    value = float(value)
    return 0.0 if value < 0.0 else 1.0 if value > 1.0 else value


class SpikeDetector:
    """True once a value has stayed at or above a threshold continuously
    for long enough. The threshold and time are passed on every update, so
    they always come from constants as they are now."""

    def __init__(self):
        self._since = None

    def reset(self):
        self._since = None

    def update(self, value, now, threshold, hold_ms):
        if value is None or value < threshold:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= hold_ms


class Elevator(Subsystem):
    def __init__(self, ina226=None, telemetry=None, servos=None, encoder=None):
        Subsystem.__init__(self, "Elevator")
        self.ina = ina226
        self._telemetry = telemetry
        self.servos = servos or ()
        self.encoder = encoder
        self.mode = IDLE
        self.target = None
        self.max_speed = 1.0
        self.speed = 0.0
        self.homed = False
        self.fault = None             # reason string while latched
        self.offset = 0
        self.current_a = None         # |servo current|; None = no reading
        self.contact = False          # homing: on the bottom stop
        self._safety = SpikeDetector()
        self._bottom = SpikeDetector()
        self._last_good_ms = None
        self._ticks = 0

    def _log(self, level, msg):
        if self._telemetry:
            self._telemetry.log(level, msg)

    def setup(self):
        """Construct hardware. Separate from __init__ so nothing touches a
        pin until the boot sequence says so."""
        if not self.servos:
            stop = constants.ELEVATOR_SERVO_STOP_US
            inverted = constants.ELEVATOR_SERVO_INVERTED
            self.servos = (
                ContinuousServo("elevator_left", constants.ELEVATOR_SERVO_L_PIN,
                                stop["left"], constants.ELEVATOR_SERVO_RANGE_US,
                                inverted["left"]),
                ContinuousServo("elevator_right", constants.ELEVATOR_SERVO_R_PIN,
                                stop["right"], constants.ELEVATOR_SERVO_RANGE_US,
                                inverted["right"]),
            )
        if self.encoder is None:
            self.encoder = QuadratureEncoder(
                constants.ELEVATOR_ENCODER_A, constants.ELEVATOR_ENCODER_B,
                constants.ELEVATOR_ENCODER_INVERTED)
        self.stop()

    # ------------------------------------------------------------ sensing
    def periodic(self):
        """Every tick, enabled or not: read the current, run the latch."""
        now = now_ms()
        if self.ina is not None and self.ina.update(read_bus=self._ticks % 5 == 0):
            self.current_a = abs(self.ina.current_a)
            self._last_good_ms = now
        else:
            self.current_a = None
        self._ticks += 1

        if self.mode == IDLE:
            self._safety.reset()
            self._bottom.reset()
            return
        if (self._last_good_ms is None
                or now - self._last_good_ms > constants.INA226_STALE_MS):
            self.trip("current sensor lost - no limit sensing")
            return
        if self.mode == HOMING:
            self.contact = self._bottom.update(
                self.current_a, now,
                constants.HOMING_CURRENT_A, constants.HOMING_CURRENT_MS)
        elif self._safety.update(self.current_a, now,
                                 constants.SAFETY_CURRENT_A,
                                 constants.SAFETY_CURRENT_MS):
            self.trip("current spike: %.2f A for %d ms"
                      % (self.current_a, constants.SAFETY_CURRENT_MS))

    def position(self):
        """Counts from home. Meaningless until homed - see `homed`."""
        if self.encoder is None:
            return None
        return self.encoder.count() - self.offset

    def can_move(self):
        return self.homed and self.fault is None and bool(self.servos)

    # ------------------------------------------- only active commands call these
    def go_to(self, target, max_speed=1.0):
        """Start or retarget a closed-loop move. False if refused: not
        homed, or faulted."""
        if not self.can_move():
            return False
        self.target = max(0, min(constants.ELEVATOR_MAX_COUNTS, int(target)))
        self.max_speed = fraction(max_speed)
        self.mode = POSITION
        return True

    def control(self):
        """One tick of the closed loop - moving and holding alike."""
        if self.mode != POSITION or not self.can_move():
            return
        error = self.target - self.position()
        if abs(error) <= constants.ELEVATOR_TOLERANCE_COUNTS:
            speed = 0.0
        else:
            speed = error / float(constants.ELEVATOR_PROP_BAND_COUNTS)
            speed = max(-1.0, min(1.0, speed)) * self.max_speed
            floor = constants.ELEVATOR_MIN_DRIVE
            if abs(speed) < floor:
                speed = floor if error > 0 else -floor
        self._drive(speed)

    def at_target(self):
        return (self.mode == POSITION and self.target is not None
                and abs(self.target - self.position())
                <= constants.ELEVATOR_TOLERANCE_COUNTS)

    def start_homing(self):
        """Drive down to the bottom stop. Refused without the current
        sensor, the only way to find the bottom."""
        if self.ina is None or not self.ina.healthy:
            self.trip("cannot home: current sensor unavailable")
            return False
        self.homed = False
        self.contact = False
        self.target = None
        self._bottom.reset()
        self._safety.reset()
        self.mode = HOMING
        self.drive_homing()
        return True

    def drive_homing(self):
        if self.mode == HOMING:
            self._drive(-fraction(constants.HOMING_SPEED))

    def finish_homing(self):
        """On the bottom: stop, and make this spot count 0."""
        self._drive(0.0)
        self.offset = self.encoder.count()
        self.homed = True
        self._safety.reset()
        self.mode = POSITION          # hold at 0 until told otherwise
        self.target = 0
        self.max_speed = 1.0
        self._log("INFO", "elevator homed")

    def trip(self, reason):
        """Latch a fault: stop, forget home. Only clear_fault() undoes it.
        The FIRST reason is kept - it is the root cause."""
        if self.fault is None:
            self._log("ERROR", "elevator stopped: %s - press home to re-home"
                      % reason)
            self.fault = reason
        self.homed = False
        self.stop()

    def clear_fault(self):
        """The home button only."""
        if self.fault is not None:
            self._log("INFO", "elevator fault cleared by the operator")
        self.fault = None

    def stop(self):
        """Failsafe hook (every disabled tick): servos to stop, no target."""
        self.mode = IDLE
        self.target = None
        self._drive(0.0)

    def _drive(self, speed):
        self.speed = speed
        for servo in self.servos:
            if speed == 0.0:
                servo.stop()
            else:
                servo.set(speed)

    # ------------------------------------------------------------ telemetry
    def telemetry(self):
        return {
            "elevator_pos": self.position(),
            "elevator_target": self.target,
            "elevator_mode": self.mode,
            "elevator_homed": self.homed,
            "elevator_fault": self.fault,
            "elevator_current": (None if self.current_a is None
                                 else round(self.current_a, 3)),
            "elevator_speed": round(self.speed, 2),
            "elevator_skipped": (self.encoder.skipped()
                                 if self.encoder else None),
        }
