"""
Elevator bench - the bench sketch's manual jogging, on the robot.

No networking, no scheduler, no state machine. The elevator servos, the
encoder, the INA226 and the arm servo, driven directly through the same
HAL classes the firmware uses, so what you measure here is what the
firmware sees. For bring-up: servo directions and stop trim, the encoder's
direction, the top of travel, and the current numbers homing and the
safety latch need.

In Thonny: stop main.py (Ctrl-C), upload this file to /, then in the Shell:

    >>> import elevator_bench as eb
    >>> eb.status()          # encoder count, servo current, pack voltage
    >>> eb.neutral(3)        # both servos at their stop pulse for 3 s - watch for creep
    >>> eb.jog(0.3, 400)     # speed + = UP, for 400 ms; prints counts and peak current
    >>> eb.watch(5)          # count / current every 100 ms for 5 s - move it by hand
    >>> eb.arm(90)           # arm to 90 degrees
    >>> eb.home()            # the homing sequence on its own: arm, down to the spike, zero

Every motion stops on a current spike (SAFETY_CURRENT_A for
SAFETY_CURRENT_MS) and is capped at MAX_JOG_MS. Ctrl-C and Thonny's Stop
halt the script but NOT the servos' last pulse - eb.stop() sends both to
their stop pulse; pull power if in doubt.
"""

import time

from machine import I2C, Pin

import constants
from clock import now_ms
from hal.ina226 import INA226
from hal.quadrature import QuadratureEncoder
from hal.servo import ContinuousServo, PositionalServo

MAX_JOG_MS = 3000

_i2c = None
_ina = None
_servos = None
_encoder = None
_arm = None
_zero = 0


def _bus():
    global _i2c
    if _i2c is None:
        _i2c = I2C(constants.I2C0_ID, sda=Pin(constants.I2C0_SDA),
                   scl=Pin(constants.I2C0_SCL), freq=constants.I2C0_FREQ)
    return _i2c


def _sensor():
    global _ina
    if _ina is None:
        _ina = INA226(_bus())
        if not _ina.init():
            print("!! INA226 not answering (%s) - eb.status() for the bus"
                  % _ina.error)
    return _ina


def _elevator():
    global _servos, _encoder
    if _servos is None:
        stop = constants.ELEVATOR_SERVO_STOP_US
        inv = constants.ELEVATOR_SERVO_INVERTED
        rng = constants.ELEVATOR_SERVO_RANGE_US
        _servos = (
            ContinuousServo("left", constants.ELEVATOR_SERVO_L_PIN,
                            stop["left"], rng, inv["left"]),
            ContinuousServo("right", constants.ELEVATOR_SERVO_R_PIN,
                            stop["right"], rng, inv["right"]),
        )
        _encoder = QuadratureEncoder(constants.ELEVATOR_ENCODER_A,
                                     constants.ELEVATOR_ENCODER_B,
                                     constants.ELEVATOR_ENCODER_INVERTED)
    return _servos


def _count():
    _elevator()
    return _encoder.count() - _zero


def _current():
    ina = _sensor()
    if ina.update():
        return abs(ina.current_a)
    return None


def _drive(speed):
    for servo in _elevator():
        if speed == 0:
            servo.stop()
        else:
            servo.set(speed)


def stop():
    """Both servos to their stop pulse."""
    _drive(0)
    print("stopped")


def status():
    """One line: count, current, pack voltage, the I2C scan."""
    ina = _sensor()
    current = _current()
    print("count %d (skipped %d) | servo current %s | pack %s | I2C %s" % (
        _count(), _encoder.skipped(),
        "n/a" if current is None else "%.3f A%s" % (
            current, " (CLIPPED)" if ina.clipped else ""),
        "n/a" if ina.bus_v is None else "%.2f V" % ina.bus_v,
        ["0x%02X" % a for a in _bus().scan()]))


def neutral(seconds=3):
    """Hold both servos at their stop pulse. If either creeps, trim its
    ELEVATOR_SERVO_STOP_US entry by a few us and try again."""
    _drive(0)
    start = _count()
    time.sleep(seconds)
    print("moved %d counts while at stop (stop pulses: %s)" % (
        _count() - start, [s.pulse_us for s in _elevator()]))


def jog(speed, ms=400):
    """Run the elevator at `speed` (+ = UP) for `ms`, then stop. Prints the
    counts moved - they must be POSITIVE for an upward jog - and the peak
    current. Stops early on a current spike."""
    ms = min(ms, MAX_JOG_MS)
    start, peak, spike_since = _count(), 0.0, None
    t0 = now_ms()
    try:
        _drive(speed)
        while now_ms() - t0 < ms:
            current = _current()
            if current is not None:
                peak = max(peak, current)
                if current >= constants.SAFETY_CURRENT_A:
                    spike_since = spike_since or now_ms()
                    if now_ms() - spike_since >= constants.SAFETY_CURRENT_MS:
                        print("!! current spike %.2f A - stopped" % current)
                        break
                else:
                    spike_since = None
            time.sleep_ms(constants.CONTROL_LOOP_PERIOD_MS)
    finally:
        _drive(0)
    moved = _count() - start
    print("speed %+.2f for %d ms: moved %+d counts, peak current %.3f A%s" % (
        speed, now_ms() - t0, moved, peak,
        "" if speed == 0 or (moved > 0) == (speed > 0) else
        "  <<< WRONG WAY: check ELEVATOR_SERVO_INVERTED / ELEVATOR_ENCODER_INVERTED"))


def watch(seconds=5):
    """Print count and current every 100 ms. Turn the mechanism by hand,
    or jog it, to see what the firmware sees."""
    t0 = now_ms()
    while now_ms() - t0 < seconds * 1000:
        current = _current()
        print("%6d ms  count %5d  current %s" % (
            now_ms() - t0, _count(),
            "n/a" if current is None else "%.3f A" % current))
        time.sleep_ms(100)


def arm(angle):
    """Send the arm to `angle` (clamped to ARM_MIN/MAX_ANGLE)."""
    global _arm
    if _arm is None:
        _arm = PositionalServo(constants.ARM_SERVO_PIN, constants.ARM_MIN_US,
                               constants.ARM_MAX_US, constants.ARM_MIN_ANGLE,
                               constants.ARM_MAX_ANGLE)
    _arm.write(angle)
    print("arm -> %.1f deg (%d us)" % (_arm.angle, _arm.pulse_us))


def home(with_coral=False):
    """The homing sequence by itself: arm to its homing angle, then down at
    HOMING_SPEED until the current holds at HOMING_CURRENT_A for
    HOMING_CURRENT_MS. That spot becomes count 0 for this bench session.
    Prints the current it saw, which is what HOMING_CURRENT_A is tuned from."""
    global _zero
    arm(constants.HOMING_ARM_ANGLE_WITH_CORAL if with_coral
        else constants.HOMING_ARM_ANGLE)
    time.sleep_ms(int(1000.0 * 180 / constants.ARM_MAX_DEG_PER_S)
                  + constants.ARM_SETTLE_MS)
    t0, since, peak = now_ms(), None, 0.0
    try:
        _drive(-constants.HOMING_SPEED)
        while True:
            if now_ms() - t0 > constants.HOMING_TIMEOUT_MS:
                print("!! no spike within HOMING_TIMEOUT_MS - wrong direction, "
                      "or HOMING_CURRENT_A too high (peak seen %.3f A)" % peak)
                return False
            current = _current()
            if current is not None:
                peak = max(peak, current)
                if current >= constants.HOMING_CURRENT_A:
                    since = since or now_ms()
                    if now_ms() - since >= constants.HOMING_CURRENT_MS:
                        break
                else:
                    since = None
            time.sleep_ms(constants.CONTROL_LOOP_PERIOD_MS)
    finally:
        _drive(0)
    _zero = _encoder.count()
    print("homed in %d ms: count zeroed, peak current %.3f A" % (
        now_ms() - t0, peak))
    return True
