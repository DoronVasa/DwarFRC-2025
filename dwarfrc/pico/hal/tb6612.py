"""
TB6612FNG channel driver.

One instance per motor. Each channel is PWM + IN1 + IN2; STBY is tied to
VCC in hardware, so there is no standby line to drive.

## What set() means here

`set(speed)` takes a fraction of the *robot's* top speed, not this
motor's. Asking for "0.5" has to mean the same ground speed on all four
corners, and the conversion from that to duty is per-motor.

duty = min_duty + |speed| * speed_scale * (1 - min_duty)

- `speed_scale` = robot_max_rpm / this_motor_max_rpm, holding every wheel
  to the slowest one's ceiling. All four motors are 500 RPM today, so
  every scale is 1.0 and this is an identity - the layer is kept because
  it makes a future mismatch self-correcting instead of a robot that
  mysteriously curves. The original drivetrain was 120 RPM on the right
  against 330 on the left, which is why it exists at all.
- `min_duty` is the stiction floor, the duty at which this motor just
  begins to turn under load. It belongs here rather than at the
  drivetrain level because it is a property of one motor on one supply -
  and it did not become obsolete with the gearbox mismatch: every N20 has
  a floor, and the drivetrain's 2S rail moved where it sits.

The linear duty->RPM assumption is an approximation. It is a decent one
in the middle of the range and a poor one near zero, which is what the
stiction term is patching. There is no encoder, so this is open loop and
cannot be better than the numbers in constants.py.

## Direction pins are objects, not GPIO numbers

IN1/IN2 arrive as output bits (hal/output_bit.py): anything with
value(level). Since rev 2026-10 they are MCP23017 bits; the PWM pin is
always native. Two rules follow from the bus being able to fail:

- stop() must work without the bus. It zeroes PWM first - which alone
  stops the channel driving - and only then tries the IN pins, ignoring
  a failure. The failsafe path therefore never depends on I2C.
- set() must not apply duty if the direction write failed. The latch may
  still hold the OLD direction, and duty on top of that drives the wheel
  the wrong way. The motor holds PWM at 0 instead and reports the fault.
"""

from machine import PWM, Pin

import constants
from hal.motor import Motor
from hal.output_bit import make_output


class TB6612Motor(Motor):
    def __init__(self, name, pwm_gpio, in1, in2,
                 inverted=False, speed_scale=1.0, min_duty=0.0,
                 brake=True, freq=None):
        """`in1`/`in2` are output bits (see hal/output_bit.py), not GPIO
        numbers. `pwm_gpio` is always a native Pico pin."""
        Motor.__init__(self, name, inverted)
        self.speed_scale = float(speed_scale)
        self.min_duty = float(min_duty)
        self.brake = brake

        self._pwm = PWM(Pin(pwm_gpio))
        self._pwm.duty_u16(0)
        self._pwm.freq(freq or constants.PWM_FREQ_HZ)
        self._in1 = in1
        self._in2 = in2

        self._duty = 0.0
        self.direction_faults = 0
        self.pwm_gpio = pwm_gpio
        self.wiring = {"pwm": "GP%d" % pwm_gpio,
                       "in1": in1.label, "in2": in2.label}

        # Construct stopped, before anything can command it.
        self.stop()

    # ---------------------------------------------------------------- output
    def duty_for(self, speed):
        """Pure function: commanded speed fraction -> duty fraction.

        Split out so the mapping can be tested off-hardware and inspected
        in telemetry without touching a pin.
        """
        speed = self.clamp(speed)
        magnitude = abs(speed)
        if magnitude == 0.0:
            return 0.0
        duty = self.min_duty + magnitude * self.speed_scale * (1.0 - self.min_duty)
        if duty > 1.0:
            duty = 1.0
        return duty if speed > 0 else -duty

    def set(self, speed):
        speed = self.clamp(speed)
        self._demand = speed
        duty = self.duty_for(speed)
        self._duty = duty

        if duty == 0.0:
            self._apply_stop()
            return

        forward = duty > 0
        if self.inverted:
            forward = not forward
        # TB6612 truth table: IN1 H / IN2 L = one direction, L/H = other.
        try:
            self._in1.value(1 if forward else 0)
            self._in2.value(0 if forward else 1)
        except OSError:
            # Direction unknown - the expander may still latch the old
            # one. Refuse to drive rather than risk driving backwards.
            self.direction_faults += 1
            self._duty = 0.0
            self._pwm.duty_u16(0)
            return
        self._pwm.duty_u16(int(abs(duty) * 65535))

    def stop(self):
        self._demand = 0.0
        self._duty = 0.0
        self._apply_stop()

    def _apply_stop(self):
        # Duty goes to zero FIRST, on the native PWM pin. That alone stops
        # the channel driving, so everything after it is refinement.
        self._pwm.duty_u16(0)
        # Short brake is IN1 H + IN2 H. Coast is IN1 L + IN2 L. On the
        # expander these can fail; the channel is already stopped, so a
        # failure here is swallowed - stop() must never raise, or
        # Motor.stop_all() would leave the motors after this one running.
        level = 1 if self.brake else 0
        try:
            self._in1.value(level)
            self._in2.value(level)
        except OSError:
            pass

    # ------------------------------------------------------------- telemetry
    def duty(self):
        return self._duty

    def __repr__(self):
        return "<TB6612 %s speed=%.2f duty=%.2f>" % (
            self.name, self._demand, self._duty)


def _build(name, driver_name, channel, expander, **kwargs):
    """One TB6612 channel from the pin map. Direction bits are resolved
    through make_output(), so they may be native or on the expander."""
    driver = dict((d["name"], d) for d in constants.DRIVERS)[driver_name]
    suffix = "a" if channel == "a" else "b"
    return TB6612Motor(
        name,
        pwm_gpio=driver["pwm_%s" % suffix],
        in1=make_output(driver["%sin1" % suffix], expander),
        in2=make_output(driver["%sin2" % suffix], expander),
        brake=constants.MOTOR_BRAKE_ON_STOP,
        **kwargs)


def build_drive_motors(expander=None):
    """Construct all four drivetrain motors from constants.DRIVE_MOTORS.

    `expander` is the MCP23017 the direction bits live on; it is only
    optional for a pin map whose direction pins are all native.
    Returns {name: TB6612Motor}. Every motor is stopped on construction.
    """
    if constants.SPEED_MATCH_ENABLED:
        # Everything is held to the slowest wheel. Anything else means the
        # wheels disagree about ground speed, and a mecanum base that
        # disagrees with itself curves rather than translating.
        robot_max_rpm = min(constants.MOTOR_FREE_RPM.values())
    else:
        robot_max_rpm = None

    motors = {}
    for name, (driver_name, channel) in constants.DRIVE_MOTORS.items():
        free_rpm = constants.MOTOR_FREE_RPM.get(name, 1.0)
        scale = 1.0 if robot_max_rpm is None else robot_max_rpm / free_rpm
        motors[name] = _build(
            name, driver_name, channel, expander,
            inverted=constants.MOTOR_INVERTED.get(name, False),
            speed_scale=scale,
            min_duty=constants.MOTOR_MIN_DUTY.get(name, 0.0))
    return motors


def build_mechanism_motors(names, expander=None):
    """Construct the named motors from constants.MECHANISM_MOTORS.

    Mechanism motors are not speed-matched: no speed_scale, no stiction
    floor - set(0.2) means 20% duty. Each subsystem builds only the motors
    it owns, so two subsystems can never both hold one channel.
    """
    motors = {}
    for name in names:
        driver_name, channel = constants.MECHANISM_MOTORS[name]
        motors[name] = _build(
            name, driver_name, channel, expander,
            inverted=constants.MECHANISM_INVERTED.get(name, False))
    return motors
