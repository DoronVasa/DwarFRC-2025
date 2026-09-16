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
"""

from machine import PWM, Pin

import constants
from hal.motor import Motor


class TB6612Motor(Motor):
    def __init__(self, name, pwm_gpio, in1_gpio, in2_gpio,
                 inverted=False, speed_scale=1.0, min_duty=0.0,
                 brake=True, freq=None):
        Motor.__init__(self, name, inverted)
        self.speed_scale = float(speed_scale)
        self.min_duty = float(min_duty)
        self.brake = brake

        self._in1 = Pin(in1_gpio, Pin.OUT, value=0)
        self._in2 = Pin(in2_gpio, Pin.OUT, value=0)
        self._pwm = PWM(Pin(pwm_gpio))
        self._pwm.freq(freq or constants.PWM_FREQ_HZ)

        self._duty = 0.0
        self.gpio = {"pwm": pwm_gpio, "in1": in1_gpio, "in2": in2_gpio}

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
        self._in1.value(1 if forward else 0)
        self._in2.value(0 if forward else 1)
        self._pwm.duty_u16(int(abs(duty) * 65535))

    def stop(self):
        self._demand = 0.0
        self._duty = 0.0
        self._apply_stop()

    def _apply_stop(self):
        # Short brake is IN1 H + IN2 H. Coast is IN1 L + IN2 L. Either
        # way duty goes to zero first, so the H-bridge is never left
        # driving into a direction change.
        self._pwm.duty_u16(0)
        level = 1 if self.brake else 0
        self._in1.value(level)
        self._in2.value(level)

    # ------------------------------------------------------------- telemetry
    def duty(self):
        return self._duty

    def __repr__(self):
        return "<TB6612 %s speed=%.2f duty=%.2f>" % (
            self.name, self._demand, self._duty)


def build_drive_motors():
    """Construct all four drivetrain motors from constants.

    Returns {name: TB6612Motor}. Every motor is stopped on construction.
    """
    drivers = {d["name"]: d for d in constants.DRIVERS}

    if constants.SPEED_MATCH_ENABLED:
        # Everything is held to the slowest wheel. Anything else means the
        # wheels disagree about ground speed, and a mecanum base that
        # disagrees with itself curves rather than translating.
        robot_max_rpm = min(constants.MOTOR_FREE_RPM.values())
    else:
        robot_max_rpm = None

    motors = {}
    for name, (driver_name, channel) in constants.MOTORS.items():
        driver = drivers[driver_name]
        suffix = "a" if channel == "a" else "b"
        free_rpm = constants.MOTOR_FREE_RPM.get(name, 1.0)
        scale = 1.0 if robot_max_rpm is None else robot_max_rpm / free_rpm

        motors[name] = TB6612Motor(
            name,
            pwm_gpio=driver["pwm_%s" % suffix],
            in1_gpio=driver["%sin1" % suffix],
            in2_gpio=driver["%sin2" % suffix],
            inverted=constants.MOTOR_INVERTED.get(name, False),
            speed_scale=scale,
            min_duty=constants.MOTOR_MIN_DUTY.get(name, 0.0),
            brake=constants.MOTOR_BRAKE_ON_STOP,
        )
    return motors
