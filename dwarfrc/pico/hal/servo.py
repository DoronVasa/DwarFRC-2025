"""
Hobby servos on 50 Hz PWM. Two kinds, deliberately not one class:

ContinuousServo (TK320MG, the elevator) - the pulse sets SPEED. The stop
pulse is stop; stop +/- range is full speed either way. It IS a motor, so
it subclasses Motor: Motor.stop_all() - the disabled state, the link
watchdog, every crash handler - zeroes it like every other motor.
"Stopped" means the stop pulse, never "no pulse": a digital servo that
loses its signal may keep doing whatever it was last told.

PositionalServo (TowerPro 9g, the arm) - the pulse sets ANGLE. It is not
a motor and stop_all() does not touch it: a positional servo that is not
being sent anywhere new holds where it is, which is the stopped state.
It sends nothing at all until its first command, so the arm stays limp
from power-on until the robot first moves it - it never jumps at boot.
"""

from machine import PWM, Pin

import constants
from hal.motor import Motor


class ContinuousServo(Motor):
    def __init__(self, name, gpio, stop_us, range_us, inverted=False):
        Motor.__init__(self, name, inverted)
        self.stop_us = stop_us
        self.range_us = range_us
        self.pulse_us = None
        self._pwm = PWM(Pin(gpio))
        self._pwm.freq(constants.SERVO_FREQ_HZ)
        self.stop()

    def set(self, speed):
        speed = self.clamp(speed)
        self._demand = speed
        if self.inverted:
            speed = -speed
        self._write(self.stop_us + speed * self.range_us)

    def stop(self):
        self._demand = 0.0
        self._write(self.stop_us)

    def _write(self, us):
        us = int(us)
        if us != self.pulse_us:
            self.pulse_us = us
            self._pwm.duty_ns(us * 1000)


class PositionalServo:
    def __init__(self, gpio, min_us, max_us,
                 min_angle=0.0, max_angle=180.0):
        self.gpio = gpio
        self.min_us = min_us
        self.max_us = max_us
        self.min_angle = min_angle
        self.max_angle = max_angle
        self.angle = None             # None = never commanded, limp
        self.pulse_us = None
        self._pwm = None

    def pulse_for(self, angle):
        """Pure: angle in degrees (0-180 scale) -> pulse width in us."""
        return int(self.min_us + (self.max_us - self.min_us) * angle / 180.0)

    def write(self, angle):
        angle = max(self.min_angle, min(self.max_angle, float(angle)))
        if self._pwm is None:
            self._pwm = PWM(Pin(self.gpio))
            self._pwm.freq(constants.SERVO_FREQ_HZ)
        us = self.pulse_for(angle)
        if us != self.pulse_us:
            self.pulse_us = us
            self._pwm.duty_ns(us * 1000)
        self.angle = angle
