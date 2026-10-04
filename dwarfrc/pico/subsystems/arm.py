"""
Arm: a TowerPro 9g positional servo with no position feedback.

A positional servo goes to whatever angle it is told, at its own speed.
To give routines an arm SPEED, the firmware moves the commanded angle
toward the target a little each tick - (speed x ARM_MAX_DEG_PER_S) - and
the servo follows. With no feedback, "arrived" is a judgement: the
command has reached the target and ARM_SETTLE_MS has passed for the
servo to catch up.

The first command after power-on is special: where the arm actually is
is unknown, so it is sent straight to the target and given a full sweep's
time to get there.

Stopping (disabled, faulted) means holding: the commanded angle freezes
and nothing new is sent, so the servo keeps holding its last angle. The
arm never moves while disabled - and never goes limp with a coral in the
gripper either.
"""

import constants
from clock import now_ms
from command_based.subsystem import Subsystem
from hal.servo import PositionalServo
from subsystems.elevator import fraction


class Arm(Subsystem):
    def __init__(self, servo=None):
        Subsystem.__init__(self, "Arm")
        self.servo = servo
        self.angle = None             # commanded angle; None = never moved
        self.target = None
        self.speed = 1.0
        self._arrive_at = None
        self._last_ms = None

    def setup(self):
        if self.servo is None:
            self.servo = PositionalServo(
                constants.ARM_SERVO_PIN, constants.ARM_MIN_US,
                constants.ARM_MAX_US, constants.ARM_MIN_ANGLE,
                constants.ARM_MAX_ANGLE)

    def set_target(self, angle, speed=1.0):
        angle = max(constants.ARM_MIN_ANGLE,
                    min(constants.ARM_MAX_ANGLE, float(angle)))
        if angle != self.target:
            self._arrive_at = None
        self.target = angle
        self.speed = fraction(speed)

    def control(self, now=None):
        """One tick: walk the commanded angle toward the target. Only the
        command that owns the arm calls this, so only while enabled."""
        if self.target is None:
            return
        now = now_ms() if now is None else now
        dt = 0 if self._last_ms is None else min(now - self._last_ms, 100)
        self._last_ms = now

        if self.angle is None:
            sweep = constants.ARM_MAX_ANGLE - constants.ARM_MIN_ANGLE
            self.angle = self.target
            self._arrive_at = (now + int(1000.0 * sweep / constants.ARM_MAX_DEG_PER_S)
                               + constants.ARM_SETTLE_MS)
        elif self.angle != self.target:
            step = constants.ARM_MAX_DEG_PER_S * self.speed * dt / 1000.0
            delta = self.target - self.angle
            if abs(delta) <= step:
                self.angle = self.target
                self._arrive_at = now + constants.ARM_SETTLE_MS
            else:
                self.angle += step if delta > 0 else -step
        elif self._arrive_at is None:
            # Retargeted to exactly where the command already was (a move
            # cut short, then sent to that same angle): arrived after the
            # usual settle.
            self._arrive_at = now + constants.ARM_SETTLE_MS
        self.servo.write(self.angle)

    def at_target(self, now=None):
        now = now_ms() if now is None else now
        return (self.target is not None and self.angle == self.target
                and self._arrive_at is not None and now >= self._arrive_at)

    def stop(self):
        """Hold where the command is. Sends nothing new."""
        if self.angle is not None:
            self.target = self.angle
        self._last_ms = None

    def telemetry(self):
        return {
            "arm_angle": None if self.angle is None else round(self.angle, 1),
            "arm_target": self.target,
        }
