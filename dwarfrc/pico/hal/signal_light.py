"""
Robot Signal Light (RSL), with the Pico's onboard LED as its exact twin.

FRC convention: solid ON while disabled, blinking while enabled, off when
the robot is off. "Enabled" here is the EFFECTIVE state the failsafe
decided - main.py passes Robot.enabled, never the PC's request - so the
light can never claim the robot is live while the watchdog holds it
disabled. That is the one rule this file exists to keep.

## Why the two lights cannot drift apart

There is one pattern, computed once per call, and every output is written
from it in the same call. Nothing else in the firmware touches either
light. The only difference between them is write latency: the RSL is a
GPIO (instant), the onboard LED sits behind the CYW43 radio chip (a short
SPI transaction), so the onboard LED trails by microseconds. Each output
remembers what it last showed and is rewritten whenever it disagrees with
the pattern, so a write that failed once is corrected on the next tick.
"""

from machine import Pin

import constants


def pattern(enabled, ms_since_enable):
    """Pure: should the light be lit? Disabled is solid. Enabled blinks,
    starting with an OFF phase so that enabling is visible immediately."""
    if not enabled:
        return True
    period = constants.RSL_ON_MS + constants.RSL_OFF_MS
    return (ms_since_enable % period) >= constants.RSL_OFF_MS


class _Output:
    def __init__(self, pin, active_low=False):
        self._pin = pin
        self._active_low = active_low
        self.shown = None             # what this output last displayed

    def show(self, lit):
        if lit == self.shown:
            return
        level = 1 if lit else 0
        if self._active_low:
            level ^= 1
        try:
            self._pin.value(level)
        except Exception:
            # A light must never take the control loop down. Leaving
            # `shown` stale makes the next update() retry the write.
            return
        self.shown = lit


class SignalLight:
    def __init__(self, rsl=None, onboard=None):
        if rsl is None:
            rsl = Pin(constants.RSL_PIN, Pin.OUT)
        if onboard is None:
            try:
                onboard = Pin(constants.ONBOARD_LED_PIN, Pin.OUT)
            except Exception:
                # No CYW43 LED (wrong board, radio fault): the RSL still
                # works. A status light must never stop the robot booting.
                onboard = None
        outputs = [_Output(rsl, constants.RSL_ACTIVE_LOW)]  # RSL first: GPIO
        if onboard is not None:
            outputs.append(_Output(onboard))                # then the CYW43 LED
        self._outputs = tuple(outputs)
        self.enabled = False
        self._enabled_at = 0
        self.lit = True
        self._show(True)              # robot on and disabled: solid

    def update(self, enabled, now):
        """Call once per control tick with the effective enabled state."""
        if enabled and not self.enabled:
            self._enabled_at = now
        self.enabled = enabled
        self._show(pattern(enabled, now - self._enabled_at))

    def _show(self, lit):
        self.lit = lit
        for output in self._outputs:
            output.show(lit)

    def in_sync(self):
        """True when every output shows the current pattern."""
        return all(o.shown == self.lit for o in self._outputs)
