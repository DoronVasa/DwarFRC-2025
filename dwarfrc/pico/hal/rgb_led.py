"""
One RGB LED on three PWM pins.

The status LEDs are common anode (constants.RGB_ACTIVE_LOW): a leg lights
when its pin goes LOW, so duty_u16(0) is FULL brightness. Every PWM is
therefore created already at "off", so no leg can flash on while the
LEDs are being set up - the "drive them high early in boot" rule in
harness_build_guide.csv.

Each leg takes its own frequency, because a leg that shares a PWM slice
with a motor must run at the motor's frequency (constants.RGB1_BLUE_FREQ_HZ).
Brightness follows duty, so the frequency is invisible.
"""

from machine import PWM, Pin

_FULL = 65535


class RGBLed:
    def __init__(self, pins, freqs, active_low=True):
        self.active_low = active_low
        off = _FULL if active_low else 0
        self._pwm = tuple(PWM(Pin(pins[leg]), freq=freqs[leg], duty_u16=off)
                          for leg in ("r", "g", "b"))
        self.rgb = (0, 0, 0)

    def show(self, rgb):
        """(r, g, b), each 0..255. Writes only what changed."""
        rgb = tuple(rgb)
        if rgb == self.rgb:
            return
        for pwm, old, new in zip(self._pwm, self.rgb, rgb):
            if new != old:
                duty = int(new) * 257          # 255 -> 65535
                pwm.duty_u16(_FULL - duty if self.active_low else duty)
        self.rgb = rgb
