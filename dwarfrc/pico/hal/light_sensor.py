"""
Photoresistor on an ADC pin, read as a median of a few samples.

The divider is LDR to 3V3 and 10k to GND, so the reading RISES with light:
a coral blocking the cradle shows up as a drop. No filter cap is fitted
(see the LDR note in harness_build_guide.csv) and seven motors switch at
20 kHz nearby, so each tick takes CRADLE_SAMPLES quick reads and keeps the
median - one sample landing on a switching edge cannot move it.
"""

from machine import ADC, Pin


class LightSensor:
    def __init__(self, gpio, samples=5):
        self._adc = ADC(Pin(gpio))
        self.samples = max(1, int(samples))

    def read(self):
        """0..65535, brighter is higher."""
        values = sorted(self._adc.read_u16() for _ in range(self.samples))
        return values[len(values) // 2]
