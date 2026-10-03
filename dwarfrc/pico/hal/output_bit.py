"""
Digital output bits that live either on a Pico pin or on the MCP23017.

The contract is machine.Pin's: value(level) sets, value() reads back.
TB6612Motor only ever talks to that shape, so moving a direction pin
between the Pico and the expander is a constants.py edit and nothing
else. Every bit also carries a `label` ("GP4", "MCP GPA0") so logs and
the bench tool can say where a signal physically is.

One difference callers must respect: a native write cannot fail, an
expander write can (OSError). See hal/mcp23017.py for what that means.
"""

from machine import Pin

from hal.mcp23017 import parse_bit


class NativeBit:
    def __init__(self, gpio):
        self.gpio = gpio
        self.label = "GP%d" % gpio
        self._pin = Pin(gpio, Pin.OUT, value=0)

    def value(self, level=None):
        if level is None:
            return self._pin.value()
        self._pin.value(1 if level else 0)


def make_output(spec, expander=None):
    """Build an output bit from a pin-map entry: an int is a Pico GPIO,
    a string like "GPA0" is an expander bit."""
    if isinstance(spec, int):
        return NativeBit(spec)
    index = parse_bit(spec)
    if expander is None:
        raise ValueError("%s is an MCP23017 bit but no expander was given"
                         % spec)
    return expander.bit(index)
