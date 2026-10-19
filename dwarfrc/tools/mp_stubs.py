"""Shim MicroPython-only modules so the firmware imports under CPython.

Not a simulator - just enough of machine/network/time for the pure-logic
and driver-mapping tests to run off-hardware.
"""
import sys, types, time as _t

if not hasattr(_t, "ticks_ms"):
    _t.ticks_ms = lambda: int(_t.monotonic() * 1000) & 0x3FFFFFFF
    _t.ticks_diff = lambda a, b: ((a - b + 0x20000000) & 0x3FFFFFFF) - 0x20000000
if not hasattr(_t, "ticks_us"):
    _t.ticks_us = lambda: int(_t.monotonic() * 1000000) & 0x3FFFFFFF
if not hasattr(_t, "sleep_ms"):
    _t.sleep_ms = lambda ms: _t.sleep(ms / 1000.0)


class Pin:
    OUT = 1
    IN = 0
    PULL_UP = 1
    PULL_DOWN = 2
    IRQ_RISING = 4
    IRQ_FALLING = 8
    def __init__(self, n, mode=None, pull=None, value=None):
        self.n = n; self.mode = mode; self.handler = None; self.hard = None
        self.pull = pull if mode == Pin.IN else None
        if mode == Pin.IN:           # an input idles where its pull puts it
            self._v = 1 if pull == Pin.PULL_UP else 0
        else:                        # Pin(n, OUT, value) or Pin(n, OUT, value=v)
            v = value if value is not None else pull
            self._v = v or 0
    def value(self, v=None):
        if v is None: return self._v
        self._v = v
    def irq(self, handler=None, trigger=None, hard=False):
        self.handler = handler; self.trigger = trigger; self.hard = hard


class PWM:
    def __init__(self, pin, freq=None, duty_u16=None):
        self.pin = pin; self._freq = freq or 0
        self._duty = 0 if duty_u16 is None else duty_u16
        self.writes = []                 # every duty_u16 written, in order
    def freq(self, f=None):
        if f is None: return self._freq
        self._freq = f
    def duty_u16(self, d=None):
        if d is None: return self._duty
        self._duty = d; self.writes.append(d)
    def duty_ns(self, ns=None):
        if ns is None: return getattr(self, "_ns", 0)
        self._ns = ns
    def deinit(self): self._duty = 0


class ADC:
    """Returns `level` (0..65535). Tests that care set it."""
    def __init__(self, pin): self.pin = pin; self.level = 30000
    def read_u16(self): return self.level


class I2C:
    """Refuses reads by default, which is how a missing sensor behaves."""
    def __init__(self, *a, **k): pass
    def readfrom_mem(self, *a, **k): raise OSError("no device")
    def writeto_mem(self, *a, **k): raise OSError("no device")
    def scan(self): return []


class WDT:
    def __init__(self, timeout=0): self.timeout = timeout
    def feed(self): pass


def install():
    m = types.ModuleType('machine')
    m.Pin = Pin; m.PWM = PWM; m.I2C = I2C; m.WDT = WDT; m.ADC = ADC
    sys.modules['machine'] = m
    sys.modules['network'] = types.ModuleType('network')
    return m
