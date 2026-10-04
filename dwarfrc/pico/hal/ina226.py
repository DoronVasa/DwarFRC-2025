"""
INA226: elevator servo current (shunt) and pack voltage (VBUS).

Wiring (harness_build_guide.csv): the shunt sits in the 2S feed to the two
elevator servos and nothing else; VBUS taps the pack directly. So the two
readings are two different nodes and are read as two separate numbers -
the chip's POWER register multiplies them and is meaningless here.

Current is computed from the raw SHUNT VOLTAGE register divided by the
fitted resistor (constants.INA226_SHUNT_OHMS), not from the chip's
CURRENT register. That register depends on a calibration value written at
boot; a wrong or lost calibration makes it read a confident wrong number.
Shunt volts over ohms cannot be wrong that way - the resistance is a
wiring fact, written in one place.

The shunt voltage spans +/-81.92 mV (2.5 uV/LSB). A reading pinned at the
end of that range is flagged `clipped`: the real current is higher than
the number says, which matters because the travel limits read it.

Like the other I2C drivers, nothing here raises. A sensor that stops
answering marks itself unhealthy and is retried at most every
INA226_RETRY_MS, so a dead bus costs one timeout per retry, not one per
tick.
"""

import constants
from clock import now_ms

_CONFIG = 0x00
_SHUNT = 0x01
_BUS = 0x02
_MANUFACTURER = 0xFE
_TI = 0x5449                     # "TI"
_SHUNT_V_PER_LSB = 2.5e-6
_BUS_V_PER_LSB = 1.25e-3
_FULL_SCALE = 32767
# Averaging 4, 1.1 ms bus + 1.1 ms shunt conversions, continuous: a fresh
# averaged reading about every 9 ms - several per control tick.
_CONFIG_VALUE = 0x4327


def _signed(value):
    return value - 65536 if value & 0x8000 else value


class INA226:
    def __init__(self, i2c, address=None):
        self.i2c = i2c
        self.address = constants.INA226_ADDR if address is None else address
        self.healthy = False
        self.error = "not initialised"
        self.current_a = 0.0          # signed, servo feed
        self.bus_v = None             # pack voltage
        self.clipped = False
        self.reads = 0
        self.errors = 0
        self._retry_at = None

    def init(self):
        """Never raises. Returns True if the chip answered as an INA226."""
        try:
            maker = self._read(_MANUFACTURER)
            if maker != _TI:
                self._fail("manufacturer id 0x%04X, expected 0x%04X"
                           % (maker, _TI))
                return False
            self.i2c.writeto_mem(self.address, _CONFIG,
                                 bytes([_CONFIG_VALUE >> 8,
                                        _CONFIG_VALUE & 0xFF]))
        except OSError as exc:
            self._fail(repr(exc))
            return False
        self.healthy = True
        self.error = None
        self._retry_at = None
        return True

    def update(self, read_bus=True):
        """Read the current (and optionally the pack voltage). Returns True
        if the readings are fresh."""
        if not self.healthy:
            if self._retry_at is not None and now_ms() < self._retry_at:
                return False
            if not self.init():
                return False
        try:
            raw = _signed(self._read(_SHUNT))
            if read_bus:
                self.bus_v = self._read(_BUS) * _BUS_V_PER_LSB
        except OSError as exc:
            self._fail(repr(exc))
            return False
        self.clipped = raw >= _FULL_SCALE or raw <= -_FULL_SCALE
        self.current_a = raw * _SHUNT_V_PER_LSB / constants.INA226_SHUNT_OHMS
        self.reads += 1
        return True

    def _read(self, register):
        data = self.i2c.readfrom_mem(self.address, register, 2)
        return (data[0] << 8) | data[1]

    def _fail(self, error):
        self.healthy = False
        self.error = error
        self.errors += 1
        self._retry_at = now_ms() + constants.INA226_RETRY_MS

    def telemetry(self):
        return {
            "ina_ok": self.healthy,
            "ina_clipped": self.clipped,
            "ina_error": self.error,
        }
