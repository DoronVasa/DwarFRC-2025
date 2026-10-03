"""
MCP23017 16-bit I2C GPIO expander, used as an output latch for the 14
TB6612 direction pins (rev 2026-10: the Pico has 26 GPIO, the robot needs
36, and direction pins are the ones that can afford I2C latency).

Bits are numbered 0-15: GPA0-GPA7 are 0-7, GPB0-GPB7 are 8-15. The pin
map in constants.py spells them as the CSV does ("GPA0"); parse_bit()
converts.

## Why it is safe to put a bus between the Pico and the motors

A TB6612 channel with PWM at 0 cannot drive, whatever its IN pins hold
(it short-brakes, or coasts if both are low). PWM stays on native Pico
pins, so every stop path - Motor.stop(), the disabled state, the link
watchdog - works without this chip, and keeps working if the bus dies.

## What happens when the bus fails

write_bit() raises OSError, and the caller must treat that motor's
direction as UNKNOWN: the latch may still hold the previous direction, so
applying duty could drive the wheel the wrong way. TB6612Motor refuses to
drive in that case. The expander then marks itself unhealthy and stops
touching the bus until MCP23017_RETRY_MS has passed, at which point it
re-runs init() - a chip that was reset or re-plugged comes back with
every pin an input, so a bare register write would not be enough.

## Bus traffic

Writes happen only when a latch bit actually changes, which for a motor
means a reversal or a stop. Steady driving costs no I2C time at all.
"""

import constants
from clock import now_ms

# Register addresses with IOCON.BANK = 0 (the power-on default), where the
# A and B registers sit next to each other and a two-byte write fills both.
_IODIRA = 0x00
_GPIOA = 0x12
_OLATA = 0x14

_PORTS = "AB"


def parse_bit(name):
    """'GPA0'..'GPA7' -> 0..7, 'GPB0'..'GPB7' -> 8..15."""
    if (not isinstance(name, str) or len(name) != 4 or name[:2] != "GP"
            or name[2] not in _PORTS or name[3] not in "01234567"):
        raise ValueError("not an MCP23017 bit name: %r" % (name,))
    return _PORTS.index(name[2]) * 8 + int(name[3])


def bit_name(index):
    return "GP%s%d" % (_PORTS[index // 8], index % 8)


class MCP23017:
    def __init__(self, i2c, address=None):
        self.i2c = i2c
        self.address = constants.MCP23017_ADDR if address is None else address
        self.healthy = False
        self.error = "not initialised"
        self.writes = 0
        self.errors = 0
        # Shadow of OLATA | OLATB << 8 - what the chip was last told,
        # successfully. Outputs are only ever written from here, so this
        # is authoritative and a bit change needs no read-modify-write.
        self._olat = 0
        self._retry_at = None

    # ----------------------------------------------------------------- setup
    def init(self):
        """Latch every output low, then make all 16 pins outputs.

        Latch before direction, so no pin is ever an output holding a
        stale level - after a soft reboot the chip still has whatever the
        last run left in it. All-low means every TB6612 channel coasts.
        The two spare bits (GPB6/GPB7) become outputs too: an unconnected
        pin is better driven than floating.

        Returns True on success. Never raises, so a missing expander
        degrades the robot to "motors refuse to drive" rather than
        preventing it from booting and reporting why.
        """
        try:
            self.i2c.writeto_mem(self.address, _OLATA, b"\x00\x00")
            self.i2c.writeto_mem(self.address, _IODIRA, b"\x00\x00")
        except OSError as exc:
            self._fail(exc)
            return False
        self._olat = 0
        self.healthy = True
        self.error = None
        self._retry_at = None
        return True

    # ---------------------------------------------------------------- output
    def write_bit(self, index, level):
        """Set one output. Raises OSError if the expander cannot be
        reached, in which case the bit's real state is unknown."""
        if not self.healthy:
            self._recover()

        mask = 1 << index
        new = (self._olat | mask) if level else (self._olat & ~mask)
        if new == self._olat:
            return

        port = index // 8
        try:
            self.i2c.writeto_mem(self.address, _OLATA + port,
                                 bytes([(new >> (8 * port)) & 0xFF]))
        except OSError as exc:
            self._fail(exc)
            raise
        self._olat = new
        self.writes += 1

    def latched(self, index):
        """What this bit was last set to (not a bus read)."""
        return (self._olat >> index) & 1

    def read_pins(self):
        """Actual pad levels of all 16 pins, read from the GPIO registers.

        Unlike latched(), this asks the chip, so a pin held by something
        outside the expander reads back wrong. Diagnostic use only - it
        costs a bus transaction. Raises OSError.
        """
        data = self.i2c.readfrom_mem(self.address, _GPIOA, 2)
        return data[0] | (data[1] << 8)

    def bit(self, index):
        return ExpanderBit(self, index)

    # --------------------------------------------------------------- faults
    def _fail(self, exc):
        self.healthy = False
        self.error = repr(exc)
        self.errors += 1
        self._retry_at = now_ms() + constants.MCP23017_RETRY_MS

    def _recover(self):
        if self._retry_at is not None and now_ms() < self._retry_at:
            raise OSError("MCP23017 offline: %s" % self.error)
        if not self.init():
            raise OSError("MCP23017 offline: %s" % self.error)

    # ------------------------------------------------------------ telemetry
    def telemetry(self):
        return {
            "mcp_ok": self.healthy,
            "mcp_writes": self.writes,
            "mcp_errors": self.errors,
            "mcp_error": self.error,
        }


class ExpanderBit:
    """One expander output, shaped like machine.Pin: value(level) sets,
    value() reads back. The read-back is the latch, not the pad - use
    MCP23017.read_pins() to ask the hardware."""

    def __init__(self, expander, index):
        self.expander = expander
        self.index = index
        self.label = "MCP " + bit_name(index)

    def value(self, level=None):
        if level is None:
            return self.expander.latched(self.index)
        self.expander.write_bit(self.index, 1 if level else 0)
