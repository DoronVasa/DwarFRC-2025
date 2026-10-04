"""Test doubles shared by the host test suites. Not a simulator: just
enough behaviour for the firmware's own logic to be exercised."""


class FakeMCPBus:
    """An MCP23017 at 0x20 on a fake I2C bus. Registers behave as on the
    chip with IOCON.BANK=0 (sequential writes fill A then B); a GPIO read
    returns the pad levels, i.e. the latch plus anything `stuck_high`.
    `dead` makes every transaction fail the way a NACK or timeout does.
    Any other address refuses, which is how an absent chip behaves."""
    def __init__(s, *args, **kwargs):
        s.reset(); s.dead = False; s.stuck_high = 0; s.log = []; s.attempts = 0
    def reset(s):                       # power-on: all inputs, latch 0
        s.regs = bytearray(0x16); s.regs[0] = s.regs[1] = 0xFF
    def writeto_mem(s, addr, reg, data):
        s.attempts += 1
        if s.dead or addr != 0x20: raise OSError(5)
        for i, b in enumerate(data): s.regs[reg + i] = b
        s.log.append((reg, bytes(data)))
    def readfrom_mem(s, addr, reg, n):
        s.attempts += 1
        if s.dead or addr != 0x20: raise OSError(5)
        if reg == 0x12:
            pads = s.olat() | s.stuck_high
            return bytes([pads & 0xFF, pads >> 8][:n])
        return bytes(s.regs[reg:reg + n])
    def scan(s): return [] if s.dead else [0x20]
    def olat(s): return s.regs[0x14] | (s.regs[0x15] << 8)
    def iodir(s): return s.regs[0x00] | (s.regs[0x01] << 8)
    def pin(s, n): return (s.olat() >> n) & 1


class FakeTelemetry:
    def __init__(s): s.logs = []; s.providers = []
    def log(s, level, msg): s.logs.append((level, msg))
    def add_provider(s, fn): s.providers.append(fn)


class FakeClock:
    """A now_ms() the test moves by hand."""
    def __init__(s, start=0): s.t = start
    def __call__(s): return s.t
    def advance(s, ms): s.t += ms; return s.t


class FakeINA226:
    """An INA226 at 0x40: the TI manufacturer id, CONFIG, and the SHUNT and
    BUS voltage registers. Set `current` (amps through the shunt) and
    `bus_v`; the SHUNT register holds what the chip would read for that
    current through a `shunt_ohms` resistor, pinned at full scale exactly
    as the chip pins it. `dead` fails every transaction like a NACK."""
    ADDRESS = 0x40
    def __init__(s, shunt_ohms=0.1):
        s.shunt_ohms = shunt_ohms; s.current = 0.0; s.bus_v = 7.6
        s.dead = False; s.maker = 0x5449; s.config = 0x4127; s.reads = 0
        s.attempts = 0
    def writeto_mem(s, addr, reg, data):
        s.attempts += 1
        if s.dead or addr != s.ADDRESS: raise OSError(5)
        if reg == 0x00: s.config = (data[0] << 8) | data[1]
    def readfrom_mem(s, addr, reg, n):
        s.attempts += 1
        if s.dead or addr != s.ADDRESS: raise OSError(5)
        s.reads += 1
        if reg == 0x01:
            raw = int(round(s.current * s.shunt_ohms / 2.5e-6))
            value = max(-32768, min(32767, raw)) & 0xFFFF
        elif reg == 0x02:
            value = int(round(s.bus_v / 1.25e-3)) & 0x7FFF
        elif reg == 0xFE:
            value = s.maker
        elif reg == 0x00:
            value = s.config
        else:
            value = 0
        return bytes([value >> 8, value & 0xFF][:n])


class FakeBus:
    """Several fake chips on one I2C bus: {address: chip}. An address no
    chip answers refuses, as on a real bus."""
    def __init__(s, chips): s.chips = chips
    def _chip(s, addr):
        chip = s.chips.get(addr)
        if chip is None: raise OSError(5)
        return chip
    def writeto_mem(s, addr, reg, data): s._chip(addr).writeto_mem(addr, reg, data)
    def readfrom_mem(s, addr, reg, n): return s._chip(addr).readfrom_mem(addr, reg, n)
    def scan(s): return sorted(a for a, c in s.chips.items() if not c.dead)
