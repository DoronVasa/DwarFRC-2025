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
