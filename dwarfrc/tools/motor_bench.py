"""
Motor bench - direct pin-level diagnosis, bypassing everything.

No networking, no scheduler, no watchdog, no speed matching, no
inversion. Just the three signals of one TB6612 channel, driven to known
states, so a multimeter can answer "is this software or hardware".

Copy to the Pico alongside the firmware and drive it from the REPL:

    In Thonny: right-click this file -> Upload to /, then in the Shell:

    >>> import motor_bench as mb
    >>> mb.bus()                  # are all three I2C chips answering?
    >>> mb.pins()                 # what is wired where
    >>> mb.levels('back_right')   # step the IN pins, PWM off - probe voltages
    >>> mb.spin('back_right')     # drive both directions at full duty
    >>> mb.sweep()                # every drivetrain motor, both directions
    >>> mb.sweep(duty=0.25)       # again at quarter speed - must be SLOWER

A channel is named either by its motor ('back_right', 'intake',
'straightinator') or as 'driver.channel' ('gripper.a' = gripper roller),
so a channel can be checked before it has a name or firmware of its own.

ROBOT ON BLOCKS. This drives motors at full duty with no failsafe and no
watchdog - it is a bench instrument, not robot code. Ctrl-C and Thonny's
Stop halt the script, NOT the PWM; pull power if a wheel keeps turning.

## Where the signals are (rev 2026-10)

PWM is a Pico pin. IN1/IN2 are NOT Pico pins any more: they are MCP23017
outputs ("MCP GPA0"), so there is no Pico header pin to probe for them.
Probe the expander's own GPAx/GPBx pin, then the TB6612's IN pad. Every
function here needs the expander answering on the I2C bus - mb.bus()
first if anything fails.

## TB6612FNG truth table (per channel, STBY high)

    IN1   IN2   PWM    Output
    H     L     H      forward   (AO1 high, AO2 low)
    L     H     H      reverse   (AO1 low,  AO2 high)
    H     H     x      short brake  -> 0V ACROSS THE MOTOR
    L     L     H      stop / coast -> 0V across the motor
    x     x     L      not driving  -> 0V across the motor
                       (short brake, or coast if both IN are low)

The important row is the third one. "Motor gets no voltage in one
direction" is what a short brake looks like on a multimeter, and a short
brake is what you get when BOTH IN pins are high. If a channel drives one
way and brakes the other, the usual cause is that one IN pin never
actually goes low.
"""

import time

from machine import I2C, PWM, Pin

import constants
from hal.mcp23017 import MCP23017
from hal.output_bit import NativeBit, make_output

_DRIVERS = dict((d["name"], d) for d in constants.DRIVERS)
_NAMED = dict(constants.DRIVE_MOTORS)
_NAMED.update(constants.MECHANISM_MOTORS)
_I2C_NAMES = {constants.MAG3110_ADDR: "MAG3110",
              constants.MCP23017_ADDR: "MCP23017",
              constants.INA226_ADDR: "INA226"}

_i2c = None
_mcp = None


def _bus():
    global _i2c
    if _i2c is None:
        _i2c = I2C(constants.I2C0_ID, sda=Pin(constants.I2C0_SDA),
                   scl=Pin(constants.I2C0_SCL), freq=constants.I2C0_FREQ)
    return _i2c


def _expander():
    """The MCP23017, initialised (all 16 outputs latched low). Raises if
    it does not answer - nothing on this bench can drive without it."""
    global _mcp
    if _mcp is None:
        _mcp = MCP23017(_bus())
    if not _mcp.healthy and not _mcp.init():
        raise OSError("MCP23017 not answering at 0x%02X (%s) - run mb.bus()"
                      % (_mcp.address, _mcp.error))
    return _mcp


def _channel(name):
    if name in _NAMED:
        driver_name, channel = _NAMED[name]
    else:
        parts = name.split(".")
        driver_name, channel = parts[0], parts[-1]
        if (len(parts) != 2 or driver_name not in _DRIVERS
                or channel not in ("a", "b")):
            raise ValueError("unknown channel %r - use a motor name or "
                             "'driver.a' / 'driver.b'" % name)
    driver = _DRIVERS[driver_name]
    if driver["pwm_%s" % channel] is None:
        raise ValueError("%s channel %s is not wired"
                         % (driver_name, channel.upper()))
    return {
        "motor": name,
        "driver": driver_name,
        "channel": channel.upper(),
        "pwm": driver["pwm_%s" % channel],
        "in1": driver["%sin1" % channel],
        "in2": driver["%sin2" % channel],
    }


def _bits(c):
    """Output-bit objects for a channel's IN1 and IN2."""
    expander = None
    if not (isinstance(c["in1"], int) and isinstance(c["in2"], int)):
        expander = _expander()
    return make_output(c["in1"], expander), make_output(c["in2"], expander)


def _where(spec):
    """Human description of where to probe a pin-map entry."""
    if isinstance(spec, int):
        return "GP%d (header pin %s)" % (spec, _phys(spec))
    return "MCP %s" % spec


def _phys(gpio):
    """Physical header pin for a GPIO on a Pico 2 W, for probing."""
    table = {0: 1, 1: 2, 2: 4, 3: 5, 4: 6, 5: 7, 6: 9, 7: 10, 8: 11, 9: 12,
             10: 14, 11: 15, 12: 16, 13: 17, 14: 19, 15: 20, 16: 21, 17: 22,
             18: 24, 19: 25, 20: 26, 21: 27, 22: 29, 26: 31, 27: 32, 28: 34}
    return table.get(gpio, "?")


def bus():
    """Scan I2C and name what answers. All three must be present; a
    missing 0x20 means no direction control for any motor."""
    found = _bus().scan()
    for addr in sorted(_I2C_NAMES):
        print("  0x%02X %-9s %s" % (addr, _I2C_NAMES[addr],
                                    "ok" if addr in found else "MISSING"))
    for addr in found:
        if addr not in _I2C_NAMES:
            print("  0x%02X unexpected device" % addr)
    return found


def pins(name=None):
    """Print the pin map. Check this against the physical wiring first."""
    names = [name] if name else (sorted(constants.DRIVE_MOTORS)
                                 + sorted(constants.MECHANISM_MOTORS))
    print("%-12s %-7s %-3s %-16s %-10s %s" % (
        "motor", "driver", "ch", "PWM", "IN1", "IN2"))
    for n in names:
        c = _channel(n)
        print("%-12s %-7s %-3s GP%-2d (pin %-2s)    %-10s %s" % (
            c["motor"], c["driver"], c["channel"],
            c["pwm"], _phys(c["pwm"]),
            _where(c["in1"]), _where(c["in2"])))


def levels(name, dwell=6):
    """Step the IN pins through all four states with PWM held LOW.

    Nothing spins - this is purely so you can probe with a multimeter.
    Measure in two places for each state:

      1. The expander's own output pin listed below (pin -> GND).
      2. The TB6612's IN1/IN2 pads themselves (pad -> GND).

    If (1) toggles but (2) does not, the fault is between them: a broken
    joint, or a short to 3V3 that a continuity test would not catch.
    """
    c = _channel(name)
    in1, in2 = _bits(c)
    print("\n=== %s : %s driver channel %s ===" % (
        c["motor"], c["driver"], c["channel"]))
    print("IN1 = %s" % _where(c["in1"]))
    print("IN2 = %s" % _where(c["in2"]))
    print("PWM GP%d held LOW throughout - motor will not turn.\n" % c["pwm"])

    pwm = PWM(Pin(c["pwm"]))
    pwm.freq(constants.PWM_FREQ_HZ)
    pwm.duty_u16(0)

    try:
        for a, b, label in ((0, 0, "both LOW  (coast)"),
                            (1, 0, "IN1 HIGH, IN2 LOW   <- forward direction"),
                            (0, 1, "IN1 LOW,  IN2 HIGH  <- reverse direction"),
                            (1, 1, "both HIGH (short brake)")):
            in1.value(a)
            in2.value(b)
            print("  %-38s expect IN1=%s  IN2=%s" % (
                label, "3.3V" if a else "0V", "3.3V" if b else "0V"))
            time.sleep(dwell)
    finally:
        _release(pwm, in1, in2)
    print("\ndone - pins released low")
    print("If a pin reads 3.3V in EVERY state, it is stuck high. That is the")
    print("fault: a stuck-high IN pin means one direction short-brakes.")


def _release(pwm, in1, in2):
    """Return a channel to a known-safe state and free the PWM slice.

    The deinit() matters. Without it the PWM object is left for the
    garbage collector, whose finaliser disables the whole slice at some
    arbitrary later moment - possibly in the middle of the *next* run.
    That is a classic source of "works once after a reboot" behaviour.

    PWM goes first: that alone stops the channel driving, so a failure
    writing the IN bits afterwards (bus fault) cannot leave it running.
    """
    try:
        pwm.duty_u16(0)
    except Exception:
        pass
    try:
        pwm.deinit()
    except Exception:
        pass
    try:
        in1.value(0)
        in2.value(0)
    except OSError as exc:
        print("  (could not release IN pins: %r - PWM is off)" % exc)


def _pad_level(bit):
    """Read back what the pin is ACTUALLY at, not what it was told."""
    if isinstance(bit, NativeBit):
        return bit.value()
    return (bit.expander.read_pins() >> bit.index) & 1


def readback(name):
    """Command each IN pin low and high, then read the pin back.

    For an expander bit this reads the MCP23017's GPIO register, which
    reports the actual pin level, not the latch. So "commanded 0, reads 1"
    means the pin is being held high by something outside the expander -
    which is the one thing a continuity test cannot see.
    """
    c = _channel(name)
    in1, in2 = _bits(c)
    print("\n=== readback: %s ===" % name)
    results = {}
    try:
        for label, bit in (("IN1", in1), ("IN2", in2)):
            row = []
            for want in (0, 1, 0):
                bit.value(want)
                time.sleep_ms(5)
                row.append((want, _pad_level(bit)))
            ok = all(w == g for w, g in row)
            results[label] = ok
            print("  %s %-10s: %s   %s" % (
                label, bit.label,
                " ".join("cmd%d->rd%d" % (w, g) for w, g in row),
                "ok" if ok else "<<< PIN DOES NOT FOLLOW THE COMMAND"))
    finally:
        in1.value(0)
        in2.value(0)
    return results


def spin_nopwm(name, dwell=2.0, pause=1.0):
    """Drive both directions with the PWM pin held statically HIGH.

    This is the decisive test for PWM-peripheral involvement. The TB6612
    does not need a modulated PWM input - a constant high is simply 100%
    duty. So this exercises exactly the same H-bridge paths with the PWM
    peripheral never initialised.

    If both directions work here, repeatably, but spin() fails on its
    second run, the fault is in the PWM peripheral or its state - not the
    wiring and not the driver chip.
    """
    c = _channel(name)
    in1, in2 = _bits(c)
    print("\n=== %s WITHOUT the PWM peripheral (GP%d held static high) ===" % (
        c["motor"], c["pwm"]))

    pwm_pin = Pin(c["pwm"], Pin.OUT, value=0)
    try:
        for a, b, label in ((1, 0, "direction A (IN1 H / IN2 L)"),
                            (0, 1, "direction B (IN1 L / IN2 H)")):
            print("  %s ..." % label)
            in1.value(a)
            in2.value(b)
            pwm_pin.value(1)
            time.sleep(dwell)
            pwm_pin.value(0)
            time.sleep(pause)
    finally:
        pwm_pin.value(0)
        try:
            in1.value(0)
            in2.value(0)
        except OSError:
            pass
    print("  stopped")


def repeat(name, times=3, **kwargs):
    """Run spin() several times in one go, to catch a first-run-only fault
    without needing a reboot between attempts."""
    for i in range(times):
        print("\n----- run %d of %d -----" % (i + 1, times))
        spin(name, **kwargs)
        time.sleep(1.0)


def spin(name, duty=1.0, dwell=2.0, pause=1.0):
    """Drive one channel forward then reverse at raw duty.

    Raw means raw: no inversion, no speed matching, no stiction floor.
    Both directions should behave identically. If one drives and the
    other sits still with no voltage across the motor, the channel is
    short-braking rather than driving.
    """
    c = _channel(name)
    in1, in2 = _bits(c)
    print("\n=== %s : GP%d PWM, %s IN1, %s IN2, duty %.0f%% ===" % (
        c["motor"], c["pwm"], in1.label, in2.label, duty * 100))

    pwm = PWM(Pin(c["pwm"]))
    pwm.freq(constants.PWM_FREQ_HZ)
    pwm.duty_u16(0)

    level = int(max(0.0, min(1.0, duty)) * 65535)
    try:
        for a, b, label in ((1, 0, "direction A (IN1 H / IN2 L)"),
                            (0, 1, "direction B (IN1 L / IN2 H)")):
            print("  %s ..." % label)
            in1.value(a)
            in2.value(b)
            pwm.duty_u16(level)
            time.sleep(dwell)
            pwm.duty_u16(0)
            in1.value(1)
            in2.value(1)          # brake between directions
            time.sleep(pause)
    finally:
        _release(pwm, in1, in2)
    print("  stopped")


def sweep(duty=1.0, dwell=2.0):
    """Every drivetrain motor, both directions, one at a time. Watch each
    wheel. Run it at a partial duty too: at 1.0 a PWM line stuck high is
    indistinguishable from a working one (ARCHITECTURE.md section 16)."""
    for name in ("front_left", "front_right", "back_left", "back_right"):
        spin(name, duty=duty, dwell=dwell)
        time.sleep(1.0)
    print("\nsweep complete")


def swap_test(name_a, name_b):
    """Drive two channels in turn so you can move one motor between them.

    Physically move the suspect motor's leads to the other channel's
    outputs and re-run. If the fault stays with the CHANNEL, it is the
    driver or its wiring. If it follows the MOTOR, it is the motor.
    """
    print("Run this, then move the motor leads between the two channels")
    print("and run it again.\n")
    spin(name_a)
    time.sleep(1.0)
    spin(name_b)
