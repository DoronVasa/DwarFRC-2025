"""
Motor bench - direct pin-level diagnosis, bypassing everything.

No networking, no scheduler, no watchdog, no speed matching, no
inversion. Just the three pins of one TB6612 channel, driven to known
states, so a multimeter can answer "is this software or hardware".

Copy to the Pico alongside the firmware and drive it from the REPL:

    mpremote connect COM5 fs cp tools/motor_bench.py :
    mpremote connect COM5 repl

    >>> import motor_bench as mb
    >>> mb.pins()                 # what is wired where
    >>> mb.levels('back_right')   # step the IN pins, PWM off - probe voltages
    >>> mb.spin('back_right')     # drive both directions at full duty
    >>> mb.sweep()                # every motor, both directions

ROBOT ON BLOCKS. This drives motors at full duty with no failsafe and no
watchdog - it is a bench instrument, not robot code.

## TB6612FNG truth table (per channel, STBY high)

    IN1   IN2   PWM    Output
    H     L     H      forward   (AO1 high, AO2 low)
    L     H     H      reverse   (AO1 low,  AO2 high)
    H     H     x      short brake  -> 0V ACROSS THE MOTOR
    L     L     H      stop / coast -> 0V across the motor
    x     x     L      short brake  -> 0V across the motor

The important row is the third one. "Motor gets no voltage in one
direction" is what a short brake looks like on a multimeter, and a short
brake is what you get when BOTH IN pins are high. If a channel drives one
way and brakes the other, the usual cause is that one IN pin never
actually goes low.
"""

import time

from machine import PWM, Pin

import constants

_DRIVERS = dict((d["name"], d) for d in constants.DRIVERS)


def _channel(motor_name):
    driver_name, channel = constants.MOTORS[motor_name]
    driver = _DRIVERS[driver_name]
    suffix = "a" if channel == "a" else "b"
    return {
        "motor": motor_name,
        "driver": driver_name,
        "channel": channel.upper(),
        "pwm": driver["pwm_%s" % suffix],
        "in1": driver["%sin1" % suffix],
        "in2": driver["%sin2" % suffix],
    }


def _phys(gpio):
    """Physical header pin for a GPIO on a Pico 2 W, for probing."""
    table = {0: 1, 1: 2, 2: 4, 3: 5, 4: 6, 5: 7, 6: 9, 7: 10, 8: 11, 9: 12,
             10: 14, 11: 15, 12: 16, 13: 17, 14: 19, 15: 20, 16: 21, 17: 22,
             18: 24, 19: 25, 20: 26, 21: 27, 22: 29, 26: 31, 27: 32, 28: 34}
    return table.get(gpio, "?")


def pins(motor_name=None):
    """Print the pin map. Check this against the physical wiring first."""
    names = [motor_name] if motor_name else sorted(constants.MOTORS)
    print("%-12s %-6s %-3s %-14s %-14s %s" % (
        "motor", "driver", "ch", "PWM", "IN1", "IN2"))
    for name in names:
        c = _channel(name)
        print("%-12s %-6s %-3s GP%-2d (pin %-2s) GP%-2d (pin %-2s) GP%-2d (pin %s)" % (
            c["motor"], c["driver"], c["channel"],
            c["pwm"], _phys(c["pwm"]),
            c["in1"], _phys(c["in1"]),
            c["in2"], _phys(c["in2"])))


def levels(motor_name, dwell=6):
    """Step the IN pins through all four states with PWM held LOW.

    Nothing spins - this is purely so you can probe with a multimeter.
    Measure in two places for each state:

      1. The Pico header pins listed below (GPIO -> GND).
      2. The TB6612's IN1/IN2 pads themselves (pad -> GND).

    If (1) toggles but (2) does not, the fault is between them: a broken
    joint, or a short to 3V3 that a continuity test would not catch.
    """
    c = _channel(motor_name)
    print("\n=== %s : %s driver channel %s ===" % (
        c["motor"], c["driver"], c["channel"]))
    print("IN1 = GP%d (header pin %s)" % (c["in1"], _phys(c["in1"])))
    print("IN2 = GP%d (header pin %s)" % (c["in2"], _phys(c["in2"])))
    print("PWM held LOW throughout - motor will not turn.\n")

    in1 = Pin(c["in1"], Pin.OUT)
    in2 = Pin(c["in2"], Pin.OUT)
    pwm = PWM(Pin(c["pwm"]))
    pwm.freq(constants.PWM_FREQ_HZ)
    pwm.duty_u16(0)

    for a, b, label in ((0, 0, "both LOW  (coast)"),
                        (1, 0, "IN1 HIGH, IN2 LOW   <- forward direction"),
                        (0, 1, "IN1 LOW,  IN2 HIGH  <- reverse direction"),
                        (1, 1, "both HIGH (short brake)")):
        in1.value(a)
        in2.value(b)
        print("  %-38s expect IN1=%s  IN2=%s" % (
            label, "3.3V" if a else "0V", "3.3V" if b else "0V"))
        time.sleep(dwell)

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
    """
    try:
        pwm.duty_u16(0)
    except Exception:
        pass
    try:
        pwm.deinit()
    except Exception:
        pass
    in1.value(0)
    in2.value(0)


def readback(motor_name):
    """Command each IN pin low and high, then read the pad back.

    Pin.value() on an output reads the *actual pad level*, not what was
    commanded. So if this reports "commanded 0, reads 1", the pin is being
    held high by something outside the Pico - which is the one thing a
    continuity test cannot see.
    """
    c = _channel(motor_name)
    print("\n=== readback: %s ===" % motor_name)
    results = {}
    for label, gpio in (("IN1", c["in1"]), ("IN2", c["in2"])):
        pin = Pin(gpio, Pin.OUT)
        row = []
        for want in (0, 1, 0):
            pin.value(want)
            time.sleep_ms(5)
            got = pin.value()
            row.append((want, got))
        pin.value(0)
        ok = all(w == g for w, g in row)
        results[label] = ok
        print("  %s GP%-2d (pin %-2s): %s   %s" % (
            label, gpio, _phys(gpio),
            " ".join("cmd%d->rd%d" % (w, g) for w, g in row),
            "ok" if ok else "<<< PAD DOES NOT FOLLOW THE COMMAND"))
    return results


def spin_nopwm(motor_name, dwell=2.0, pause=1.0):
    """Drive both directions with the PWM pin held statically HIGH.

    This is the decisive test for PWM-peripheral involvement. The TB6612
    does not need a modulated PWM input - a constant high is simply 100%
    duty. So this exercises exactly the same H-bridge paths using nothing
    but three plain GPIOs, with the PWM peripheral never initialised.

    If both directions work here, repeatably, but spin() fails on its
    second run, the fault is in the PWM peripheral or its interaction
    with the neighbouring pin - not the wiring and not the driver chip.
    """
    c = _channel(motor_name)
    print("\n=== %s WITHOUT the PWM peripheral (GP%d held static high) ===" % (
        c["motor"], c["pwm"]))

    pwm_pin = Pin(c["pwm"], Pin.OUT, value=0)
    in1 = Pin(c["in1"], Pin.OUT, value=0)
    in2 = Pin(c["in2"], Pin.OUT, value=0)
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
        in1.value(0)
        in2.value(0)
    print("  stopped")


def repeat(motor_name, times=3, **kwargs):
    """Run spin() several times in one go, to catch a first-run-only fault
    without needing a reboot between attempts."""
    for i in range(times):
        print("\n----- run %d of %d -----" % (i + 1, times))
        spin(motor_name, **kwargs)
        time.sleep(1.0)


def spin(motor_name, duty=1.0, dwell=2.0, pause=1.0):
    """Drive one channel forward then reverse at raw duty.

    Raw means raw: no inversion, no speed matching, no stiction floor.
    Both directions should behave identically. If one drives and the
    other sits still with no voltage across the motor, the channel is
    short-braking rather than driving.
    """
    c = _channel(motor_name)
    print("\n=== %s : GP%d PWM, GP%d IN1, GP%d IN2, duty %.0f%% ===" % (
        c["motor"], c["pwm"], c["in1"], c["in2"], duty * 100))

    in1 = Pin(c["in1"], Pin.OUT, value=0)
    in2 = Pin(c["in2"], Pin.OUT, value=0)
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
    """Every motor, both directions, one at a time. Watch each wheel."""
    for name in ("front_left", "front_right", "back_left", "back_right"):
        spin(name, duty=duty, dwell=dwell)
        time.sleep(1.0)
    print("\nsweep complete")


def swap_test(motor_a, motor_b):
    """Drive two channels in turn so you can move one motor between them.

    Physically move the suspect motor's leads to the other channel's
    outputs and re-run. If the fault stays with the CHANNEL, it is the
    driver or its wiring. If it follows the MOTOR, it is the motor.
    """
    print("Run this, then move the motor leads between the two channels")
    print("and run it again.\n")
    spin(motor_a)
    time.sleep(1.0)
    spin(motor_b)
