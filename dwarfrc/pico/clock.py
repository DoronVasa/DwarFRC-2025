"""
Monotonic milliseconds since power-on.

time.ticks_ms() wraps (at 2**30 on MicroPython, ~12.4 days) and is not a
plain integer, so it cannot be put on the wire directly. now_ms()
accumulates ticks_diff deltas into a plain int that only ever increases,
which is what the protocol's t_ms field promises.

Safe as long as it is called more often than once per wrap period; the
50Hz control loop guarantees that by four orders of magnitude.
"""

import time

_last = time.ticks_ms()
_elapsed = 0


def ticks_us():
    """A raw microsecond tick, for timing a short span with us_since().
    Wraps like ticks_ms, so it never goes on the wire itself."""
    return time.ticks_us()


def us_since(start):
    """Microseconds since a ticks_us() reading - for durations well under
    the wrap period (minutes), such as one control tick."""
    return time.ticks_diff(time.ticks_us(), start)


def now_ms():
    global _last, _elapsed
    t = time.ticks_ms()
    d = time.ticks_diff(t, _last)
    if d > 0:
        _elapsed += d
    _last = t
    return _elapsed
