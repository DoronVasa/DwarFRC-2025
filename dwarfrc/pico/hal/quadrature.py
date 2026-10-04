"""
Mouse-scroll-wheel quadrature encoder (elevator position).

Decodes exactly like the bench sketch (Pose_Playback.ino): every valid
transition of the A/B Gray sequence counts +1 or -1, a jump of two states
is a missed edge and counts nothing, and no change is ignored. So a count
on this robot means the same thing it meant on the bench.

## Why a hard interrupt

A soft (scheduled) pin interrupt waits for the Python VM, and a garbage
collection or a slow I2C transaction can hold it off long enough for
queued edges to be dropped - silently losing counts. A hard interrupt runs
immediately. The price is that the handler must never allocate memory,
so it touches only an array, a tuple and the pins, which allocate
nothing. Do not "simplify" it into something that builds a list or a
string.

A and B are not on adjacent GPIOs (GP18 / GP20 since GP19 went to front
right PWM), which rules out the RP2350's PIO quadrature decoder.
"""

from array import array

from machine import Pin

# (previous state << 2 | new state) -> count step. A state is (A << 1) | B.
# Forward walks the Gray cycle 0 -> 1 -> 3 -> 2 -> 0, reverse the other way;
# 0 <-> 3 and 1 <-> 2 skip a state (a missed edge) and count nothing.
_STEP = (0, 1, -1, 0,
         -1, 0, 0, 1,
         1, 0, 0, -1,
         0, -1, 1, 0)


class QuadratureEncoder:
    def __init__(self, pin_a, pin_b, inverted=False):
        self._a = Pin(pin_a, Pin.IN, Pin.PULL_UP)
        self._b = Pin(pin_b, Pin.IN, Pin.PULL_UP)
        self.inverted = inverted
        # [count, previous state, skipped transitions]: an array, so the
        # interrupt handler updates it in place without allocating.
        self._s = array("i", [0, (self._a.value() << 1) | self._b.value(), 0])
        handler = self._edge          # bind once - binding allocates
        trigger = Pin.IRQ_RISING | Pin.IRQ_FALLING
        self._a.irq(handler, trigger, hard=True)
        self._b.irq(handler, trigger, hard=True)

    def _edge(self, pin):
        s = self._s
        new = (self._a.value() << 1) | self._b.value()
        prev = s[1]
        if new == prev:
            return
        step = _STEP[(prev << 2) | new]
        if step:
            s[0] += step
        else:
            s[2] += 1
        s[1] = new

    def count(self):
        """Signed count since power-on. One aligned 32-bit read, so it
        cannot tear against the interrupt handler."""
        c = self._s[0]
        return -c if self.inverted else c

    def skipped(self):
        """Transitions that jumped a state - each one is a lost count. A
        number that climbs while the elevator moves means edges are being
        missed (mechanical bounce, or the wheel spinning too fast)."""
        return self._s[2]
