"""
PC-link staleness watchdog.

This is the mechanism that makes robot safety independent of the PC. It
does not care whether the PC sent DISABLED, whether the PC crashed,
whether WiFi dropped, or whether the operator tripped over the hotspot -
if no valid control frame has arrived within the timeout, outputs are
forced to zero.

It decides *when* to fail safe. main.py decides *what* that means (see
enforce_safe_state there). Deliberately no motor imports here.
"""

import constants


class LinkWatchdog:
    def __init__(self, timeout_ms=None):
        self.timeout_ms = timeout_ms or constants.WATCHDOG_TIMEOUT_MS
        self._tripped = True      # start tripped: nothing has been heard yet
        self.trip_count = 0

    def is_stale(self, state, now_ms):
        age = state.age_ms(now_ms)
        return age is None or age > self.timeout_ms

    def update(self, state, now_ms):
        """Evaluate once per control tick.

        Returns (tripped, changed) so the caller can log edges without
        spamming a message every 20ms.
        """
        stale = self.is_stale(state, now_ms)
        changed = stale != self._tripped
        if changed and stale:
            self.trip_count += 1
        self._tripped = stale
        return stale, changed

    @property
    def tripped(self):
        return self._tripped
