"""
The 2S LiPo's state, from the pack voltage the robot sends (telemetry
`battery_v`: the INA226's VBUS, which taps the pack directly).

Pure - no Qt, no pygame - so the host tests run it on a fake clock. The
driver station shows the result (ui/battery_view.py) and plays the alarm.

**Warning only. Nothing here disables the robot, at any voltage** (the
human's rule): an operator mid-move decides when to stop, the driver
station does not.

## Levels

    OK         nothing to say
    LOW        orange: "finish up - about a minute left"
    CRITICAL   flashing red + Battery Voltage Alarm.mp3: "stop now, the
               pack is being damaged"
    STORAGE    green text, separate from the above: resting in the range
               a LiPo can sit in for weeks

## Thresholds (per cell; the pack is two in series)

A LiPo's voltage is flat through most of its charge and then falls off a
cliff: from ~3.5 V/cell under load the last few percent go in minutes,
and below ~3.0 V/cell the cell is damaged (capacity lost, swelling). This
robot draws 0.2 A idle and 2 A at most, so its sag under load is small -
about 0.1 V on the pack - and the thresholds are set for voltage *under
that light load*:

    LOW_CELL_V       3.50   a few percent left: at ~1 A average that is a
                            minute or two on a 1000-2200 mAh pack
    CRITICAL_CELL_V  3.30   well before 3.0 V, with margin for a reading
                            that sags further when the robot moves again
    STORAGE          3.75 - 3.90 V/cell at rest: the band chargers'
                     "storage" mode aims for (3.80-3.85)

These are starting values for a typical LiPo - the pack's datasheet wins.

## Not crying wolf on a current spike

A motor starting pulls the pack down for a fraction of a second. So a
level is judged on the HIGHEST reading of the last WINDOW_S seconds, not
the latest: a dip is downward, so it never moves the highest reading,
and only a pack that stayed low for the whole window counts. Nothing is
judged until a full window of readings has arrived after (re)connecting.

LOW and CRITICAL then latch. A LiPo that stops working bounces back
0.1-0.15 V/cell at rest, which would clear the warning, and it would
come back the moment the robot moved - a flicker, and a wrong "fine". The
pack does not recharge itself, so the warning stays until the reading is
back at CLEAR_CELL_V (a charged pack plugged in) or the link is lost
(the robot was switched off - after reconnecting it is judged afresh).

STORAGE needs the pack resting: the robot DISABLED for REST_S seconds
(only the 0.2 A idle draw), so the reading is the voltage the pack will
sit at, not a sagged one. While enabled, a reading in the band shows a
hint to disable and check.

Per-cell values are the pack divided by two: the robot cannot see the
balance lead, so a pack with one weak cell reads as two average ones.
"""

from collections import deque

CELLS = 2

LOW_CELL_V = 3.50
CRITICAL_CELL_V = 3.30
CLEAR_CELL_V = 3.75           # a latched warning clears at/above this (another pack)
STORAGE_MIN_CELL_V = 3.75
STORAGE_MAX_CELL_V = 3.90

WINDOW_S = 5.0                # judged on the highest reading of this long
REST_S = 10.0                 # disabled this long = resting, for STORAGE
STALE_S = 2.0                 # no reading this long = unknown (link lost, INA226 lost)

UNKNOWN = "UNKNOWN"           # no reading, or not a full window yet
OK = "OK"
LOW = "LOW"
CRITICAL = "CRITICAL"

ALARM_SOUND = "Battery Voltage Alarm.mp3"


class BatteryMonitor:
    def __init__(self):
        self._readings = deque()      # (t_ms, pack_v), the last WINDOW_S
        self._first_ms = None         # start of the current unbroken run
        self._last_ms = None
        self._disabled_since = None
        self.enabled = False
        self.latched = OK
        self.pack_v = None            # the latest reading
        self.judged_v = None          # the highest of the window

    # ------------------------------------------------------------- input
    def update(self, now_ms, pack_v, enabled):
        """One telemetry message. pack_v None = the robot has no reading."""
        self.enabled = bool(enabled)
        if self.enabled:
            self._disabled_since = None
        elif self._disabled_since is None:
            self._disabled_since = now_ms
        if pack_v is None:
            return
        if self._last_ms is not None and now_ms - self._last_ms > STALE_S * 1000:
            self._forget()
        if self._first_ms is None:
            self._first_ms = now_ms
        self._last_ms = now_ms
        self.pack_v = float(pack_v)
        self._readings.append((now_ms, self.pack_v))
        while self._readings and self._readings[0][0] < now_ms - WINDOW_S * 1000:
            self._readings.popleft()
        self._judge(now_ms)

    def tick(self, now_ms):
        """Every driver-station tick: a reading that stopped arriving is
        no longer the battery's state."""
        if self._last_ms is not None and now_ms - self._last_ms > STALE_S * 1000:
            self._forget()

    def _forget(self):
        self._readings.clear()
        self._first_ms = self._last_ms = None
        self.pack_v = self.judged_v = None
        self.latched = OK

    def _judge(self, now_ms):
        if now_ms - self._first_ms < WINDOW_S * 1000:
            self.judged_v = None
            return
        self.judged_v = max(v for _, v in self._readings)
        cell = self.judged_v / CELLS
        if cell >= CLEAR_CELL_V:
            self.latched = OK
        if cell < CRITICAL_CELL_V:
            self.latched = CRITICAL
        elif cell < LOW_CELL_V and self.latched != CRITICAL:
            self.latched = LOW

    # ------------------------------------------------------------ output
    @property
    def level(self):
        if self.pack_v is None or self.judged_v is None:
            return UNKNOWN
        return self.latched

    @property
    def cell_v(self):
        return None if self.pack_v is None else self.pack_v / CELLS

    def resting(self, now_ms):
        return (not self.enabled and self._disabled_since is not None
                and now_ms - self._disabled_since >= REST_S * 1000)

    def storage(self, now_ms):
        """'yes' resting in the storage band, 'check' in the band while
        not resting (enabled, or disabled too recently), else None."""
        if self.judged_v is None:
            return None
        cell = self.judged_v / CELLS
        if not STORAGE_MIN_CELL_V <= cell <= STORAGE_MAX_CELL_V:
            return None
        return "yes" if self.resting(now_ms) else "check"

    def alarm(self):
        return self.level == CRITICAL

    def snapshot(self, now_ms):
        """For the export (ds/battery/...). The pack voltage itself is
        telemetry's battery_v; the cell voltage is that over two."""
        return {
            "level": self.level,
            "judged_v": None if self.judged_v is None else round(self.judged_v, 3),
            "storage": self.storage(now_ms),
            "resting": self.resting(now_ms),
        }
