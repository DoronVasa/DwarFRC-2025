"""
Coral cradle: passive, with a photoresistor that sees ambient room light.

There is no LED shining at the sensor, so no fixed reading means "coral".
A bright room and a dim room put the same coral at very different
numbers. What is reliable is the CHANGE: a coral sliding into the cradle
makes the reading fall suddenly and stay down. DropDetector looks for
exactly that, measured against a running estimate of ambient light.

## How a coral is flagged

    ambient  - running baseline: follows the light UP quickly and DOWN
               slowly (CRADLE_BASELINE_RISE_MS / _FALL_MS)
    line     = ambient * (1 - CRADLE_DROP_FRACTION)
    flag     = reading stays below the line for CRADLE_DROP_MS

Following DOWN slowly is what makes this a spike detector rather than a
threshold. A coral's shadow arrives in a few ticks, long before ambient
can catch up, so it is measured against the room as it was a moment ago.
A room that dims slowly is simply tracked and never flagged.

A flag fires ONCE per coral. The detector then stays latched until the
light has been back above the line for CRADLE_REARM_MS - i.e. until the
coral has left the cradle - so a coral sitting there for a minute is one
coral, not fifty. That is also why the state machine needs HANDOFF: the
detector will not fire again for a coral that is already there.

Known limits of ambient sensing, worth knowing on the field: a sustained
shadow over the cradle (a hand, driving under a table) looks like a coral.
CRADLE_DROP_MS filters out the brief ones. Detections are only acted on
while enabled (robot_container.py), because that is the only time coral
can actually move, and people handling a disabled robot cast shadows.
"""

import constants
from clock import now_ms
from command_based.subsystem import Subsystem
from hal.light_sensor import LightSensor


class DropDetector:
    """Pure logic, no hardware: feed it (reading, time) and it says when a
    coral arrived. Readings are 0..65535, brighter is higher."""

    def __init__(self):
        self.baseline = None          # ambient estimate
        self.reading = None
        self.latched = False          # flagged, and the light has not returned
        self.dark = False             # too dark to see a shadow at all
        self.arrivals = 0
        self._last_ms = None
        self._below_since = None
        self._clear_since = None

    def drop(self):
        """How far below ambient the latest reading is, as a fraction."""
        if not self.baseline or self.reading is None:
            return 0.0
        d = 1.0 - self.reading / self.baseline
        return d if d > 0.0 else 0.0

    def update(self, reading, now):
        """Returns True on the one tick a coral is flagged."""
        reading = float(reading)
        self.reading = reading
        if self.baseline is None:
            self.baseline = reading
            self._last_ms = now
            return False

        dt = now - self._last_ms
        self._last_ms = now
        if dt < 0:
            dt = 0

        fired = False
        self.dark = self.baseline < constants.CRADLE_MIN_AMBIENT
        line = self.baseline * (1.0 - constants.CRADLE_DROP_FRACTION)

        if reading < line and not self.dark:
            self._clear_since = None
            if self._below_since is None:
                self._below_since = now
            if (not self.latched
                    and now - self._below_since >= constants.CRADLE_DROP_MS):
                self.latched = True
                self.arrivals += 1
                fired = True
        else:
            self._below_since = None
            if self.latched:
                if self._clear_since is None:
                    self._clear_since = now
                if now - self._clear_since >= constants.CRADLE_REARM_MS:
                    self.latched = False
                    self._clear_since = None

        # Ambient moves AFTER the test above, so a sudden drop is judged
        # against the room as it was before the coral arrived.
        if reading > self.baseline:
            tau = constants.CRADLE_BASELINE_RISE_MS
        else:
            tau = constants.CRADLE_BASELINE_FALL_MS
        alpha = 1.0 if tau <= 0 else min(1.0, dt / float(tau))
        self.baseline += alpha * (reading - self.baseline)
        return fired


class Cradle(Subsystem):
    def __init__(self, sensor=None):
        Subsystem.__init__(self, "Cradle")
        self.sensor = sensor
        self.detector = DropDetector()
        self.read_errors = 0
        self._arrived = False

    def setup(self):
        if self.sensor is None:
            self.sensor = LightSensor(constants.CORAL_LDR_ADC_PIN,
                                      constants.CRADLE_SAMPLES)

    def periodic(self):
        """Every tick, enabled or not, so ambient is already tracked by the
        time the robot is enabled."""
        if self.sensor is None:
            return
        try:
            reading = self.sensor.read()
        except Exception:
            self.read_errors += 1
            return
        if self.detector.update(reading, now_ms()):
            self._arrived = True

    def take_arrival(self):
        """True once per flagged coral; reading it clears it."""
        arrived = self._arrived
        self._arrived = False
        return arrived

    def stop(self):
        """No actuators: nothing to make safe."""

    def telemetry(self):
        d = self.detector
        line = None
        if d.baseline is not None:
            line = int(d.baseline * (1.0 - constants.CRADLE_DROP_FRACTION))
        return {
            "cradle_raw": None if d.reading is None else int(d.reading),
            "cradle_ambient": None if d.baseline is None else int(d.baseline),
            "cradle_line": line,      # below this for CRADLE_DROP_MS = coral
            "cradle_drop": round(d.drop(), 2),
            "cradle_flag": d.latched,
            "cradle_dark": d.dark,
            "cradle_count": d.arrivals,
        }
