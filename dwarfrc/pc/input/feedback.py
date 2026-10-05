"""
Controller feedback: the lightbar mirrors the robot's status LEDs, and
the controller rumbles when the robot takes a coral.

The robot decides what its LEDs show and sends that PATTERN in telemetry
(`status_led`: colour, blink rate or rainbow). This file draws the same
pattern with the same rule as pico/status_leds.py - a host test checks
the two agree - so there is one source of truth, on the robot.

Blinks and the rainbow are drawn on the ROBOT's clock, estimated from the
`t_ms` in telemetry, so the lightbar keeps the LEDs' phase rather than
just their colour (to within the WiFi + Bluetooth latency). With no
telemetry for STALE_MS the robot is disabled by its own watchdog, so the
lightbar shows the disabled rainbow - which is what the robot shows.

Rumble: `corals_accepted` counts EMPTY -> HANDOFF on the robot. When it
goes up, the controller rumbles for rumble_on_coral_ms - a counter rather
than a state change, so a lost telemetry packet cannot lose a rumble. The
first value seen (connecting to a robot that already took corals) and a
drop (the robot rebooted) only reset the count.

Settings: the "feedback" section of bindings.json (Ctrl+R reloads it).
No Qt and no pygame in here: the controller is passed in.
"""

STALE_MS = 1000
DISABLED_PATTERN = {"name": "DISABLED", "rgb": None, "hz": 0,
                    "rainbow_ms": 6000, "brightness": 1.0}
DEFAULTS = {"mirror_status_leds": True, "rumble_on_coral_ms": 1000,
            "rumble_strength": 1.0}


def wheel(t_ms, period_ms):
    """Same colour wheel as pico/status_leds.wheel."""
    h = (t_ms % period_ms) * 6.0 / period_ms
    i = int(h)
    up = int(255 * (h - i))
    down = 255 - up
    return ((255, up, 0), (down, 255, 0), (0, 255, up),
            (0, down, 255), (up, 0, 255), (255, 0, down))[min(i, 5)]


def color_at(p, t_ms):
    """Same drawing rule as pico/status_leds.color_at."""
    if p.get("rainbow_ms"):
        rgb = wheel(t_ms, p["rainbow_ms"])
    elif p.get("rgb") is None:
        return (0, 0, 0)
    else:
        hz = p.get("hz") or 0
        if hz and (t_ms * hz * 2 // 1000) % 2:
            return (0, 0, 0)
        rgb = p["rgb"]
    b = p.get("brightness", 1.0)
    return (int(rgb[0] * b), int(rgb[1] * b), int(rgb[2] * b))


class RobotClock:
    """The robot's ms-since-boot, estimated from telemetry t_ms.

    robot_ms - local_ms is the clock offset minus the packet's delay, so
    the least-delayed packet gives the best estimate: keep the maximum, but
    let it sink 1 ms a second so the two crystals' drift is followed. A
    robot clock that goes backwards means a reboot: start again."""

    def __init__(self):
        self.offset = None
        self._robot = None
        self._local = None

    def update(self, robot_ms, local_ms):
        sample = robot_ms - local_ms
        if self.offset is None or robot_ms < self._robot:
            self.offset = sample
        else:
            sunk = self.offset - (local_ms - self._local) / 1000.0
            self.offset = max(sample, sunk)
        self._robot, self._local = robot_ms, local_ms

    def now(self, local_ms):
        return None if self.offset is None else int(local_ms + self.offset)


class ControllerFeedback:
    def __init__(self, controller, settings=None):
        self.controller = controller
        self.settings = dict(DEFAULTS)
        self.clock = RobotClock()
        self.pattern = None
        self.disabled_pattern = DISABLED_PATTERN   # the robot's, once seen
        self._last_rx = None
        self._corals = None
        self.rumbles = 0
        self.configure(settings)

    def configure(self, settings):
        merged = dict(DEFAULTS)
        merged.update(settings or {})
        self.settings = merged

    def on_telemetry(self, msg, local_ms):
        t = msg.get("t_ms")
        if isinstance(t, (int, float)):
            self.clock.update(t, local_ms)
        if isinstance(msg.get("status_led"), dict):
            self.pattern = msg["status_led"]
            if self.pattern.get("rainbow_ms"):
                self.disabled_pattern = self.pattern
        self._last_rx = local_ms
        corals = msg.get("corals_accepted")
        if isinstance(corals, int):
            if (self._corals is not None and corals > self._corals
                    and self.settings["rumble_on_coral_ms"] > 0):
                if self.controller.rumble(self.settings["rumble_strength"],
                                          self.settings["rumble_on_coral_ms"]):
                    self.rumbles += 1
            self._corals = corals

    def color(self, local_ms):
        """What the lightbar should show now."""
        fresh = (self._last_rx is not None and self.pattern is not None
                 and local_ms - self._last_rx <= STALE_MS)
        if not fresh:
            # No robot, or a robot whose watchdog has disabled it: it shows
            # the rainbow, so the controller does too (on the local clock).
            return color_at(self.disabled_pattern, local_ms)
        robot_ms = self.clock.now(local_ms)
        return color_at(self.pattern, local_ms if robot_ms is None else robot_ms)

    def tick(self, local_ms):
        """Every driver-station tick. The controller sends only changes."""
        if self.settings["mirror_status_leds"]:
            self.controller.set_led(self.color(local_ms))
