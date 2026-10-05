"""
The two RGB status LEDs: what the robot is doing, by colour and blink.

The table is constants.STATUS_LEDS (the human's, 2026-10). Choosing an
entry is choose(); drawing it at a moment is color_at(). Both are pure, so
the host tests check them exhaustively, and the driver station runs the
same drawing rule - fed the pattern from telemetry - to mirror the LEDs on
the controller's lightbar.

Priority, first that applies:

    disabled           the rainbow (the cool factor - every colour in turn)
    elevator faulted   ELEVATOR_STOPPED  (orange, 20 Hz: a warning)
    HANDOFF            HANDOFF  - for the whole state, so a homing inside
                       the handoff, or before it, still shows the handoff
    scoring routine    <level>_SCORING
    homing             HOMING
    L2 / L1 running    INTAKE
    otherwise          the state itself, solid

Blinking is on the robot's clock (ms since boot), not restarted when the
pattern changes, so the driver station can draw the same phase from the
t_ms in telemetry. The LEDs are redrawn every STATUS_LED_PERIOD_MS on
their own task (main.task_status_lights); choosing happens in the control
tick, from the same effective enabled state as the RSL.

The two reds share one PWM compare register, so the two LEDs always show
the same colour: there is one pattern, drawn on both.
"""

import constants
from hal.rgb_led import RGBLed

DISABLED = "DISABLED"
OFF = (0, 0, 0)
LEVELS = ("L1", "L2", "L3", "L4")


def choose(enabled, state, activity, fault, intake_mode):
    if not enabled:
        return DISABLED
    if fault is not None:
        return "ELEVATOR_STOPPED"
    if state == "HANDOFF":
        return "HANDOFF"
    if activity == "scoring" and state in LEVELS:
        return "%s_SCORING" % state
    if activity == "homing":
        return "HOMING"
    if intake_mode in ("intake", "unjam"):
        return "INTAKE"
    return state


def choose_for(enabled, container):
    """choose() with the inputs read off the robot."""
    sm = getattr(container, "state_machine", None)
    if sm is None:
        return DISABLED if not enabled else "EMPTY"
    elevator = container.elevator
    intake = container.intake
    return choose(enabled, sm.state, sm.activity(),
                  elevator.fault if elevator is not None else None,
                  intake.mode if intake is not None else None)


def wheel(t_ms, period_ms):
    """The colour wheel at full saturation: red -> yellow -> green -> cyan
    -> blue -> magenta -> red, once per period."""
    h = (t_ms % period_ms) * 6.0 / period_ms
    i = int(h)
    up = int(255 * (h - i))
    down = 255 - up
    if i == 0:
        return (255, up, 0)
    if i == 1:
        return (down, 255, 0)
    if i == 2:
        return (0, 255, up)
    if i == 3:
        return (0, down, 255)
    if i == 4:
        return (up, 0, 255)
    return (255, 0, down)


def lit(hz, t_ms):
    """Blink phase: ON for the first half of every 1/hz period."""
    return not hz or (t_ms * hz * 2 // 1000) % 2 == 0


def pattern(name):
    """The pattern as telemetry carries it - everything needed to draw it."""
    entry = constants.STATUS_LEDS.get(name)
    return {
        "name": name,
        "rgb": list(entry[0]) if entry else None,
        "hz": entry[1] if entry else 0,
        "rainbow_ms": constants.STATUS_RAINBOW_MS if name == DISABLED else 0,
        "brightness": constants.STATUS_LED_BRIGHTNESS,
    }


def color_at(p, t_ms):
    """Draw a pattern() at robot time t_ms. The driver station's copy of
    this function (pc/input/feedback.py) must agree - a host test checks."""
    if p["rainbow_ms"]:
        rgb = wheel(t_ms, p["rainbow_ms"])
    elif p["rgb"] is None or not lit(p["hz"], t_ms):
        return OFF
    else:
        rgb = p["rgb"]
    b = p["brightness"]
    return (int(rgb[0] * b), int(rgb[1] * b), int(rgb[2] * b))


class StatusLights:
    def __init__(self, leds=None, telemetry=None):
        self.name = DISABLED
        self.rgb = OFF
        self.error = None
        self._pattern = pattern(DISABLED)
        if leds is None:
            leds = []
            # Cosmetic: a light that will not build is logged, never fatal.
            for pins, blue in ((constants.RGB1_PINS, constants.RGB1_BLUE_FREQ_HZ),
                               (constants.RGB2_PINS, constants.RGB_PWM_FREQ_HZ)):
                freqs = {"r": constants.RGB_PWM_FREQ_HZ,
                         "g": constants.RGB_PWM_FREQ_HZ, "b": blue}
                try:
                    leds.append(RGBLed(pins, freqs, constants.RGB_ACTIVE_LOW))
                except Exception as exc:
                    self.error = repr(exc)
            if self.error and telemetry is not None:
                telemetry.log("ERROR", "status LED init failed: %s" % self.error)
        self.leds = leds

    def select(self, name):
        if name != self.name:
            self.name = name
            self._pattern = pattern(name)

    def update(self, t_ms):
        self.rgb = color_at(self._pattern, t_ms)
        for led in self.leds:
            led.show(self.rgb)

    def telemetry(self):
        return {"status_led": self._pattern}
