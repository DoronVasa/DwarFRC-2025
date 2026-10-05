"""Host-side tests for Phase 3 step 3: the RGB status LEDs (what they show
and when, the rainbow, the blink rates, the active-low driver) and the
driver station's controller feedback (the lightbar mirroring the LEDs on
the robot's clock, and the rumble when the robot takes a coral). The
Pico's and the driver station's drawing rules are compared value for
value. The LEDs in the whole robot are checked in test_elevator.py,
against the simulated elevator."""
import sys, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs; mp_stubs.install()
from fakes import FakeTelemetry

import constants
constants.LOG_TO_CONSOLE = False
import status_leds as sl
from status_leds import StatusLights, choose, color_at, lit, wheel, pattern, DISABLED
from hal.rgb_led import RGBLed

sys.path.insert(0, os.path.join(ROOT, "pc"))
import input.feedback as fb
from input.feedback import ControllerFeedback, RobotClock

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

class patched:
    def __init__(self, **values): self.values = values
    def __enter__(self):
        self.old = dict((k, getattr(constants, k)) for k in self.values)
        for k, v in self.values.items(): setattr(constants, k, v)
    def __exit__(self, *exc):
        for k, v in self.old.items(): setattr(constants, k, v)

LEVELS = ("L1", "L2", "L3", "L4")
RESTING = ("EMPTY", "CORAL_IN_GRIPPER") + LEVELS

# ================================================================ choose
print("\n== what the LEDs show ==")
check("disabled: the rainbow - whatever else is true (a fault, a routine, intake)",
      all(choose(False, st, act, f, im) == DISABLED
          for st in RESTING + ("HANDOFF",) for act in (None, "homing", "scoring")
          for f in (None, "jam") for im in ("stopped", "intake")))
check("enabled, elevator faulted: ELEVATOR_STOPPED over everything else",
      all(choose(True, st, act, "jam", im) == "ELEVATOR_STOPPED"
          for st in RESTING + ("HANDOFF",) for act in (None, "homing", "scoring", "handoff")
          for im in ("stopped", "intake", "unjam")))
check("HANDOFF: the handoff colour for the whole state - homing inside it or before it, "
      "the pickup reverse, waiting out the delay",
      all(choose(True, "HANDOFF", act, None, im) == "HANDOFF"
          for act in (None, "homing", "handoff") for im in ("stopped", "pickup_reverse", "unjam")))
check("a scoring routine: <level>_SCORING (over intake running too)",
      all(choose(True, lv, "scoring", None, im) == lv + "_SCORING"
          for lv in LEVELS for im in ("stopped", "unjam")))
check("homing (outside HANDOFF): HOMING, over intake and the state",
      all(choose(True, st, "homing", None, im) == "HOMING"
          for st in RESTING for im in ("stopped", "intake")))
check("L2 intaking or L1 unjamming: INTAKE, over the state",
      all(choose(True, st, act, None, im) == "INTAKE"
          for st in RESTING for act in (None, "pose") for im in ("intake", "unjam")))
check("otherwise the state itself - also while a pose move runs",
      all(choose(True, st, act, None, "stopped") == st for st in RESTING for act in (None, "pose")))
names = set(choose(e, st, act, f, im) for e in (True, False) for st in RESTING + ("HANDOFF",)
            for act in (None, "homing", "scoring", "handoff", "pose") for f in (None, "x")
            for im in ("stopped", "intake", "unjam", "pickup_reverse"))
missing = sorted(n for n in names if n != DISABLED and n not in constants.STATUS_LEDS)
check("every pattern choose() can return has an entry in STATUS_LEDS%s"
      % (" - MISSING %s" % missing if missing else ""), not missing)
check("check_fractions() accepts the shipped table", constants.check_fractions() == [])
bad = dict(constants.STATUS_LEDS); bad["EMPTY"] = ((0, 0, 300), 0); bad["L1"] = ((0, 0, 0), -1)
with patched(STATUS_LEDS=bad):
    w = constants.check_fractions()
    check("...and flags a colour past 255 and a negative blink rate", len(w) == 2)

# ================================================================ drawing
print("\n== drawing: blinks and the rainbow ==")
for hz in (4, 10, 20):
    period = 1000 // hz
    on = [t for t in range(period) if lit(hz, t)]
    check("%d Hz: ON for the first half of every %d ms period, OFF for the second" % (hz, period),
          on == list(range(period // 2)) and lit(hz, 5 * period) and not lit(hz, 5 * period + period // 2))
check("0 Hz is solid", all(lit(0, t) for t in range(0, 3000, 7)))
P = 6000
cols = [wheel(t, P) for t in range(0, P, 10)]
check("the rainbow: always fully saturated - one channel at 255, one at 0",
      all(max(c) == 255 and min(c) == 0 for c in cols))
check("...passes red, yellow, green, cyan, blue and magenta once per STATUS_RAINBOW_MS",
      all(any(c == want for c in cols) for want in ((255, 0, 0), (255, 255, 0), (0, 255, 0),
                                                    (0, 255, 255), (0, 0, 255), (255, 0, 255)))
      and wheel(0, P) == wheel(P, P) == (255, 0, 0))
check("...and scrolls smoothly: 10 ms apart, no channel jumps by more than 3",
      all(max(abs(a - b) for a, b in zip(x, y)) <= 3 for x, y in zip(cols, cols[1:] + cols[:1])))
p = pattern("EMPTY")
check("a solid pattern draws its colour", color_at(p, 123) == tuple(constants.STATUS_LEDS["EMPTY"][0]))
h = pattern("HANDOFF")
check("a 10 Hz pattern: colour, then off 50 ms later",
      color_at(h, 0) == (255, 0, 0) and color_at(h, 50) == (0, 0, 0) and color_at(h, 100) == (255, 0, 0))
with patched(STATUS_LED_BRIGHTNESS=0.5):
    check("STATUS_LED_BRIGHTNESS scales every colour (0.5)", color_at(pattern("EMPTY"), 0) == (0, 0, 127)
          and max(color_at(pattern(DISABLED), 0)) == 127)
check("the DISABLED pattern is the rainbow, at STATUS_RAINBOW_MS",
      pattern(DISABLED)["rainbow_ms"] == constants.STATUS_RAINBOW_MS
      and color_at(pattern(DISABLED), 0) == (255, 0, 0))

# ============================================================== the driver
print("\n== the RGB LED driver ==")
led = RGBLed({"r": 12, "g": 13, "b": 9}, {"r": 1000, "g": 1000, "b": 20000}, active_low=True)
pw = led._pwm
check("constructed already OFF (common anode: duty 65535) - no leg ever flashes on at boot",
      all(x._duty == 65535 and x.writes == [] for x in pw))
check("each leg at its own frequency (LED 1's blue at the gripper slice's 20 kHz)",
      [x._freq for x in pw] == [1000, 1000, 20000])
led.show((255, 100, 0))
check("active low: 255 -> duty 0 (full), 100 -> 39%% on, 0 -> 65535 (off)",
      [x._duty for x in pw] == [0, 65535 - 100 * 257, 65535])
n = sum(len(x.writes) for x in pw)
led.show((255, 100, 0)); led.show([255, 100, 0])
check("the same colour again writes nothing", sum(len(x.writes) for x in pw) == n)
led.show((255, 0, 0))
check("a change writes only the legs that changed", sum(len(x.writes) for x in pw) == n + 1)
cathode = RGBLed({"r": 1, "g": 2, "b": 4}, {"r": 1000, "g": 1000, "b": 1000}, active_low=False)
cathode.show((255, 0, 128))
check("active_low=False drives the duty straight", [x._duty for x in cathode._pwm] == [65535, 0, 128 * 257])

lights = StatusLights()
check("StatusLights builds both LEDs from constants: RGB1_PINS / RGB2_PINS",
      len(lights.leds) == 2 and lights.error is None
      and [x.pin.n for x in lights.leds[0]._pwm] == [constants.RGB1_PINS[k] for k in "rgb"]
      and [x.pin.n for x in lights.leds[1]._pwm] == [constants.RGB2_PINS[k] for k in "rgb"])
check("...LED 1's blue at RGB1_BLUE_FREQ_HZ (the gripper's PWM_FREQ_HZ), everything else at RGB_PWM_FREQ_HZ",
      lights.leds[0]._pwm[2]._freq == constants.RGB1_BLUE_FREQ_HZ == constants.PWM_FREQ_HZ
      and all(x._freq == constants.RGB_PWM_FREQ_HZ for x in lights.leds[0]._pwm[:2] + lights.leds[1]._pwm))
check("...and starts on the DISABLED pattern, every leg off until the first draw",
      lights.name == DISABLED and all(x._duty == (65535 if constants.RGB_ACTIVE_LOW else 0)
                                      for led_ in lights.leds for x in led_._pwm))
lights.select("L3"); lights.update(10)
check("select + update: both LEDs show the same colour (the reds share one register anyway)",
      lights.leds[0].rgb == lights.leds[1].rgb == tuple(constants.STATUS_LEDS["L3"][0]))
tm = lights.telemetry()["status_led"]
check("telemetry carries the whole pattern - name, colour, blink, rainbow, brightness",
      tm["name"] == "L3" and tm["rgb"] == list(constants.STATUS_LEDS["L3"][0])
      and tm["hz"] == constants.STATUS_LEDS["L3"][1] and tm["rainbow_ms"] == 0 and "brightness" in tm)
import hal.rgb_led as rgb_module
_Pin = rgb_module.Pin
class _BadPin:
    def __init__(s, *a, **k): raise ValueError("pin in use")
rgb_module.Pin = _BadPin
try:
    tel = FakeTelemetry()
    broken = StatusLights(telemetry=tel); broken.select("EMPTY"); broken.update(0)
    check("an LED that cannot be built is logged, never fatal - the robot still boots",
          broken.leds == [] and broken.error and any(l == "ERROR" for l, _ in tel.logs))
except Exception as e:
    check("an LED that cannot be built is logged, never fatal - the robot still boots (%r)" % e, False)
finally:
    rgb_module.Pin = _Pin

# ===================================================== the Pico and the DS agree
print("\n== the driver station draws exactly what the robot draws ==")
diffs = 0
for brightness in (1.0, 0.37):
    with patched(STATUS_LED_BRIGHTNESS=brightness):
        for name in list(constants.STATUS_LEDS) + [DISABLED]:
            pat = pattern(name)
            for t in range(0, 13000, 7):
                if fb.color_at(pat, t) != color_at(pat, t): diffs += 1
check("every pattern, every 7 ms for 13 s, two brightnesses: pc color_at == pico color_at (%d differ)"
      % diffs, diffs == 0)

# =============================================================== feedback
print("\n== controller feedback ==")
class FakeController:
    def __init__(s): s.leds = []; s.rumbled = []; s.ok = True
    def set_led(s, rgb):
        rgb = tuple(rgb)
        if not s.leds or s.leds[-1] != rgb: s.leds.append(rgb)
        return s.ok
    def rumble(s, strength, ms): s.rumbled.append((strength, ms)); return s.ok

c = RobotClock()
c.update(50000, 1000); c.update(50100 - 30, 1100)        # second packet 30 ms late
check("robot clock: the least-delayed packet wins (a late one does not drag it back)",
      abs(c.now(1200) - 50200) <= 1)
c.update(500, 1300)
check("...a robot clock that went backwards (a reboot) starts over", c.now(1400) == 600)
c = RobotClock(); c.update(10000, 0)
for i in range(1, 61): c.update(10000 + i * 1000 - 5, i * 1000)   # robot 5 ms/min slower... each 5 ms late
check("...and follows a steadily later clock within a few ms (crystal drift)",
      abs(c.now(60000) - (10000 + 60000 - 5)) <= 2)

ctl = FakeController(); f = ControllerFeedback(ctl)
f.tick(0)
check("no telemetry yet: the lightbar shows the disabled rainbow (no robot = nothing enabled)",
      ctl.leds[-1] == fb.color_at(fb.DISABLED_PATTERN, 0))
handoff = pattern("HANDOFF")
f.on_telemetry({"t_ms": 20000, "status_led": handoff, "corals_accepted": 3}, 1000)
check("first telemetry: a robot that already took 3 corals - no rumble for those",
      ctl.rumbled == [])
f.tick(1000); a = ctl.leds[-1]; f.tick(1050); b = ctl.leds[-1]
check("HANDOFF mirrored on the robot's clock: red at robot t=20000, off at 20050",
      a == (255, 0, 0) and b == (0, 0, 0))
f.on_telemetry({"t_ms": 20100, "status_led": handoff, "corals_accepted": 4}, 1100)
check("corals_accepted goes up: ONE rumble, at rumble_strength for rumble_on_coral_ms (1000)",
      ctl.rumbled == [(1.0, 1000)] and f.rumbles == 1)
f.on_telemetry({"t_ms": 20200, "status_led": handoff, "corals_accepted": 4}, 1200)
check("...the same count again: nothing more", len(ctl.rumbled) == 1)
f.on_telemetry({"t_ms": 300, "status_led": handoff, "corals_accepted": 0}, 1300)
check("...the robot rebooted (count back to 0): no rumble, just a new baseline", len(ctl.rumbled) == 1)
f.on_telemetry({"t_ms": 400, "status_led": handoff, "corals_accepted": 2}, 1400)
check("...a lost packet cannot lose a rumble: 0 -> 2 still rumbles", len(ctl.rumbled) == 2)
f.on_telemetry({"t_ms": 500, "status_led": pattern(DISABLED), "corals_accepted": 2}, 1500)
f.tick(1500)
check("DISABLED mirrored: the rainbow, on the robot's clock (robot t=500)",
      ctl.leds[-1] == fb.color_at(pattern(DISABLED), 500))
f.on_telemetry({"t_ms": 600, "status_led": pattern("L4"), "corals_accepted": 2}, 1600)
f.tick(1600 + fb.STALE_MS + 20)
check("telemetry stale for STALE_MS: the robot's watchdog has disabled it - rainbow",
      ctl.leds[-1] == fb.color_at(pattern(DISABLED), 1600 + fb.STALE_MS + 20))
f.configure({"mirror_status_leds": False, "rumble_on_coral_ms": 0})
n_leds = len(ctl.leds)
f.on_telemetry({"t_ms": 700, "status_led": pattern("L4"), "corals_accepted": 3}, 1700); f.tick(1700)
check("bindings.json \"feedback\": mirroring off sends no colour; rumble 0 ms never rumbles",
      len(ctl.leds) == n_leds and len(ctl.rumbled) == 2)
f.configure({"rumble_on_coral_ms": 250, "rumble_strength": 0.4})
f.on_telemetry({"t_ms": 800, "status_led": pattern("L4"), "corals_accepted": 4}, 1800)
check("...and the length and strength come from there (250 ms at 0.4); missing keys default",
      ctl.rumbled[-1] == (0.4, 250) and f.settings["mirror_status_leds"] is True)
check("garbage telemetry (no t_ms, a string count) is ignored, not raised",
      f.on_telemetry({"corals_accepted": "x", "status_led": 5}, 1900) is None)

import json
cfg = json.load(open(os.path.join(ROOT, "pc/input/bindings.json")))
check("bindings.json carries the feedback settings (rumble 1000 ms by default)",
      cfg.get("feedback", {}).get("rumble_on_coral_ms") == 1000)

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f_ in fails: print("  -", f_)
sys.exit(1 if fails else 0)
