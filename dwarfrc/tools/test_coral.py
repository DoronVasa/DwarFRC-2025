"""Host-side tests for Phase 3 step 1: the RSL and onboard LED, the coral
path (intake + straightinator), the cradle drop detector, and the state
machine - unit tests first, then the whole robot driven through its real
control loop with control frames, exactly as the PC would."""
import sys, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs; mp_stubs.install()
from fakes import FakeMCPBus, FakeTelemetry, FakeClock

# One hand-moved clock for everything. Installed BEFORE any firmware module
# runs `from clock import now_ms`, so every module binds this one.
import clock
CLOCK = FakeClock(10000)
clock.now_ms = CLOCK

import constants
constants.LOG_TO_CONSOLE = False
from comms import protocol
from hal.mcp23017 import MCP23017
from hal.signal_light import SignalLight, pattern
from subsystems.intake import Intake, fraction
from subsystems.cradle import Cradle, DropDetector
from command_based.scheduler import Scheduler
from state_machine import RobotStateMachine, STATES, EMPTY, HANDOFF

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)
def near(a, b, tol=1e-6): return abs(a - b) < tol


class patched:
    """Temporarily change constants - proves a behaviour really comes from
    the number in constants.py rather than from a copy of it."""
    def __init__(self, **values): self.values = values
    def __enter__(self):
        self.old = dict((k, getattr(constants, k)) for k in self.values)
        for k, v in self.values.items(): setattr(constants, k, v)
    def __exit__(self, *exc):
        for k, v in self.old.items(): setattr(constants, k, v)


class RecPin:
    """A pin that records what it shows; can be told to fail N writes."""
    def __init__(s, fail=0): s.v = None; s.writes = 0; s.fail = fail
    def value(s, v=None):
        if v is None: return s.v
        if s.fail:
            s.fail -= 1; raise OSError("cyw43 busy")
        s.v = v; s.writes += 1


class FakeSensor:
    def __init__(s, level=30000): s.level = level; s.broken = False
    def read(s):
        if s.broken: raise OSError("adc")
        return s.level


def runs(values):
    """[(value, length), ...] for consecutive equal values."""
    out = []
    for v in values:
        if out and out[-1][0] == v: out[-1][1] += 1
        else: out.append([v, 1])
    return [tuple(r) for r in out]

TICK = constants.CONTROL_LOOP_PERIOD_MS
P = constants.RSL_ON_MS + constants.RSL_OFF_MS

# ===================================================================== RSL
print("\n== RSL pattern ==")
check("disabled: solid on, at any time", all(pattern(False, t) for t in range(0, 5000, 7)))
check("enabled: dark the instant it is enabled (enabling is visible at once)",
      pattern(True, 0) is False)
check("enabled: OFF for RSL_OFF_MS, then ON for RSL_ON_MS, repeating",
      not pattern(True, constants.RSL_OFF_MS - 1) and pattern(True, constants.RSL_OFF_MS)
      and pattern(True, P - 1) and not pattern(True, P))
with patched(RSL_ON_MS=200, RSL_OFF_MS=300):
    check("the blink timing comes from constants (200 on / 300 off)",
          not pattern(True, 299) and pattern(True, 300)
          and pattern(True, 499) and not pattern(True, 500))

print("\n== RSL and onboard LED stay in lockstep ==")
rsl, led = RecPin(), RecPin()
light = SignalLight(rsl=rsl, onboard=led)
check("constructed solid: robot on and disabled", rsl.v == 1 and led.v == 1)
seen, lockstep, t = [], True, 0
for _ in range(int(3 * P / TICK)):
    light.update(True, t)
    seen.append(rsl.v)
    lockstep = lockstep and rsl.v == led.v and light.in_sync()
    t += TICK
check("over three blink periods, RSL and LED agree on every single tick", lockstep)
r = runs(seen)
check("blinks OFF %dms / ON %dms at 50Hz ticks (%s)" % (
          constants.RSL_OFF_MS, constants.RSL_ON_MS, r[:4]),
      r[0] == (0, constants.RSL_OFF_MS // TICK) and r[1] == (1, constants.RSL_ON_MS // TICK)
      and r[2] == (0, constants.RSL_OFF_MS // TICK))
check("pins are written only when the light changes, not every tick",
      rsl.writes == len(r) + 1 and led.writes == len(r) + 1)
light.update(False, t)
check("disable mid-blink: solid on the very same tick", rsl.v == 1 and led.v == 1)
light.update(True, t + 7000)
check("re-enable restarts the pattern: dark at once", rsl.v == 0 and led.v == 0)

rsl2, led2 = RecPin(), RecPin(fail=1)
light2 = SignalLight(rsl=rsl2, onboard=led2)
check("a failed onboard-LED write never holds the RSL back",
      rsl2.v == 1 and led2.v is None and not light2.in_sync())
light2.update(False, 20)
check("...and is retried next tick, so the two are back in sync", led2.v == 1 and light2.in_sync())
import hal.signal_light as signal_light_module
_RealPin = signal_light_module.Pin
class _NoLedPin(_RealPin):
    def __init__(s, n, *a, **k):
        if n == constants.ONBOARD_LED_PIN: raise ValueError("no such pin: LED")
        _RealPin.__init__(s, n, *a, **k)
signal_light_module.Pin = _NoLedPin
try:
    bare = SignalLight(); bare.update(True, 0)
    check("a board without the onboard LED still boots, and its RSL still works",
          bare._outputs[0]._pin.value() == 0 and len(bare._outputs) == 1)
except Exception as e:
    check("a board without the onboard LED still boots, and its RSL still works", False)
finally:
    signal_light_module.Pin = _RealPin
with patched(RSL_ACTIVE_LOW=True):
    rsl3, led3 = RecPin(), RecPin()
    SignalLight(rsl=rsl3, onboard=led3)
    check("RSL_ACTIVE_LOW inverts the RSL pin only (lit = pin LOW), not the LED",
          rsl3.v == 0 and led3.v == 1)

# ============================================================ intake (unit)
print("\n== intake + straightinator ==")
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
it = Intake(mcp); it.setup()
check("intake on MECH channel A: GP6 + MCP GPB0/GPB1",
      it.motors["intake"].wiring == {"pwm": "GP6", "in1": "MCP GPB0", "in2": "MCP GPB1"})
check("straightinator on MECH channel B: GP7 + MCP GPB2/GPB3",
      it.motors["straightinator"].wiring == {"pwm": "GP7", "in1": "MCP GPB2", "in2": "MCP GPB3"})
check("constructed stopped", it.mode == "stopped"
      and all(m.duty() == 0.0 for m in it.motors.values()))
it.take_in()
check("take_in: intake %.1f + straightinator %.1f, both forward" % (
          constants.INTAKE_SPEED, constants.STRAIGHTINATOR_SPEED),
      near(it.motors["intake"].duty(), constants.INTAKE_SPEED)
      and near(it.motors["straightinator"].duty(), constants.STRAIGHTINATOR_SPEED)
      and it.mode == "intake")
# Which IN pin goes high for "forward" depends on MECHANISM_INVERTED.
IN_F = 0 if constants.MECHANISM_INVERTED["intake"] else 1
ST_F = 0 if constants.MECHANISM_INVERTED["straightinator"] else 1
check("...forward on the expander, as MECHANISM_INVERTED says (GPB0/1 intake, GPB2/3 straightinator)",
      bus.pin(8) == IN_F and bus.pin(9) == 1 - IN_F
      and bus.pin(10) == ST_F and bus.pin(11) == 1 - ST_F)
it.push_out(0.3, 0.6, "unjam")
check("push_out: both backwards at the given magnitudes",
      near(it.motors["intake"].duty(), -0.3) and near(it.motors["straightinator"].duty(), -0.6)
      and bus.pin(8) == 1 - IN_F and bus.pin(9) == IN_F)
it.stop()
check("stop: both zero", all(m.duty() == 0.0 for m in it.motors.values()) and it.mode == "stopped")
with patched(INTAKE_SPEED=0.5):
    it.take_in()
    check("intake speed is read from constants each time", near(it.motors["intake"].duty(), 0.5))
it.stop()
flipped = dict(constants.MECHANISM_INVERTED)
flipped["intake"] = not flipped["intake"]
with patched(MECHANISM_INVERTED=flipped):
    bus2 = FakeMCPBus(); mcp2 = MCP23017(bus2); mcp2.init()
    inv = Intake(mcp2); inv.setup(); inv.take_in()
    check("flipping MECHANISM_INVERTED swaps the intake's IN pins, not the commanded sign",
          bus2.pin(8) == 1 - IN_F and bus2.pin(9) == IN_F and inv.motors["intake"].duty() > 0
          and bus2.pin(10) == ST_F)
check("fraction() clamps to 0..1", fraction(-0.4) == 0.0 and fraction(1.7) == 1.0
      and fraction(0.25) == 0.25)
check("check_fractions() is clean with the shipped values", constants.check_fractions() == [])
with patched(UNJAM_INTAKE_SPEED=-0.3):
    w = constants.check_fractions()
    check("...and reports a negative speed by name", len(w) == 1 and "UNJAM_INTAKE_SPEED" in w[0])
with patched(PICKUP_REVERSE_STRAIGHTINATOR_SPEED=1.5, CRADLE_DROP_FRACTION=0.0):
    check("...and a speed over 1, and a drop fraction that can never trigger",
          len(constants.check_fractions()) == 2)

# ========================================================== drop detector
print("\n== cradle drop detector ==")
# The detector and cradle tests run on a FIXED set of cradle values, not on
# whatever constants.py holds today, so tuning the cradle on the robot can
# never break them. The shipped values are checked by check_fractions() above.
CRADLE_PROFILE = dict(CRADLE_DROP_FRACTION=0.55, CRADLE_DROP_MS=100,
                      CRADLE_BASELINE_FALL_MS=5000, CRADLE_BASELINE_RISE_MS=250,
                      CRADLE_REARM_MS=300, CRADLE_MIN_AMBIENT=1500)
_cradle_profile = patched(**CRADLE_PROFILE); _cradle_profile.__enter__()
def feed(det, level, ms, t, step=TICK):
    """Feed a constant level for `ms`. Returns (t, [times it fired])."""
    fired, end = [], t + ms
    while t < end:
        t += step
        if det.update(level, t): fired.append(t)
    return t, fired

d = DropDetector(); t = 0
check("the first sample only seeds ambient - even a dark one never fires",
      d.update(500, t) is False and d.baseline == 500)
d = DropDetector(); t, f = feed(d, 30000, 3000, 0)
check("steady room light for 3s: no flag, ambient = room", f == [] and near(d.baseline, 30000, 1))
t0 = t
t, f = feed(d, 5000, 400, t)
check("a coral's shadow (-83%%) is flagged exactly CRADLE_DROP_MS after it starts (%s)" % f,
      f == [t0 + TICK + constants.CRADLE_DROP_MS])
t, f = feed(d, 5000, 20000, t)
check("a coral sitting there for 20s is ONE coral, not a stream of flags",
      f == [] and d.arrivals == 1)
t, f = feed(d, 30000, 1000, t)
t, f = feed(d, 5000, 400, t)
check("coral leaves, light returns, next coral: flagged again", len(f) == 1 and d.arrivals == 2)

d = DropDetector(); t, _ = feed(d, 30000, 3000, 0)
t, f1 = feed(d, 5000, 60, t); t, f2 = feed(d, 30000, 1000, t)
check("a 60ms flicker (shorter than CRADLE_DROP_MS) is ignored", f1 == [] and f2 == [])
t, f = feed(d, 18000, 3000, t)
check("a shallow 40%% dip (CRADLE_DROP_FRACTION is %.0f%%) is ignored, however long"
      % (100 * constants.CRADLE_DROP_FRACTION), f == [])

d = DropDetector(); t, _ = feed(d, 30000, 3000, 0); fired = []
for i in range(3000):                       # 30000 -> 10000 over 60s
    t += TICK
    if d.update(30000 - 20000 * i / 3000.0, t): fired.append(t)
check("the room dimming by 67%% over a minute is tracked, never flagged", fired == [])

d = DropDetector(); t, _ = feed(d, 30000, 3000, 0)
t, f = feed(d, 5000, 400, t); t, f1 = feed(d, 30000, 200, t); t, f2 = feed(d, 5000, 400, t)
check("a coral wiggling (light back for less than CRADLE_REARM_MS) stays one coral",
      len(f) == 1 and f1 == [] and f2 == [] and d.arrivals == 1)

d = DropDetector(); t, _ = feed(d, 1000, 3000, 0); t, f = feed(d, 100, 1000, t)
check("a room too dark to cast a shadow (< CRADLE_MIN_AMBIENT) never flags, and says so",
      f == [] and d.dark is True)

with patched(CRADLE_DROP_FRACTION=0.3):
    d = DropDetector(); t, _ = feed(d, 30000, 3000, 0); t, f = feed(d, 18000, 400, t)
    check("CRADLE_DROP_FRACTION is the 'how much': at 0.3 the 40%% dip is a coral", len(f) == 1)
with patched(CRADLE_DROP_MS=300):
    d = DropDetector(); t, _ = feed(d, 30000, 3000, 0)
    t, f1 = feed(d, 5000, 200, t); t, _ = feed(d, 30000, 1000, t); t, f2 = feed(d, 5000, 400, t)
    check("CRADLE_DROP_MS is the 'how long': at 300ms a 200ms dip is not, 400ms is",
          f1 == [] and len(f2) == 1)

print("\n== cradle subsystem ==")
s = FakeSensor(30000); c = Cradle(sensor=s)
for _ in range(100): CLOCK.advance(TICK); c.periodic()
s.level = 5000
flags = []
for _ in range(20): CLOCK.advance(TICK); c.periodic(); flags.append(c.take_arrival())
check("take_arrival() is True exactly once per coral", flags.count(True) == 1)
tm = c.telemetry()
check("telemetry: raw, ambient, drop line, drop, flag, dark, count",
      set(("cradle_raw", "cradle_ambient", "cradle_line", "cradle_drop", "cradle_flag",
           "cradle_dark", "cradle_count")) <= set(tm) and tm["cradle_flag"] is True
      and tm["cradle_line"] == int(c.detector.baseline * (1 - constants.CRADLE_DROP_FRACTION)))
s.broken = True; CLOCK.advance(TICK); c.periodic()
check("a failed ADC read is counted, not raised", c.read_errors == 1)
check("the cradle has no outputs: stop() is a harmless no-op", c.stop() is None)
_cradle_profile.__exit__(None, None, None)

# ===================================================== state machine (unit)
print("\n== state machine ==")
check("seven states: the six proposed plus HANDOFF",
      STATES == ("EMPTY", "HANDOFF", "CORAL_IN_GRIPPER", "L1", "L2", "L3", "L4"))
sched = Scheduler(); sched.set_enabled(True); tel = FakeTelemetry()
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
it = Intake(mcp); it.setup(); sched.register_subsystem(it)
sm = RobotStateMachine(sched, it, telemetry=tel)
check("starts EMPTY, and L2 may intake", sm.state == EMPTY and sm.can_intake())
sm.coral_detected()
check("a flagged coral: EMPTY -> HANDOFF, pickup reverse scheduled, L2 locked out",
      sm.state == HANDOFF and sched.is_scheduled(sm.pickup_reverse) and not sm.can_intake())
check("...and the transition is logged", any("EMPTY -> HANDOFF" in m for _, m in tel.logs))
for _ in range(60): CLOCK.advance(TICK); sched.run()
check("the reverse finishes on its own", not sched.is_scheduled(sm.pickup_reverse))
sm.coral_detected()
check("a flag while not EMPTY: stays HANDOFF, warns about a second coral",
      sm.state == HANDOFF and any(l == "WARN" and "second" in m for l, m in tel.logs))
check("...and still reverses - 'whenever the cradle detects a coral'",
      sched.is_scheduled(sm.pickup_reverse))
sm.reset()
check("reset: back to EMPTY and the reverse cancelled",
      sm.state == EMPTY and not sched.is_scheduled(sm.pickup_reverse))

# ================================================== the whole robot, live
print("\n== the whole robot: L2, L1, D-pad left, cradle, failsafe ==")
import robot_container
robot_container.I2C = lambda *a, **k: FakeMCPBus()
import main
robot = main.Robot()
robot.setup()
rc = robot.container
sensor = FakeSensor(30000)
rc.cradle.sensor = sensor
lights = robot.signal_light._outputs
SEQ = [0]; HELD = [set()]

def tick(enabled=True, held=(), light=None, send=True, n=1):
    """One 20ms control tick: the PC's frame arrives, then main's loop runs."""
    for _ in range(n):
        CLOCK.advance(TICK)
        if light is not None:
            sensor.level = light
        if send:
            h, prev = set(held), HELD[0]
            SEQ[0] += 1
            frame = protocol.validate_control({
                "type": "control", "seq": SEQ[0], "enabled": enabled,
                "drive": {"vx": 0, "vy": 0, "omega": 0},
                "actions_held": sorted(h), "actions_pressed": sorted(h - prev),
                "actions_released": sorted(prev - h)})
            robot.state.apply(frame, CLOCK(), ("pc", 5801))
            HELD[0] = h
        robot.control_tick()

def duties():
    return (round(rc.intake.motors["intake"].duty(), 3),
            round(rc.intake.motors["straightinator"].duty(), 3))
INTAKE = (constants.INTAKE_SPEED, constants.STRAIGHTINATOR_SPEED)
REVERSE = (-constants.PICKUP_REVERSE_INTAKE_SPEED, -constants.PICKUP_REVERSE_STRAIGHTINATOR_SPEED)
UNJAM = (-constants.UNJAM_INTAKE_SPEED, -constants.UNJAM_STRAIGHTINATOR_SPEED)
STOP = (0.0, 0.0)
L2, L1, RESET = "intake_coral", "unjam_coral", "reset_state"

def until(cond, limit=200, **kw):
    for i in range(limit):
        tick(**kw)
        if cond(): return i + 1
    return None

def settle():
    """Back to a known start: EMPTY, nothing held, cradle clear and re-armed."""
    rc.state_machine.reset()
    tick(held=(), light=30000, n=60)

# --- RSL from the effective state ---
check("RSL + LED solid from boot, before the PC is ever heard",
      lights[0]._pin.value() == 1 and lights[1]._pin.value() == 1)
tick(enabled=False, n=5)
check("PC connected but DISABLED: still solid", lights[0]._pin.value() == 1 and robot.enabled is False)
tick(enabled=True)
check("enabled: both go dark on the same tick the robot enables",
      robot.enabled and lights[0]._pin.value() == 0 and lights[1]._pin.value() == 0)
seen, lockstep = [], True
for _ in range(int(2 * P / TICK)):
    tick(enabled=True)
    seen.append(lights[0]._pin.value())
    lockstep = lockstep and lights[0]._pin.value() == lights[1]._pin.value()
check("blinking through the real control loop, RSL and onboard LED in lockstep",
      lockstep and 0 in seen and 1 in seen)
stale_ticks = until(lambda: robot.failsafe, send=False)
check("the PC goes silent while asking for ENABLED: the failsafe trips (%s ticks)" % stale_ticks,
      robot.failsafe and robot.state.enabled is True and robot.enabled is False)
check("...and the RSL goes solid on that same tick - it follows the failsafe, not the PC",
      lights[0]._pin.value() == 1 and lights[1]._pin.value() == 1)
tick(enabled=True)
check("link back: enabled and blinking again, starting dark", robot.enabled
      and lights[0]._pin.value() == 0)

# --- L2 intake ---
settle()
tick(held={L2})
check("L2 held: intake + straightinator forward at the INTAKE speeds %s" % (duties(),),
      duties() == INTAKE and rc.intake.mode == "intake")
tick(held=())
check("L2 released: both stop", duties() == STOP)

# --- coral arrives while L2 is held ---
settle()
tick(held={L2})
n = until(lambda: rc.state_machine.state == HANDOFF, held={L2}, light=5000)
check("coral shadow with L2 held: state EMPTY -> HANDOFF (%s ticks)" % n,
      rc.state_machine.state == HANDOFF)
check("...and the pickup reverse overrides L2 at once: intake %.1f / straightinator %.1f backwards %s"
      % (constants.PICKUP_REVERSE_INTAKE_SPEED, constants.PICKUP_REVERSE_STRAIGHTINATOR_SPEED, duties()),
      duties() == REVERSE and rc.intake.mode == "pickup_reverse")
started = rc.state_machine.pickup_reverse._start
# It ends on the first 20ms tick at or past PICKUP_REVERSE_MS.
end_ticks = -(-constants.PICKUP_REVERSE_MS // TICK)
tick(held={L2}, n=end_ticks - 1 - (CLOCK() - started) // TICK)
check("still reversing just before PICKUP_REVERSE_MS, L2 still held", duties() == REVERSE)
tick(held={L2})
check("reverse ends on the first tick at or past PICKUP_REVERSE_MS", duties() == STOP
      and CLOCK() - started == end_ticks * TICK)
tick(held={L2}, n=50)
check("L2 still held after the reverse: intake does NOT resume", duties() == STOP)
tick(held=()); tick(held={L2}, n=5)
check("a fresh L2 press while in HANDOFF is ignored (one coral at a time)",
      duties() == STOP and rc.state_machine.state == HANDOFF)

# --- D-pad left ---
tick(held={L2, RESET}); tick(held={L2})
check("D-pad left: back to EMPTY", rc.state_machine.state == EMPTY)
check("...L2 held across the reset does not start on its own", duties() == STOP)
tick(held=(), light=30000, n=30); tick(held={L2})
check("...press L2 again: intaking", duties() == INTAKE)
tick(held=())

# --- L2 pressed during the reverse ---
settle()
until(lambda: rc.state_machine.state == HANDOFF, light=5000)
check("coral pushed in by hand (no L2): still flagged, still reversed", duties() == REVERSE)
tick(held={L2}, n=10)
check("L2 pressed DURING the reverse cannot cut it short", duties() == REVERSE)
tick(held={L2}, n=60)
check("...and gets nothing after it either (not EMPTY)", duties() == STOP)
tick(held=())

# --- D-pad left mid-reverse ---
settle()
until(lambda: rc.state_machine.state == HANDOFF, light=5000)
tick(n=5)
tick(held={RESET})
check("D-pad left mid-reverse: reverse cancelled at once, EMPTY",
      duties() == STOP and rc.state_machine.state == EMPTY)
tick(held=())

# --- L1 unjam ---
settle()
rc.state_machine.coral_detected()       # put the robot in HANDOFF
tick(n=60)                              # let that reverse finish
tick(held={L1})
check("L1 held: unjam backwards at the UNJAM speeds, even in HANDOFF %s" % (duties(),),
      duties() == UNJAM and rc.intake.mode == "unjam")
tick(held=())
check("L1 released: stops", duties() == STOP)

settle()
tick(held={L2}); tick(held={L2, L1})
check("L1 beats L2: pressing L1 while intaking switches to unjam", duties() == UNJAM)
tick(held={L2})
check("...releasing L1 stops; the L2 that was interrupted needs a fresh press", duties() == STOP)
tick(held=())
tick(held={L1}); tick(held={L1, L2}, n=5)
check("L2 pressed while L1 is unjamming cannot take over", duties() == UNJAM)
tick(held={L2}, n=2)   # bindings are polled in order, so one tick (20ms) late
check("...L1 released with L2 still held: L2 gets its turn", duties() == INTAKE)
tick(held=())

settle()
until(lambda: rc.state_machine.state == HANDOFF, light=5000)
tick(held={L1}, n=5)
check("L1 pressed during the pickup reverse waits for it", duties() == REVERSE)
tick(held={L1}, n=50)
check("...then takes over while still held", duties() == UNJAM)
tick(held=())

# --- disabled ---
settle()
tick(enabled=False, light=5000, n=30)
check("a coral flag while DISABLED is ignored: still EMPTY",
      rc.state_machine.state == EMPTY and rc.cradle.detector.arrivals > 0)
check("...and logged, so a hand test while disabled still shows the sensor works",
      any("while disabled" in entry["msg"] for entry in robot.telemetry._queue))
tick(enabled=True, n=10)
check("...and it does not fire late on enable", rc.state_machine.state == EMPTY)
settle()
until(lambda: rc.state_machine.state == HANDOFF, light=5000)
tick(enabled=False)
check("disable mid-reverse: motors stop at once", duties() == STOP)
check("...but the state survives: the coral did not go anywhere", rc.state_machine.state == HANDOFF)
tick(enabled=False, held={RESET}); tick(enabled=False)
check("D-pad left works while DISABLED", rc.state_machine.state == EMPTY)

with patched(PICKUP_REVERSE_MS=500):
    settle()
    until(lambda: rc.state_machine.state == HANDOFF, light=5000)
    started = rc.state_machine.pickup_reverse._start
    until(lambda: duties() == STOP)
    check("PICKUP_REVERSE_MS is the reverse length (500ms when set to 500)",
          CLOCK() - started == 500)

tm = {}
for provider in robot.telemetry.providers: tm.update(provider())
check("telemetry carries robot_state, intake_mode, intake_duty and the cradle",
      set(("robot_state", "intake_mode", "intake_duty", "cradle_raw", "cradle_line",
           "cradle_flag")) <= set(tm))

# ===================================================== the PC's bindings
print("\n== driver station bindings ==")
sys.path.insert(0, os.path.join(ROOT, "pc"))
from input.bindings import Bindings
class Snap:
    def __init__(s, buttons): s.axes, s.buttons = {}, buttons
# Which physical button does what is the driver's choice (bindings.json),
# so read it from there rather than hard-coding it here.
import json
ACTIONS = json.load(open(os.path.join(ROOT, "pc/input/bindings.json")))["actions"]
BUTTON_FOR = dict((action, button) for button, action in ACTIONS.items())
for action in (L2, L1, RESET):
    button = BUTTON_FOR.get(action)
    b = Bindings(os.path.join(ROOT, "pc/input/bindings.json"))
    held, pressed, _ = b.actions_from(Snap({button: True}) if button else Snap({}))
    check("%s -> %s" % (button, action), held == [action] and pressed == [action])
check("the Pico binds all three", all(a in rc._bindings for a in (L2, L1, RESET)))
check("L2 and L1 are HELD bindings, D-pad left a PRESS",
      rc._bindings[L2][0] == "held" and rc._bindings[L1][0] == "held"
      and rc._bindings[RESET][0] == "pressed")

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
