"""Host-side tests for Phase 3 step 2: the scoring end - elevator, arm,
gripper, routines, and the state machine's scoring transitions.

Unit tests first. Then the whole robot, driven through its real control
loop with control frames exactly as the PC sends them, against a simulated
elevator: the two servo pulses move a carriage between hard stops, the
carriage turns the real quadrature decoder's pins, and a stalled servo
draws current through a fake INA226 chip that the real driver reads. So
homing, the safety latch and every routine run end to end - firmware
logic, decoder and driver included - without a robot."""
import sys, os, math, json
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs; mp_stubs.install()
from fakes import FakeMCPBus, FakeTelemetry, FakeClock, FakeINA226, FakeBus

# One hand-moved clock for everything. Installed BEFORE any firmware module
# runs `from clock import now_ms`, so every module binds this one.
import clock
CLOCK = FakeClock(10000)
clock.now_ms = CLOCK

import constants
constants.LOG_TO_CONSOLE = False
from machine import Pin
from comms import protocol
from command_based.subsystem import Subsystem
from hal.motor import Motor
from hal.mcp23017 import MCP23017
from hal.quadrature import QuadratureEncoder
from hal.servo import ContinuousServo, PositionalServo
from hal.ina226 import INA226
from subsystems.elevator import Elevator, SpikeDetector
from subsystems.arm import Arm
from subsystems.gripper import Gripper
from subsystems.intake import Intake
from commands.routine import Pose, Routine, RoutineCommand, Step, check_routines
import routines
from state_machine import EMPTY, HANDOFF, CORAL_IN_GRIPPER, L1, L2, L3, L4

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)
def near(a, b, tol=1e-6): return a is not None and abs(a - b) < tol


class patch_attrs:
    """Temporarily change module attributes - proves a behaviour really
    comes from the tuning value rather than from a copy of it."""
    def __init__(self, module, **values): self.module = module; self.values = values
    def __enter__(self):
        self.old = dict((k, getattr(self.module, k)) for k in self.values)
        for k, v in self.values.items(): setattr(self.module, k, v)
    def __exit__(self, *exc):
        for k, v in self.old.items(): setattr(self.module, k, v)
def patched(**values): return patch_attrs(constants, **values)

# ===================================================== the test profile
# The shipped tuning (constants.py, routines.py) is the human's to change at
# any time, so every behaviour test below runs on a FIXED profile - the
# spec's starting values - and cannot break when a number is tuned. The
# shipped values are checked twice instead: valid, here, and played through
# the simulator at the very end ("the shipped tuning").
from commands.routine import HOME
print("\n== the shipped tuning is valid ==")
w = check_routines(routines.POSES, routines.HANDOFF, routines.SCORE)
check("the shipped poses and routines pass check_routines%s" % (": %s" % w if w else ""), w == [])
w = constants.check_fractions()
check("the shipped constants pass check_fractions%s" % (": %s" % w if w else ""), w == [])
PROFILE = dict(
    ELEVATOR_MAX_COUNTS=60, ELEVATOR_TOLERANCE_COUNTS=1, ELEVATOR_PROP_BAND_COUNTS=4,
    ELEVATOR_MIN_DRIVE=0.3, ELEVATOR_MOVE_TIMEOUT_MS=8000,
    HOMING_SPEED=0.75, HOMING_ARM_ANGLE=30, HOMING_ARM_ANGLE_WITH_CORAL=50,
    HOMING_CURRENT_A=0.7, HOMING_CURRENT_MS=80, HOMING_TIMEOUT_MS=10000,
    SAFETY_CURRENT_A=0.75, SAFETY_CURRENT_MS=200,
    INA226_SHUNT_OHMS=0.1, INA226_RETRY_MS=500, INA226_STALE_MS=100,
    ARM_MIN_US=544, ARM_MAX_US=2400, ARM_MIN_ANGLE=0, ARM_MAX_ANGLE=180,
    ARM_MAX_DEG_PER_S=600, ARM_SETTLE_MS=150,
    GRIPPER_HOLD_SPEED=0.0, GRIPPER_EJECT_SPEED=1.0, GRIPPER_FORWARD_SPEED=1.0,
    HANDOFF_DELAY_MS=300,
    GAME_PRELOAD_STATE="HANDOFF",
    PICKUP_REVERSE_MS=250, CRADLE_DROP_FRACTION=0.5, CRADLE_DROP_MS=100,
    CRADLE_REARM_MS=300, CRADLE_MIN_AMBIENT=1500,
    CRADLE_BASELINE_FALL_MS=5000, CRADLE_BASELINE_RISE_MS=250,
)
SHIPPED_CONSTANTS = dict((k, getattr(constants, k)) for k in PROFILE)
SHIPPED_ROUTINES = dict((k, getattr(routines, k)) for k in (
    "POSES", "HANDOFF", "SCORE", "POSE_ELEVATOR_SPEED", "POSE_ARM_SPEED"))
for k, v in PROFILE.items(): setattr(constants, k, v)
routines.POSES = {
    "EMPTY": Pose(elevator=0, arm=30), "CORAL_IN_GRIPPER": Pose(elevator=0, arm=50),
    "L1": Pose(elevator=10, arm=80), "L2": Pose(elevator=20, arm=90),
    "L3": Pose(elevator=34, arm=100), "L4": Pose(elevator=48, arm=110)}
routines.HANDOFF = Routine("handoff", [
    Step(elevator=10, elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.0),
    Step(elevator=0,  elevator_speed=0.5, arm=0, arm_speed=1.0, gripper=1.0),
    Step(elevator=5,  elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.3)])
routines.SCORE = dict((lvl, Routine("score " + lvl, [Step(gripper=-1.0, time_ms=600)]))
                      for lvl in ("L1", "L2", "L3", "L4"))
routines.POSE_ELEVATOR_SPEED = routines.POSE_ARM_SPEED = 1.0

TICK = constants.CONTROL_LOOP_PERIOD_MS
STOP_US = constants.ELEVATOR_SERVO_STOP_US
def ticks_for(ms): return -(-ms // TICK)       # whole ticks covering ms
def expect(speed):
    """The two elevator servo pulses for an elevator speed (+ = up)."""
    out = []
    for side in ("left", "right"):
        s = -speed if constants.ELEVATOR_SERVO_INVERTED[side] else speed
        out.append(int(STOP_US[side] + s * constants.ELEVATOR_SERVO_RANGE_US))
    return tuple(out)

# ================================================================ encoder
print("\n== quadrature encoder ==")
GRAY = (0, 1, 3, 2)              # (A << 1) | B, walked forward

class Wheel:
    """Turns an encoder's two stub pins the way the scroll wheel does: one
    pin changes per edge, and each change fires that pin's interrupt."""
    def __init__(s, enc):
        s.a, s.b = enc._a, enc._b
        s.i = GRAY.index((s.a.value() << 1) | s.b.value())
    def turn(s, n):
        for _ in range(abs(n)):
            s.i = (s.i + (1 if n > 0 else -1)) % 4
            for pin, level in ((s.a, GRAY[s.i] >> 1), (s.b, GRAY[s.i] & 1)):
                if pin.value() != level:
                    pin.value(level); pin.handler(pin)
    def miss(s):
        """Both pins change before the interrupt runs: a missed edge."""
        s.i = (s.i + 2) % 4
        s.a.value(GRAY[s.i] >> 1); s.b.value(GRAY[s.i] & 1)
        s.a.handler(s.a)

enc = QuadratureEncoder(18, 20)
w = Wheel(enc)
check("A and B: pulled-up inputs, each with a HARD interrupt on both edges",
      all(p.mode == Pin.IN and p.pull == Pin.PULL_UP and p.hard is True
          and p.trigger == Pin.IRQ_RISING | Pin.IRQ_FALLING for p in (enc._a, enc._b)))
check("starts at 0", enc.count() == 0 and enc.skipped() == 0)
w.turn(24)
check("24 transitions forward count +24 - every valid transition, as on the bench",
      enc.count() == 24)
w.turn(-10)
check("10 back: 14", enc.count() == 14)
for _ in range(50): w.turn(1); w.turn(-1)
check("jitter on one edge (50 x forward/back) nets exactly zero", enc.count() == 14)
w.miss()
check("a two-state jump (a missed edge) counts nothing, and is reported",
      enc.count() == 14 and enc.skipped() == 1)
w.turn(5)
check("...and the decoder is back in step straight after it", enc.count() == 19)
enc._a.handler(enc._a)
check("an interrupt with no change (a bounce that settled) counts nothing",
      enc.count() == 19 and enc.skipped() == 1)
inv = QuadratureEncoder(18, 20, inverted=True); Wheel(inv).turn(7)
check("inverted=True (ELEVATOR_ENCODER_INVERTED) flips the sign", inv.count() == -7)

# ================================================================= servos
print("\n== servos ==")
left = ContinuousServo("t_left", 14, 1500, 500)
check("continuous servo: 50 Hz, constructed AT its stop pulse - stopped means the stop pulse",
      left._pwm.freq() == 50 and left.pulse_us == 1500 and left._pwm.duty_ns() == 1500000)
seen = []
for v in (1.0, -0.5, 3.0): left.set(v); seen.append(left.pulse_us)
check("speed -> pulse: +1 = stop+range, -0.5 = stop-range/2, clamped (%s)" % seen,
      seen == [2000, 1250, 2000])
left.set(float("nan"))
check("a NaN speed is a stop", left.pulse_us == 1500)
right = ContinuousServo("t_right", 15, 1500, 500, inverted=True)
right.set(1.0)
check("the mirrored servo (inverted): +1 = stop-range", right.pulse_us == 1000)
trim = ContinuousServo("t_trim", 15, 1512, 500)
trim.set(0.5)
check("a trimmed stop pulse shifts the whole range (1512: +0.5 -> 1762)", trim.pulse_us == 1762)
left.set(0.7); right.set(-0.7)
Motor.stop_all()
check("Motor.stop_all() - disabled, failsafe, crash handler - sends every continuous servo to its stop pulse",
      left.pulse_us == 1500 and right.pulse_us == 1500 and trim.pulse_us == 1512
      and left.get() == 0.0)

arm_servo = PositionalServo(10, 544, 2400, 0, 180)
check("positional servo: sends NOTHING until its first command - the arm never jumps at boot",
      arm_servo._pwm is None and arm_servo.angle is None)
Motor.stop_all()
check("...and is not a Motor: stop_all() leaves it alone",
      arm_servo._pwm is None and arm_servo not in Motor.all())
seen = []
for angle in (0, 90, 180, -20, 200): arm_servo.write(angle); seen.append(arm_servo.pulse_us)
check("angle -> pulse as Arduino's Servo.write does (544-2400 us), clamped: %s" % seen,
      seen == [544, 1472, 2400, 544, 2400] and arm_servo._pwm.freq() == 50)

# ================================================================= INA226
print("\n== INA226 ==")
chip = FakeINA226(0.1)
ina = INA226(FakeBus({0x40: chip}))
check("unhealthy until init", not ina.healthy)
check("init: TI's manufacturer id checked, CONFIG 0x4327 written (avg 4, continuous)",
      ina.init() and ina.healthy and chip.config == 0x4327)
chip.current = 0.5; chip.bus_v = 7.62
check("current = shunt volts / INA226_SHUNT_OHMS (0.500 A), pack = VBUS (7.62 V)",
      ina.update() and near(ina.current_a, 0.5, 1e-4) and near(ina.bus_v, 7.62, 1e-3)
      and not ina.clipped)
chip.current = -0.3; chip.bus_v = 7.0
ina.update(read_bus=False)
check("signed current; read_bus=False leaves the pack voltage alone",
      near(ina.current_a, -0.3, 1e-4) and near(ina.bus_v, 7.62, 1e-3))
chip.current = 2.0; ina.update()
check("past full scale (81.92 mV): pinned at %.3f A and flagged clipped" % ina.current_a,
      ina.clipped and near(ina.current_a, 0.8192, 1e-3))
with patched(INA226_SHUNT_OHMS=0.05):
    chip.current = 0.25; ina.update()        # the fitted resistor is still 0.1
    check("the resistance comes from constants: the same shunt volts over 0.05 ohm read double",
          near(ina.current_a, 0.5, 1e-4))
chip.maker = 0x1234
other = INA226(FakeBus({0x40: chip}))
check("a chip that is not an INA226 is refused, and says why",
      not other.init() and "manufacturer" in other.error)
chip.maker = 0x5449
chip.dead = True
check("bus failure: update() returns False, never raises, marks itself unhealthy",
      ina.update() is False and not ina.healthy and ina.errors == 1)
before = chip.attempts
CLOCK.advance(constants.INA226_RETRY_MS - TICK); ina.update()
check("...and is NOT retried before INA226_RETRY_MS: a dead bus costs one timeout per retry",
      chip.attempts == before)
chip.dead = False
CLOCK.advance(TICK)
check("...retried once INA226_RETRY_MS has passed, and recovers", ina.update() and ina.healthy)
nobody = INA226(FakeBus({}))
check("nothing on the bus at all: init and update just return False",
      nobody.init() is False and nobody.update() is False)
check("telemetry: ina_ok, ina_clipped, ina_error",
      set(ina.telemetry()) == set(("ina_ok", "ina_clipped", "ina_error")))

# ========================================================= spike detector
print("\n== spike detector ==")
d = SpikeDetector()
seen = [d.update(0.8, t, 0.7, 80) for t in (0, 60, 79, 80)]
check("true once the value has stayed at/above the threshold for hold_ms", seen == [False, False, False, True])
d.reset()
seen = [d.update(v, t, 0.7, 80) for v, t in ((0.8, 0), (0.5, 40), (0.8, 60), (0.8, 139), (0.8, 140))]
check("a dip restarts the clock", seen == [False, False, False, False, True])
d.reset()
check("exactly AT the threshold counts; a missing reading (None) does not",
      d.update(0.7, 0, 0.7, 0) is True and d.update(None, 1, 0.7, 0) is False)

# ======================================================= elevator (unit)
print("\n== elevator ==")
class FakeEncoder:
    def __init__(s, c=0): s.c = c
    def count(s): return s.c
    def skipped(s): return 0

chip = FakeINA226(constants.INA226_SHUNT_OHMS)
ina = INA226(FakeBus({0x40: chip})); ina.init()
tel = FakeTelemetry(); fenc = FakeEncoder(7)
el = Elevator(ina, tel, encoder=fenc); el.setup()
def pulses_of(e): return tuple(s.pulse_us for s in e.servos)
def sense(current, ms):
    """`current` through the shunt for `ms`: one periodic() per tick."""
    for _ in range(ticks_for(ms)):
        chip.current = current; CLOCK.advance(TICK); el.periodic()

L_SERVO, R_SERVO = el.servos
check("two servos on GP%d / GP%d, mirrored as ELEVATOR_SERVO_INVERTED says"
      % (constants.ELEVATOR_SERVO_L_PIN, constants.ELEVATOR_SERVO_R_PIN),
      L_SERVO._pwm.pin.n == constants.ELEVATOR_SERVO_L_PIN
      and R_SERVO._pwm.pin.n == constants.ELEVATOR_SERVO_R_PIN
      and (L_SERVO.inverted, R_SERVO.inverted) == (constants.ELEVATOR_SERVO_INVERTED["left"],
                                                   constants.ELEVATOR_SERVO_INVERTED["right"]))
check("after setup: both at their stop pulse, idle, NOT homed",
      pulses_of(el) == expect(0) and el.mode == "idle" and not el.homed)
check("refuses to move before it is homed", el.go_to(20) is False and el.mode == "idle")
sense(0.9, 1000)
check("idle: even a big current (someone back-driving it) never trips", el.fault is None)
ok = el.start_homing()
check("start_homing: DOWN at HOMING_SPEED %s" % (pulses_of(el),),
      ok and el.mode == "homing" and pulses_of(el) == expect(-constants.HOMING_SPEED))
sense(0.3, 400)
check("homing: a free-running current is not the bottom", not el.contact)
sense(0.8, constants.HOMING_CURRENT_MS)
check("HOMING_CURRENT_A seen for just under HOMING_CURRENT_MS: not yet", not el.contact)
sense(0.8, TICK)
check("...still there HOMING_CURRENT_MS after it started: contact - the bottom stop", el.contact)
sense(0.8, 3 * constants.SAFETY_CURRENT_MS)
check("...and no fault however long it lasts: the safety latch does not run while homing",
      el.fault is None)
el.finish_homing()
check("finish_homing: this spot is count 0; homed; holding there with the servos at stop",
      el.homed and el.position() == 0 and el.offset == 7 and el.target == 0
      and el.mode == "position" and pulses_of(el) == expect(0))

el.go_to(20); seen = []
for pos in (0, 12, 17, 18, 19, 20, 21, 22, 30):
    fenc.c = 7 + pos; el.control(); seen.append(round(el.speed, 3))
check("closed loop to 20: full speed far off, ramping over ELEVATOR_PROP_BAND_COUNTS, "
      "stopped within ELEVATOR_TOLERANCE_COUNTS, reversing past it: %s" % seen,
      seen == [1.0, 1.0, 0.75, 0.5, 0.0, 0.0, 0.0, -0.5, -1.0])
fenc.c = 7 + 12; el.control()
check("...and the pulses carry it: %s" % (pulses_of(el),), pulses_of(el) == expect(1.0))
el.go_to(20, max_speed=0.5); seen = []
for pos in (0, 17, 18): fenc.c = 7 + pos; el.control(); seen.append(round(el.speed, 3))
check("a step's elevator_speed caps it (0.5) and ELEVATOR_MIN_DRIVE floors it: %s" % seen,
      seen == [0.5, 0.375, 0.3])
fenc.c = 7 + 19
check("at_target within ELEVATOR_TOLERANCE_COUNTS...", el.at_target())
fenc.c = 7 + 17
check("...and not outside it", not el.at_target())
el.go_to(999); a = el.target; el.go_to(-5); b = el.target
check("targets clamp to 0..ELEVATOR_MAX_COUNTS (%s, %s)" % (a, b),
      a == constants.ELEVATOR_MAX_COUNTS and b == 0)

el.go_to(20); fenc.c = 7 + 10; el.control()
sense(constants.SAFETY_CURRENT_A - 0.01, 2000)
check("moving, just under SAFETY_CURRENT_A for 2 s: no trip", el.fault is None)
sense(0.8, constants.SAFETY_CURRENT_MS); sense(0.3, TICK); sense(0.8, constants.SAFETY_CURRENT_MS)
check("two spikes each a tick short of SAFETY_CURRENT_MS, a dip between: no trip", el.fault is None)
n0 = len(tel.logs)
sense(0.8, TICK)
check("...held one tick longer - SAFETY_CURRENT_MS in all: TRIPPED (%s)" % el.fault,
      el.fault is not None and "current spike" in el.fault)
check("...servos at stop, idle, home forgotten",
      pulses_of(el) == expect(0) and el.mode == "idle" and not el.homed)
check("...logged once, as an ERROR that says to press home",
      [lvl for lvl, _ in tel.logs[n0:]] == ["ERROR"] and "press home" in tel.logs[-1][1])
first = el.fault
el.trip("something later"); sense(0.8, 1000)
check("the latch holds and keeps the FIRST reason (the root cause); no second log",
      el.fault == first and len(tel.logs) == n0 + 1)
refused = el.go_to(10); el.control()
check("faulted: go_to refused, control() drives nothing",
      refused is False and el.speed == 0.0 and pulses_of(el) == expect(0))
el.clear_fault()
check("clear_fault() (the home button's job): the fault goes, but it must re-home before it moves",
      el.fault is None and not el.homed and el.go_to(10) is False)

el.start_homing(); sense(0.8, constants.HOMING_CURRENT_MS + TICK); el.finish_homing(); el.go_to(30)
chip.dead = True
sense(0.3, constants.INA226_STALE_MS)
check("current sensor gone while moving: still running at INA226_STALE_MS", el.fault is None)
sense(0.3, TICK)
check("...faulted the tick after: no limit sensing means no moving (%s)" % el.fault,
      el.fault is not None and "sensor lost" in el.fault and pulses_of(el) == expect(0))
el.clear_fault(); el.stop()
sense(0.0, 1000)
check("idle with the sensor gone: no fault - nothing is moving", el.fault is None)
check("start_homing with no working sensor refuses - and faults: it could never find the bottom",
      el.start_homing() is False and el.fault is not None and "cannot home" in el.fault
      and pulses_of(el) == expect(0))
chip.dead = False; el.clear_fault()
sense(0.0, constants.INA226_RETRY_MS + TICK)
check("the sensor back: healthy again within INA226_RETRY_MS", ina.healthy)
el.start_homing(); sense(0.8, constants.HOMING_CURRENT_MS + TICK); el.finish_homing(); el.go_to(30)
with patched(SAFETY_CURRENT_A=0.5, SAFETY_CURRENT_MS=100):
    sense(0.55, 100 + TICK)
    check("SAFETY_CURRENT_A / SAFETY_CURRENT_MS are read from constants: 0.5 A for 100 ms trips",
          el.fault is not None)
tm = el.telemetry()
check("telemetry: elevator_pos / target / mode / homed / fault / current / speed / skipped",
      set(("elevator_pos", "elevator_target", "elevator_mode", "elevator_homed", "elevator_fault",
           "elevator_current", "elevator_speed", "elevator_skipped")) <= set(tm))

# ==================================================================== arm
print("\n== arm ==")
arm = Arm(); arm.setup()
arm.control(0)
check("never commanded: limp, nothing sent", arm.servo._pwm is None and arm.angle is None)
FULL = (int(1000.0 * (constants.ARM_MAX_ANGLE - constants.ARM_MIN_ANGLE) / constants.ARM_MAX_DEG_PER_S)
        + constants.ARM_SETTLE_MS)
arm.set_target(30); t = 1000; arm.control(t)
check("first command: straight to the target - where the arm IS is unknown",
      arm.angle == 30 and arm.servo.angle == 30)
while not arm.at_target(t) and t < 5000: t += TICK; arm.control(t)
check("...and given a full sweep plus ARM_SETTLE_MS (%d ms) to get there" % FULL,
      t - 1000 == ticks_for(FULL) * TICK)
arm.set_target(90, speed=0.5); t0, angles = t, []
while not arm.at_target(t) and t < 9000: t += TICK; arm.control(t); angles.append(arm.angle)
steps = [b - a for a, b in zip([30.0] + angles, angles)]
STEP = constants.ARM_MAX_DEG_PER_S * 0.5 * TICK / 1000.0
check("speed 0.5 walks at half ARM_MAX_DEG_PER_S - %.1f deg a tick, never more" % STEP,
      max(steps) <= STEP + 1e-9 and min(steps) >= 0 and 90.0 in angles)
t_reach = t0 + (angles.index(90.0) + 1) * TICK
check("...reaching 90 after 60 deg / %.0f deg/s, then 'arrived' ARM_SETTLE_MS later"
      % (constants.ARM_MAX_DEG_PER_S * 0.5),
      t_reach - t0 == ticks_for(int(60 * 1000 / (constants.ARM_MAX_DEG_PER_S * 0.5))) * TICK
      and t - t_reach == ticks_for(constants.ARM_SETTLE_MS) * TICK)
arm.set_target(400)
check("targets clamp to ARM_MIN/MAX_ANGLE", arm.target == constants.ARM_MAX_ANGLE)
arm.set_target(0, 1.0); t += TICK; arm.control(t); t += TICK; arm.control(t)
mid = arm.angle
arm.stop()
for _ in range(10): t += TICK; arm.control(t)
check("stop() mid-move holds where the command was: no further movement",
      arm.angle == mid and arm.target == mid and 0 < mid < 90)
arm.set_target(mid)
for _ in range(10): t += TICK; arm.control(t)
check("...and a move to exactly that angle still arrives (after ARM_SETTLE_MS)", arm.at_target(t))

# ================================================================ gripper
print("\n== gripper ==")
gbus = FakeMCPBus(); gmcp = MCP23017(gbus); gmcp.init()
grip = Gripper(gmcp); grip.setup()
G = constants.GRIPPER_DRIVER
check("on GRIPPER channel A: GP%d + MCP %s/%s" % (G["pwm_a"], G["ain1"], G["ain2"]),
      grip.motor.wiring == {"pwm": "GP%d" % G["pwm_a"], "in1": "MCP " + G["ain1"],
                            "in2": "MCP " + G["ain2"]})
seen = []
for v in (1.0, -0.6, 5, -5): grip.set(v); seen.append(round(grip.motor.duty(), 3))
grip.stop(); seen.append(grip.motor.duty())
check("signed: + in, - out, clamped to -1..1, stop = 0: %s" % seen,
      seen == [1.0, -0.6, 1.0, -1.0, 0.0])
G_IN = 0 if constants.MECHANISM_INVERTED["gripper"] else 1
grip.set(0.5)
check("+ (pull IN) on the expander as MECHANISM_INVERTED says (GPB4 / GPB5)",
      gbus.pin(12) == G_IN and gbus.pin(13) == 1 - G_IN)
grip.set(0.3); grip.set_override(-1.0)
a = grip.motor.duty(); grip.set(0.7); b = grip.motor.duty()
grip.set_override(None); c = grip.motor.duty()
check("an override wins over set() while it lasts (%s, %s), and lets go to the last set() (%s)"
      % (a, b, c), a == -1.0 and b == -1.0 and near(c, 0.7))
grip.set_override(-1.0); grip.stop()
check("stop() clears the override too", grip.override is None and grip.motor.duty() == 0.0)
grip.set(0.2)
grip.set_override(-1.0, "R1"); grip.set_override(0.8, "L3")
a = grip.motor.duty()
grip.set_override(-1.0, "R1")                      # R1 re-asserted on the next tick
b = grip.motor.duty()
grip.set_override(None, "L3"); c = grip.motor.duty()
grip.set_override(None, "R1"); d = grip.motor.duty()
check("two overrides: the one pressed last wins (%s), re-asserting the other does not jump it "
      "ahead (%s); letting go hands back to the other (%s), then to set() (%s)" % (a, b, c, d),
      near(a, 0.8) and near(b, 0.8) and c == -1.0 and near(d, 0.2))
grip.stop()

# ========================================================= routine player
print("\n== routine player ==")
class StubElevator(Subsystem):
    """Arrives when the test says so."""
    def __init__(s):
        Subsystem.__init__(s, "StubElevator")
        s.fault = None; s.target = None; s.cap = None; s.arrived = False; s.homed = True
        s.mode = "position"
    def go_to(s, target, max_speed=1.0):
        if not s.homed or s.fault: return False
        s.target, s.cap, s.arrived = target, max_speed, False; return True
    def control(s): pass
    def at_target(s): return s.arrived
    def trip(s, reason): s.fault = reason
    def start_homing(s): s.mode = "homing"; s.contact = False; return True
    def drive_homing(s): pass
    def finish_homing(s): s.mode = "position"; s.target = 0; s.arrived = True
    def stop(s): s.mode = "idle"

se = StubElevator(); sa = Arm(); sa.setup(); sg = Gripper()    # no motor: records speed
results = []
def note(cmd, result): results.append(result)
r = Routine("test", [Step(elevator=10, elevator_speed=0.6, arm=40, gripper=0.5),
                     Step(arm=60, arm_speed=0.5),
                     Step(gripper=-1.0, time_ms=200)])
cmd = RoutineCommand(r, se, sa, sg, on_done=note)
check("requires elevator, arm and gripper - not the intake, which no step uses",
      set(cmd.getRequirements()) == set((se, sa, sg)))
cmd.initialize()
check("step 1 starts everything it names at once: elevator 10 at 0.6, arm 40, gripper 0.5",
      se.target == 10 and se.cap == 0.6 and sa.target == 40 and sg.speed == 0.5
      and cmd.progress() == "test 1/3")
for _ in range(40): CLOCK.advance(TICK); cmd.execute()
check("...and waits for the elevator, though the arm arrived long ago", cmd.index == 0)
se.arrived = True; CLOCK.advance(TICK); cmd.execute()
check("both arrived: step 2. What it leaves out carries on (gripper 0.5, elevator held at 10)",
      cmd.index == 1 and sg.speed == 0.5 and se.target == 10 and sa.target == 60
      and sa.speed == 0.5 and cmd.progress() == "test 2/3")
n = 0
while cmd.index == 1 and n < 100: CLOCK.advance(TICK); cmd.execute(); n += 1
t2 = CLOCK()
check("step 2 names only the arm, so it ends when the arm arrives", cmd.index == 2 and sa.at_target())
while cmd.result is None and CLOCK() - t2 < 5000: CLOCK.advance(TICK); cmd.execute()
check("step 3 lasts its time_ms (200 ms) with the gripper reversed",
      CLOCK() - t2 == 200 and sg.speed == -1.0 and cmd.result == "done")
cmd.end(False)
check("done: on_done('done'), and the gripper keeps the routine's last word until the next command",
      results == ["done"] and sg.speed == -1.0)
cmd2 = RoutineCommand(r, se, sa, sg, on_done=note)
cmd2.initialize(); CLOCK.advance(TICK); cmd2.execute(); cmd2.end(True)
check("interrupted: on_done('interrupted'), and the gripper is stopped",
      results[-1] == "interrupted" and sg.speed == 0.0)
slow = RoutineCommand(Routine("slow", [Step(elevator=30)]), se, sa, sg, on_done=note)
slow.initialize(); start = CLOCK()
while slow.result is None and CLOCK() - start < 20000: CLOCK.advance(TICK); slow.execute()
check("a step that never arrives times out after ELEVATOR_MOVE_TIMEOUT_MS and FAULTS the elevator (%s)" % se.fault,
      slow.result == "fault" and se.fault is not None and "timed out" in se.fault
      and CLOCK() - start == constants.ELEVATOR_MOVE_TIMEOUT_MS + TICK)
se.fault = None
quick = RoutineCommand(Routine("quick", [Step(elevator=30, timeout_ms=500)]), se, sa, sg)
quick.initialize(); start = CLOCK()
while quick.result is None and CLOCK() - start < 20000: CLOCK.advance(TICK); quick.execute()
check("...or after the step's own timeout_ms (500)", quick.result == "fault" and CLOCK() - start == 520)
se.fault = None; se.homed = False
refused = RoutineCommand(r, se, sa, sg, on_done=note); refused.initialize()
check("an elevator step the elevator refuses (not homed, or faulted): 'fault' at once",
      refused.result == "fault")
se.homed = True
cut = RoutineCommand(r, se, sa, sg); cut.initialize()
se.fault = "jam"; CLOCK.advance(TICK); cut.execute()
check("the elevator faulting mid-routine ends it: 'fault'", cut.result == "fault")
se.fault = None
homer = RoutineCommand(Routine("h", [Step(elevator=HOME), Step(gripper=0.5, time_ms=100)]),
                       se, sa, sg, on_done=note)
homer.initialize()
CLOCK.advance(TICK); homer.execute(); waiting = homer.index == 0 and se.mode == "homing"
se.contact = True; CLOCK.advance(TICK); homer.execute()
check("a HOME step homes, and arrives only once the bottom is found",
      waiting and homer.index == 1 and se.mode == "position")
cut = RoutineCommand(Routine("h", [Step(elevator=HOME)]), se, sa, sg)
cut.initialize(); CLOCK.advance(TICK); cut.execute(); cut.end(True)
check("...and one cut short stops the elevator - never left driving down", se.mode == "idle")
se.mode = "position"
imcp = MCP23017(FakeMCPBus()); imcp.init()
intake = Intake(imcp); intake.setup()
spit = RoutineCommand(Routine("spit", [Step(intake=-0.5)]), se, sa, sg, intake)
check("a routine that drives the intake requires it too", intake in spit.getRequirements())
spit.initialize()
check("...intake -0.5, the straightinator left as it was (stopped)",
      near(intake.motors["intake"].duty(), -0.5) and intake.motors["straightinator"].duty() == 0.0)

# ============================================================ the checks
print("\n== pose and routine checks ==")
w = check_routines(routines.POSES, routines.HANDOFF, routines.SCORE)
check("the test profile's poses and routines are clean%s" % (": %s" % w if w else ""), w == [])
w = check_routines(routines.POSES, Routine("h", [Step(elevator=HOME, arm=10)]), routines.SCORE)
check("...a step may home (elevator=HOME)", w == [])
w = check_routines(dict(routines.POSES, L1=Pose(elevator=HOME, arm=10)), routines.HANDOFF,
                   routines.SCORE)
check("...but a pose may not - it is flagged, not a crash at boot",
      len(w) == 1 and "pose L1: elevator" in w[0])
poses = dict(routines.POSES); del poses["L2"]
poses["L4"] = Pose(elevator=constants.ELEVATOR_MAX_COUNTS + 5, arm=90)
poses["L1"] = Pose(elevator=10, arm=-10)
score = dict(routines.SCORE); del score["L3"]
bad = Routine("bad", [Step(elevator=-1, elevator_speed=1.5, arm=200, gripper=-2.0, time_ms=-5)])
w = check_routines(poses, bad, score)
check("...and catch a missing pose, a pose past the top, an arm past its limit, a missing "
      "scoring routine and every bad step field (%d warnings)" % len(w),
      all(any(s in x for x in w) for s in (
          "no pose for L2", "pose L4: elevator", "pose L1: arm", "no scoring routine for L3",
          "elevator -1", "elevator_speed 1.5", "arm 200", "gripper -2.0", "negative time_ms")))
check("...and a routine with no steps",
      any("no steps" in x for x in check_routines(routines.POSES, Routine("e", []), routines.SCORE)))
check("check_fractions() is clean with the test profile", constants.check_fractions() == [])
with patched(SAFETY_CURRENT_A=0.9):
    w = constants.check_fractions()
    check("...warns when a current threshold is past what the shunt can read (0.9 A > 0.82 A)",
          len(w) == 1 and "SAFETY_CURRENT_A" in w[0])
with patched(HOMING_ARM_ANGLE=200, HOMING_SPEED=1.5, GRIPPER_HOLD_SPEED=-3):
    w = constants.check_fractions()
    check("...and a homing angle past the arm's limits, a speed over 1, a hold speed past -1",
          len(w) == 3)

# ===================================================== the whole robot
print("\n== the whole robot, against a simulated elevator ==")
import robot_container
import main
del Motor._registry[:]            # forget the unit tests' servos and motors
MCP = FakeMCPBus(); CHIP = FakeINA226(constants.INA226_SHUNT_OHMS)
robot_container.I2C = lambda *a, **k: FakeBus({0x20: MCP, 0x40: CHIP})
robot = main.Robot()
LOGS = []                         # every log line (the real queue drops the oldest)
_log = robot.telemetry.log
def _record(level, text):
    LOGS.append((level, text)); _log(level, text)
robot.telemetry.log = _record
robot.setup()
rc = robot.container
SM, EL, ARM, GR = rc.state_machine, rc.elevator, rc.arm, rc.gripper

class FakeSensor:
    def __init__(s, level=30000): s.level = level
    def read(s): return s.level
sensor = FakeSensor(30000); rc.cradle.sensor = sensor
DARK, ROOM = 5000, 30000          # cradle light with / without a coral in it


class Plant:
    """The elevator, physically. Each tick: read the two servo pulses,
    move the carriage (in encoder counts above the bottom hard stop),
    turn the encoder wheel to match, and put the current the servos draw
    through the INA226's shunt. A servo pushing against something it
    cannot move - a hard stop, a jam, the other servo - draws stall
    current. The robot does not know where the bottom is until it homes."""
    FULL_SPEED = 40.0             # counts per second at full servo speed
    STALL_A = 1.0                 # past the 0.1 ohm shunt's clip: reads a pinned 0.82 A
    def __init__(s, start):
        s.pos = float(start); s.top = constants.ELEVATOR_MAX_COUNTS + 2.0
        s.jam = None; s.stalled = False
        s.wheel = Wheel(EL.encoder)
        s.shown = int(math.floor(s.pos + 0.5))
        # How the robot is built - which servo faces the other way, which
        # way the encoder turns. constants.py is taken to describe it right.
        s.mirrored = dict(constants.ELEVATOR_SERVO_INVERTED)
        s.flipped = constants.ELEVATOR_ENCODER_INVERTED
    def pushes(s):
        out = []
        for servo, side in zip(EL.servos, ("left", "right")):
            v = (servo.pulse_us - STOP_US[side]) / float(constants.ELEVATOR_SERVO_RANGE_US)
            out.append(-v if s.mirrored[side] else v)
        return out
    def step(s, ms):
        p = s.pushes(); v = sum(p) / len(p)
        lo, hi = 0.0, s.top
        if s.jam is not None:
            if s.pos <= s.jam: hi = min(hi, s.jam)
            else: lo = max(lo, s.jam)
        new = s.pos + v * s.FULL_SPEED * ms / 1000.0
        blocked = (v < 0 and new <= lo) or (v > 0 and new >= hi)
        s.pos = max(lo, min(hi, new))
        s.stalled = blocked or p[0] * p[1] < 0
        CHIP.current = s.STALL_A if s.stalled else (0.10 + 0.30 * abs(v) if v else 0.01)
        s._turn()
    def slip(s, counts):
        """The encoder gains counts with the carriage standing still - the
        drift a re-zero exists to remove."""
        s.wheel.turn(-counts if s.flipped else counts)
    def nudge(s, counts):
        """Something outside moves the carriage - a bump, a sag."""
        s.pos = max(0.0, min(s.top, s.pos + counts)); s._turn()
    def _turn(s):
        want = int(math.floor(s.pos + 0.5))
        while s.shown != want:
            d = 1 if want > s.shown else -1
            s.wheel.turn(-d if s.flipped else d)
            s.shown += d

PLANT = Plant(start=12)
SEQ = [0]; HELD = [set()]

def tick(enabled=True, held=(), light=None, n=1, send=True, drive=(0, 0, 0), extra=()):
    """One 20ms control tick: the elevator moves, the PC's frame arrives,
    then main's loop runs."""
    for _ in range(n):
        CLOCK.advance(TICK)
        PLANT.step(TICK)
        if light is not None:
            sensor.level = light
        if send:
            h, prev = set(held), HELD[0]
            SEQ[0] += 1
            frame = protocol.validate_control({
                "type": "control", "seq": SEQ[0], "enabled": enabled,
                "drive": {"vx": drive[0], "vy": drive[1], "omega": drive[2]},
                "actions_held": sorted(h), "actions_pressed": sorted((h - prev) | set(extra)),
                "actions_released": sorted(prev - h)})
            robot.state.apply(frame, CLOCK(), ("pc", 5801))
            HELD[0] = h
        robot.control_tick()

def until(cond, limit=500, **kw):
    for i in range(limit):
        tick(**kw)
        if cond(): return i + 1
    return None

def press(action, **kw):
    """One press and release, as the PC sends it."""
    tick(held={action}, **kw); tick(**kw)

def pulses(): return tuple(s.pulse_us for s in EL.servos)
def logged(text, since=0): return any(text in m for _, m in LOGS[since:])
def routine(): return SM.telemetry()["routine"]
def active(): return None if SM.active is None else SM.active.name
def at_rest(): return SM.active is None and SM.at_pose()
def settle(limit=1500, **kw): return until(at_rest, limit, **kw)
def homing_done(**kw): return until(lambda: active() != "Home", 1500, **kw)
def led(): return robot.status_lights.name
def drawn():
    """Draw the status LEDs now (main's LED task does this every 10 ms)
    and return what LED 1's three legs are driven to, as 0..255."""
    robot.status_lights.update(CLOCK())
    duties = [x._duty for x in robot.status_lights.leds[0]._pwm]
    if constants.RGB_ACTIVE_LOW: duties = [65535 - d for d in duties]
    return tuple(d // 257 for d in duties)
def at(state):
    pose = routines.POSES[state]
    return (abs(EL.position() - pose.elevator) <= constants.ELEVATOR_TOLERANCE_COUNTS
            and ARM.angle == pose.arm)
def get_coral():
    """From EMPTY at rest: a coral lands in the cradle, is handed off, and
    the robot comes to rest in CORAL_IN_GRIPPER."""
    tick(light=ROOM, n=20)
    until(lambda: SM.state == HANDOFF, light=DARK)
    until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK)
    tick(light=ROOM)
    settle()
    return SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER)

# --- boot ---
tick(enabled=False, n=25)
check("boot, disabled: both elevator servos at their stop pulse %s, the carriage where it was"
      % (pulses(),), pulses() == expect(0) and near(PLANT.pos, 12))
check("...the arm limp (nothing ever sent), the elevator not homed, the robot EMPTY",
      ARM.servo._pwm is None and not EL.homed and SM.state == EMPTY)
check("...the INA226 found at boot, and its pack voltage is the battery telemetry (%s V)"
      % robot.read_battery(), rc.ina226.healthy and robot.read_battery() == 7.6)
import status_leds
check("status LEDs while disabled: the rainbow, drawn on both LEDs (%s)" % (drawn(),),
      led() == "DISABLED" and drawn() == status_leds.wheel(CLOCK(), constants.STATUS_RAINBOW_MS)
      and robot.status_lights.leds[1].rgb == robot.status_lights.leds[0].rgb)

print("\n-- enable: homing --")
n0 = len(LOGS)
tick(enabled=True)
check("enabled: homing starts on that same tick - the elevator DOWN at HOMING_SPEED %s and, "
      "together with it, the arm to HOMING_ARM_ANGLE (%s deg: the robot is EMPTY)"
      % (pulses(), constants.HOMING_ARM_ANGLE),
      active() == "Home" and routine() == "homing" and logged("homing (enabled)", n0)
      and pulses() == expect(-constants.HOMING_SPEED)
      and ARM.target == constants.HOMING_ARM_ANGLE and ARM.angle == constants.HOMING_ARM_ANGLE)
check("status LEDs: HOMING from the enable tick", led() == "HOMING")
stall_at = None
for _ in range(500):
    tick()
    if PLANT.stalled and stall_at is None: stall_at = CLOCK()
    if EL.homed: break
check("down onto the bottom stop; its stall current held HOMING_CURRENT_MS = home (%s ms after the stall)"
      % (None if stall_at is None else CLOCK() - stall_at),
      EL.homed and stall_at is not None
      and CLOCK() - stall_at == ticks_for(constants.HOMING_CURRENT_MS) * TICK)
check("...that spot is count 0: the robot's 0 is the bottom stop (the encoder read %d there)" % EL.offset,
      EL.position() == 0 and near(PLANT.pos, 0.0) and EL.offset == -12 and logged("elevator homed", n0))
n = settle()
check("then EMPTY's pose %r, at rest, servos at stop (%s ticks)" % (routines.POSES[EMPTY], n),
      n is not None and SM.state == EMPTY and at(EMPTY) and pulses() == expect(0) and EL.fault is None)
check("status LEDs: EMPTY, drawn solid in its colour %s" % (drawn(),),
      led() == "EMPTY" and drawn() == tuple(int(c * constants.STATUS_LED_BRIGHTNESS)
                                            for c in constants.STATUS_LEDS["EMPTY"][0]))
tick(held={"intake_coral"}, n=2)
a = led()
tick(held={"unjam_coral"}, n=2)
b = led()
tick()
check("status LEDs: INTAKE while L2 intakes or L1 unjams (%s, %s), EMPTY again after" % (a, b),
      a == b == "INTAKE" and led() == "EMPTY")
n0 = len(LOGS)
for action in ("elevator_l1", "elevator_l2", "elevator_l3", "elevator_l4", "score"): press(action)
check("in EMPTY, X / O / Square / Triangle and score do nothing - and say why",
      SM.state == EMPTY and SM.active is None and logged("L3 ignored: no coral", n0)
      and logged("score ignored: not at a level", n0))

print("\n-- a coral: the handoff --")
tick(light=ROOM, n=20)
corals = SM.corals_accepted
until(lambda: SM.state == HANDOFF, light=DARK)
check("corals_accepted counts the coral (the driver station rumbles on it)",
      SM.corals_accepted == corals + 1)
t_flag = CLOCK()
check("the cradle flags a coral: HANDOFF, the pickup reverse runs, the handoff waits",
      SM.state == HANDOFF and rc.intake.mode == "pickup_reverse" and SM.active is None)
check("...status LEDs HANDOFF from that tick (the delay counts as the handoff)", led() == "HANDOFF")
press("elevator_l4", light=DARK)
check("...level buttons do nothing in HANDOFF", SM.state == HANDOFF and SM.active is None)
until(lambda: active() == "handoff", light=DARK)
check("the handoff starts HANDOFF_DELAY_MS after the flag (%d ms)" % (CLOCK() - t_flag),
      CLOCK() - t_flag == ticks_for(constants.HANDOFF_DELAY_MS) * TICK)
trace = []
while SM.state == HANDOFF and len(trace) < 1000:
    tick(light=DARK)
    trace.append(dict(step=routine(), pos=EL.position(), target=EL.target, speed=EL.speed,
                      grip=GR.motor.duty(), arm=ARM.angle, led=led()))
order = []
for e in trace:
    if not order or order[-1] != e["step"]: order.append(e["step"])
s1, s2, s3 = [[e for e in trace if e["step"] == "handoff %d/3" % i] for i in (1, 2, 3)]
check("the handoff plays its three steps in order, then the CORAL_IN_GRIPPER pose: %s" % order,
      order == ["handoff 1/3", "handoff 2/3", "handoff 3/3", "pose CORAL_IN_GRIPPER 1/1"])
check("step 1: elevator up to 10 at full speed, arm to 0, gripper off",
      s1 and all(e["target"] == 10 and e["grip"] == 0.0 for e in s1)
      and max(e["pos"] for e in s1 + s2[:1]) >= 9 and max(abs(e["speed"]) for e in s1) == 1.0
      and s1[-1]["arm"] == 0)
check("step 2: down to 0 at elevator_speed 0.5 - never faster - the gripper pulling in at 1.0",
      s2 and all(e["target"] == 0 and e["grip"] == 1.0 and abs(e["speed"]) <= 0.5 for e in s2)
      and max(abs(e["speed"]) for e in s2) == 0.5 and min(e["pos"] for e in s2 + s3[:1]) <= 1)
check("step 3: up to 5 with the gripper at 0.3",
      s3 and all(e["target"] == 5 and near(e["grip"], 0.3) for e in s3)
      and abs(trace[-1]["pos"] - 5) <= 1)
tick(light=ROOM); settle()
check("status LEDs: HANDOFF through every handoff step",
      all(e["led"] == "HANDOFF" for e in trace if e["step"].startswith("handoff")))
check("then at rest in the CORAL_IN_GRIPPER pose %r, gripper at GRIPPER_HOLD_SPEED"
      % (routines.POSES[CORAL_IN_GRIPPER],),
      SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER)
      and near(GR.motor.duty(), constants.GRIPPER_HOLD_SPEED))

print("\n-- L4 and scoring --")
n0 = len(LOGS)
press("elevator_l4")
check("Triangle from CORAL_IN_GRIPPER: L4 at once, moving to its pose",
      SM.state == L4 and active() == "pose L4")
press("score")
check("score while still moving: ignored, and says why",
      SM.state == L4 and active() == "pose L4" and logged("score ignored: still moving", n0))
settle()
check("at the L4 pose %r: elevator %d, arm %s" % (routines.POSES[L4], EL.position(), ARM.angle),
      SM.state == L4 and at(L4) and near(PLANT.pos, routines.POSES[L4].elevator, 1.5))
check("status LEDs: L4", led() == "L4")
press("score")
check("score at the pose: the L4 scoring routine", active() == "score L4")
n0 = len(LOGS)
press("elevator_l1")
check("a level button DURING the scoring routine is ignored - and says why",
      SM.state == L4 and active() == "score L4" and logged("L1 ignored: score L4 is running", n0))
held, leds = [], []
while SM.state == L4 and len(held) < 500:
    held.append((EL.position(), GR.motor.duty())); leds.append(led()); tick()
check("status LEDs: L4_SCORING throughout the scoring routine", set(leds) == set(["L4_SCORING"]))
check("...the gripper pushes OUT throughout, the elevator holding L4",
      held and all(g == -1.0 for _, g in held)
      and all(abs(p - routines.POSES[L4].elevator) <= 1 for p, _ in held))
check("scoring done: EMPTY, and re-homing at once - arm to HOMING_ARM_ANGLE (EMPTY now)",
      SM.state == EMPTY and active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE
      and logged("homing (after scoring)", n0))
check("...with the gripper stopped for it, not left spinning outward", GR.motor.duty() == 0.0)
check("status LEDs: HOMING after the score", led() == "HOMING")
homing_done(); settle()
check("...homed again - the carriage on the bottom stop reads 0 - and at the EMPTY pose",
      EL.homed and near(PLANT.pos, 0.0) and EL.position() == 0 and at(EMPTY))
check("status LEDs: EMPTY again", led() == "EMPTY")

print("\n-- levels --")
check("another coral, handed off: CORAL_IN_GRIPPER", get_coral())
def cradle_dip():
    """Shade the cradle until it flags, as an arm passing over it would."""
    flags = rc.cradle.detector.arrivals
    tick(light=ROOM, n=20)
    until(lambda: rc.cradle.detector.arrivals > flags, 100, light=DARK)
    tick(light=DARK, n=5)
    flagged = rc.cradle.detector.arrivals > flags
    tick(light=ROOM, n=20)
    return flagged
n0 = len(LOGS); corals = SM.corals_accepted
flagged = cradle_dip()
check("a cradle dip with a coral in the gripper is IGNORED: no pickup reverse, no warning, "
      "state unchanged, no rumble", flagged and SM.state == CORAL_IN_GRIPPER and SM.active is None
      and SM.corals_accepted == corals
      and rc.intake.mode == "stopped" and logged("cradle flag ignored in CORAL_IN_GRIPPER", n0)
      and not logged("second coral", n0) and not logged("pickup", n0))
press("elevator_l3"); settle()
n0 = len(LOGS)
flagged = cradle_dip()
check("...and at a level (L3) too", flagged and SM.state == L3 and rc.intake.mode == "stopped"
      and logged("cradle flag ignored in L3", n0))
check("Square: L3, at its pose", SM.state == L3 and at(L3))
press("elevator_l3")
check("Square AGAIN: back to CORAL_IN_GRIPPER", SM.state == CORAL_IN_GRIPPER)
settle()
check("...and its pose", at(CORAL_IN_GRIPPER))
press("elevator_l1"); press("elevator_l1")
check("a quick double-tap of X: CORAL_IN_GRIPPER again", SM.state == CORAL_IN_GRIPPER)
settle()
press("elevator_l2"); settle(); press("elevator_l4")
check("level to level directly: O then Triangle = L2 -> L4", SM.state == L4 and active() == "pose L4")
tick(n=5)
press("elevator_l1")
check("X while still moving to L4 retargets: L1", SM.state == L1 and active() == "pose L1")
settle()
check("...and it ends at the L1 pose, not L4's", at(L1))
press("elevator_l1"); settle()
n0 = len(LOGS); press("score")
check("score in CORAL_IN_GRIPPER: ignored - only from a level",
      SM.state == CORAL_IN_GRIPPER and SM.active is None and logged("score ignored: not at a level", n0))

print("\n-- Home --")
press("elevator_l2"); settle()
n0 = len(LOGS)
swing_from = ARM.angle
press("home_elevator")
check("Home at L2: homes, arm to HOMING_ARM_ANGLE_WITH_CORAL (a coral is held)",
      active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL
      and logged("homing (home button)", n0))
check("...the elevator already driving down while the arm is still swinging (%.0f deg, from %.0f "
      "to %d): arm and elevator move together" % (ARM.angle, swing_from,
                                                  constants.HOMING_ARM_ANGLE_WITH_CORAL),
      pulses() == expect(-constants.HOMING_SPEED)
      and constants.HOMING_ARM_ANGLE_WITH_CORAL < ARM.angle < swing_from)
press("elevator_l4")
check("level buttons are ignored while homing", SM.state == L2 and logged("L4 ignored", n0))
homing_done(); settle()
check("...homed, then CORAL_IN_GRIPPER in its pose - 'home, then CORAL IN GRIPPER'",
      EL.homed and SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER)
      and logged("re-homed holding a coral", n0))

print("\n-- the safety latch --")
with patch_attrs(routines, POSE_ARM_SPEED=0.05):      # slow arm: still moving at the jam
    press("elevator_l4")
    until(lambda: EL.position() >= 15, 200)
    PLANT.jam = PLANT.pos + 0.5                       # something in the way
    until(lambda: PLANT.stalled, 20); t_stall = CLOCK()
    n0 = len(LOGS)
    until(lambda: EL.fault is not None, 100)
    trip_ms, arm_at_trip, servos_at_trip = CLOCK() - t_stall, ARM.angle, pulses()
    tick(n=50)
check("a jam mid-move: the stall trips the latch SAFETY_CURRENT_MS after it began (%d ms): %s"
      % (trip_ms, EL.fault),
      EL.fault is not None and "current spike" in EL.fault
      and trip_ms == ticks_for(constants.SAFETY_CURRENT_MS) * TICK)
check("...servos at their stop pulse on that same tick, the move abandoned",
      servos_at_trip == expect(0) and SM.active is None and logged("elevator stopped", n0))
check("...the state still L4: the coral has not gone anywhere", SM.state == L4)
check("...and NOTHING moves afterwards: servos stopped, the arm frozen mid-move at %.1f deg"
      % arm_at_trip,
      pulses() == expect(0) and ARM.angle == arm_at_trip
      and arm_at_trip < routines.POSES[L4].arm and not PLANT.stalled)
check("status LEDs: ELEVATOR_STOPPED (orange, 20 Hz) while the fault is latched",
      led() == "ELEVATOR_STOPPED")
n0 = len(LOGS)
press("elevator_l1"); press("score")
check("while faulted, level buttons and score are refused, and say why",
      SM.state == L4 and SM.active is None and pulses() == expect(0)
      and logged("L1 ignored: the elevator is not ready", n0)
      and logged("score ignored: the elevator is not ready", n0)
      and not logged("still moving", n0))
tick(enabled=False, n=5)
check("status LEDs: disabled with the fault latched - the rainbow", led() == "DISABLED")
tick(n=50)
check("disable, re-enable: NOT re-homed - the fault waits for the operator, who is told",
      EL.fault is not None and SM.active is None and pulses() == expect(0)
      and logged("enabled with the elevator faulted", n0))
PLANT.jam = None
press("home_elevator")
check("Home: fault cleared, homing at once with the WITH-CORAL arm angle (state L4)",
      EL.fault is None and active() == "Home"
      and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL)
homing_done(); settle()
check("...then CORAL_IN_GRIPPER in its pose", SM.state == CORAL_IN_GRIPPER
      and at(CORAL_IN_GRIPPER) and near(PLANT.pos, 0.0))

press("elevator_l3")
until(lambda: EL.position() >= 10, 200)
CHIP.dead = True; t_dead = CLOCK()
until(lambda: EL.fault is not None, 50)
check("the INA226 lost mid-move: stopped within INA226_STALE_MS (%d ms): %s"
      % (CLOCK() - t_dead, EL.fault),
      EL.fault is not None and "sensor lost" in EL.fault
      and CLOCK() - t_dead <= constants.INA226_STALE_MS + TICK and pulses() == expect(0))
CHIP.dead = False
tick(n=50)
check("the sensor coming back clears nothing: still latched, still stopped",
      EL.fault is not None and rc.ina226.healthy and pulses() == expect(0))
tick(enabled=False, n=3)
press("home_elevator", enabled=False)
check("Home while DISABLED: clears the fault, moves nothing",
      EL.fault is None and SM.active is None and pulses() == expect(0))
tick()
check("...and homing runs on enable", active() == "Home")
homing_done(); settle()
check("...ending in CORAL_IN_GRIPPER (it was at L3 with a coral)",
      SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER))

press("elevator_l3"); settle()
PLANT.nudge(-3)
tick(n=2)
check("at rest at L3, knocked down 3 counts: the hold drives it back up", EL.speed > 0)
settle()
check("...back within tolerance of L3, no fault", at(L3) and EL.fault is None)

PLANT.top = routines.POSES[L4].elevator - 8.0         # shorter travel than the poses think
press("elevator_l4")
until(lambda: EL.fault is not None, 500)
check("a pose past the REAL top of travel stalls into the top stop and trips the latch (%s)"
      % EL.fault, EL.fault is not None and "current spike" in EL.fault and near(PLANT.pos, PLANT.top))
PLANT.top = constants.ELEVATOR_MAX_COUNTS + 2.0
press("home_elevator"); homing_done(); settle()
check("...Home: homed, CORAL_IN_GRIPPER", EL.fault is None and SM.state == CORAL_IN_GRIPPER
      and at(CORAL_IN_GRIPPER))

print("\n-- interruptions --")
press("elevator_l2"); settle(); press("score")
tick(n=5)
n0 = len(LOGS)
tick(enabled=False)
check("disabled mid-score: gripper and servos stop at once", GR.motor.duty() == 0.0 and pulses() == expect(0))
check("...the state stays L2 - the coral may not be out", SM.state == L2 and logged("scoring ended: interrupted", n0))
tick(enabled=False, n=10); tick()
check("re-enabled: homes, with the with-coral arm angle",
      active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL)
homing_done(); settle()
check("...then CORAL_IN_GRIPPER", SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER))
press("reset_state"); settle()
check("Force EMPTY holding a coral (it fell out, say): EMPTY and its pose", SM.state == EMPTY and at(EMPTY))

tick(light=ROOM, n=20)
until(lambda: SM.state == HANDOFF, light=DARK)
until(lambda: routine() == "handoff 2/3", 300, light=DARK)
n0 = len(LOGS)
tick(enabled=False, light=DARK)
check("disabled mid-handoff: servos and gripper stop at once", pulses() == expect(0) and GR.motor.duty() == 0.0)
check("...but the state survives as HANDOFF: the coral is still there",
      SM.state == HANDOFF and SM.active is None and logged("handoff ended: interrupted", n0))
tick(enabled=False, light=DARK, n=25)
tick(light=DARK)
check("re-enabled: homes first, arm to the with-coral angle",
      active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL)
check("...status LEDs show HANDOFF, not HOMING: the homing is part of the handoff", led() == "HANDOFF")
until(lambda: active() == "handoff", 1000, light=DARK)
check("...then the handoff starts again from step 1", routine() == "handoff 1/3")
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
check("...and completes: CORAL_IN_GRIPPER", SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER))
press("reset_state"); settle()

tick(light=ROOM, n=20)
until(lambda: SM.state == HANDOFF, light=DARK)
until(lambda: routine() == "handoff 2/3", 300, light=DARK)
press("reset_state", light=DARK)
check("Force EMPTY mid-handoff: EMPTY at once, the handoff cancelled, the gripper stopped",
      SM.state == EMPTY and active() == "pose EMPTY" and GR.motor.duty() == 0.0)
tick(light=ROOM); settle()
check("...and the robot goes to EMPTY's pose", at(EMPTY))

tick(light=ROOM, n=20)                                # the cradle re-arms
tick(enabled=False, n=3, light=ROOM)
PLANT.nudge(6)                     # lifted while disabled: a short homing on enable
tick(light=ROOM)
check("enabled: homing", active() == "Home")
until(lambda: SM.state == HANDOFF, light=DARK); t_flag = CLOCK()
check("a coral flagged while homing: HANDOFF, and the handoff waits",
      SM.state == HANDOFF and active() == "Home")
until(lambda: active() != "Home", 100, light=DARK)
check("homing finishes first; the handoff still waits out HANDOFF_DELAY_MS",
      active() is None and EL.homed and CLOCK() - t_flag < constants.HANDOFF_DELAY_MS)
until(lambda: active() == "handoff", 100, light=DARK)
check("...and starts HANDOFF_DELAY_MS after the flag, not early (%d ms)" % (CLOCK() - t_flag),
      CLOCK() - t_flag == ticks_for(constants.HANDOFF_DELAY_MS) * TICK)
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
press("reset_state"); settle()

tick(light=ROOM, n=20)
tick(enabled=False, n=3, light=ROOM)
PLANT.nudge(20)                    # lifted further: a long homing
n0 = len(LOGS)
tick(light=ROOM)
until(lambda: SM.state == HANDOFF, light=DARK)
tick(n=ticks_for(constants.HANDOFF_DELAY_MS) + 2, light=DARK)
check("HANDOFF_DELAY_MS runs out while homing is still going: the handoff waits quietly - "
      "homing is not cut short, and no false 'handoff waiting' warning",
      active() == "Home" and SM.state == HANDOFF and not logged("handoff waiting", n0))
n0 = len(LOGS)
until(lambda: active() == "handoff", 200, light=DARK)
check("...and starts the moment homing is done", EL.homed and logged("elevator homed", n0))
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
press("reset_state"); settle()

with patched(HANDOFF_DELAY_MS=0):
    tick(light=ROOM, n=20)
    until(lambda: SM.state == HANDOFF, light=DARK)
    check("HANDOFF_DELAY_MS = 0: the handoff starts on the very tick the coral is flagged",
          active() == "handoff")
    until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
press("reset_state"); settle()

n0 = len(LOGS)
tick(light=ROOM, n=20)
until(lambda: SM.state == HANDOFF, light=DARK)
labels = []
def note_label():
    if routine() and (not labels or labels[-1] != routine()): labels.append(routine())
for _ in range(20): tick(light=ROOM); note_label()      # the cradle re-arms
until(lambda: logged("second coral", n0), 50, light=DARK)
check("a SECOND coral flagged during the handoff: warned, and reversed out",
      logged("second coral", n0) and rc.intake.mode == "pickup_reverse")
for _ in range(400):
    tick(light=ROOM); note_label()
    if SM.state == CORAL_IN_GRIPPER: break
check("...but the handoff is NOT restarted - its steps ran once, in order: %s" % labels,
      labels[:3] == ["handoff 1/3", "handoff 2/3", "handoff 3/3"] and labels.count("handoff 1/3") == 1)
settle(); press("reset_state"); settle()

print("\n-- R1: the gripper out, in any state --")
R1 = "reverse_gripper"
tick(held={R1}, n=3)
check("R1 held in EMPTY: the gripper runs OUT at GRIPPER_EJECT_SPEED, nothing else changes",
      near(GR.motor.duty(), -constants.GRIPPER_EJECT_SPEED) and SM.state == EMPTY
      and SM.active is None and pulses() == expect(0))
tick()
check("...released: back to what the pose asked for (off)", GR.motor.duty() == 0.0)
with patched(GRIPPER_EJECT_SPEED=0.4):
    tick(held={R1}, n=2)
    check("GRIPPER_EJECT_SPEED is read from constants (0.4)", near(GR.motor.duty(), -0.4))
    tick()
tick(light=ROOM, n=20)
until(lambda: SM.state == HANDOFF, light=DARK)
until(lambda: routine() == "handoff 2/3", 300, light=DARK)
tick(held={R1}, light=DARK, n=3)
check("R1 during the handoff: the gripper runs out, and the handoff carries on under it",
      near(GR.motor.duty(), -1.0) and active() == "handoff" and SM.state == HANDOFF)
tick(light=DARK)
check("...released mid-routine: the gripper is back to what the step asked for (%s)" % GR.speed,
      GR.speed > 0 and near(GR.motor.duty(), GR.speed))
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
press("elevator_l4"); settle()
tick(held={R1}, n=25)
check("R1 at L4: the gripper runs out while the elevator holds L4 - the state stays L4",
      near(GR.motor.duty(), -1.0) and SM.state == L4 and at(L4) and SM.active is None)
tick()
tick(enabled=False, held={R1}, n=3)
check("R1 while DISABLED does nothing", GR.motor.duty() == 0.0)
tick(enabled=False, n=2); tick(); homing_done(); settle()

print("\n-- L3: the gripper in, in any state --")
L3B = "forward_gripper"
tick(held={L3B}, n=3)
check("L3 held holding a coral: the gripper runs IN at GRIPPER_FORWARD_SPEED, nothing else changes",
      near(GR.motor.duty(), constants.GRIPPER_FORWARD_SPEED) and SM.state == CORAL_IN_GRIPPER
      and SM.active is None)
tick()
check("...released: back to what the pose asked for (off)", GR.motor.duty() == 0.0)
with patched(GRIPPER_FORWARD_SPEED=0.4):
    tick(held={L3B}, n=2)
    check("GRIPPER_FORWARD_SPEED is read from constants (0.4)", near(GR.motor.duty(), 0.4))
    tick()
press("elevator_l4"); settle()
check("(at L4)", SM.state == L4 and at(L4))
press("score")
until(lambda: GR.speed < 0, 300)
check("scoring: the routine pushes the coral out (%s)..." % GR.speed, GR.speed < 0)
tick(held={L3B}, n=2)
check("...L3 held turns the gripper IN instead, and the routine carries on under it",
      near(GR.motor.duty(), 1.0) and SM.active is not None and SM.active.name.startswith("score"))
tick(held={L3B, R1}, n=2)
check("R1 pressed while L3 is held: the later press wins - out", near(GR.motor.duty(), -1.0))
tick(held={L3B}, n=2)
check("...R1 let go: L3 again - in", near(GR.motor.duty(), 1.0))
tick(held={R1}, n=2)
tick(held={R1, L3B}, n=2)
check("L3 pressed while R1 is held: in", near(GR.motor.duty(), 1.0))
tick()
until(lambda: SM.state == EMPTY and SM.active is None, 2000); homing_done(); settle()
press("force_coral_in_gripper"); settle()           # as the next section expects
tick(enabled=False, held={L3B}, n=3)
check("L3 while DISABLED does nothing", GR.motor.duty() == 0.0)
tick(enabled=False, n=2); tick(); homing_done(); settle()

print("\n-- the link drops for a moment --")
def link_drop(**kw):
    """The PC's frames stop until the watchdog disables the robot. The
    driver station is still asking for ENABLED when they start again."""
    until(lambda: robot.failsafe, send=False, **kw)
def resume_lows(**kw):
    """Settle, noting where the carriage goes on the way."""
    lows = [PLANT.pos]
    for _ in range(1500):
        tick(**kw); lows.append(PLANT.pos)
        if at_rest(): break
    return min(lows)
press("elevator_l4"); settle()
n0 = len(LOGS); pos = PLANT.pos
link_drop()
check("the PC goes silent while asking for ENABLED: failsafe - servos stopped, and the status "
      "LEDs go to the rainbow: they follow the failsafe, like the RSL",
      robot.failsafe and robot.state.enabled and not robot.enabled and led() == "DISABLED"
      and pulses() == expect(0) and SM.state == L4)
tick()
check("frames again, still asking for ENABLED: re-enabled WITHOUT homing - it carries on in L4",
      robot.enabled and SM.state == L4 and EL.homed and active() != "Home"
      and logged("link back - resuming L4 without homing", n0) and not logged("homing (", n0))
low = resume_lows()
check("...back on L4's pose, the carriage never sent down (lowest %.1f, was %.1f)" % (low, pos),
      at(L4) and low >= pos - 1)
press("elevator_l2"); tick(n=5)
n0 = len(LOGS)
link_drop(); tick()
check("a drop in the middle of a move to L2: the move carries on, no homing",
      SM.state == L2 and active() == "pose L2" and not logged("homing (", n0))
settle()
check("...and gets there", at(L2))
press("score"); tick(n=5)
n0 = len(LOGS)
link_drop()
check("a drop in the middle of scoring: the routine is cut short, still L2",
      SM.state == L2 and logged("scoring ended: interrupted", n0))
tick()
check("...link back: back to L2's pose (the coral may still be there), no homing",
      SM.state == L2 and logged("link back - resuming L2 without homing", n0)
      and not logged("homing (", n0))
settle()
check("...at L2's pose, ready to score again", at(L2))
press("reset_state"); settle()
tick(light=ROOM, n=20)
until(lambda: SM.state == HANDOFF, light=DARK)
until(lambda: routine() == "handoff 2/3", 300, light=DARK)
n0 = len(LOGS)
link_drop(light=DARK)
check("a drop in the middle of the handoff: cut short, still HANDOFF",
      SM.state == HANDOFF and SM.active is None and logged("handoff ended: interrupted", n0))
tick(light=DARK)
check("...link back: the handoff starts again from step 1 - no homing first",
      routine() == "handoff 1/3" and not logged("homing (", n0)
      and logged("link back - resuming HANDOFF without homing", n0))
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
check("...and completes: CORAL_IN_GRIPPER", SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER))
press("elevator_l4"); settle()
press("home_elevator"); tick(n=3)                     # a long way down from L4
n0 = len(LOGS)
link_drop()
check("a drop in the middle of a homing: cut short, the elevator NOT homed",
      not EL.homed and EL.mode == "idle" and SM.active is None)
tick()
check("...link back: that homing carries on - nothing can move un-homed - and says why",
      active() == "Home" and logged("homing (link back - the drop cut a homing short)", n0))
homing_done(); settle()
check("...then CORAL_IN_GRIPPER's pose", SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER))
n0 = len(LOGS)
link_drop(); tick(enabled=False, n=3); tick()
check("frames say DISABLED before the robot is enabled again (the operator, or the driver "
      "station's own link-lost disable): that enable is theirs, and homes as usual",
      active() == "Home" and logged("homing (enabled)", n0))
homing_done(); settle()
n0 = len(LOGS)
tick(enabled=False, n=3); link_drop(); tick()
check("disabled by the operator, THEN the link drops, then frames asking for ENABLED: "
      "the operator's enable - it homes", active() == "Home" and logged("homing (enabled)", n0))
homing_done(); settle()

print("\n-- forcing a state --")
press("reset_state"); settle()
press("force_coral_in_gripper")
check("Force CORAL_IN_GRIPPER from EMPTY: that state at once, moving to its pose",
      SM.state == CORAL_IN_GRIPPER and active() == "pose CORAL_IN_GRIPPER")
settle()
check("...and at rest in it", at(CORAL_IN_GRIPPER))
press("reset_state"); settle()
tick(light=ROOM, n=20)
until(lambda: SM.state == HANDOFF, light=DARK)
until(lambda: routine() == "handoff 2/3", 300, light=DARK)
press("force_coral_in_gripper", light=DARK)
check("Force CORAL_IN_GRIPPER mid-handoff (it grabbed the coral after all): the handoff is "
      "cancelled, CORAL_IN_GRIPPER and its pose",
      SM.state == CORAL_IN_GRIPPER and active() == "pose CORAL_IN_GRIPPER")
tick(light=ROOM); settle()
press("reset_state"); settle()
tick(enabled=False, n=3)
press("force_coral_in_gripper", enabled=False)
check("Force CORAL_IN_GRIPPER while DISABLED (a coral loaded by hand): the state changes, "
      "nothing moves", SM.state == CORAL_IN_GRIPPER and SM.active is None and pulses() == expect(0))
tick()
check("...and the enable's homing uses the with-coral arm angle",
      active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL)
homing_done(); settle()
check("...ending in CORAL_IN_GRIPPER's pose", SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER))
press("reset_state"); settle()
press("home_elevator"); homing = SM.active; press("force_coral_in_gripper")
check("Force CORAL_IN_GRIPPER during homing: the state changes, the SAME homing carries on",
      SM.state == CORAL_IN_GRIPPER and SM.active is homing)
homing_done(); settle()
check("...and lands in CORAL_IN_GRIPPER's pose", at(CORAL_IN_GRIPPER))
press("reset_state"); settle()

print("\n-- forcing HANDOFF: a coral the cradle did not see --")
n0 = len(LOGS); corals = SM.corals_accepted
press("force_handoff", light=ROOM)
check("Force HANDOFF from EMPTY: HANDOFF, and the handoff starts at once - no "
      "HANDOFF_DELAY_MS wait, the coral has been sitting there",
      SM.state == HANDOFF and active() == "handoff" and routine() == "handoff 1/3"
      and logged("state EMPTY -> HANDOFF (set by the operator)", n0))
check("...no pickup reverse, and corals_accepted unchanged: no rumble, nothing was seen arriving",
      rc.intake.mode != "pickup_reverse" and SM.corals_accepted == corals)
check("...status LEDs: HANDOFF", led() == "HANDOFF")
until(lambda: routine() == "handoff 2/3", 300, light=ROOM)
first = SM.active
tick(held={"force_handoff"}, light=ROOM)
check("Force HANDOFF again mid-handoff: the handoff starts again (a new one, from step 1)",
      SM.state == HANDOFF and SM.active is not first and active() == "handoff"
      and first.result is None)
tick(light=ROOM)
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=ROOM); settle()
check("...and completes: CORAL_IN_GRIPPER", at(CORAL_IN_GRIPPER))
press("reset_state"); settle()
tick(enabled=False, n=3)
press("force_handoff", enabled=False)
check("Force HANDOFF while DISABLED: the state changes, nothing moves",
      SM.state == HANDOFF and SM.active is None and pulses() == expect(0))
tick()
check("...enabled: homes first, with the with-coral arm angle, status LEDs HANDOFF",
      active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL
      and led() == "HANDOFF")
until(lambda: active() == "handoff", 1000)
check("...then the handoff, from step 1", routine() == "handoff 1/3")
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000); settle()
press("reset_state"); settle()
press("home_elevator"); homing = SM.active; press("force_handoff")
check("Force HANDOFF during homing: HANDOFF, the SAME homing carries on",
      SM.state == HANDOFF and SM.active is homing)
homing_done()
check("...and the handoff follows it", active() == "handoff" and routine() == "handoff 1/3")
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000); settle()
press("reset_state"); settle()

print("\n-- a routine step that homes (elevator=HOME) --")
HOME_HANDOFF = Routine("handoff", [
    Step(elevator=10, arm=0, gripper=0.0),
    Step(elevator=HOME, arm=20, arm_speed=0.5, gripper=1.0),
    Step(elevator=5, gripper=0.3)])
def drift(): return EL.position() - int(math.floor(PLANT.pos + 0.5))
with patch_attrs(routines, HANDOFF=HOME_HANDOFF):
    tick(light=ROOM, n=20)
    until(lambda: SM.state == HANDOFF, light=DARK)
    until(lambda: active() == "handoff", light=DARK)
    PLANT.slip(4)                                     # the encoder drifts 4 counts
    until(lambda: routine() == "handoff 2/3", 300, light=DARK)
    d_before = drift()
    tick(light=DARK)
    check("the HOME step: the elevator DOWN at HOMING_SPEED, the arm moving at the same time "
          "(the encoder %d counts out)" % d_before,
          d_before == 4 and pulses() == expect(-constants.HOMING_SPEED) and EL.mode == "homing"
          and ARM.target == 20)
    check("...status LEDs stay HANDOFF while the HOME step homes", led() == "HANDOFF")
    n0 = len(LOGS)
    until(lambda: routine() != "handoff 2/3", 300, light=DARK)
    check("...done once the current says bottom: RE-ZEROED there (the drift is gone)",
          routine() == "handoff 3/3" and EL.homed and logged("elevator homed", n0)
          and drift() == 0 and EL.fault is None)
    until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
    check("...and the handoff completes: CORAL_IN_GRIPPER", at(CORAL_IN_GRIPPER))
    press("reset_state"); settle()
    tick(light=ROOM, n=20)
    until(lambda: SM.state == HANDOFF, light=DARK)
    until(lambda: routine() == "handoff 2/3", 300, light=DARK)
    tick(light=DARK)
    tick(enabled=False, light=DARK)
    check("disabled during a HOME step: servos stopped, not homed, still HANDOFF",
          pulses() == expect(0) and EL.mode == "idle" and not EL.homed and SM.state == HANDOFF)
    tick(enabled=False, light=DARK, n=10); tick(light=DARK)
    until(lambda: active() == "handoff", 1000, light=DARK)
    check("...re-enabled: homes, then the handoff starts again from step 1", routine() == "handoff 1/3")
    until(lambda: SM.state == CORAL_IN_GRIPPER, 1000, light=DARK); tick(light=ROOM); settle()
    check("...and completes", SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER) and EL.fault is None)
    press("reset_state"); settle()
    tick(light=ROOM, n=20)
    until(lambda: SM.state == HANDOFF, light=DARK)
    until(lambda: routine() == "handoff 2/3", 300, light=DARK)
    tick(light=DARK)
    press("reset_state", light=DARK)
    check("Force EMPTY during a HOME step: EMPTY, and - the elevator now un-homed - it homes "
          "rather than sit idle", SM.state == EMPTY and active() == "Home"
          and pulses() == expect(-constants.HOMING_SPEED))
    tick(light=ROOM); homing_done(); settle()
    check("...ending homed in EMPTY's pose", EL.homed and at(EMPTY) and EL.fault is None)

print("\n-- homing problems --")
check("another coral: CORAL_IN_GRIPPER", get_coral())
press("home_elevator"); homing = SM.active; press("reset_state")
check("Force EMPTY DURING homing: EMPTY at once, but the SAME homing carries on",
      SM.state == EMPTY and SM.active is homing)
homing_done(); settle()
check("...and lands in EMPTY's pose", SM.state == EMPTY and EL.homed and at(EMPTY))
press("home_elevator")
check("Home in EMPTY: homes, with the plain HOMING_ARM_ANGLE",
      active() == "Home" and ARM.target == constants.HOMING_ARM_ANGLE)
homing_done(); settle()
check("...and stays EMPTY, in its pose", SM.state == EMPTY and at(EMPTY))

with patched(HOMING_CURRENT_A=0.9, HOMING_TIMEOUT_MS=2000):
    press("home_elevator")
    t_down = SM.active._down_since                # when it started down
    until(lambda: EL.fault is not None, 300)
    check("a homing that never sees its spike (HOMING_CURRENT_A 0.9, past what the shunt reads): "
          "faulted after HOMING_TIMEOUT_MS (%d ms): %s" % (CLOCK() - t_down, EL.fault),
          EL.fault is not None and "homing timed out" in EL.fault
          and CLOCK() - t_down == 2000 + TICK and pulses() == expect(0))
press("home_elevator"); homing_done(); settle()
check("...Home with sane settings: homed", EL.homed and EL.fault is None and at(EMPTY))

tick(enabled=False, n=3)
CHIP.dead = True
tick(enabled=False, n=30)
check("the INA226 dying while DISABLED faults nothing - nothing is moving",
      EL.fault is None and not rc.ina226.healthy)
tick()
until(lambda: EL.fault is not None, 100)
check("enabled with no current sensor: homing will not drive blind (%s)" % EL.fault,
      EL.fault is not None and "cannot home" in EL.fault and pulses() == expect(0))
CHIP.dead = False
tick(n=30)
press("home_elevator"); homing_done(); settle()
check("...the sensor back, Home: homed", EL.homed and EL.fault is None and at(EMPTY))

tm = {}
for provider in robot.telemetry.providers: tm.update(provider())
want = ("status_led", "activity", "corals_accepted", "robot_state", "routine", "at_pose", "elevator_pos", "elevator_target", "elevator_mode",
        "elevator_homed", "elevator_fault", "elevator_current", "elevator_speed", "arm_angle",
        "arm_target", "gripper_duty", "ina_ok", "ina_clipped")
missing = sorted(set(want) - set(tm))
check("telemetry carries the scoring end for the dashboard%s" % (" - MISSING %s" % missing if missing else ""),
      not missing)

# ==================================== the Game option, end to end
print("\n-- the driver station's Game option, end to end --")
# The DS's real GameController (pc/game) runs a whole match against this
# simulated robot: its enable decides each frame's `enabled`, its presses
# ride in the frames, and it reads the robot's telemetry - as in the app.
sys.path.insert(0, os.path.join(ROOT, "pc"))
from game.controller import GameController, PRELOAD_ACTION
from game import match as gm
class DSEnable:
    def __init__(s): s.enabled = False; s.locked = False
    def can_enable(s): return True
    def why_not(s): return ""
    def is_enabled(s): return s.enabled
    def set_game_lock(s, v): s.locked = v
    def game_set_enabled(s, v, reason): s.enabled = v; return True
class DSSounds:
    def __init__(s): s.played = []
    def load(s): pass
    def play(s, k): s.played.append((CLOCK() + TICK, k))   # played for the coming tick
ds, sounds = DSEnable(), DSSounds()
game = GameController(ds, sounds)
def telemetry_now():
    tm = {}
    for provider in robot.telemetry.providers: tm.update(provider())
    return tm
def wheels(): return [round(m.duty(), 3) for m in rc.drivetrain.motors.values()]
def match_tick(n=1, drive=(0, 0, 0)):
    for _ in range(n):
        acts = game.tick(CLOCK() + TICK)          # the DS decides, then sends
        tick(enabled=ds.enabled, drive=drive, extra=acts, light=ROOM)
        game.on_telemetry(telemetry_now())

press("force_coral_in_gripper"); settle()       # somewhere other than a fresh boot
tick(enabled=False, n=3, light=ROOM)
corals = SM.corals_accepted
t_start = CLOCK() + TICK
check("GAME_PRELOAD_STATE = \"HANDOFF\" (the coral preloaded in the cradle) - Start: the "
      "game starts", game.start(t_start))
match_tick(10)
check("countdown: the robot DISABLED, and set to HANDOFF - the coral preloaded in the cradle "
      "(confirmed by telemetry)", not robot.enabled and SM.state == HANDOFF and game.preload_confirmed
      and telemetry_now()["game_preload_state"] == HANDOFF)
check("...no pickup reverse and no rumble for it: nothing arrived",
      rc.intake.mode == "stopped" and SM.corals_accepted == corals)
FORWARD = (0.6, 0, 0)
def match_until(cond, limit_ms, drive=(0, 0, 0)):
    """Tick until cond(); returns the ms after Start it became true."""
    while not cond() and CLOCK() - t_start < limit_ms:
        match_tick(1, drive=drive)
    return CLOCK() - t_start
match_until(lambda: False, 3000)
still = True
while not robot.enabled and CLOCK() - t_start < 6000:     # the driver pushes the stick early
    still = still and all(w == 0.0 for w in wheels())
    match_tick(1, drive=FORWARD)
check("...the stick held forward before the start does nothing while disabled", still)
t_auto = CLOCK() - t_start
check("5 s after Start: ENABLED, with the auto start sound (%d ms)" % t_auto,
      robot.enabled and t_auto == 5000 and sounds.played[-1][1] == "auto_start"
      and [k for _, k in sounds.played] == ["countdown"] * 4 + ["auto_start"]
      and [t - t_start for t, k in sounds.played] == [1000, 2000, 3000, 4000, 5000])
match_tick(1, drive=FORWARD)
check("...and the held stick drives the robot at once, the next tick (wheels %s)" % wheels(),
      all(w > 0 for w in wheels()))
check("...while the enable's homing runs - with the coral angle, in HANDOFF",
      SM.state == HANDOFF and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL)
t = match_until(lambda: SM.state == CORAL_IN_GRIPPER, 20000)
check("...then the handoff, inside autonomous: CORAL_IN_GRIPPER at %d ms" % t,
      SM.state == CORAL_IN_GRIPPER and t < 20000 and EL.fault is None)
t = match_until(lambda: not robot.enabled, 30000)
check("15 s of autonomous: DISABLED at %d ms, the auto end sound - the motors stopped" % t,
      t == 20000 and sounds.played[-1][1] == "auto_end" and all(w == 0.0 for w in wheels())
      and pulses() == expect(0))
t = match_until(lambda: robot.enabled, 30000)
check("5 s later (%d ms): ENABLED for teleop, the teleop start sound - and it homes, as every "
      "enable does" % t, t == 25000 and sounds.played[-1][1] == "teleop_start"
      and SM.activity() == "homing")
t = match_until(lambda: sounds.played[-1][1] == "endgame", 170000)
check("20 s before the end (%d ms): the endgame alert, still enabled" % t,
      t == 140000 and robot.enabled)
t = match_until(lambda: not robot.enabled, 170000)
check("2:15 of teleop (%d ms): DISABLED, the game end sound, the match over" % t,
      t == 160000 and sounds.played[-1][1] == "game_end" and game.match.phase == gm.OVER
      and pulses() == expect(0))
check("...the robot's state survives: still CORAL_IN_GRIPPER", SM.state == CORAL_IN_GRIPPER)
tick(n=2, light=ROOM); homing_done(); settle()
press("reset_state"); settle()
press("game_preload_coral")
check("the preload while ENABLED and homed: HANDOFF, and the handoff starts at once "
      "(HANDOFF has no pose to move to)", SM.state == HANDOFF and active() == "handoff")
until(lambda: SM.state == CORAL_IN_GRIPPER, 1000); settle()
check("...and completes", at(CORAL_IN_GRIPPER))
press("reset_state"); settle()

with patched(GAME_PRELOAD_STATE="CORAL_IN_GRIPPER"):
    tick(enabled=False, n=3, light=ROOM)
    t_start = CLOCK() + TICK
    game.on_telemetry(telemetry_now())
    check("GAME_PRELOAD_STATE = \"CORAL_IN_GRIPPER\" (the coral preloaded in the gripper) - "
          "Start, from EMPTY: the game starts", SM.state == EMPTY and game.start(t_start))
    acts = game.tick(CLOCK() + TICK)
    game.on_telemetry(telemetry_now())
    check("...the driver station does not take EMPTY as the preload done",
          acts == [PRELOAD_ACTION] and not game.preload_confirmed)
    tick(enabled=ds.enabled, extra=acts, light=ROOM); game.on_telemetry(telemetry_now())
    check("countdown: the robot DISABLED, and set to CORAL_IN_GRIPPER - nothing moves "
          "(confirmed by telemetry)", not robot.enabled and SM.state == CORAL_IN_GRIPPER
          and game.preload_confirmed and SM.active is None and pulses() == expect(0)
          and telemetry_now()["game_preload_state"] == CORAL_IN_GRIPPER)
    match_until(lambda: robot.enabled, 6000)
    check("auto: ENABLED - the enable's homing with the coral angle, still CORAL_IN_GRIPPER",
          SM.state == CORAL_IN_GRIPPER and SM.activity() == "homing"
          and ARM.target == constants.HOMING_ARM_ANGLE_WITH_CORAL)
    match_until(lambda: SM.activity() is None and at(CORAL_IN_GRIPPER), 20000)
    check("...then CORAL_IN_GRIPPER's pose, no handoff (%d ms after Start)" % (CLOCK() - t_start),
          SM.state == CORAL_IN_GRIPPER and at(CORAL_IN_GRIPPER) and CLOCK() - t_start < 20000
          and EL.fault is None)
    game.abort("test done"); match_tick(2)
    press("reset_state"); settle()
    press("game_preload_coral")
    check("the preload while ENABLED and homed: CORAL_IN_GRIPPER, moving to its pose",
          SM.state == CORAL_IN_GRIPPER and active() == "pose CORAL_IN_GRIPPER")
    settle(); press("reset_state"); settle()
with patched(GAME_PRELOAD_STATE="L4"):
    w = constants.check_fractions()
    press("game_preload_coral")
    check("GAME_PRELOAD_STATE neither of the two: check_fractions says so, and the preload "
          "is HANDOFF, the tested one", len(w) == 1 and "GAME_PRELOAD_STATE" in w[0]
          and SM.state == HANDOFF and telemetry_now()["game_preload_state"] == HANDOFF)
    until(lambda: SM.state == CORAL_IN_GRIPPER, 1000); settle()
press("reset_state"); settle()

# ================================================ the shipped tuning
print("\n== the shipped tuning, played through the simulator ==")
# The human's real numbers - constants.py and routines.py as committed - on
# the same simulated robot. The simulator's speeds are invented, so this is
# not a timing check; it catches a pose or routine that cannot complete
# (an unreachable target, a step that faults, a routine that never ends).
for k, v in SHIPPED_CONSTANTS.items(): setattr(constants, k, v)
for k, v in SHIPPED_ROUTINES.items(): setattr(routines, k, v)
PLANT.top = constants.ELEVATOR_MAX_COUNTS + 2.0
PLANT.jam = None
press("reset_state"); press("home_elevator"); homing_done(); settle()
check("shipped: homes and rests in EMPTY's pose %r" % (routines.POSES[EMPTY],),
      EL.homed and EL.fault is None and SM.state == EMPTY and at(EMPTY))
LEVEL_ACTION = {L1: "elevator_l1", L2: "elevator_l2", L3: "elevator_l3", L4: "elevator_l4"}
for level in (L1, L2, L3, L4):
    got = get_coral()
    press(LEVEL_ACTION[level]); settle()
    reached = SM.state == level and at(level)
    press("score")
    scoring = active() == "score " + level
    until(lambda: SM.state == EMPTY, 1500)
    homing_done(); settle()
    check("shipped: coral handed off%s, %s reached%s, scored%s, re-homed to EMPTY%s" % (
              "" if got else " (FAILED)", level, "" if reached else " (FAILED)",
              "" if scoring else " (FAILED)",
              "" if EL.fault is None else " - FAULT: %s" % EL.fault),
          got and reached and scoring and SM.state == EMPTY and EL.homed
          and EL.fault is None and at(EMPTY))

# ===================================================== the PC's bindings
print("\n== driver station bindings ==")
sys.path.insert(0, os.path.join(ROOT, "pc"))
from input.bindings import Bindings
class Snap:
    def __init__(s, buttons): s.axes, s.buttons = {}, buttons
# Which physical button does what is the driver's choice (bindings.json).
ACTIONS = json.load(open(os.path.join(ROOT, "pc/input/bindings.json")))["actions"]
BUTTON_FOR = dict((action, button) for button, action in ACTIONS.items())
SCORING = ("elevator_l1", "elevator_l2", "elevator_l3", "elevator_l4", "score", "home_elevator",
           "force_coral_in_gripper", "force_handoff")
for action in SCORING + ("reset_state", "reverse_gripper", "forward_gripper", "toggle_field_oriented"):
    button = BUTTON_FOR.get(action)
    b = Bindings(os.path.join(ROOT, "pc/input/bindings.json"))
    held, pressed, _ = b.actions_from(Snap({button: True}) if button else Snap({}))
    check("%s -> %s" % (button, action), button is not None and pressed == [action])
check("the Pico binds every scoring-end action as a PRESS",
      all(rc._bindings[a][0] == "pressed" for a in SCORING))
check("...and only home, force-CORAL_IN_GRIPPER and force-HANDOFF also work while disabled",
      [a for a in SCORING if rc._bindings[a][1].runsWhenDisabled()]
      == ["home_elevator", "force_coral_in_gripper", "force_handoff"])
check("R1 (reverse_gripper) and L3 (forward_gripper) are HELD bindings that do nothing while disabled",
      all(rc._bindings[a][0] == "held" and not rc._bindings[a][1].runsWhenDisabled()
          for a in ("reverse_gripper", "forward_gripper")))
check("...L3 is the left stick's click", BUTTON_FOR.get("forward_gripper") == "l3")

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
