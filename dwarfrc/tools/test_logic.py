"""Host-side test of the hardware-independent Pico logic + PC shaping."""
import sys, os, types, json

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# --- stub the MicroPython-only bits so CPython can import the modules ---

import mp_stubs; mp_stubs.install()

import constants, clock
from comms import protocol
from control_state import ControlState
from comms.watchdog import LinkWatchdog
from command_based.scheduler import Scheduler
from command_based.command import (Command, InstantCommand, RunCommand,
                                   SequentialCommandGroup, ParallelCommandGroup)
from command_based.subsystem import Subsystem
from hal.motor import Motor, NullMotor
from robot_container import RobotContainer

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

print("\n== pin map vs docs/hardware/pinout.csv ==")
# constants.py is transcribed by hand from the CSV. Read the CSV and
# compare every entry, so the two cannot drift apart unnoticed.
import csv
csv_pins = {}
with open(os.path.join(ROOT, "docs/hardware/pinout.csv")) as f:
    for row in csv.reader(line for line in f if not line.startswith("#")):
        if len(row) >= 3 and row[2]:
            location = row[1] or row[0]          # "GP2", or "GPA0" for the expander
            csv_pins[row[2]] = location
def gp(n): return "GP%d" % n if isinstance(n, int) else n

# driver.channel -> the name the CSV gives that channel
CHANNEL_SIGNAL = {("left","a"):"Front Left", ("left","b"):"Back Left",
                  ("right","a"):"Front Right", ("right","b"):"Back Right",
                  ("mech","a"):"Intake", ("mech","b"):"Straightinator",
                  ("gripper","a"):"Gripper Roller"}
mismatch = []
for drv in constants.DRIVERS:
    for ch in ("a","b"):
        if drv["pwm_"+ch] is None:
            continue
        sig = CHANNEL_SIGNAL[(drv["name"], ch)]
        for key, csv_sig in (("pwm_"+ch, sig+" PWM"),
                             (ch+"in1", "%s %sIN1" % (sig, ch.upper())),
                             (ch+"in2", "%s %sIN2" % (sig, ch.upper()))):
            if csv_pins.get(csv_sig) != gp(drv[key]):
                mismatch.append("%s.%s=%s, CSV %s=%s" % (
                    drv["name"], key, gp(drv[key]), csv_sig, csv_pins.get(csv_sig)))
check("every motor channel (PWM + both IN bits) matches the CSV", mismatch == [])
for m in mismatch: print("   ->", m)
check("DRIVE_MOTORS maps each wheel to the channel the CSV names",
      all(CHANNEL_SIGNAL[constants.DRIVE_MOTORS[w]] == w.replace("_"," ").title()
          for w in constants.DRIVE_MOTORS))
check("MECHANISM_MOTORS names the channels the CSV calls Intake and Straightinator",
      CHANNEL_SIGNAL[constants.MECHANISM_MOTORS["intake"]] == "Intake"
      and CHANNEL_SIGNAL[constants.MECHANISM_MOTORS["straightinator"]] == "Straightinator")
check("no channel is named twice across DRIVE_MOTORS and MECHANISM_MOTORS",
      len(set(constants.DRIVE_MOTORS.values()) | set(constants.MECHANISM_MOTORS.values()))
      == len(constants.DRIVE_MOTORS) + len(constants.MECHANISM_MOTORS))
check("the unused gripper channel B is unwired in constants too",
      csv_pins.get("Gripper Roller BIN1") is None
      and constants.GRIPPER_DRIVER["pwm_b"] is None)

OTHER = (("I2C0 SDA", constants.I2C0_SDA), ("I2C0 SCL", constants.I2C0_SCL),
         ("Arm Angle Servo", constants.ARM_SERVO_PIN),
         ("Elevator Servo L", constants.ELEVATOR_SERVO_L_PIN),
         ("Elevator Servo R", constants.ELEVATOR_SERVO_R_PIN),
         ("RGB1 Red", constants.RGB1_PINS["r"]), ("RGB1 Green", constants.RGB1_PINS["g"]),
         ("RGB1 Blue", constants.RGB1_PINS["b"]), ("RGB2 Red", constants.RGB2_PINS["r"]),
         ("RGB2 Green", constants.RGB2_PINS["g"]), ("RGB2 Blue", constants.RGB2_PINS["b"]),
         ("RSL", constants.RSL_PIN),
         ("Elevator Encoder A", constants.ELEVATOR_ENCODER_A),
         ("Elevator Encoder B", constants.ELEVATOR_ENCODER_B),
         ("Coral Cradle Photoresistor", constants.CORAL_LDR_ADC_PIN))
bad = [(sig, gp(pin), csv_pins.get(sig)) for sig, pin in OTHER if csv_pins.get(sig) != gp(pin)]
check("servos, LEDs, RSL, encoder, LDR and I2C match the CSV", bad == [])
for m in bad: print("   ->", m)
csv_gpio = set(v for k, v in csv_pins.items() if v.startswith("GP") and v[2:].isdigit()
               and k not in ("SPARE", "DAMAGED"))
check("constants claim exactly the native pins the CSV uses (22)",
      set(gp(g) for _, g in constants.pin_claims()) == csv_gpio and len(csv_gpio) == 22)
csv_damaged = set()
with open(os.path.join(ROOT, "docs/hardware/pinout.csv")) as f:
    for row in csv.reader(line for line in f if not line.startswith("#")):
        if len(row) >= 3 and row[2] == "DAMAGED":
            csv_damaged.add(row[1])
check("pins the CSV marks DAMAGED are exactly constants.DAMAGED_GPIO (GP3)",
      csv_damaged == set(gp(g) for g in constants.DAMAGED_GPIO) == {"GP3"})
addr = {}                                    # addresses live in their own table
with open(os.path.join(ROOT, "docs/hardware/pinout.csv")) as f:
    for row in csv.reader(line for line in f if not line.startswith("#")):
        if len(row) >= 3 and row[2].startswith("0x"):
            addr[row[0]] = int(row[2], 16)
check("I2C addresses match the CSV (MAG 0x0E, MCP 0x20, INA 0x40)",
      addr == {"MAG3110": constants.MAG3110_ADDR, "MCP23017": constants.MCP23017_ADDR,
               "INA226": constants.INA226_ADDR})

print("\n== pin map guards ==")
pw = constants.check_pwm_conflicts()
for c in pw: print("   ->", c)
check("no PWM slice conflicts in the rev 2026-10b map", pw == [])
pc_ = constants.check_pin_claims()
for c in pc_: print("   ->", c)
check("no GPIO or expander bit claimed twice", pc_ == [])
check("the RGB red pair really does share a compare register (allowed, not missed)",
      constants.pwm_slice(constants.RGB1_PINS["r"]) == constants.pwm_slice(constants.RGB2_PINS["r"]))

def with_patch(obj, key, value, fn):
    if isinstance(obj, dict):
        old = obj[key]; obj[key] = value
        try: return fn()
        finally: obj[key] = old
    old = getattr(obj, key); setattr(obj, key, value)
    try: return fn()
    finally: setattr(obj, key, old)
r = with_patch(constants.LEFT_DRIVER, "pwm_a", 20, constants.check_pwm_conflicts)
check("guard is real: two motors on one compare register (GP20 vs GP4, 2A) caught",
      any("2A" in w and "locked" in w for w in r))
r = with_patch(constants.RIGHT_DRIVER, "pwm_b", 11, constants.check_pwm_conflicts)
check("guard is real: a 20kHz motor on the 50Hz servo slice caught",
      any("frequency" in w for w in r))
r = with_patch(constants.GRIPPER_DRIVER, "ain2", "GPA0", constants.check_pin_claims)
check("guard is real: one expander bit on two motors caught",
      any("GPA0" in w for w in r))
r = with_patch(constants, "RSL_PIN", 25, constants.check_pin_claims)
check("guard is real: a radio-owned GPIO caught", any("GP25" in w for w in r))
r = with_patch(constants.RIGHT_DRIVER, "pwm_a", 3, constants.check_pin_claims)
check("guard is real: putting front right back on damaged GP3 is caught",
      any("GP3" in w and "damaged" in w for w in r))
r = with_patch(constants, "RSL_PIN", 2, constants.check_pin_claims)
check("guard is real: a GPIO claimed twice caught", any("GP2 claimed" in w for w in r))

print("\n== protocol validation ==")
good = {"type":"control","seq":1,"enabled":True,
        "drive":{"vx":0.5,"vy":-0.2,"omega":0.1},
        "actions_held":["a"],"actions_pressed":[],"actions_released":[]}
check("accepts a good frame", protocol.validate_control(good) is not None)
check("rejects wrong type", protocol.validate_control({"type":"log","seq":1}) is None)
check("rejects missing seq", protocol.validate_control({"type":"control"}) is None)
check("missing enabled -> DISABLED",
      protocol.validate_control({"type":"control","seq":1})["enabled"] is False)
check("string enabled -> DISABLED",
      protocol.validate_control({"type":"control","seq":1,"enabled":"true"})["enabled"] is False)
huge = protocol.validate_control({"type":"control","seq":1,"drive":{"vx":99.0}})
check("clamps out-of-range axis", huge["vx"] == 1.0)
nan = protocol.validate_control({"type":"control","seq":1,"drive":{"vx":"fast"}})
check("non-numeric axis -> 0", nan["vx"] == 0.0)
check("survives truncated json", protocol.decode(b'{"type":"contr') == [])
check("parses multiple lines per datagram",
      len(protocol.decode(b'{"type":"log","a":1}\n{"type":"log","a":2}\n')) == 2)

print("\n== control state ==")
st = ControlState()
st.apply(protocol.validate_control(dict(good, seq=10)), 1000, ("1.2.3.4",5801))
check("accepts first frame", st.seq == 10 and st.frames_rx == 1)
st.apply(protocol.validate_control(dict(good, seq=9)), 1010, ("1.2.3.4",5801))
check("drops reordered older frame", st.seq == 10 and st.frames_stale_dropped == 1)
st.apply(protocol.validate_control(dict(good, seq=11)), 1020, ("1.2.3.4",5801))
check("accepts newer frame", st.seq == 11)
st.apply(protocol.validate_control(dict(good, seq=1)), 1030, ("1.2.3.4",5801))
check("low seq soon after a good frame is still treated as reordering", st.seq == 11)
st.apply(protocol.validate_control(dict(good, seq=1)), 2000, ("1.2.3.4",5801))
check("low seq after a >watchdog gap resyncs (PC app restarted)", st.seq == 1)
st.zero_inputs()
check("zero_inputs clears sticks and edges",
      st.vx == 0 and st.actions_held == () and st.take_edges() == ([],[]))

print("\n== watchdog ==")
wd = LinkWatchdog(250)
fresh = ControlState()
check("trips before any frame ever arrives", wd.is_stale(fresh, 0))
fresh.apply(protocol.validate_control(good), 1000, None)
check("clear at 100ms age", not wd.is_stale(fresh, 1100))
check("clear at 249ms age", not wd.is_stale(fresh, 1249))
check("trips at 251ms age", wd.is_stale(fresh, 1251))
_, changed = wd.update(fresh, 1100); wd.update(fresh, 1120)
tripped, changed2 = wd.update(fresh, 1400)
check("reports the trip edge exactly once", tripped and changed2)
_, changed3 = wd.update(fresh, 1500)
check("does not re-report while still tripped", not changed3)

print("\n== motors + failsafe ==")
Motor._registry = []
m1, m2 = NullMotor("front_left"), NullMotor("back_right")
m1.set(0.8); m2.set(-0.4)
check("motors hold demand", m1.get() == 0.8)
Motor.stop_all()
check("stop_all zeroes every registered motor", m1.get() == 0.0 and m2.get() == 0.0)
m1.set(5.0); check("clamps above 1.0", m1.get() == 1.0)
m1.set(float('nan')); check("NaN -> 0", m1.get() == 0.0)
m1.set("banana"); check("garbage -> 0", m1.get() == 0.0)

print("\n== scheduler ==")
class FakeSub(Subsystem):
    def __init__(s, n): Subsystem.__init__(s, n); s.stops = 0; s.ticks = 0
    def periodic(s): s.ticks += 1
    def stop(s): s.stops += 1

sched = Scheduler()
arm = sched.register_subsystem(FakeSub("arm"))
elev = sched.register_subsystem(FakeSub("elevator"))
log = []
c1 = RunCommand(lambda: log.append("c1"), (arm,), name="C1")
c2 = RunCommand(lambda: log.append("c2"), (arm,), name="C2")

check("refuses to schedule while disabled", sched.schedule(c1) is False)
sched.set_enabled(True)
check("schedules when enabled", sched.schedule(c1) is True)
sched.run()
check("runs the command", log == ["c1"])
sched.schedule(c2)
check("second command displaces the first (same requirement)",
      sched.is_scheduled(c2) and not sched.is_scheduled(c1))
sched.run()
check("only the winner executes", log == ["c1","c2"])
check("periodic runs for all subsystems", arm.ticks == 2 and elev.ticks == 2)
sched.set_enabled(False)
check("disabling cancels running commands", not sched.is_scheduled(c2))
sched.run(); log_len = len(log); sched.run()
check("no commands execute while disabled", len(log) == log_len)
check("periodic still runs while disabled", arm.ticks == 4)
sched.stop_all_subsystems()
check("stop_all_subsystems hits every subsystem", arm.stops == 1 and elev.stops == 1)

print("\n== command groups ==")
order = []
seq_cmd = SequentialCommandGroup(
    InstantCommand(lambda: order.append("first")),
    InstantCommand(lambda: order.append("second")), name="Seq")
sched.set_enabled(True); sched.schedule(seq_cmd)
for _ in range(4): sched.run()
check("sequential group runs in order", order == ["first","second"])
check("sequential group finishes", not sched.is_scheduled(seq_cmd))

par = []
par_cmd = ParallelCommandGroup(
    RunCommand(lambda: par.append("arm"), (arm,)),
    RunCommand(lambda: par.append("elev"), (elev,)), name="Par")
sched.schedule(par_cmd); sched.run()
check("parallel group runs members together", set(par) == {"arm","elev"})
check("parallel group unions requirements",
      set(par_cmd.getRequirements()) == {arm, elev})
try:
    ParallelCommandGroup(RunCommand(lambda: None,(arm,)), RunCommand(lambda: None,(arm,)))
    check("rejects parallel members sharing a subsystem", False)
except ValueError:
    check("rejects parallel members sharing a subsystem", True)

print("\n== robot container bindings ==")
sched2 = Scheduler()
st2 = ControlState()
rc = RobotContainer(sched2, st2)
sub = sched2.register_subsystem(FakeSub("intake"))
hits = []
rc.bind_toggle("intake_toggle", RunCommand(lambda: hits.append(1), (sub,), name="Intake"))
sched2.set_enabled(True)
st2.apply(protocol.validate_control(
    {"type":"control","seq":1,"enabled":True,"actions_pressed":["intake_toggle"],
     "actions_held":["intake_toggle"]}), 0, None)
rc.poll(True); sched2.run()
check("toggle press starts the command", len(hits) == 1)
st2.apply(protocol.validate_control(
    {"type":"control","seq":2,"enabled":True,"actions_pressed":["intake_toggle"]}), 0, None)
rc.poll(True); sched2.run()
check("second press stops it", len(hits) == 1)
st2.apply(protocol.validate_control(
    {"type":"control","seq":3,"enabled":True,"actions_pressed":["nonexistent"]}), 0, None)
rc.poll(True)
check("unbound action counted, not crashed", rc.unbound_actions.get("nonexistent") == 1)
st2.apply(protocol.validate_control(
    {"type":"control","seq":4,"enabled":False,"actions_pressed":["intake_toggle"]}), 0, None)
rc.poll(False)
check("edges pressed while disabled do not fire later", len(hits) == 1)

print("\n== PC-side shaping ==")
sys.path.insert(0, os.path.join(ROOT, "pc"))
from input.bindings import Bindings, _deadband
class Snap:
    def __init__(s, axes, buttons): s.axes, s.buttons = axes, buttons
b = Bindings(os.path.join(ROOT, "pc/input/bindings.json"))
check("loads bindings.json", b.error is None)
s = Snap({"left_y":-1.0,"left_x":0.0,"right_x":0.0}, {})
vx, vy, om = b.drive_from(s)
check("full forward stick -> vx +1.0", abs(vx - 1.0) < 1e-6)
s = Snap({"left_y":0.0,"left_x":-1.0,"right_x":0.0}, {})
check("stick LEFT -> +vy (WPILib: +y is left)", b.drive_from(s)[1] > 0.99)
s = Snap({"left_y":0.0,"left_x":0.0,"right_x":-1.0}, {})
check("stick right-x LEFT -> +omega (CCW positive)", b.drive_from(s)[2] > 0)
s = Snap({"left_y":0.05,"left_x":0.05,"right_x":0.05}, {})
check("deadband kills small noise", b.drive_from(s) == (0.0, 0.0, 0.0))
check("deadband edge is continuous", abs(_deadband(0.0801, 0.08)) < 0.002)
s = Snap({"left_y":-0.5,"left_x":0,"right_x":0}, {})
expected = ((0.5 - 0.08) / 0.92) ** 2   # deadband rescale, then square
check("square curve applied after deadband rescale",
      abs(b.drive_from(s)[0] - expected) < 1e-6)
s = Snap({}, {"options": True})
held, pressed, released = b.actions_from(s)
check("button -> logical action",
      held == ["reset_field_forward"] and pressed == ["reset_field_forward"])
held, pressed, released = b.actions_from(s)
check("held does not re-fire press edge",
      held == ["reset_field_forward"] and pressed == [])
held, pressed, released = b.actions_from(Snap({}, {"options": False}))
check("release edge emitted once",
      released == ["reset_field_forward"] and held == [])

import protocol as pc_protocol
msg = pc_protocol.make_control(1, True, 0.5, 0, 0, ["a"], [[7, "a", 1], [8, "b", 0]])
rt = protocol.validate_control(pc_protocol.decode(pc_protocol.encode(msg))[0])
check("PC frame round-trips through Pico validator", rt is not None and rt["vx"] == 0.5)
check("...button events too: numbered, in order, press or release",
      rt["events"] == [(7, "a", True), (8, "b", False)])
check("both sides speak the same protocol version",
      pc_protocol.PROTOCOL_VERSION == constants.PROTOCOL_VERSION == 2)

print("\n" + "="*54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
