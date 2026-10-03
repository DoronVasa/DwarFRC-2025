"""Host-side test of the Phase 2 drivetrain math."""
import sys, os, types, math
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs
machine = mp_stubs.install()
Pin, PWM = mp_stubs.Pin, mp_stubs.PWM

import constants
from subsystems.drivetrain import (Drivetrain, mecanum_wheel_speeds,
                                   field_to_robot, WHEELS)
from hal.motor import Motor
from hal.tb6612 import TB6612Motor, build_drive_motors
from hal.mag3110 import wrap_pi, _signed16
from hal.mcp23017 import MCP23017, parse_bit, bit_name
from hal.output_bit import NativeBit, make_output
import hal.mcp23017 as mcp_module

fails=[]
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ")+label)
    if not cond: fails.append(label)
def near(a,b,tol=1e-6): return abs(a-b)<tol


class FakeMCPBus:
    """An MCP23017 at 0x20 on a fake I2C bus. Registers behave as on the
    chip with IOCON.BANK=0 (sequential writes fill A then B); a GPIO read
    returns the pad levels, i.e. the latch plus anything `stuck_high`.
    `dead` makes every transaction fail the way a NACK or timeout does."""
    def __init__(s):
        s.reset(); s.dead = False; s.stuck_high = 0; s.log = []; s.attempts = 0
    def reset(s):                       # power-on: all inputs, latch 0
        s.regs = bytearray(0x16); s.regs[0] = s.regs[1] = 0xFF
    def writeto_mem(s, addr, reg, data):
        s.attempts += 1
        if s.dead or addr != 0x20: raise OSError(5)
        for i, b in enumerate(data): s.regs[reg + i] = b
        s.log.append((reg, bytes(data)))
    def readfrom_mem(s, addr, reg, n):
        s.attempts += 1
        if s.dead or addr != 0x20: raise OSError(5)
        if reg == 0x12:
            pads = s.olat() | s.stuck_high
            return bytes([pads & 0xFF, pads >> 8][:n])
        return bytes(s.regs[reg:reg + n])
    def olat(s): return s.regs[0x14] | (s.regs[0x15] << 8)
    def iodir(s): return s.regs[0x00] | (s.regs[0x01] << 8)
    def pin(s, n): return (s.olat() >> n) & 1

def new_mcp():
    bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init(); return mcp

# The expander's retry window runs on now_ms(); give the tests a clock
# they can move by hand.
CLOCK = [0]
mcp_module.now_ms = lambda: CLOCK[0]

print("\n== mecanum kinematics (normalized, X-roller) ==")
s = mecanum_wheel_speeds(1.0, 0, 0)
check("pure forward: all four wheels forward, equal",
      all(near(v,1.0) for v in s.values()))
s = mecanum_wheel_speeds(-1.0, 0, 0)
check("pure reverse: all four backward", all(near(v,-1.0) for v in s.values()))
s = mecanum_wheel_speeds(0, 1.0, 0)
check("strafe LEFT (+vy): FL/BR back, FR/BL forward",
      near(s['front_left'],-1) and near(s['back_right'],-1)
      and near(s['front_right'],1) and near(s['back_left'],1))
s = mecanum_wheel_speeds(0, -1.0, 0)
check("strafe RIGHT (-vy): mirror of the above",
      near(s['front_left'],1) and near(s['front_right'],-1))
s = mecanum_wheel_speeds(0, 0, 1.0)
check("rotate CCW (+omega): left side back, right side forward",
      near(s['front_left'],-1) and near(s['back_left'],-1)
      and near(s['front_right'],1) and near(s['back_right'],1))

s = mecanum_wheel_speeds(1.0, 1.0, 1.0)
check("saturating input stays within [-1,1]",
      all(-1.0-1e-9 <= v <= 1.0+1e-9 for v in s.values()))
raw = {"front_left":1-1-1,"front_right":1+1+1,"back_left":1+1-1,"back_right":1-1+1}
peak = max(abs(v) for v in raw.values())
check("desaturation preserves wheel RATIOS (direction of travel)",
      all(near(s[w], raw[w]/peak) for w in WHEELS))
s = mecanum_wheel_speeds(0.5, 0.25, 0.1)
check("non-saturating input is left untouched", near(s['front_left'], 0.5-0.25-0.1))

print("\n== field-oriented transform ==")
vx,vy = field_to_robot(1.0, 0.0, 0.0)
check("heading 0: field frame == robot frame", near(vx,1) and near(vy,0))
vx,vy = field_to_robot(1.0, 0.0, math.radians(90))
check("robot turned 90deg CCW, stick forward -> robot drives RIGHT (-vy)",
      near(vx,0,1e-9) and near(vy,-1.0,1e-9))
vx,vy = field_to_robot(1.0, 0.0, math.radians(180))
check("robot turned 180, stick forward -> robot drives backward",
      near(vx,-1.0,1e-9) and near(vy,0,1e-9))
vx,vy = field_to_robot(1.0, 0.0, math.radians(-90))
check("robot turned 90deg CW, stick forward -> robot drives LEFT (+vy)",
      near(vx,0,1e-9) and near(vy,1.0,1e-9))
for deg in (0,37,90,144,180,-60):
    vx,vy = field_to_robot(0.6,-0.3, math.radians(deg))
    if not near(math.hypot(vx,vy), math.hypot(0.6,-0.3), 1e-9):
        check("rotation preserves vector magnitude at %d deg" % deg, False); break
else:
    check("rotation preserves vector magnitude at every angle", True)

print("\n== heading wrap ==")
check("wrap_pi(+190deg) -> -170deg", near(math.degrees(wrap_pi(math.radians(190))), -170, 1e-9))
check("wrap_pi(-190deg) -> +170deg", near(math.degrees(wrap_pi(math.radians(-190))), 170, 1e-9))
check("wrap_pi(+540deg) -> +180deg", near(abs(math.degrees(wrap_pi(math.radians(540)))), 180, 1e-9))
check("signed16 handles negatives", _signed16(0xFF,0xFF)==-1 and _signed16(0x7F,0xFF)==32767)

print("\n== speed matching (fast pair held back to the slow pair) ==")
Motor._registry=[]
motors = build_drive_motors(new_mcp())
check("four motors built", len(motors)==4)
# Derived from constants, not hardcoded: which side is slow is a wiring
# fact that can change, but the invariant never does.
RPM = constants.MOTOR_FREE_RPM
slowest = min(RPM.values())
check("the slowest wheel runs at full scale",
      all(near(motors[n].speed_scale, 1.0) for n in RPM if RPM[n] == slowest))
check("every other wheel is scaled by slowest/its_own_rpm",
      all(near(motors[n].speed_scale, slowest/RPM[n], 1e-9) for n in RPM))
slow_name = min(RPM, key=lambda n: RPM[n])
fast_name = max(RPM, key=lambda n: RPM[n])
fl, fr = motors[fast_name], motors[slow_name]
fl.set(1.0); fr.set(1.0)
check("fast wheel held back to %.3f duty, slow wheel at 1.0" % (slowest/RPM[fast_name]),
      near(fl.duty(), slowest/RPM[fast_name], 1e-9) and near(fr.duty(), 1.0))
fast_rpm = fl.duty()*RPM[fast_name]
slow_rpm = fr.duty()*RPM[slow_name]
print("     -> %s %.1f RPM, %s %.1f RPM" % (fast_name, fast_rpm, slow_name, slow_rpm))
check("every wheel reaches the SAME ground RPM at full command",
      near(fast_rpm, slow_rpm, 1e-6))
fl.set(0.5); fr.set(0.5)
check("and at half command",
      near(fl.duty()*RPM[fast_name], fr.duty()*RPM[slow_name], 1e-6))
fl.set(-0.5)
check("sign preserved through the scaling", fl.duty() < 0)
fl.set(0.0)
check("zero command -> zero duty", fl.duty()==0.0)

print("\n== stiction feedforward ==")
m = TB6612Motor("t", 5, NativeBit(4), NativeBit(3), speed_scale=120.0/330.0, min_duty=0.18)
check("zero stays zero (no floor applied to a stopped motor)", m.duty_for(0.0)==0.0)
check("smallest non-zero command lands just above the stiction floor",
      m.duty_for(0.001) > 0.18 and m.duty_for(0.001) < 0.19)
check("full command still reaches the matched ceiling",
      near(m.duty_for(1.0), 0.18 + (120/330)*0.82, 1e-9))
check("mapping is monotonic",
      all(m.duty_for(i/20) < m.duty_for((i+1)/20) for i in range(20)))
check("duty never exceeds 1.0", m.duty_for(5.0) <= 1.0)
m2 = TB6612Motor("t2", 5, NativeBit(4), NativeBit(3), speed_scale=1.0, min_duty=0.5)
check("clamps at 1.0 even with a large floor + full scale", m2.duty_for(1.0)==1.0)

print("\n== MCP23017 expander ==")
check("bit names parse as the CSV spells them",
      parse_bit("GPA0")==0 and parse_bit("GPA7")==7
      and parse_bit("GPB0")==8 and parse_bit("GPB7")==15)
check("bit_name round-trips all 16", all(parse_bit(bit_name(i))==i for i in range(16)))
bad_ok = True
for bad in ("GPC0", "GPA8", "gpa0", "GPA", 3, "GPB10"):
    try: parse_bit(bad); bad_ok = False
    except ValueError: pass
check("malformed bit names are rejected, not guessed at", bad_ok)

bus = FakeMCPBus(); bus.regs[0x14] = 0xFF   # stale latch, as after a soft reboot
mcp = MCP23017(bus)
check("init succeeds with the chip present", mcp.init() and mcp.healthy)
check("init latches every output LOW before making any pin an output",
      bus.log[0] == (0x14, b"\x00\x00") and bus.log[1] == (0x00, b"\x00\x00"))
check("all 16 pins end up outputs, all low", bus.iodir()==0 and bus.olat()==0)
dead = FakeMCPBus(); dead.dead = True
m_dead = MCP23017(dead)
check("init on a dead bus returns False instead of raising",
      m_dead.init() is False and not m_dead.healthy and m_dead.error)

n = len(bus.log)
mcp.write_bit(9, 1)
check("a GPB bit writes OLATB, one byte", bus.log[-1] == (0x15, b"\x02"))
mcp.write_bit(3, 1)
check("writing port A leaves port B alone", bus.pin(9)==1 and bus.pin(3)==1)
n = len(bus.log)
mcp.write_bit(3, 1); mcp.write_bit(9, 1)
check("re-writing an unchanged bit costs no bus traffic", len(bus.log)==n)

check("make_output: int -> native Pico pin",
      isinstance(make_output(4), NativeBit) and make_output(4).label=="GP4")
b10 = make_output("GPB2", mcp)
check("make_output: 'GPB2' -> expander bit 10", b10.index==10 and b10.label=="MCP GPB2")
try:
    make_output("GPA0"); check("an expander bit without an expander is refused", False)
except ValueError:
    check("an expander bit without an expander is refused", True)

print("\n== TB6612 pin behaviour (direction bits on the expander) ==")
Motor._registry=[]
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
m = TB6612Motor("m", pwm_gpio=2, in1=mcp.bit(0), in2=mcp.bit(1), brake=True)
m.set(0.5)
check("forward: IN1 high, IN2 low - on the chip, not just the shadow",
      bus.pin(0)==1 and bus.pin(1)==0)
check("forward: PWM duty tracks command", abs(m._pwm.duty_u16()/65535 - 0.5) < 0.01)
m.set(-0.5)
check("reverse: IN1 low, IN2 high", bus.pin(0)==0 and bus.pin(1)==1)
m.stop()
check("stop: duty zeroed, both IN high (short brake)",
      m._pwm.duty_u16()==0 and bus.pin(0)==1 and bus.pin(1)==1)
mc = TB6612Motor("c", 3, mcp.bit(2), mcp.bit(3), brake=False); mc.set(0.5); mc.stop()
check("coast mode: both IN low", bus.pin(2)==0 and bus.pin(3)==0)
mi = TB6612Motor("i", 4, mcp.bit(4), mcp.bit(5), inverted=True); mi.set(0.5)
check("inverted motor flips the IN pins", bus.pin(4)==0 and bus.pin(5)==1)
check("inverted motor reports the commanded sign, not the pin sign",
      mi.get()==0.5 and mi.duty()>0)
check("PWM frequency set from constants", m._pwm.freq()==constants.PWM_FREQ_HZ)
m.set(0.7)                       # leave brake: this one write is expected
n = len(bus.log)
for _ in range(10): m.set(0.7); m.set(0.3)
check("steady driving in one direction costs no I2C traffic", len(bus.log)==n)
mn = TB6612Motor("n", 5, NativeBit(20), NativeBit(21)); mn.set(-0.4)
check("native direction pins still work (an int in the pin map)",
      mn._in1.value()==0 and mn._in2.value()==1)

Motor._registry=[]
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
built = build_drive_motors(mcp)
check("every motor is stopped on construction",
      all(x.duty()==0.0 and x._pwm.duty_u16()==0 for x in built.values()))
check("...and short-braked: all eight drivetrain IN bits latched high",
      bus.olat() & 0xFF == 0xFF and bus.olat() >> 8 == 0)
WIRING = {"front_left":  {"pwm":"GP2", "in1":"MCP GPA0", "in2":"MCP GPA1"},
          "back_left":   {"pwm":"GP4", "in1":"MCP GPA2", "in2":"MCP GPA3"},
          "front_right": {"pwm":"GP19","in1":"MCP GPA4", "in2":"MCP GPA5"},
          "back_right":  {"pwm":"GP5", "in1":"MCP GPA6", "in2":"MCP GPA7"}}
check("motors land on the rev 2026-10b pins (pinout.csv)",
      all(built[w].wiring == WIRING[w] for w in WIRING))
built["back_right"].set(1.0)
check("back_right forward drives GPA6 high, GPA7 low",
      bus.pin(6)==1 and bus.pin(7)==0)
try:
    Motor._registry=[]
    build_drive_motors(); check("building the drivetrain without the expander fails loudly", False)
except ValueError:
    check("building the drivetrain without the expander fails loudly", True)

print("\n== I2C failure: the expander drops out mid-drive ==")
Motor._registry=[]
CLOCK[0] = 0
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
fl = TB6612Motor("fl", 2, mcp.bit(0), mcp.bit(1))
br = TB6612Motor("br", 5, mcp.bit(6), mcp.bit(7))
fl.set(0.6); br.set(0.6)
bus.dead = True
try:
    fl.set(-0.6); raised = False
except Exception:
    raised = True
check("a failed direction write does not raise out of set()", not raised)
check("...and the motor refuses to drive: PWM held at 0",
      fl._pwm.duty_u16()==0 and fl.duty()==0.0 and fl.direction_faults==1)
check("(the latch still says FORWARD - duty now would have driven it the wrong way)",
      bus.pin(0)==1 and bus.pin(1)==0)
check("expander marks itself unhealthy and says why", not mcp.healthy and mcp.error)
fl.set(0.6)
check("even the latched direction is refused while the expander is down",
      fl._pwm.duty_u16()==0)
n = bus.attempts
for _ in range(20): fl.set(0.6); br.set(-0.6); fl.stop()
check("inside the retry window the dead bus is not touched at all", bus.attempts==n)
try:
    br.stop(); raised = False
except Exception:
    raised = True
check("stop() never raises on a dead bus", not raised and br._pwm.duty_u16()==0)
Motor._registry=[]
ms = [TB6612Motor("s%d"%i, 2+i, mcp.bit(2*i), mcp.bit(2*i+1)) for i in range(3)]
bus.dead = False; mcp.init()
for x in ms: x.set(0.8)
bus.dead = True; CLOCK[0] += 10_000
Motor.stop_all()
check("Motor.stop_all() zeroes EVERY motor's PWM with the bus dead",
      all(x._pwm.duty_u16()==0 for x in ms))

Motor._registry=[]
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
fl = TB6612Motor("fl", 2, mcp.bit(0), mcp.bit(1))
bus.dead = True; fl.set(0.5)
bus.dead = False; bus.reset()           # chip re-powered: every pin an input again
CLOCK[0] += constants.MCP23017_RETRY_MS - 1
fl.set(0.5)
check("no retry before MCP23017_RETRY_MS", not mcp.healthy and fl._pwm.duty_u16()==0)
CLOCK[0] += 1
fl.set(0.5)
check("after the window it re-inits (pins outputs again) and drives",
      mcp.healthy and bus.iodir()==0 and bus.pin(0)==1 and bus.pin(1)==0
      and fl._pwm.duty_u16() > 0)

print("\n== drivetrain integration ==")
class FakeMag:
    def __init__(s): s.healthy=True; s.heading_rad=0.0; s.present=True
    def update(s, now=None): return True
    def age_ms(s, now=None): return 0
    def heading_deg(s): return math.degrees(s.heading_rad)
    def telemetry(s): return {"mag_ok": s.healthy}
Motor._registry=[]
class FakeTelemetry:
    def __init__(s): s.logs = []; s.providers = []
    def log(s, level, msg): s.logs.append((level, msg))
    def add_provider(s, fn): s.providers.append(fn)
tel = FakeTelemetry()
bus = FakeMCPBus(); mcp = MCP23017(bus); mcp.init()
dt = Drivetrain(telemetry=tel, expander=mcp)
dt.motors = build_drive_motors(mcp)
dt._direction_ok = True
dt.mag = FakeMag()
dt.periodic()
check("forward captured from the first healthy reading", dt.field_forward_rad==0.0)

dt.drive(1.0, 0, 0)
check("field frame active when heading is healthy", dt._using_field_frame)
check("heading == forward: all wheels forward", all(v>0 for v in dt._wheel_speeds.values()))

# robot physically rotated 90deg CCW; operator still pushes stick "away"
dt.mag.heading_rad = math.radians(90)
dt.drive(1.0, 0, 0)
s = dt._wheel_speeds
check("robot turned 90 CCW, stick forward -> base strafes RIGHT in its own frame",
      near(s['front_left'],1.0,1e-9) and near(s['front_right'],-1.0,1e-9)
      and near(s['back_left'],-1.0,1e-9) and near(s['back_right'],1.0,1e-9))

dt.reset_field_forward()
dt.drive(1.0, 0, 0)
check("re-zeroing forward at the new heading makes stick-forward drive straight again",
      all(near(v,1.0,1e-9) for v in dt._wheel_speeds.values()))

dt.mag.healthy = False
dt.drive(1.0, 0, 0)
check("unhealthy magnetometer -> silent fallback to robot-oriented",
      dt._using_field_frame is False
      and all(near(v,1.0) for v in dt._wheel_speeds.values()))
dt.mag.healthy = True
dt.set_field_oriented(False)
dt.drive(1.0, 0, 0)
check("field-oriented toggled off -> robot frame", dt._using_field_frame is False)
dt.set_field_oriented(True)

dt.mag.heading_rad = math.radians(37)
dt.drive(0.8, 0.2, 0.3)
check("omega is NOT rotated into the field frame",
      near(dt._commanded[2], 0.3))
dt.stop()
check("stop zeroes every wheel and every motor",
      all(v==0.0 for v in dt._wheel_speeds.values())
      and all(m.duty()==0.0 for m in dt.motors.values()))
t = dt.telemetry()
check("telemetry exposes heading, forward, frame and speed_match",
      set(("heading_deg","field_forward_deg","field_frame_active","speed_match",
           "wheel_speeds","wheel_duty")) <= set(t))

dt.mag.heading_rad = dt.field_forward_rad
bus.dead = True
dt.drive(0.5, 0, 0); dt.drive(-0.5, 0, 0)
dt.periodic(); dt.periodic()
errors = [m for lvl, m in tel.logs if lvl == "ERROR" and "MCP23017" in m]
check("losing the expander is logged ONCE as an ERROR, not every tick", len(errors)==1)
check("...and every wheel is held at zero duty",
      all(m.duty()==0.0 for m in dt.motors.values()))
bus.dead = False; CLOCK[0] += constants.MCP23017_RETRY_MS
dt.drive(-0.5, 0, 0); dt.periodic()
check("recovery is logged and the wheels drive again",
      any(lvl == "INFO" and "MCP23017" in m for lvl, m in tel.logs)
      and all(m.duty() < 0 for m in dt.motors.values()))
dt.stop()

print("\n== speed match disabled (after the motors are replaced) ==")
constants.SPEED_MATCH_ENABLED = False
Motor._registry=[]
m2 = build_drive_motors(new_mcp())
check("all scales return to 1.0", all(near(x.speed_scale,1.0) for x in m2.values()))
m2['front_left'].set(1.0); m2['front_right'].set(1.0)
check("both sides now command full duty", m2['front_left'].duty()==1.0 and m2['front_right'].duty()==1.0)
constants.SPEED_MATCH_ENABLED = True

print("\n== boot with nothing answering on I2C ==")
# mp_stubs' I2C refuses every transaction - no MCP23017, no MAG3110.
# The robot must still boot, say why it cannot drive, and hold still.
from robot_container import RobotContainer
from command_based import scheduler as scheduler_module
from control_state import ControlState
Motor._registry=[]
tel = FakeTelemetry()
rc = RobotContainer(scheduler_module.Scheduler(), ControlState(), tel)
try:
    rc.setup(); booted = True
except Exception as e:
    booted = False; print("     ->", repr(e))
check("RobotContainer.setup() completes with the expander missing", booted)
check("...logs the expander failure as an ERROR",
      any(lvl=="ERROR" and "MCP23017" in m for lvl, m in tel.logs))
rc.drivetrain.drive(1.0, 0, 0)
check("...and every wheel refuses to drive",
      len(Motor.all())==4 and all(m._pwm.duty_u16()==0 for m in Motor.all()))

print("\n== motor_bench (host-side smoke test) ==")
import motor_bench as mb
check("bench names drivetrain channels by motor",
      mb._channel("back_right")["pwm"]==5 and mb._channel("back_right")["in1"]=="GPA6")
check("bench reaches mechanism channels as driver.channel",
      mb._channel("mech.a")["pwm"]==6 and mb._channel("mech.b")["in2"]=="GPB3"
      and mb._channel("gripper.a")["in1"]=="GPB4")
for bad in ("gripper.b", "nosuch.a", "left.c", "front_left.a.b"):
    try: mb._channel(bad); ok = False
    except ValueError: ok = True
    if not ok: break
check("bench refuses unwired or unknown channels", ok)
mb._i2c = FakeMCPBus(); mb._mcp = None
res = mb.readback("front_left")
check("bench readback passes on a healthy expander", res == {"IN1": True, "IN2": True})
mb._i2c.stuck_high = 1 << 1      # GPA1 = front_left IN2, held high externally
res = mb.readback("front_left")
check("bench readback catches a pin held high outside the chip (the section 13 bug)",
      res == {"IN1": True, "IN2": False})
mb._i2c.stuck_high = 0
mb.spin("back_left", dwell=0, pause=0)
check("bench spin leaves the channel released (IN low)",
      mb._i2c.pin(2)==0 and mb._i2c.pin(3)==0)

print("\n"+"="*54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
