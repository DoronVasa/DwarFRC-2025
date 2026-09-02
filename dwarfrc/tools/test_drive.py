"""Host-side test of the Phase 2 drivetrain math."""
import sys, os, types, math
ROOT = "/mnt/user-data/outputs/dwarfrc"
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

fails=[]
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ")+label)
    if not cond: fails.append(label)
def near(a,b,tol=1e-6): return abs(a-b)<tol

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
motors = build_drive_motors()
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
m = TB6612Motor("t", 5,4,3, speed_scale=120.0/330.0, min_duty=0.18)
check("zero stays zero (no floor applied to a stopped motor)", m.duty_for(0.0)==0.0)
check("smallest non-zero command lands just above the stiction floor",
      m.duty_for(0.001) > 0.18 and m.duty_for(0.001) < 0.19)
check("full command still reaches the matched ceiling",
      near(m.duty_for(1.0), 0.18 + (120/330)*0.82, 1e-9))
check("mapping is monotonic",
      all(m.duty_for(i/20) < m.duty_for((i+1)/20) for i in range(20)))
check("duty never exceeds 1.0", m.duty_for(5.0) <= 1.0)
m2 = TB6612Motor("t2", 5,4,3, speed_scale=1.0, min_duty=0.5)
check("clamps at 1.0 even with a large floor + full scale", m2.duty_for(1.0)==1.0)

print("\n== TB6612 pin behaviour ==")
Motor._registry=[]
m = TB6612Motor("m", pwm_gpio=5, in1_gpio=4, in2_gpio=3, brake=True)
m.set(0.5)
check("forward: IN1 high, IN2 low", m._in1.value()==1 and m._in2.value()==0)
check("forward: PWM duty tracks command", abs(m._pwm.duty_u16()/65535 - 0.5) < 0.01)
m.set(-0.5)
check("reverse: IN1 low, IN2 high", m._in1.value()==0 and m._in2.value()==1)
m.stop()
check("stop: duty zeroed FIRST, both IN high (short brake)",
      m._pwm.duty_u16()==0 and m._in1.value()==1 and m._in2.value()==1)
mc = TB6612Motor("c", 5,4,3, brake=False); mc.set(0.5); mc.stop()
check("coast mode: both IN low", mc._in1.value()==0 and mc._in2.value()==0)
mi = TB6612Motor("i", 5,4,3, inverted=True); mi.set(0.5)
check("inverted motor flips the IN pins", mi._in1.value()==0 and mi._in2.value()==1)
check("inverted motor reports the commanded sign, not the pin sign",
      mi.get()==0.5 and mi.duty()>0)
check("PWM frequency set from constants", m._pwm.freq()==constants.PWM_FREQ_HZ)
Motor._registry=[]
built = build_drive_motors()
check("every motor is stopped on construction",
      all(x.duty()==0.0 for x in built.values()))
check("motors land on the CSV pins (right pwm_a=GP5)",
      built['back_right'].gpio['pwm']==5 and built['back_right'].gpio['in1']==4)
check("front_left on left driver channel A (GP18/GP20/GP19)",
      built['front_left'].gpio['pwm']==18 and built['front_left'].gpio['in1']==20)

print("\n== drivetrain integration ==")
class FakeMag:
    def __init__(s): s.healthy=True; s.heading_rad=0.0; s.present=True
    def update(s, now=None): return True
    def age_ms(s, now=None): return 0
    def heading_deg(s): return math.degrees(s.heading_rad)
    def telemetry(s): return {"mag_ok": s.healthy}
Motor._registry=[]
dt = Drivetrain()
dt.motors = build_drive_motors()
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

print("\n== speed match disabled (after the motors are replaced) ==")
constants.SPEED_MATCH_ENABLED = False
Motor._registry=[]
m2 = build_drive_motors()
check("all scales return to 1.0", all(near(x.speed_scale,1.0) for x in m2.values()))
m2['front_left'].set(1.0); m2['front_right'].set(1.0)
check("both sides now command full duty", m2['front_left'].duty()==1.0 and m2['front_right'].duty()==1.0)
constants.SPEED_MATCH_ENABLED = True

print("\n"+"="*54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
