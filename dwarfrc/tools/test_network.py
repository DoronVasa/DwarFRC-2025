"""Host-side tests for the input-lag fixes (ARCHITECTURE.md section 25).

- Telemetry is built a provider at a time, yielding in between, and is
  the same message it was.
- The control tick runs when a fresh frame lands (TickPacer), with a
  minimum gap and a fallback tick - checked on the real control loop
  under a virtual clock.
- A frame that arrives too late is dropped (FrameLateness): a stall's
  buffered burst, but never ordinary jitter, clock drift, a restarted
  driver station or a frame with no send time.
- Button presses and releases are numbered events, repeated in several
  frames, applied once - so a lost frame loses nothing.
- The robot's own WiFi network comes up (and refuses to without a
  password), on a fake network module.
"""
import sys, os, json, random
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs; mp_stubs.install()
from fakes import FakeMCPBus, FakeINA226, FakeBus, FakeClock

import clock
CLOCK = FakeClock(50000)
clock.now_ms = CLOCK

import constants
constants.LOG_TO_CONSOLE = False
import robot_container, main
from comms import link as link_module, protocol
from control_state import ControlState, FrameLateness
import telemetry as telemetry_module

sys.path.insert(0, os.path.join(ROOT, "pc"))
import protocol as pc_protocol

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

class Stop(BaseException): pass   # past the control loop's own "except Exception"

class FakeSock:
    def __init__(s): s.queue = []; s.sent = []
    def recvfrom(s, n):
        if not s.queue: raise OSError(11)
        return s.queue.pop(0), ("192.168.4.16", 50000)
    def sendto(s, data, addr): s.sent.append((data, addr))

robot_container.I2C = lambda *a, **k: FakeBus({0x20: FakeMCPBus(), 0x40: FakeINA226(constants.INA226_SHUNT_OHMS)})
robot = main.Robot(); robot.setup()

def ctl(seq, pc_t=0, events=None, enabled=True, **extra):
    msg = {"type": "control", "seq": seq, "pc_t_ms": pc_t, "enabled": enabled,
           "drive": {"vx": 0.0, "vy": 0.0, "omega": 0.0}, "actions_held": []}
    if events is not None:
        msg["events"] = events
    msg.update(extra)
    return protocol.validate_control(msg)

# ================================================== cooperative telemetry
print("\n== telemetry: sent a provider at a time ==")

class Yields:
    """asyncio for telemetry.py: sleep_ms(0) is a yield, counted; any
    other sleep ends the task."""
    def __init__(s): s.yields = 0
    async def sleep_ms(s, ms):
        if ms == 0:
            s.yields += 1
            return
        raise Stop()

def run(coro_fn, module, shim):
    real = module.asyncio; module.asyncio = shim
    try:
        import asyncio
        asyncio.run(coro_fn())
    except Stop:
        pass
    finally:
        module.asyncio = real

tel = robot.telemetry
fake = FakeSock(); robot.link.sock = fake; robot.state.pc_addr = ("192.168.4.16", 5801)
CLOCK.advance(20); robot.control_tick()
whole = tel.snapshot()
shim = Yields()
run(tel.send_snapshot, telemetry_module, shim)
data = fake.sent[-1][0]
sent = json.loads(data)
skip = ("seq", "t_ms", "tel_bytes", "tel_us", "tel_block_us", "free_mem")
check("the message sent in steps has exactly the keys and values of the one built in one go",
      {k: v for k, v in sent.items() if k not in skip} == {k: v for k, v in whole.items() if k not in skip})
check("...it is still a telemetry message, newline-terminated, with its seq and t_ms",
      sent["type"] == "telemetry" and data.endswith(b"\n") and sent["seq"] == whole["seq"] + 1
      and sent["t_ms"] == CLOCK())
steps = len(tel.providers) + 2
check("it yields to the other tasks after every provider (%d yields for %d steps)"
      % (shim.yields, steps), shim.yields == steps)
check("compact JSON: no spaces after the separators (%d bytes)" % len(data),
      b", " not in data and b'": ' not in data)
run(tel.send_snapshot, telemetry_module, Yields())
again = json.loads(fake.sent[-1][0])
check("the next message says how big the last was, the time spent on it, and the longest step",
      again["tel_bytes"] == len(data) and again["tel_block_us"] <= again["tel_us"])
trace_shim = Yields()
run(tel.send_trace, telemetry_module, trace_shim)
tr = json.loads(fake.sent[-1][0])
check("the trace is sent the same way, and says its longest step too",
      tr["type"] == "trace" and "block_us" in tr and "tick" in tr and "rx" in tr
      and trace_shim.yields == len(tel.trace_providers) + 1)

def boom(): raise ValueError("bad sensor")
tel.providers.append(boom)
run(tel.send_snapshot, telemetry_module, Yields())
check("a provider that raises costs its own keys only: provider_error, and the rest still sent",
      json.loads(fake.sent[-1][0]).get("provider_error") == "bad sensor"
      and "battery_v" in json.loads(fake.sent[-1][0]))
tel.providers.remove(boom)
check("protocol.join_fields: an empty piece adds nothing, a repeated key decodes as the last one",
      json.loads(protocol.join_fields(['"a":1', "", '"a":2,"b":3'])) == {"a": 2, "b": 3})

# =========================================================== tick pacing
print("\n== the control tick: when a frame lands ==")
P = main.TickPacer(on_frame=True)
wait, wake, target = P.plan(1000, False, None)
check("the first tick runs at once", wait == 0)
P.ticked(1000, target)
wait, wake, target = P.plan(1003, False, None)
check("no frame yet: wait for one, at most TICK_FALLBACK_MS after the last tick",
      wake and wait == constants.TICK_FALLBACK_MS - 3 and target == 1000 + constants.TICK_FALLBACK_MS)
wait, wake, target = P.plan(1012, True, 1011)
check("a fresh frame: tick now, due when it was read (1 ms ago)", wait <= 0 and target == 1011)
wait, wake, target = P.plan(1002, True, 1002)
check("...but never sooner than TICK_MIN_GAP_MS after the last tick",
      wait == constants.TICK_MIN_GAP_MS - 2 and not wake)
F = main.TickPacer(on_frame=False)
F.ticked(1000, 1000)
check("TICK_ON_FRAME False: the fixed 20 ms cadence, frames or not",
      F.plan(1005, True, 1004)[:2] == (15, False))
F.ticked(1047, 1020)
check("...and a tick a whole period late resyncs instead of spiralling",
      F.plan(1047, False, None)[0] == constants.CONTROL_LOOP_PERIOD_MS)

class VirtualLoop:
    """asyncio for main.py, on the fake clock: sleeps move the clock,
    waiting on the doorbell jumps to the next scripted frame (if it lands
    in time) and delivers it the way the receive task would."""
    TimeoutError = TimeoutError
    class Event:
        def __init__(e): e.flag = False
        def set(e): e.flag = True
        def clear(e): e.flag = False
        async def wait(e): pass
    def __init__(s, frames, ticks):
        s.frames = sorted(frames); s.ticks = ticks; s.n = 0
    def deliver_due(s):
        while s.frames and s.frames[0][0] <= CLOCK():
            at, seq, pc_t = (s.frames.pop(0) + (0,))[:3]
            robot.state.apply(ctl(seq, pc_t), at, ("pc", 5801))
            if robot.link.notify: robot.link.notify()
    async def sleep_ms(s, ms):
        target = CLOCK() + ms
        while s.frames and s.frames[0][0] <= target:
            CLOCK.t = max(CLOCK(), s.frames[0][0]); s.deliver_due()
        CLOCK.t = target
    async def wait_for_ms(s, aw, ms):
        aw.close()
        if s.frames and s.frames[0][0] <= CLOCK() + ms:
            CLOCK.t = max(CLOCK(), s.frames[0][0]); s.deliver_due(); return
        CLOCK.t += ms
        raise TimeoutError()

def run_control(frames, n_ticks):
    """The real task_control, until n_ticks have run. Returns the trace rows."""
    robot.tick_trace = []
    loop = VirtualLoop(frames, n_ticks)
    real_tick = robot.control_tick
    def counted():
        real_tick()
        loop.n += 1
        if loop.n > n_ticks: raise Stop()
    robot.control_tick = counted
    real = main.asyncio; main.asyncio = loop
    real_trace = constants.TRACE_TICK_ROWS; constants.TRACE_TICK_ROWS = 10000
    try:
        import asyncio
        try: asyncio.run(robot.task_control())
        except Stop: pass
    finally:
        main.asyncio = real; robot.control_tick = real_tick
        constants.TRACE_TICK_ROWS = real_trace
    cols = main.Robot.TICK_COLS
    return [dict(zip(cols, r)) for r in robot.tick_trace]

random.seed(3)
robot.state.seq = -1; robot.state.last_rx_ms = None
t0 = CLOCK() + 1
frames = [(t0 + 20 * k + random.randint(0, 6), 1000 + k) for k in range(50)]
rows = run_control(frames, 60)
frame_ticks = [r for r in rows if r["woke"] == 1]
ages = [r["age_ms"] for r in frame_ticks]
check("frames every 20 ms with jitter: each is acted on as it lands (%d of %d ticks started by a "
      "frame, longest wait %d ms)" % (len(frame_ticks), len(rows), max(ages)),
      len(frame_ticks) >= 45 and max(ages) <= constants.TICK_MIN_GAP_MS)
check("...and every frame reached a tick (seq %d..%d, none skipped)"
      % (frame_ticks[0]["seq"], frame_ticks[-1]["seq"]),
      sorted(set(r["seq"] for r in frame_ticks)) == list(range(1000, 1050)))
gaps = [b["t_ms"] - a["t_ms"] for a, b in zip(rows, rows[1:])]
check("no two ticks closer than TICK_MIN_GAP_MS (closest %d ms)" % min(gaps),
      min(gaps) >= constants.TICK_MIN_GAP_MS)
start = CLOCK()
rows = run_control([], 14)
gaps = [b["t_ms"] - a["t_ms"] for a, b in zip(rows, rows[1:])]
check("no frames: the fallback tick still runs every TICK_FALLBACK_MS (%s)" % sorted(set(gaps)),
      set(gaps) == {constants.TICK_FALLBACK_MS} and all(r["woke"] == 0 for r in rows[1:]))
check("...so the watchdog still sees the silence and the robot is disabled",
      robot.failsafe and not robot.enabled)
t1 = CLOCK() + 3
burst = [(t1, 2000), (t1, 2001), (t1, 2002), (t1, 2003)]
rows = run_control(burst + [(t1 + 20, 2004)], 4)
check("four frames landing at once (after a stall): one tick, acting on the newest",
      [r["seq"] for r in rows if r["woke"]][:2] == [2003, 2004])

# ============================================================ late frames
print("\n== late frames: dropped, measured on the Pico alone ==")
L = FrameLateness()
OFFSET = -3_000_000          # Pico ms - PC ms
def at(pc_ms, delay): return pc_ms + OFFSET + delay
random.seed(5)
lates = []
for k in range(500):
    pc = 10_000 + 20 * k
    lates.append(L.update(pc, at(pc, 6 + random.random() * 40)))
check("ordinary WiFi jitter (6-46 ms): never later than the jitter itself (max %.1f ms)" % max(lates),
      max(lates) <= 41)
pcs = [20_000 + 20 * k for k in range(100)]                  # sent during a 2 s stall
burst = [L.update(pc, at(pcs[-1], 10)) for pc in pcs]         # all handed over as it ends
check("a stall's buffered burst: the oldest %.0f ms late, the newest on time (%.0f ms)"
      % (burst[0], burst[-1]), burst[0] > 1900 and burst[-1] < 10)
check("...and the next ordinary frame is on time again", L.update(22_100, at(22_100, 8)) <= 2)
D = FrameLateness(); random.seed(6)
drift = []
for k in range(180_000):                                     # an hour at 50 Hz, 60 ppm drift
    pc = 10_000 + 20 * k
    drift.append(D.update(pc, at(pc, 6 + random.random() * 20) + pc * 60e-6))
check("an hour of 60 ppm clock drift: never mistaken for lateness (max %.1f ms)" % max(drift),
      max(drift) < 30)
J = FrameLateness(); J.update(3_610_000, at(3_610_000, 8))
check("a PC clock that jumps an hour back is not a network: the measurement restarts",
      J.update(10_020, at(3_610_020, 8)) == 0 and J.relearns == 1)
check("...and one that jumps forward is simply on time",
      J.update(7_210_040, at(3_610_040, 8)) == 0 and J.relearns == 1)
check("no send time in the frame (protocol 1): lateness unknown, never dropped",
      FrameLateness().update(0, 123) is None)

S = ControlState()
check("ControlState: an on-time frame is applied",
      S.apply(ctl(1, 10_000), at(10_000, 8), None) and S.fresh)
S.fresh = False
check("...a frame 300 ms late is dropped, counted, and does not ring for a tick",
      not S.apply(ctl(2, 10_020), at(10_020, 300), None) and S.frames_late_dropped == 1
      and not S.fresh and S.seq == 1)
check("...the next on-time frame is applied", S.apply(ctl(3, 10_040), at(10_040, 9), None))
check("a restarted driver station (seq and clock from zero, after the watchdog gap) is a new "
      "session and is applied", S.apply(ctl(1, 500), at(10_040, 9) + 400, None) and S.seq == 1)
robot.state.seq = -1; robot.state.last_rx_ms = None; robot.state.lateness.reset()
start = CLOCK() + 1
frames = [(start + 20 * k, 3000 + k, start + 20 * k - OFFSET - 8) for k in range(10)]
rows = run_control(frames, 12)
check("on the robot: enabled while frames are on time", robot.enabled)
t = CLOCK()
run_control([(t + 20 * k, 3100 + k, t + 20 * k - OFFSET - 600) for k in range(1, 20)], 20)
check("...only late frames arriving: none applied, and the watchdog disables the robot "
      "(%d dropped)" % robot.state.frames_late_dropped,
      robot.state.frames_late_dropped >= 10 and robot.failsafe and not robot.enabled)

# ========================================================== button events
print("\n== button presses: numbered, repeated, applied once ==")
E = pc_protocol.EdgeEvents()
E.add(["score"], [], 1000)
sent = [E.take(1000 + 20 * k) for k in range(7)]
check("the DS sends each press in EDGE_REPEAT frames in a row, then stops",
      [len(f) for f in sent] == [1] * pc_protocol.EDGE_REPEAT + [0] * (7 - pc_protocol.EDGE_REPEAT)
      and sent[0] == [[1, "score", 1]])
E.add(["elevator_l4"], ["score"], 2000)
check("presses and releases each get their own number", E.take(2000) == [[2, "elevator_l4", 1], [3, "score", 0]])
check("...and never once older than EDGE_MAX_AGE_MS, however few were sent",
      E.take(2000 + pc_protocol.EDGE_MAX_AGE_MS + 1) == [])

S = ControlState()
seq = [0]
def frame_with(events, applied=True):
    seq[0] += 1
    wire = pc_protocol.make_control(seq[0], True, 0, 0, 0, [], events)
    c = protocol.validate_control(pc_protocol.decode(pc_protocol.encode(wire))[0])
    return S.apply(c, 1000 + seq[0], None) if applied else None
E = pc_protocol.EdgeEvents()
E.add(["score"], [], 0)
frames = [E.take(20 * k) for k in range(5)]
frame_with(frames[0], applied=False)          # lost
frame_with(frames[1], applied=False)          # lost
for f in frames[2:]: frame_with(f)
pressed, released = S.take_edges()
check("the first two frames carrying a press lost: it still arrives, once", pressed == ["score"])
E.add([], ["score"], 200)
for k in range(5): frame_with(E.take(200 + 20 * k))
pressed, released = S.take_edges()
check("all five repeats arriving: the release is applied once, not five times",
      pressed == [] and released == ["score"])
check("a reordered older frame carrying the same event is dropped by its seq anyway",
      not S.apply(protocol.validate_control({"type": "control", "seq": 1, "events": [[1, "score", 1]]}),
                  1000 + seq[0], None))
S2 = ControlState()
S2.apply(ctl(1, events=[[50, "home_elevator", 1]]), 1000, None)
S2.take_edges()
S2.apply(ctl(1, events=[[1, "score", 1]]), 2000, None)
check("a new session (restarted DS) starts the numbering afresh", S2.take_edges()[0] == ["score"])
S3 = ControlState()
S3.apply(ctl(1, actions_pressed=["score"], actions_released=["intake_coral"]), 1000, None)
check("a protocol-1 frame (lists, no events) still works", S3.take_edges() == (["score"], ["intake_coral"]))
check("junk in events is skipped, not raised",
      protocol.validate_control({"type": "control", "seq": 1,
                                 "events": [[1, "a", 1], "x", [True, "b", 1], [2, 3, 1], [3, "c"]]})["events"]
      == [(1, "a", True)])

# ============================================================ receive
print("\n== the receive task rings for a tick ==")
rings = []
lk = robot.link
lk.notify = lambda: rings.append(CLOCK())
lk.sock = FakeSock()
robot.state.seq = -1; robot.state.last_rx_ms = None; robot.state.lateness.reset(); robot.state.fresh = False
lk.sock.queue = [protocol.encode({"type": "control", "seq": 1, "pc_t_ms": 0, "enabled": False})]
run(lk.task_receive, link_module, Yields())
check("a fresh frame drained: the control loop is rung once", len(rings) == 1)
robot.state.fresh = False
lk.sock.queue = [protocol.encode({"type": "control", "seq": 1, "pc_t_ms": 0, "enabled": False})]
run(lk.task_receive, link_module, Yields())
check("only a stale (repeated) frame: no ring", len(rings) == 1)
check("host tests poll; on the Pico the task sleeps on the socket (RX_WAIT_ON_SOCKET)",
      link_module._IO_QUEUE is None and constants.RX_WAIT_ON_SOCKET)

# =========================================================== own network
print("\n== the robot's own WiFi network ==")
class FakeWLAN:
    def __init__(s, kind, fail_essid=False):
        s.kind = kind; s.configs = []; s._active = False; s.fail_essid = fail_essid
    def config(s, *a, **k):
        if a: return {"pm": 0xA11140}.get(a[0])
        if s.fail_essid and "essid" in k: raise ValueError("unknown config param")
        s.configs.append(k)
    def active(s, v=None):
        if v is None: return s._active
        s._active = v
    def ifconfig(s): return ("192.168.4.1", "255.255.255.0", "192.168.4.1", "0.0.0.0") if s._active else ("0.0.0.0",) * 4
    def status(s, what=None):
        if what == "stations": return [b"\x01" * 6]
        raise OSError("not on AP")
made = []
net = sys.modules["network"]
net.AP_IF, net.STA_IF = 1, 0
def WLAN(kind, fail_essid=False):
    w = FakeWLAN(kind, fail_essid=getattr(WLAN, "fail", False)); made.append(w); return w
net.WLAN = WLAN

class Sock:
    def __init__(s, *a): s.opts = []; s.bound = None
    def setsockopt(s, *a): s.opts.append(a)
    def bind(s, addr): s.bound = addr
    def setblocking(s, v): pass
    def close(s): pass
import types, socket as _socket
fake_socket = types.SimpleNamespace(socket=Sock, AF_INET=_socket.AF_INET, SOCK_DGRAM=_socket.SOCK_DGRAM,
                                    SOL_SOCKET=_socket.SOL_SOCKET, SO_REUSEADDR=_socket.SO_REUSEADDR,
                                    SO_BROADCAST=_socket.SO_BROADCAST)
link_module.socket = fake_socket       # the link's own name for it, not CPython's socket module

class Logs:
    def __init__(s): s.lines = []
    def log(s, level, text): s.lines.append((level, text))
class Steps:
    """Ends the wifi task once it settles into supervising."""
    def __init__(s, limit): s.n = 0; s.limit = limit
    async def sleep_ms(s, ms):
        s.n += 1
        if s.n >= s.limit: raise Stop()

constants.AP_PASSWORD = "robot-pass-123"
logs = Logs(); L2 = link_module.Link(ControlState(), logs)
run(L2.task_wifi, link_module, Steps(2))
w = made[-1]
check("WIFI_MODE ap: the robot's own network, named AP_SSID, with the password and channel",
      w.kind == net.AP_IF and w.configs[0] == {"essid": "DwarFRC", "password": "robot-pass-123",
                                                "channel": constants.AP_CHANNEL})
check("...up, at 192.168.4.1, the control socket bound, beacons to 192.168.4.255",
      L2.connected and L2.ip == "192.168.4.1" and L2.broadcast_ip == "192.168.4.255"
      and L2.sock.bound == ("0.0.0.0", constants.CONTROL_PORT))
check("...power save off, and the log says to join it from the PC",
      {"pm": 0xA11140} in w.configs and any("join it from the PC" in t for _, t in logs.lines))
check("...telemetry: how many devices joined; no RSSI (the PC is the one to ask)",
      L2.clients() == 1 and L2.rssi() is None)
WLAN.fail = True
L3 = link_module.Link(ControlState(), Logs())
run(L3.task_wifi, link_module, Steps(2))
check("older firmware without essid/password: ssid/key instead",
      made[-1].configs[0] == {"ssid": "DwarFRC", "key": "robot-pass-123", "channel": constants.AP_CHANNEL}
      and L3.connected)
WLAN.fail = False
constants.AP_PASSWORD = None
logs = Logs(); L4 = link_module.Link(ControlState(), logs)
run(L4.task_wifi, link_module, Steps(1))
check("no AP_PASSWORD in secrets.py: the network is not started, and the log says why",
      not L4.connected and (not made[-1].configs) and any(
          l == "ERROR" and "AP_PASSWORD" in t for l, t in logs.lines))
constants.AP_PASSWORD = "short"
L5 = link_module.Link(ControlState(), Logs())
run(L5.task_wifi, link_module, Steps(1))
check("...nor with one under 8 characters (WPA2 refuses it)", not L5.connected)

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
