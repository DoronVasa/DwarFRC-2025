"""Host-side tests for the latency diagnostics (ARCHITECTURE.md section 24).

The robot's half: the real receive task drains a fake socket and records
one row per control frame; the real control loop records one row per
tick; the real telemetry task sends the trace as its own datagram after
each telemetry message, and keeps it to one packet.

The export's half: a simulated session with known clocks - a Pico clock
offset and drift, uplink and downlink delays, a lag spike, a stalled
control loop - is recorded and exported, and every number in the file is
checked against the truth it was built from: one-way delays both ways,
how old each tick's command was, and the driver station's own timing."""
import sys, os, json, math, random, tempfile
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs; mp_stubs.install()
from fakes import FakeMCPBus, FakeINA226, FakeBus, FakeClock

# One hand-moved clock, installed before any firmware module binds now_ms.
import clock
CLOCK = FakeClock(50000)
clock.now_ms = CLOCK

import constants
constants.LOG_TO_CONSOLE = False
import robot_container, main
from comms import link as link_module, protocol
import telemetry as telemetry_module

sys.path.insert(0, os.path.join(ROOT, "pc"))
from recording import plotjuggler as pj
from recording.recorder import Recorder
from pj_csv import pj_read

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

TMP = tempfile.mkdtemp(prefix="dwarfrc_latency_")

class Stop(Exception): pass

class OneLoop:
    """Stands in for asyncio inside a firmware task: the first real sleep
    ends the task, so one pass of its loop runs. sleep_ms(0) is a yield
    (telemetry is sent in steps) and lets the pass carry on."""
    TimeoutError = TimeoutError
    class Event:
        def __init__(e): e.flag = False
        def set(e): e.flag = True
        def clear(e): e.flag = False
        async def wait(e): pass
    def __init__(s): s.slept = []; s.yields = 0
    async def sleep_ms(s, ms):
        if ms == 0:
            s.yields += 1
            return
        s.slept.append(ms); raise Stop()
    async def wait_for_ms(s, aw, ms):
        aw.close(); s.slept.append(ms); raise Stop()

def run_once(task, module):
    shim = OneLoop(); real = module.asyncio; module.asyncio = shim
    try:
        import asyncio
        asyncio.run(task())
    except Stop:
        pass
    finally:
        module.asyncio = real
    return shim.slept

class FakeSock:
    def __init__(s): s.queue = []; s.sent = []
    def recvfrom(s, n):
        if not s.queue: raise OSError(11)
        return s.queue.pop(0), ("192.168.43.10", 50000)
    def sendto(s, data, addr): s.sent.append((data, addr))

def frame(seq, pc_t, enabled=True, vx=0.0):
    return protocol.encode({"type": "control", "seq": seq, "pc_t_ms": pc_t, "enabled": enabled,
                            "drive": {"vx": vx, "vy": 0.0, "omega": 0.0},
                            "actions_held": [], "actions_pressed": [], "actions_released": []})

# ================================================================ the robot
print("\n== the robot: receive trace ==")
robot_container.I2C = lambda *a, **k: FakeBus({0x20: FakeMCPBus(), 0x40: FakeINA226(constants.INA226_SHUNT_OHMS)})
robot = main.Robot(); robot.setup()
link = robot.link
link.sock = FakeSock()
link.sock.queue = [frame(10, 9000), frame(11, 9020), frame(12, 9040)]
run_once(link.task_receive, link_module)
rows = link.rx_trace
check("three frames waiting in one drain: three rows - Pico read time, seq, the PC's send time, "
      "accepted, place in the burst", [r[1:5] for r in rows] == [[10, 9000, 1, 1], [11, 9020, 1, 2], [12, 9040, 1, 3]]
      and all(r[0] == CLOCK() for r in rows))
check("...rx_burst_max says a frame queued behind two others", link.rx_burst_max == 3)
check("...and the frame in force keeps its PC send time (seq 12, sent at 9040)",
      robot.state.seq == 12 and robot.state.pc_t_ms == 9040)
CLOCK.advance(37)
link.sock.queue = [frame(11, 9020)]
run_once(link.task_receive, link_module)
check("a stale (reordered) frame is traced as not accepted",
      link.rx_trace[-1][1:4] == [11, 9020, 0])
check("the receive task's longest gap between polls is measured (37 ms here)",
      link.rx_poll_gap_max_ms == 37)

print("\n== the robot: tick trace ==")
CLOCK.advance(5)
slept = run_once(robot.task_control, main)
row = dict(zip(main.Robot.TICK_COLS, robot.tick_trace[-1]))
check("one row per control tick: when, how late, how long, the frame in force and its PC send time",
      row["t_ms"] == CLOCK() and row["seq"] == 12 and row["pc_t_ms"] == 9040
      and isinstance(row["dur_us"], int) and row["dur_us"] >= 0)
check("...the frame's age at that tick (42 ms after it was read)", row["age_ms"] == 42)
check("...enabled, the drive command and the four wheel duties, the elevator and the arm",
      row["enabled"] == 1 and all(k in row for k in ("vx", "duty_fl", "duty_br",
                                                     "elevator_pos", "elevator_speed", "arm_angle")))
check("late_ms is how long other tasks held the loop past the tick's slot", row["late_ms"] == 0)

print("\n== the robot: the trace message ==")
for k in range(4):
    CLOCK.advance(20); run_once(robot.task_control, main)
for k in range(5):
    link._trace_rx(CLOCK(), {"seq": 13 + k, "pc_t_ms": 9060 + 20 * k}, True, 1)
fake = FakeSock(); link.sock = fake; robot.state.pc_addr = ("192.168.43.10", 5801)
run_once(robot.telemetry.task_telemetry, telemetry_module)
msgs = [json.loads(d) for d, _ in fake.sent]
kinds = [m["type"] for m in msgs]
check("each telemetry message is followed by a trace message, as its own datagram",
      kinds == ["telemetry", "trace"])
tel, tr = msgs
check("the trace carries every tick and frame since the last one (%d ticks, %d frames), and the "
      "receive task's timing" % (len(tr["tick"]["rows"]), len(tr["rx"]["rows"])),
      len(tr["tick"]["rows"]) == 5 and len(tr["rx"]["rows"]) == 4 + 5
      and all(k in tr for k in ("rx_poll_gap_max_ms", "rx_burst_max", "wifi_pm", "wifi_rssi")))
sizes = [len(d) for d, _ in fake.sent]
check("telemetry stays where it was (%d bytes); the trace fits one packet (%d bytes < 1472)"
      % (sizes[0], sizes[1]), sizes[1] < 1472)
check("telemetry reports the previous message's size and build time, and the log queue",
      all(k in tel for k in ("tel_bytes", "tel_us", "logs_queued", "logs_dropped")))
fake.sent = []
run_once(robot.telemetry.task_telemetry, telemetry_module)
again = [json.loads(d) for d, _ in fake.sent]
check("...the next telemetry says how big the last one was (%d bytes)" % again[0]["tel_bytes"],
      again[0]["tel_bytes"] == sizes[0] and again[1]["bytes"] == sizes[1])
check("...and rows are sent once: the next trace starts empty",
      again[1]["tick"]["rows"] == [] and again[1]["rx"]["rows"] == [])
for k in range(40):
    link._trace_rx(CLOCK(), {"seq": 100 + k, "pc_t_ms": 1}, True, 1)
check("with no PC to send to, the receive rows cap at TRACE_RX_ROWS, dropping the oldest",
      len(link.rx_trace) == constants.TRACE_RX_ROWS and link.rx_trace[-1][1] == 139
      and link.rx_trace_dropped >= 15)
constants.TRACE_ENABLED = False
link.rx_trace = []; robot.tick_trace = []; fake.sent = []
CLOCK.advance(20); run_once(robot.task_control, main)
link._trace_rx(CLOCK(), {"seq": 200, "pc_t_ms": 1}, True, 1)
run_once(robot.telemetry.task_telemetry, telemetry_module)
check("TRACE_ENABLED = False: no rows, no trace message - telemetry as before",
      robot.tick_trace == [] and link.rx_trace == [] and
      [json.loads(d)["type"] for d, _ in fake.sent] == ["telemetry"])
constants.TRACE_ENABLED = True

# ================================================================ the export
print("\n== the export, against a session with known clocks ==")
random.seed(11)
OFFSET = 123456.0            # Pico ms = DS ms - OFFSET (+ drift)
PPM = 60e-6
def pico_of(ds): return (ds - OFFSET) * (1 + PPM)
def ds_of(pico): return pico / (1 + PPM) + OFFSET
def uplink(ds):                              # PC -> Pico, one way
    spike = 300.0 if 190000 <= ds < 191000 else 0.0
    return 5.0 + random.random() * 40 + spike
def downlink(ds): return 5.0 + random.random() * 40

DS_COLS = ["ds_ms", "interval_ms", "dur_ms", "poll_ms", "handler_ms", "seq", "sent", "enabled",
           "left_x", "left_y", "right_x", "right_y", "l2", "r2", "vx", "vy", "omega"]
rec = Recorder()
events = []                                  # (arrival ds_ms, kind, payload)
frames = {}                                  # seq -> (pc send ds, pico read ds)
STALL = (200000, 200400)                     # the Pico's loop held for 400 ms
t0, t_end = 140000, 260000
seq = 0; in_force = None
pending_rx, pending_ticks = [], []
ds_rows = []
next_tick = t0 + 3.0
truth_ticks = []
for ds in range(t0, t_end, 20):              # the DS's 50 Hz tick
    seq += 1
    up = uplink(ds)
    frames[seq] = (ds, ds + up)
    ds_rows.append([ds + 0.0, 20.0, 0.4, 0.1, 0.0, seq, 1, 1, 0.5, 0, 0, 0, 0, 0, 0.5, 0, 0])
    if len(ds_rows) == 10:
        events.append((ds + 0.5, "S", ds_rows)); ds_rows = []
events.sort()
# The Pico: reads frames as they land, ticks every 20 ms (late through the stall).
reads = sorted((read, s) for s, (sent, read) in frames.items())
k = 0
tick = t0 + 3.0
pico_tel_seq = 0
while tick < t_end - 200:
    start = tick
    if STALL[0] <= tick < STALL[1]:
        start = STALL[1]                    # this tick could not run until the stall ended
    while k < len(reads) and reads[k][0] <= start:
        read, s = reads[k]
        pending_rx.append([round(pico_of(read)), s, int(frames[s][0]), 1, 1])
        if in_force is None or s > in_force:
            in_force = s
        k += 1
    late = start - tick
    pending_ticks.append([round(pico_of(start)), int(late), 900, in_force,
                          None if in_force is None else int(frames[in_force][0]), 0, 1,
                          0.5, 0, 0, 0.5, 0.5, 0.5, 0.5, 0, 0.0, 180])
    if in_force is not None:
        truth_ticks.append((start, start - frames[in_force][0], late))
    if len(pending_ticks) == 5:                 # a telemetry period: telemetry, then the trace
        pico_tel_seq += 1
        sent_at = start + 1
        tel = {"type": "telemetry", "seq": pico_tel_seq, "t_ms": round(pico_of(sent_at)),
               "state": {"enabled": True}, "elevator_pos": 3}
        trace = {"type": "trace", "seq": pico_tel_seq, "t_ms": round(pico_of(sent_at)),
                 "tick": {"cols": list(main.Robot.TICK_COLS), "rows": pending_ticks},
                 "rx": {"cols": list(link_module.Link.RX_COLS), "rows": pending_rx},
                 "rx_poll_gap_max_ms": 2, "rx_burst_max": 1}
        d1, d2 = downlink(sent_at), downlink(sent_at)
        events.append((sent_at + d1, "T", (tel, sent_at, d1)))
        events.append((sent_at + d2, "R", trace))
        pending_ticks, pending_rx = [], []
    tick += 20                               # ticks inside the stall all run at its end
events.sort(key=lambda e: e[0])
truth_down = {}
for at, kind, payload in events:
    if kind == "T":
        tel, sent_at, d = payload
        truth_down[tel["seq"]] = d
        rec.telemetry(tel, at)
    elif kind == "R":
        rec.robot_trace(payload, at)
    else:
        rec.ds_trace(payload, DS_COLS, at)
records, codes = rec.snapshot()
path = os.path.join(TMP, "lat.csv")
stats = pj.export(records, codes, t_end, None, path)
header, series, problems = pj_read(path)
check("PlotJuggler reads it cleanly (%d rows, %d columns)%s" % (stats["rows"], stats["columns"],
      "" if not problems else ": " + "; ".join(problems[:3])), not problems)
for col in ("trace/rx/uplink_ms", "trace/rx/seq", "trace/tick/input_age_ms", "trace/tick/late_ms",
            "trace/tick/dur_us", "trace/tick/duty_fl", "trace/rx_poll_gap_max_ms",
            "ds/telemetry_delay_ms", "ds/tick/interval_ms", "ds/tick/handler_ms", "ds/tick/left_x",
            "ds/tick/seq"):
    if col not in header:
        check("column %s is in the file" % col, False)
check("every latency column is in the file: trace/rx/*, trace/tick/*, ds/tick/*, ds/telemetry_delay_ms",
      all(c in header for c in ("trace/rx/uplink_ms", "trace/tick/input_age_ms", "ds/tick/interval_ms")))

# One row per frame and per tick, at 50 Hz, at the right time.
up = series["trace/rx/uplink_ms"]
check("one row per control frame read: %d of %d" % (len(up), len(frames)), len(up) >= len(frames) - 15)
err_up = []
seqs = [int(v) for _, v in series["trace/rx/seq"]]
ups = [v for _, v in up]
for s, u in zip(seqs, ups):
    sent, read = frames[s]
    err_up.append(u - (read - sent))
check("uplink_ms is the real one-way PC->Pico delay, every frame within %.1f..%.1f ms of the truth "
      "(NTP midpoint from both directions; 60 ppm drift)" % (min(err_up), max(err_up)),
      max(abs(e) for e in err_up) < 3.0)
spike = [u for s, u in zip(seqs, ups) if 190000 <= frames[s][0] < 191000]
check("...and the injected 300 ms lag spike shows as %d frames at %.0f-%.0f ms"
      % (len(spike), min(spike), max(spike)), len(spike) == 50 and min(spike) > 300)
ages = series["trace/tick/input_age_ms"]
lates = series["trace/tick/late_ms"]
check("one row per control tick, 50 Hz: %d rows" % len(ages), abs(len(ages) - len(truth_ticks)) <= 5)
err_age = [a - truth for (t, a), (_, truth, _) in zip(ages, truth_ticks[-len(ages):])]
check("input_age_ms is how old the command was when the Pico acted on it - within %.1f..%.1f ms "
      "of the truth" % (min(err_age), max(err_age)), max(abs(e) for e in err_age) < 3.0)
stall = [v for t, v in lates if v >= 100]
check("the 400 ms loop stall shows in late_ms (%d ticks, up to %.0f ms) at the right time"
      % (len(stall), max(stall) if stall else 0),
      stall and max(stall) >= 380 and all(abs(t - STALL[1] / 1000.0) < 0.05 for t, v in lates if v >= 100))
down = series["ds/telemetry_delay_ms"]
tel_seq = [int(v) for _, v in series["seq"]]
err_down = [d - truth_down[s] for (_, d), s in zip(down, tel_seq)]
check("ds/telemetry_delay_ms is now the real one-way Pico->PC delay, within %.1f..%.1f ms"
      % (min(err_down), max(err_down)), max(abs(e) for e in err_down) < 3.0)
ds_int = series["ds/tick/interval_ms"]
check("the driver station's own ticks: %d rows at their own times, 20 ms apart" % len(ds_int),
      len(ds_int) >= len(frames) - 10 and abs(ds_int[1][0] - ds_int[0][0] - 0.020) < 1e-6)
check("...with the raw stick and the frame sent on each",
      series["ds/tick/left_x"][0][1] == 0.5 and series["ds/tick/seq"][0][1] == 1.0)
times = [float(l.split(",", 1)[0]) for l in open(path).read().splitlines()[1:]]
check("rows from both clocks interleave in time order", all(b >= a for a, b in zip(times, times[1:])))

print("\n== a window of it ==")
stats60 = pj.export(records, codes, t_end, 50, os.path.join(TMP, "lat60.csv"))
h60, s60, p60 = pj_read(os.path.join(TMP, "lat60.csv"))
first = min(t for t, _ in s60["trace/tick/input_age_ms"])
check("last 50 s: trace rows from %.2f s (window starts %.1f s), nothing older, reads cleanly"
      % (first, (t_end - 50000) / 1000.0), not p60 and first >= (t_end - 50000) / 1000.0 - 1e-6
      and first < (t_end - 50000) / 1000.0 + 0.1)

print("\n== an uneven link ==")
# Asymmetric: the fastest uplink 5 ms, the fastest downlink 15 ms. NTP
# assumes them equal, so each one-way figure is off by half the difference.
rec = Recorder(); random.seed(5)
for n in range(600):
    ds = 10000 + n * 100
    pico = ds - 7000
    rows = [[pico - 20 * k, n * 5 + k, ds - 20 * k - (5 + random.random() * 30), 1, 1] for k in range(5)]
    rec.telemetry({"type": "telemetry", "t_ms": pico, "seq": n}, ds + 15 + random.random() * 30)
    rec.robot_trace({"type": "trace", "t_ms": pico, "seq": n,
                     "rx": {"cols": list(link_module.Link.RX_COLS), "rows": rows}}, ds + 16 + random.random() * 30)
times_, delays = pj.robot_times(rec.snapshot()[0])
best = min(delays.values())
check("asymmetric link (5 ms up, 15 ms down at best): the fastest downlink reads %.1f ms - "
      "off by half the difference, as documented" % best, abs(best - 10.0) < 1.5)

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
