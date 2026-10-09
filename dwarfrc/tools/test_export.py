"""Host-side tests for the driver station's "Export to PlotJuggler"
(pc/recording/): the recorder, the flattening of every value into columns,
the robot-time mapping, the time windows, and the CSV itself - read back
with a port of PlotJuggler's own CSV splitter and type rules
(plotjuggler_plugins/DataLoadCSV/csv_parser.cpp), so "PlotJuggler can read
it" is checked against what PlotJuggler actually does.

The telemetry is the firmware's real snapshot (main.Robot under the
MicroPython stubs), so a key the firmware adds is covered without this
file changing; and every key the driver station shows is checked to be
in the export."""
import sys, os, ast, re, json, math, random, tempfile, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pico")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mp_stubs; mp_stubs.install()
from fakes import FakeMCPBus, FakeINA226, FakeBus
import constants, robot_container, main

sys.path.insert(0, os.path.join(ROOT, "pc"))
from recording import plotjuggler as pj
from recording.recorder import Recorder

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

TMP = tempfile.mkdtemp(prefix="dwarfrc_export_")
def tmp(name): return os.path.join(TMP, name)

# ------------------------------------------------- PlotJuggler's reader, ported
def pj_split(line, sep=","):
    """csv_parser.cpp SplitLine, line for line."""
    parts = []; inside = False; quoted = False; start = 0; qs = qe = 0
    n = len(line)
    for pos in range(n):
        if line[pos] == '"':
            if inside: quoted = True; qe = pos - 1
            else: qs = pos + 1
            inside = not inside
        done = False; add_empty = False; end = pos
        if not inside and line[pos] == sep: done = True
        if pos + 1 == n:
            done = True; end = pos + 1
            if line[pos] == sep: end = pos; add_empty = True
        if done:
            part = line[qs:qe + 1] if quoted else line[start:end]
            parts.append(part.strip()); start = pos + 1; quoted = False; inside = False
        if add_empty: parts.append("")
    return parts

def pj_is_number(text):
    try: float(text); return True
    except ValueError: return False

def pj_read(path):
    """(header, {column: [(t, value)]}, problems) the way PlotJuggler loads
    it with 'time' as the time column."""
    lines = open(path, encoding="utf-8").read().split("\n")
    if lines and lines[-1] == "": lines.pop()
    header = pj_split(lines[0]); problems = []
    if len(set(header)) != len(header): problems.append("duplicate column names")
    if any(not h for h in header): problems.append("empty column name")
    ti = header.index("time") if "time" in header else -1
    if ti != 0: problems.append("time is not the first column")
    kinds = [None] * len(header); series = {h: [] for h in header}
    prev = None
    for k, line in enumerate(lines[1:], 2):
        parts = pj_split(line)
        if len(parts) != len(header):
            problems.append("line %d: %d cells, header has %d" % (k, len(parts), len(header))); continue
        if not pj_is_number(parts[ti]):
            problems.append("line %d: time %r" % (k, parts[ti])); continue
        t = float(parts[ti])
        if prev is not None and t < prev: problems.append("line %d: time runs backwards" % k)
        prev = t
        for i, cell in enumerate(parts):
            if i == ti or cell == "": continue
            if kinds[i] is None: kinds[i] = "number" if pj_is_number(cell) else "text"
            if kinds[i] == "number":
                if not pj_is_number(cell):
                    problems.append("line %d: text %r in number column %s (PJ drops it)" % (k, cell, header[i]))
                    continue
                series[header[i]].append((t, float(cell)))
            else:
                series[header[i]].append((t, cell))
    # PlotJuggler's curve tree splits names on '/': no name may be both a
    # curve and a folder.
    names = set(header)
    for h in header:
        p = h.split("/")
        for j in range(1, len(p)):
            if "/".join(p[:j]) in names:
                problems.append("%s is both a curve and a folder (%s)" % ("/".join(p[:j]), h))
    return header, series, problems

# ------------------------------------------------- the firmware's real telemetry
robot_container.I2C = lambda *a, **k: FakeBus({0x20: FakeMCPBus(), 0x40: FakeINA226(constants.INA226_SHUNT_OHMS)})
_stdout = sys.stdout; sys.stdout = open(os.devnull, "w")
robot = main.Robot(); robot.setup(); robot.control_tick()
SNAP = json.loads(json.dumps(robot.telemetry.snapshot()))
sys.stdout.close(); sys.stdout = _stdout

def ds_sample(enabled=False, vx=0.0, held=(), phase="IDLE", clock=None):
    """Shaped like DriverStation._ds_sample (pc/app.py)."""
    return {"enabled": enabled, "drive": {"vx": vx, "vy": 0.0, "omega": 0.0},
            "actions_held": list(held), "controller_ok": True, "link_ok": True,
            "beacon_fresh": True, "robot_ip": "192.168.43.7", "send_errors": 0,
            "game": {"phase": phase, "clock_s": clock, "endgame": False}}

def session(seconds=20, latency=lambda i: 30, extra=None):
    """A recorder fed `seconds` of telemetry at 10 Hz and DS ticks at 50 Hz.
    Pico boots at DS time 1000 ms; extra(i, msg) may change message i."""
    rec = Recorder()
    events = []
    for i in range(seconds * 10):
        msg = json.loads(json.dumps(SNAP)); msg["seq"] = i + 1; msg["t_ms"] = 500 + i * 100
        if extra: extra(i, msg)
        events.append((1000 + msg["t_ms"] + latency(i), "T", msg))
    for k in range(seconds * 50):
        events.append((1000 + k * 20, "D", ds_sample(enabled=(k >= 100), vx=0.5 if 300 <= k < 400 else 0.0)))
    events.sort(key=lambda e: e[0])
    for at, kind, payload in events:
        rec.telemetry(payload, at) if kind == "T" else rec.ds(payload, at)
    return rec, events[-1][0]

def export(rec, now, window_s, name):
    records, codes = rec.snapshot()
    stats = pj.export(records, codes, now, window_s, tmp(name))
    return (stats,) + pj_read(tmp(name))

# ============================================================== the menu
print("\n== the choices ==")
check("the five choices, in the human's words and order",
      [w[0] for w in pj.WINDOWS] == ["last 30 seconds", "last 60 seconds", "last 120 seconds",
                                     "last 240 seconds", "whole session"]
      and [w[1] for w in pj.WINDOWS] == [30, 60, 120, 240, None])

# ============================================================== every value
print("\n== every value, from the firmware's real snapshot ==")
rec, now = session(20, extra=lambda i, m: m.update(
    commands_running=["DriveCommand"] + (["HomingCommand"] if 50 <= i < 80 else []),
    robot_state="EMPTY" if i < 60 else ("HANDOFF" if i < 120 else "L2"),
    routine=None if i < 60 else "handoff",
    elevator_pos=i % 40,
    elevator_target=None if i < 100 else 20,
    elevator_fault=None if i != 150 else "current spike",
    status_led=dict(m["status_led"], rgb=None if i < 100 else [255, 0, 0])))
rec.robot_log({"type": "log", "t_ms": 2000, "level": "WARN", "msg": 'link stale (250ms), "failsafe"'}, 2600)
rec.ds_log("INFO", "telemetry link lost, robot DISABLED", 3000)
stats, header, series, problems = export(rec, now, None, "all.csv")
check("PlotJuggler reads it: every line has every column, time first and never backwards, "
      "no text in a number column, no curve that is also a folder%s"
      % ("" if not problems else " - " + "; ".join(problems[:4])), not problems)

def leaves(obj, path=""):
    out = []
    for path_, value in pj.flatten(obj):
        out.append(path_)
    return out
missing = []
for path in leaves({k: v for k, v in SNAP.items() if k != "type"}):
    if path in header or path + "/text" in header or any(h.startswith(path + "/") for h in header):
        continue
    if isinstance(dict(pj.flatten(SNAP)).get(path), pj.TextSet):
        continue                               # an empty list has no items to show
    missing.append(path)
check("every value in the firmware's telemetry has a column (%d leaves%s)"
      % (len(leaves(SNAP)), "" if not missing else ", missing: %s" % missing[:5]), not missing)

# Every key the driver station shows - its state tabs and its plots.
src = open(os.path.join(ROOT, "pc", "ui", "state_view.py")).read()
tree = ast.parse(src)
shown = set()
for node in tree.body:
    if isinstance(node, ast.Assign) and node.targets[0].id in ("HEADER", "TABS"):
        for c in ast.walk(node.value):
            if isinstance(c, ast.Constant) and isinstance(c.value, str): shown.add(c.value)
shown -= {"Robot", "Scoring", "Coral path", "Drive", "System"}       # tab titles
src = open(os.path.join(ROOT, "pc", "ui", "telemetry_view.py")).read()
shown |= set(re.findall(r'msg\.get\("(\w+)"', src)) | set(re.findall(r'msg\["(\w+)"\]', src))
shown -= {"t_ms"} - set(header)
def exported(key):
    for name in (key, "state/" + key):
        if name in header or name + "/text" in header or any(h.startswith(name + "/") for h in header):
            return True
    return key in ("actions_held",) and any(h.startswith("ds/actions_held") for h in header) \
        or isinstance(dict(pj.flatten(SNAP)).get(key), pj.TextSet)
not_out = sorted(k for k in shown if k in SNAP or k in SNAP["state"] or k == "heading_rel_deg")
not_out = [k for k in not_out if not exported(k)]
check("every value the driver station shows (%d keys in its tabs and plots) is exported%s"
      % (len(shown), "" if not not_out else ": missing %s" % not_out), not not_out)
check("...including the robot's enabled state (state/enabled) and the driver station's own "
      "request (ds/enabled), both 1/0",
      {v for _, v in series["state/enabled"]} <= {0.0, 1.0}
      and {v for _, v in series["ds/enabled"]} == {0.0, 1.0})
check("...and the robot's failsafe, the link and the controller",
      all(c in header for c in ("state/failsafe", "state/link_ok", "ds/link_ok", "ds/controller_ok")))
check("...and the driver station's game phase and clock",
      "ds/game/phase/text" in header and "ds/game/clock_s" in header)
check("...and both logs: the line as text and the level as a number",
      [v for _, v in series["log/robot/text"]] == ["WARN link stale (250ms), 'failsafe'"]
      and [v for _, v in series["log/robot/level"]] == [2.0]
      and any("telemetry link lost" in v for _, v in series["log/ds/text"]))

print("\n== how each type becomes columns ==")
check("a number is a number: elevator_pos 0..39",
      [v for _, v in series["elevator_pos"]][:41] == [float(i % 40) for i in range(41)])
check("a bool is 1/0: state/failsafe", {v for _, v in series["state/failsafe"]} == {1.0})
check("text is two columns: robot_state/text (words) and robot_state/code (steps)",
      [v for _, v in series["robot_state/text"]][58:62] == ["EMPTY", "EMPTY", "HANDOFF", "HANDOFF"]
      and [v for _, v in series["robot_state/code"]][58:62] == [1.0, 1.0, 2.0, 2.0])
check("codes are in order of first appearance: EMPTY 1, HANDOFF 2, L2 3",
      rec.codes["robot_state"] == {"EMPTY": 1, "HANDOFF": 2, "L2": 3})
check("None in a text value is the text 'None' and code 0, not a gap (routine before the handoff)",
      series["routine/text"][0][1] == "None" and series["routine/code"][0][1] == 0.0
      and series["routine/code"][-1][1] == 1.0)
check("...and a fault that comes and goes reads None -> 'current spike' -> None",
      [v for _, v in series["elevator_fault/text"]][149:152] == ["None", "current spike", "None"])
check("None in a number is a gap: elevator_target has points only once it is set (from sample 100)",
      len(series["elevator_target"]) == 100 and series["elevator_target"][0][1] == 20.0)
check("a list of text is one 0/1 column per item, written in every row - 0 when absent",
      [v for _, v in series["commands_running/HomingCommand"]][48:52] == [0.0, 0.0, 1.0, 1.0]
      and len(series["commands_running/HomingCommand"]) == 200
      and {v for _, v in series["commands_running/DriveCommand"]} == {1.0})
check("a list of numbers is one column per index: status_led/rgb/0..2 once the LEDs have a colour",
      all(len(series["status_led/rgb/%d" % k]) == 100 for k in range(3))
      and series["status_led/rgb/0"][0][1] == 255.0)
check("...and the same path as None (the rainbow) does not make a curve that is also a folder",
      "status_led/rgb" not in header)
check("nested dicts are paths: outputs/elevator_left, rx/ok, intake_duty/straightinator",
      all(c in header for c in ("outputs/elevator_left", "rx/ok", "intake_duty/straightinator")))
vx = series["ds/drive/vx"]
up = [k for k in range(1, len(vx)) if vx[k][1] != vx[k - 1][1]]
check("the driver station's values are ds/...: ds/drive/vx steps 0 -> 0.5 -> 0, each a step - "
      "the old value one tick (20 ms) before the new one",
      [vx[k][1] for k in up] == [0.5, 0.0]
      and all(abs((vx[k][0] - vx[k - 1][0]) - 0.02) < 1e-6 for k in up))
check("columns run robot, robot log, driver station, driver-station log",
      header.index("elevator_pos") < header.index("log/robot/text")
      < header.index("ds/enabled") < header.index("log/ds/text"))

print("\n== a value added later ==")
def later(i, m):
    if i >= 100: m["elevator_new_debug"] = {"error": i * 0.5, "phase": "climb" if i % 2 else "settle"}
rec2, now2 = session(20, extra=later)
rec2.ds(dict(ds_sample(), future_ds_value=3.5), now2 + 20)
_, header2, series2, problems2 = export(rec2, now2 + 20, None, "later.csv")
check("a telemetry key the firmware adds mid-session is exported, with no exporter change",
      "elevator_new_debug/error" in header2 and len(series2["elevator_new_debug/error"]) == 100
      and "elevator_new_debug/phase/text" in header2)
check("...and so is a driver-station value added to _ds_sample()",
      series2["ds/future_ds_value"] == [((now2 + 20) / 1000.0, 3.5)])
check("...and the file still reads cleanly", not problems2)

# ============================================================== the windows
print("\n== how far back ==")
rec, now = session(300)
rows = {}
for label, window_s in pj.WINDOWS:
    stats, header, series, problems = export(rec, now, window_s, "w.csv")
    t = [v for v, _ in series["elevator_pos"]]
    rows[window_s] = (stats, t, problems)
for window_s in (30, 60, 120, 240):
    stats, t, problems = rows[window_s]
    first = (now - window_s * 1000) / 1000.0
    check("last %d seconds: from %.1f s to the end - %d telemetry samples, nothing older"
          % (window_s, first, len(t)),
          not problems and min(t) >= first and min(t) < first + 0.15 and abs(len(t) - window_s * 10) <= 1)
stats, t, problems = rows[None]
check("whole session: all %d telemetry samples" % len(t), len(t) == 3000 and not problems)
check("whole session (5 min) is %.1f MB; 60 s is %.2f MB"
      % (rows[None][0]["bytes"] / 1e6, rows[60][0]["bytes"] / 1e6), rows[60][0]["bytes"] < 2e6)

# ============================================================== robot time
print("\n== robot time ==")
random.seed(7)
PPM = 80e-6                         # the two crystals disagree
def run_clock(minutes, reboot_at=None, burst_every=97):
    rec = Recorder(); truth = {}
    boot_ds = 2000.0; t = 400; i = 0; ds_send = boot_ds + t
    seq = 0
    while ds_send < minutes * 60000:
        if reboot_at and ds_send >= reboot_at and boot_ds < reboot_at:
            boot_ds = ds_send + 3000; t = 2500     # reboot: WiFi takes a while
            ds_send = boot_ds + t
        ds_send = boot_ds + t * (1 + PPM)
        lag = 15 + random.random() * 120 + (350 if i % burst_every == 0 else 0)
        msg = {"type": "telemetry", "seq": seq, "t_ms": t, "x": i}
        truth[i] = (ds_send, ds_send + lag)
        rec.telemetry(msg, ds_send + lag)
        i += 1; seq += 1; t += 100
    return rec, truth
rec, truth = run_clock(20)
records, _ = rec.snapshot()
times, delays = pj.robot_times(records)
mapped = [times[k] for k in range(len(records))]
err = [mapped[k] - truth[k][0] for k in range(len(records))]
arrive = [truth[k][1] for k in range(len(records))]
gap = [mapped[k + 1] - mapped[k] for k in range(len(mapped) - 1)]
agap = [arrive[k + 1] - arrive[k] for k in range(len(arrive) - 1)]
check("20 min at 10 Hz, 80 ppm clock drift, 15-135 ms jitter, 350 ms bursts: every sample placed "
      "%.1f-%.1f ms after it was taken - within 3 ms of the 15 ms best-case lag" % (min(err), max(err)),
      min(err) >= 12.0 and max(err) <= 18.0)
check("...spacing is the Pico's: %.2f-%.2f ms between samples, against %.0f-%.0f ms by arrival"
      % (min(gap), max(gap), min(agap), max(agap)), min(gap) > 99.5 and max(gap) < 100.5)
check("...and never runs backwards", all(g > 0 for g in gap))
check("ds/telemetry_delay_ms is each message's delay over the best case (bursts show as ~350+; "
      "lowest %.1f ms - a few ms under 0 is a sample below the clock line)" % min(delays.values()),
      max(delays.values()) > 340 and min(delays.values()) > -5)
rec, now = session(20, latency=lambda i: 15 + (i * 37) % 120)
_, _, series, _ = export(rec, now, None, "jitter.csv")
gaps = [series["elevator_pos"][k + 1][0] - series["elevator_pos"][k][0]
        for k in range(len(series["elevator_pos"]) - 1)]
check("...and the export uses it: with 15-135 ms of jitter, the file's samples are %.3f-%.3f s apart"
      % (min(gaps), max(gaps)), min(gaps) > 0.0995 and max(gaps) < 0.1005)
rec, truth = run_clock(6, reboot_at=180000)
records, _ = rec.snapshot()
times, _ = pj.robot_times(records)
err = [times[k] - truth[k][0] for k in range(len(records))]
check("a reboot (t_ms back to 2500) starts a new epoch: still within %.1f-%.1f ms on both sides"
      % (min(err), max(err)), min(err) >= 12.0 and max(err) <= 18.0)
# A log sent by the new boot before its first telemetry arrives.
rec.robot_log({"type": "log", "t_ms": 2400, "level": "INFO", "msg": "boot"}, 183000 + 2400 + 20)
records2 = sorted(rec.snapshot()[0], key=lambda r: r[0])
times2, _ = pj.robot_times(records2)
log_at = [times2[k] for k, r in enumerate(records2) if r[1] == pj.ROBOT_LOG][0]
check("...and a boot log that arrives before the new boot's telemetry lands on the new boot's "
      "clock (%.0f ms, sent at ~%.0f)" % (log_at, 183000 + 2400 * (1 + PPM)),
      abs(log_at - (183000 + 2400 * (1 + PPM))) < 40)
rec = Recorder()
for k, (t, at) in enumerate([(100, 150), (300, 330), (200, 345), (400, 430)]):
    rec.telemetry({"type": "telemetry", "t_ms": t, "seq": k}, at)
times, _ = pj.robot_times(rec.snapshot()[0])
check("a reordered packet (t_ms 300 then 200) is a step back, not a reboot: one epoch, in t_ms order",
      times[2] < times[1] and abs((times[1] - times[2]) - 100) < 1e-6)

# ============================================================== the recorder
print("\n== the recorder ==")
rec = Recorder()
for k in range(500):
    rec.ds(ds_sample(vx=1.0 if k >= 250 else 0.0), k * 20)
records, _ = rec.snapshot()
check("the driver station's values are kept only when they change: 500 ticks, %d records"
      % len(records), len(records) == 4)
check("...plus the last tick before each change, so a step exports as a step, not a ramp",
      [r[0] for r in records] == [0, 4980, 5000, 9980])
rec, _ = session(60)
per = rec.size_bytes() / 600.0
check("telemetry costs %.0f bytes a message kept (~%.0f MB an hour), not the ~10 KB of a parsed one"
      % (per, per * 36000 / 1e6), per < 1500)
small = Recorder(max_bytes=200000)
for i in range(3000):
    msg = dict(SNAP, t_ms=i * 100, seq=i); small.telemetry(msg, i * 100 + 30)
check("past its memory cap the oldest go first: %d kept, under the cap, first now %.0f s"
      % (len(small._records), small.first_ms / 1000.0),
      small.size_bytes() <= 200000 and small.trimmed and small.first_ms > 0
      and small._records[-1][0] == 2999 * 100 + 30)
records, codes = small.snapshot()
pj.export(records, codes, 300000, None, tmp("trimmed.csv"))
check("...and 'whole session' then exports what is kept", not pj_read(tmp("trimmed.csv"))[2])

# ============================================================== speed
print("\n== speed ==")
rec, now = session(600)
records, codes = rec.snapshot()
t0 = time.time(); stats = pj.export(records, codes, now, None, tmp("ten.csv")); took = time.time() - t0
check("10 minutes (%d rows, %.1f MB) exports in %.1f s, on a worker thread"
      % (stats["rows"], stats["bytes"] / 1e6, took), took < 30)
import tracemalloc
tracemalloc.start(); pj.export(records, codes, now, None, tmp("ten.csv"))
peak = tracemalloc.get_traced_memory()[1]; tracemalloc.stop()
check("...in %.1f MB of memory at most - two passes, so it stays flat however long the session"
      % (peak / 1e6), peak < 20e6)
t0 = time.time(); pj.export(records, codes, now, 60, tmp("sixty.csv")); took = time.time() - t0
check("the last 60 s of it in %.2f s" % took, took < 5)

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
