"""Host-side tests for the driver station's battery warnings (pc/battery.py)
on a fake clock: the levels, a spike never raising a warning, a whole
discharge with motor spikes on top, the latch, the storage text, and the
rule that nothing in the battery path disables the robot."""
import sys, os, re, random
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pc"))

import battery as b
from battery import BatteryMonitor, OK, LOW, CRITICAL, UNKNOWN

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

def feed(m, t0, seconds, volts, enabled=False, hz=10):
    """Telemetry at 10 Hz from t0 for `seconds`. volts: a number, or
    f(t_ms) -> volts. Returns the time after the last message."""
    t = t0
    for k in range(int(seconds * hz)):
        t = t0 + k * 1000 // hz
        v = volts(t) if callable(volts) else volts
        m.update(t, v, enabled(t) if callable(enabled) else enabled)
        m.tick(t)
    return t + 1000 // hz

# ================================================================ levels
print("\n== levels ==")
m = BatteryMonitor()
t = feed(m, 0, 4.8, 6.0)
check("nothing is judged before a full %.0f s of readings: 4.8 s at 6.0 V is UNKNOWN, no alarm"
      % b.WINDOW_S, m.level == UNKNOWN and not m.alarm())
t = feed(m, t, 0.5, 6.0)
check("...then 6.0 V (3.0 V/cell) is CRITICAL, with the alarm", m.level == CRITICAL and m.alarm())
for pack, want in ((8.4, OK), (7.4, OK), (7.02, OK), (6.98, LOW), (6.62, LOW), (6.58, CRITICAL)):
    m = BatteryMonitor(); feed(m, 0, 6, pack)
    check("%.2f V pack (%.2f V/cell): %s" % (pack, pack / 2, want), m.level == want)
m = BatteryMonitor(); feed(m, 0, 6, 7.62)
check("the cell voltage is the pack over two: 7.62 V -> 3.81 V/cell", abs(m.cell_v - 3.81) < 1e-9)

# ================================================================ spikes
print("\n== a dip is not a warning ==")
m = BatteryMonitor()
spiky = lambda t: 6.3 if (t % 2000) < 600 else 7.3     # 0.6 s at 3.15 V/cell every 2 s
feed(m, 0, 120, spiky, enabled=True)
check("2 minutes of 0.6 s dips to 3.15 V/cell (below CRITICAL) on a 3.65 V/cell pack: never "
      "a warning", m.level == OK)
m = BatteryMonitor(); levels = set()
t = feed(m, 0, 10, 7.3)
for k in range(45):
    m.update(t + k * 100, 6.3, True); levels.add(m.level)
check("a 4.5 s sag to 3.15 V/cell (shorter than the %.0f s window): still OK" % b.WINDOW_S,
      levels == {OK})
for k in range(45, 60):
    m.update(t + k * 100, 6.3, True)
check("...held for longer than the window, it is real: CRITICAL", m.level == CRITICAL)

# ================================================================ a discharge
print("\n== a whole discharge, motor spikes on top ==")
random.seed(3)
def rest_v(t):
    """Resting pack voltage over 20 min: slow, then the LiPo cliff."""
    x = t / (20 * 60000.0)
    return 2 * (4.15 - 0.45 * x - (0.9 * (x - 0.8) / 0.2) ** 2 * (x > 0.8))
def loaded(t):
    """Driving: 0.1-0.25 V of sag, and a 0.4 V spike for 0.2 s now and then."""
    sag = 0.1 + 0.15 * random.random()
    spike = 0.4 if random.random() < 0.05 else 0.0
    return rest_v(t) - sag - spike
m = BatteryMonitor(); seen = []
t = 0
while t < 20 * 60000:
    m.update(t, loaded(t), True); m.tick(t)
    if not seen or seen[-1][1] != m.level:
        seen.append((t, m.level))
    t += 100
order = [lvl for _, lvl in seen]
check("levels run UNKNOWN -> OK -> LOW -> CRITICAL, each once - no flicker (%s)"
      % ", ".join("%s at %.0f s" % (lvl, at / 1000.0) for at, lvl in seen),
      order == [UNKNOWN, OK, LOW, CRITICAL])
low_at = [at for at, lvl in seen if lvl == LOW][0]
crit_at = [at for at, lvl in seen if lvl == CRITICAL][0]
check("LOW comes %.0f s before CRITICAL - about the minute it promises" % ((crit_at - low_at) / 1000.0),
      30000 <= crit_at - low_at <= 180000)
check("CRITICAL comes while the resting pack is still above 3.0 V/cell (%.2f V/cell)"
      % (rest_v(crit_at) / 2), rest_v(crit_at) / 2 > 3.0)

# ================================================================ latch
print("\n== the warning stays until the pack changes ==")
m = BatteryMonitor()
t = feed(m, 0, 6, 6.9, enabled=True)
t = feed(m, t, 60, 7.15, enabled=False)          # stopped: bounces back 0.125 V/cell
check("LOW, then the robot stops and the pack bounces back to 3.58 V/cell: still LOW",
      m.level == LOW)
t = feed(m, t, 6, 6.5)
t = feed(m, t, 30, 6.9)
check("CRITICAL is not undone by a bounce back into LOW's range", m.level == CRITICAL and m.alarm())
t = feed(m, t, 6, 8.35)
check("a charged pack (8.35 V) clears it, link never lost", m.level == OK and not m.alarm())

m = BatteryMonitor()
t = feed(m, 0, 6, 6.5)
m.tick(t + 2500)
check("telemetry stops (robot off, link lost): UNKNOWN after %.0f s and the alarm stops"
      % b.STALE_S, m.level == UNKNOWN and not m.alarm() and m.pack_v is None)
t = feed(m, t + 30000, 4, 6.5)
check("...back with the same pack: UNKNOWN for the first window, no alarm yet", m.level == UNKNOWN)
t = feed(m, t, 2, 6.5)
check("...then CRITICAL again", m.level == CRITICAL)
m = BatteryMonitor(); t = feed(m, 0, 6, 7.4)
for k in range(25):
    m.update(t + k * 100, None, False); m.tick(t + k * 100)
check("the robot reports no voltage (INA226 lost): UNKNOWN once stale, not a guess",
      m.level == UNKNOWN and m.pack_v is None)

# ================================================================ storage
print("\n== storage ==")
for pack, enabled, secs, want in ((7.62, False, 12, "yes"), (7.62, True, 12, "check"),
                                  (7.62, False, 6, "check"), (7.50, False, 12, "yes"),
                                  (7.80, False, 12, "yes"), (7.86, False, 12, None),
                                  (7.44, False, 12, None), (8.30, False, 12, None)):
    m = BatteryMonitor(); t = feed(m, 0, secs, pack, enabled=enabled)
    what = "disabled %d s" % secs if not enabled else "enabled"
    check("%.2f V/cell, %s: %s" % (pack / 2, what, want), m.storage(t) == want)
m = BatteryMonitor()
t = feed(m, 0, 30, 7.62, enabled=True)
t = feed(m, t, 5, 7.62)
check("just disabled after driving: 'check' until it has rested %.0f s" % b.REST_S,
      m.storage(t) == "check")
t = feed(m, t, 6, 7.62)
check("...then 'yes'", m.storage(t) == "yes")
check("the export snapshot carries the level, the judged voltage, storage and resting",
      m.snapshot(t) == {"level": OK, "judged_v": 7.62, "storage": "yes", "resting": True})

# ================================================================ never disables
print("\n== never disables the robot ==")
src = open(os.path.join(ROOT, "pc", "battery.py")).read() \
    + open(os.path.join(ROOT, "pc", "ui", "battery_view.py")).read()
app = open(os.path.join(ROOT, "pc", "app.py")).read()
tick = app[app.index("def _battery_tick"):app.index("def _ds_sample")]
forbidden = ("force_disable", "set_enabled", "enable_toggle", "game_set_enabled")
check("battery.py, battery_view.py and the DS's battery tick never touch the enable switch",
      not any(f in src + tick for f in forbidden))
check("the alarm file the human added is where the driver station looks for it",
      os.path.exists(os.path.join(ROOT, "pc", "Game Sounds", b.ALARM_SOUND)))

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
