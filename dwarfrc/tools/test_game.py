"""Host-side tests for the driver station's Game option: the match
timeline (pc/game/match.py) on a fake clock, and the controller that runs
it (pc/game/controller.py) against a fake enable switch and fake sounds -
every period, every sound at its second, the preloaded coral, and every
way a game must end. The robot's side of a match runs end to end in
test_elevator.py, against the simulated elevator."""
import sys, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "pc"))

from game import match as m
from game.match import Match, schedule, mmss
from game.controller import GameController, PRELOAD_ACTION, PRELOAD_RESEND_MS

fails = []
def check(label, cond):
    print(("  PASS  " if cond else "  FAIL  ") + label)
    if not cond: fails.append(label)

# ================================================================ timeline
print("\n== the match timeline ==")
ev = schedule()
def when(kind, arg): return [t for t, k, a in ev if k == kind and a == arg]
check("countdown: Count Down.wav at 1, 2, 3 and 4 s - one a second, the fifth second is the start",
      when("sound", "countdown") == [1000, 2000, 3000, 4000])
check("5 s: the auto start sound and the robot ENABLED, together",
      when("sound", "auto_start") == [5000] and when("enable", m.AUTO) == [5000])
check("20 s (15 s of auto): the auto end sound and DISABLED",
      when("sound", "auto_end") == [20000] and when("disable", m.PAUSE) == [20000])
check("25 s (5 s disabled): the teleop start sound and ENABLED",
      when("sound", "teleop_start") == [25000] and when("enable", m.TELEOP) == [25000])
check("20 s before the end of the 2:15 teleop: the endgame alert",
      when("sound", "endgame") == [25000 + 135000 - 20000])
check("2:15 into teleop: the game end sound and DISABLED",
      when("sound", "game_end") == [160000] and when("disable", m.OVER) == [160000])
check("at one moment the enable changes first, then the phase, then the sound",
      [k for t, k, a in ev if t == 20000] == ["disable", "phase", "sound"]
      and [k for t, k, a in ev if t == 5000] == ["enable", "phase", "sound"])
check("the sound files are the human's (pc/Game Sounds)",
      all(os.path.exists(os.path.join(ROOT, "pc", "Game Sounds", f)) for f in m.SOUNDS.values()))

mt = Match(); mt.start(1000)
got = []
for t in range(1000, 1000 + 170000, 20):
    got += [(t - 1000, k, a) for k, a in mt.update(t)]
check("ticked every 20 ms, every event fires exactly once, on the tick it is due",
      [(t, k, a) for t, k, a in got] == [(t, k, a) for t, k, a in ev])
mt = Match(); mt.start(0)
burst = mt.update(200000)
check("a stalled driver station still gets every event, in order, once",
      burst == [(k, a) for t, k, a in ev] and mt.update(200001) == [] and mt.phase == m.OVER)

mt = Match(); mt.start(0)
def clock_at(t):
    mt.update(t); return mt.phase, mt.clock(t)
check("the clock: countdown 5..1", [clock_at(t)[1][0] for t in (0, 999, 1000, 4000, 4999)] == [5, 5, 4, 1, 1])
check("...autonomous from 0:15", clock_at(5000) == (m.AUTO, (15, False)) and clock_at(19999)[1][0] == 1)
check("...5 s disabled between the periods", clock_at(20000) == (m.PAUSE, (5, False)))
check("...teleop from 2:15", clock_at(25000) == (m.TELEOP, (135, False)) and mmss(135) == "2:15")
check("...the endgame flagged for the last 20 s",
      clock_at(25000 + 115000 - 1)[1] == (21, False) and clock_at(25000 + 115000)[1] == (20, True))
check("...0:00 when it is over", clock_at(160000) == (m.OVER, (0, False)))

# ============================================================== controller
print("\n== the game controller ==")
class FakeEnable:
    def __init__(s): s.enabled = False; s.link = True; s.ctl = True; s.locked = False; s.log = []
    def can_enable(s): return s.link and s.ctl
    def why_not(s): return "no link" if not s.link else "no controller" if not s.ctl else ""
    def is_enabled(s): return s.enabled
    def set_game_lock(s, v): s.locked = v
    def game_set_enabled(s, v, reason):
        if v and not s.can_enable(): return False
        s.enabled = v; s.log.append((v, reason)); return True
class FakeSounds:
    def __init__(s): s.played = []; s.loaded = 0
    def load(s): s.loaded += 1
    def play(s, k): s.played.append(k)

def new():
    en, snd, logs = FakeEnable(), FakeSounds(), []
    return en, snd, logs, GameController(en, snd, log=lambda l, t: logs.append((l, t)))

def run(game, t0, t1, step=20, telemetry=None):
    """Tick from t0 to t1; returns [(t, actions)] for ticks that sent any."""
    sent = []
    for t in range(t0, t1, step):
        if telemetry: game.on_telemetry(telemetry(t))
        acts = game.tick(t)
        if acts: sent.append((t, acts))
    return sent

en, snd, logs, g = new()
en.link = False
check("no start without a link (the same rule as the enable button)",
      g.start(0) is False and not g.match.running and "no link" in g.why_not_start())
en.link = True; g.on_telemetry({"robot_state": "EMPTY", "elevator_fault": "current spike"})
check("no start with the elevator's safety latch set - the home button clears that, not a match",
      g.start(0) is False and "press home" in g.why_not_start())
g.on_telemetry({"robot_state": "EMPTY", "elevator_fault": None})
en.enabled = True
check("Start: the robot DISABLED for the countdown, enabling locked, the sounds loaded",
      g.start(0) and en.enabled is False and en.locked and snd.loaded == 1 and g.match.phase == m.COUNTDOWN)
state = {"s": "EMPTY"}
sent = run(g, 0, 700, telemetry=lambda t: {"robot_state": state["s"], "elevator_fault": None})
check("the preloaded coral: game_preload_coral sent at once and every %d ms while unconfirmed (%s)"
      % (PRELOAD_RESEND_MS, [t for t, _ in sent]),
      [t for t, _ in sent] == [0, 260, 520] and all(a == [PRELOAD_ACTION] for _, a in sent))
state["s"] = "HANDOFF"
sent = run(g, 700, 5000, telemetry=lambda t: {"robot_state": state["s"], "elevator_fault": None})
check("...and no more once telemetry shows HANDOFF", sent == [] and g.preload_confirmed)
check("...the robot still disabled through the countdown", en.enabled is False)
run(g, 5000, 5020)
check("5 s: ENABLED for autonomous, the auto start sound", en.enabled and snd.played[-1] == "auto_start"
      and snd.played.count("countdown") == 4 and g.match.phase == m.AUTO)
run(g, 5020, 20020)
check("20 s: DISABLED, the auto end sound", not en.enabled and snd.played[-1] == "auto_end"
      and g.match.phase == m.PAUSE)
run(g, 20020, 25020)
check("25 s: ENABLED for teleop, the teleop start sound", en.enabled and snd.played[-1] == "teleop_start")
run(g, 25020, 160000)
check("20 s before the end: the endgame alert, still enabled",
      snd.played[-1] == "endgame" and en.enabled)
run(g, 160000, 160020)
check("2:15 of teleop: DISABLED, the game end sound, the lock released - Restart available",
      not en.enabled and snd.played[-1] == "game_end" and g.match.phase == m.OVER
      and not en.locked and g.why_not_start() is None)
check("the whole match, in order: %s" % snd.played,
      snd.played == ["countdown"] * 4 + ["auto_start", "auto_end", "teleop_start", "endgame", "game_end"])
check("Restart: a second game starts the same way", g.start(170000) and g.match.phase == m.COUNTDOWN
      and g.preload_pending)

print("\n== a game ends at once on any disable it did not ask for ==")
for phase_at, label in ((2000, "in the countdown"), (10000, "in autonomous"),
                        (22000, "in the disabled pause"), (60000, "in teleop")):
    en, snd, logs, g = new()
    g.start(0); run(g, 0, phase_at)
    g.on_operator_disable("spacebar")
    n = len(snd.played)
    run(g, phase_at, 170000)
    check("Space %s: game ABORTED, robot disabled, never re-enabled by the game, no more sounds"
          % label, g.match.phase == m.ABORTED and not en.enabled and not en.locked
          and len(snd.played) == n and "spacebar" in g.match.reason)
en, snd, logs, g = new()
g.start(0); run(g, 0, 6000)
g.enable.enabled = False; g.on_operator_disable("link lost")
check("link lost mid-autonomous: aborted, says why", g.match.phase == m.ABORTED and "link lost" in g.match.reason)
en, snd, logs, g = new()
g.start(0); run(g, 0, 3000)
en.ctl = False
run(g, 3000, 6000)
check("the controller gone when autonomous should start: not enabled, aborted, says why",
      not en.enabled and g.match.phase == m.ABORTED and "no controller" in g.match.reason)
en, snd, logs, g = new()
g.start(0); run(g, 0, 10000)
g.abort("aborted by the operator")
check("the Abort button: disabled at once, unlocked", not en.enabled and not en.locked
      and g.match.phase == m.ABORTED)
en, snd, logs, g = new()
g.start(0); run(g, 0, 6000)
g.on_operator_disable("x")
en2 = len(en.log)
g._set_enabled(False, "game: pause")
check("the game's own disables are not mistaken for the operator's",
      g.match.phase == m.ABORTED and len(en.log) == en2 + 1)
en, snd, logs, g = new()
g.start(0); run(g, 0, 20020)
check("...nor does its own pause disable end the game", g.match.phase == m.PAUSE)
class Announcing(FakeEnable):
    """A switch that announces EVERY disable, the game's own included."""
    def game_set_enabled(s, v, reason):
        if not v: g.on_operator_disable(reason)
        return FakeEnable.game_set_enabled(s, v, reason)
en, snd, logs = Announcing(), FakeSounds(), []
g = GameController(en, snd)
g.start(0); run(g, 0, 170000)
check("...even with a switch that announces every disable, the game's own never end it",
      g.match.phase == m.OVER)
en, snd, logs, g = new()
g.start(0)
run(g, 0, 5020, telemetry=lambda t: {"robot_state": "EMPTY", "elevator_fault": None})
check("a robot that never confirms the preload: warned at the auto start, and the requests stop",
      any(l == "WARN" and "never confirmed" in t for l, t in logs) and not g.preload_pending
      and run(g, 5020, 6000) == [])

print("\n== where the preloaded coral is: the robot says ==")
def says(state, preload):
    return lambda t: {"robot_state": state, "elevator_fault": None, "game_preload_state": preload}
en, snd, logs, g = new()
g.start(0)
sent = run(g, 0, 700, telemetry=says("HANDOFF", "CORAL_IN_GRIPPER"))
check("a robot that preloads CORAL_IN_GRIPPER (GAME_PRELOAD_STATE): HANDOFF is not the preload "
      "done - still sending", len(sent) == 3 and not g.preload_confirmed)
sent = run(g, 700, 2000, telemetry=says("CORAL_IN_GRIPPER", "CORAL_IN_GRIPPER"))
check("...CORAL_IN_GRIPPER is: confirmed, no more requests, and the log says which",
      sent == [] and g.preload_confirmed
      and any("preloaded coral (CORAL_IN_GRIPPER)" in t for _, t in logs))
en, snd, logs, g = new()
g.start(0)
sent = run(g, 0, 700, telemetry=says("CORAL_IN_GRIPPER", "HANDOFF"))
check("a robot that preloads HANDOFF: CORAL_IN_GRIPPER is not the preload done",
      len(sent) == 3 and not g.preload_confirmed)
g.on_telemetry({"robot_state": "EMPTY", "elevator_fault": None})
check("telemetry with no game_preload_state (firmware from before it): HANDOFF, as that "
      "firmware does", g.preload_state == "HANDOFF")

print("\n" + "=" * 54)
print("FAILURES: %d" % len(fails))
for f in fails: print("  -", f)
sys.exit(1 if fails else 0)
