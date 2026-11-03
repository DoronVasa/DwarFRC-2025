# Architecture

Status: **Phases 1-2 implemented and working, but on the robot's PREVIOUS
harness. The rewire is finished (rev 2026-10, as built, and first power-up
passed) and the drivetrain works on it** — the pin map and the MCP23017
direction pins are done (§15) and the robot drives correctly (2026-10b).
The coral path (intake, straightinator, cradle), the state machine and the
RSL run on the robot (§17), and so does the scoring end - elevator, arm,
gripper, homing, the safety latch and the routines (§18) - and the RGB
status LEDs with the controller's lightbar and rumble (§19). The driver
station's Game option, a simulated FRC match, runs with the robot (§20).
The driver station exports any stretch of a session to PlotJuggler
(§22). The input-lag work (§25) made the robot its own WiFi network,
ticks it on frame arrival and changed the protocol to version 2 - it runs
on the robot (the human, 2026-11). §14 lists what the
rewire changed,
and `ROADMAP.md` Phase 3 is that work in order. The
design below was confirmed by the human before implementation. Deviations
and additions made during implementation are recorded in §10 rather than
left to drift — see `ROADMAP.md` for what's built vs. planned.

## 1. System overview

Two independent processes talking over UDP across a phone hotspot:

- **PC driver station** (PySide6 app): reads the DualSense controller,
  applies the ENABLED/DISABLED gate, sends control frames, receives and
  displays telemetry/logs.
- **Pico 2 W firmware** (MicroPython): receives control frames, runs a
  watchdog that zeroes motors on stale/missing input, and hosts a
  command/subsystem scheduler that future mechanism code plugs into.

Both sides run their own independent send/receive loops — there is no
request/response handshake for the real-time channel. This mirrors how
the real FRC Driver Station/robot link behaves and keeps both sides
simple: a dropped packet just means the next one arrives ~20ms later,
not a broken exchange.

## 2. Transport: UDP, not TCP or WebSockets

**Decision: UDP**, one socket per side, for both control and telemetry.

Reasoning:
- This is a real-time control link, not a file transfer. A stale packet
  is worse than a missing one — TCP's retransmission/head-of-line
  blocking means a single lost packet on a spotty hotspot delays every
  packet behind it, which is exactly wrong for a drivebase control loop.
  UDP just drops it and the next frame (sent ~20ms later) supersedes it.
- Both sides already need app-level staleness detection (the watchdog),
  which UDP's lack of delivery guarantees makes natural rather than
  redundant with a transport-level guarantee.
- WebSockets add HTTP handshake/framing overhead on top of TCP with none
  of TCP's benefits solved and none of UDP's simplicity — no upside here
  since neither side is a browser.
- MicroPython's `socket` module supports UDP natively with low overhead,
  which matters on a microcontroller.

Trade-off accepted: no delivery guarantee, no ordering guarantee. The
protocol compensates with sequence numbers (for detecting reordering/
duplication, mostly for diagnostics) and a monotonic timestamp (for
staleness, which is the safety-critical part).

## 3. Addressing: discovery beacon, not a hardcoded IP

A phone hotspot's DHCP server can hand out a different IP to the Pico on
each reconnect (e.g. after a Pico reboot). Hardcoding an IP in
`constants.py` would silently break the link on any such reassignment.

Instead: the Pico periodically broadcasts a small UDP beacon
(`{"type":"beacon","device":"dwarfrc-pico","ip":"...","ts_ms":...}`) to
the subnet broadcast address on a fixed, well-known port, roughly once
per second. The PC app listens for beacons on that port at all times; the
first beacon (or any beacon whose IP differs from the currently tracked
one) sets/updates the target IP for the control socket. This removes the
need to ever manually enter an IP, and self-heals after a Pico reboot or
hotspot DHCP change.

Ports, as implemented (5800-5810 is the FRC team-use block, borrowed for
familiarity):

| Port | Bound by | Carries |
|---|---|---|
| 5800 | Pico | `control` (PC -> Pico) |
| 5801 | PC | `telemetry`, `log` (Pico -> PC) |
| 5802 | PC | `beacon` (Pico -> subnet broadcast) |

The Pico does not need a discovery mechanism of its own: it learns the
PC's address from the source address of the control frames it receives,
and sends telemetry back to that address on port 5801.

**Known failure mode.** Some phone hotspots, and any AP with client
isolation enabled, drop subnet broadcast traffic between clients. Where
that happens the beacon never arrives and discovery silently does
nothing. The PC's connection panel therefore carries a manual IP override
as an escape hatch (see §10).

## 4. PC app structure

Recommended library: **PySide6** (Qt for Python) for the UI, with
**pyqtgraph** for live telemetry plots.

Why PySide6 over alternatives:
- Native, reliable "always-on-top" window flag
  (`Qt.WindowStaysOnTopHint`) across platforms — this is a hard
  requirement (driver station should stay visible/on top), and it is a
  one-line flag in Qt rather than a workaround.
- Qt's docking/layout system suits a panel that will grow (enable
  toggle, connection status, graphs, log scrollback, and later a button-
  mapping editor) without becoming a pile of ad hoc widgets.
- PySide6 is LGPL (the official Qt Company binding) — no licensing
  friction for a personal project, unlike PyQt6's GPL/commercial dual
  license.
- `pyqtgraph` is built for exactly this: high-refresh-rate scrolling
  line plots (battery voltage, heading, loop time) that stay smooth at
  the telemetry rate, without the per-frame redraw cost of matplotlib.

Alternative considered: Dear PyGui (immediate-mode, GPU-accelerated,
simpler mental model, has its own built-in plotting). It's a reasonable
choice and would work — recommending PySide6 instead because the docking/
window-management maturity and Qt's native always-on-top support are a
better fit for a small always-visible control panel that will accumulate
more panels over time.

Networking on the PC side: use Qt's own `QUdpSocket` (signal-based,
`readyRead`) plus a `QTimer` for the fixed-rate outgoing control frame,
rather than bridging `asyncio` into the Qt event loop. One event loop,
fewer moving parts.

Controller input: **pygame** (`pygame.joystick`). SDL2's game controller
database recognizes the DualSense as a standard gamepad and exposes
sticks/triggers/buttons/d-pad — enough for drivebase axes and button-
mapped actions. `pydualsense` (a dedicated DualSense HID library) is a
reasonable future add-on if the project later wants the lightbar (e.g.
red/green to mirror ENABLED/DISABLED — a nice touch), rumble, or adaptive
triggers; not needed for this pass, and adding it later doesn't require
touching the pygame-based input path.

Planned PC-side layout (not yet created):
```
pc/
  app.py                  # main window, always-on-top, assembles panels
  ui/
    enable_toggle.py
    connection_status.py
    telemetry_view.py     # pyqtgraph plots + enum/bool indicators
    log_view.py           # scrollback, capped buffer
  input/
    controller.py         # pygame joystick reading
    bindings.py           # loads/saves physical->logical button map
    bindings.json          # user-editable config, not code
  network/
    link.py               # QUdpSocket control send / telemetry recv
    discovery.py           # beacon listener, tracks current Pico IP
  protocol.py              # shared message encode/decode (mirrors Pico's)
```

## 5. Button mapping: where the split lives

Two requirements pull in different directions: the PC app should let you
remap *physical* buttons without touching code, and the Pico should host
an FRC-style command/subsystem framework where commands are bound to
*logical* actions (matching the model already familiar from FRC).

Resolution: split it at that boundary.
- **PC side** owns a physical→logical config (e.g. `bindings.json`
  mapping `"button_a" -> "intake_toggle"`), editable without code
  changes. Each frame, the PC sends the drive axes plus the current set
  of active logical action names (and press/release edges for one-shot
  actions) — never raw button indices.
- **Pico side** owns logical→command binding (the `RobotContainer`-
  equivalent), where a future `"intake_toggle"` action gets bound to an
  actual `Command` instance in the scheduler.

This means remapping which physical button does what never requires
touching Pico firmware, while the command-based framework on the Pico
still binds against meaningful names, matching the FRC mental model.

## 6. Pico firmware structure

**Decision: MicroPython**, not CircuitPython.

Reasoning:
- Pico 2 W / RP2350 support is first-class and mature in MicroPython;
  CircuitPython's RP2350 support has historically lagged behind.
- `uasyncio` gives the concurrency this project actually needs: WiFi
  reconnect, UDP receive, the watchdog timer, telemetry send, and the
  future command scheduler all run as cooperative tasks in one loop.
- `machine.WDT` (hardware watchdog) is available as a second, independent
  layer under the application-level watchdog — if the firmware hangs
  outright, the hardware WDT resets the board, which leaves motors
  unpowered (they default off at boot) rather than stuck at their last
  commanded value.
- Direct `machine.PWM`/`Pin` access is what a dozen-plus-motor project
  needs; MicroPython's lower-level hardware API is a better fit here than
  CircuitPython's higher-level, more device-specific driver ecosystem.

Planned Pico-side layout (infrastructure only — no concrete motor or
mechanism code yet):
```
pico/
  main.py                  # boot: start wifi, then all asyncio tasks
  constants.py              # single source of truth: pins, IDs, gains, timeouts
  comms/
    link.py                 # UDP socket, beacon broadcast, wifi reconnect
    protocol.py              # message encode/decode (mirrors PC's)
    watchdog.py               # PC-link staleness -> force-zero outputs
  command_based/
    command.py                # Command base class (initialize/execute/isFinished/end)
    subsystem.py                # Subsystem base class (periodic() hook)
    scheduler.py                 # cooperative scheduler tied to the main loop tick
  hal/
    motor.py                     # Motor interface/ABC only — no concrete driver yet
  telemetry.py                    # log/telemetry streaming helpers
  clock.py                         # wrap-safe monotonic ms since boot
  control_state.py                  # the shared state object comms writes to
  robot_container.py                 # logical action -> command bindings
  secrets.example.py                  # wifi credentials template
```

Key separation (explicitly requested): communication/command-receiving
code never calls into mechanism execution directly. `comms/link.py`
only ever updates a shared, current-command state object; the scheduler
loop reads that state each tick. This means future robot code (a
drivebase subsystem, an arm, etc.) is added entirely inside
`command_based/` and `hal/` without touching the networking layer.

The `Motor` base class is an interface only this pass (e.g. `set_speed`,
`stop`, identity) — no `TB6612Motor` concrete implementation yet, per the
scope for this pass.

## 7. Failsafe / watchdog behavior (precise)

- The Pico tracks `last_rx_ms` (monotonic ms since boot) on every valid
  control frame received.
- Every control-loop tick (~50Hz / 20ms), if
  `now_ms - last_rx_ms > WATCHDOG_TIMEOUT_MS` (proposed **250ms** — about
  12 missed frames at 50Hz, generous margin for hotspot jitter), the
  firmware force-sets all motor outputs to zero and marks internal state
  `DISABLED_FAILSAFE`, regardless of the last received `enabled` value.
- Independent of timeout: whenever the most recently received `enabled`
  flag is `false`, outputs are zeroed every tick — not just left at their
  last value. This satisfies "actively zeroed, not just not updated"
  even when packets are still arriving normally.
- `machine.WDT` is fed once per healthy main-loop iteration only, with a
  hardware timeout longer than the software one (proposed **1500ms**) —
  it exists purely to recover from an outright firmware hang, not as the
  primary safety mechanism.
- WiFi reconnect: on disconnect, retry with backoff (1s, 2s, 5s, capped
  at 10s), indefinitely, as an independent task. The motor watchdog keeps
  zeroing throughout, since no control frames arrive during a WiFi outage
  anyway — the two mechanisms compose correctly without special-casing.
- PC-side "connection" is a UI concept, not a safety one (the PC never
  drives motors directly): mark the connection indicator "lost" if no
  telemetry has arrived for **1000ms**, and keep listening for beacons
  regardless of that state so it can silently recover.

## 8. Telemetry & logging schema

Two message kinds, sent independently so log volume never affects
telemetry rate:

**Telemetry** (fixed-rate snapshot, **10Hz**). The schema grew during
implementation: the fields below are what a snapshot actually carries.
Providers are registered at boot (`Telemetry.add_provider`), so a future
subsystem adds its own keys without this file's structure changing.
```json
{
  "type": "telemetry",
  "seq": 1234,
  "t_ms": 58213,
  "state": {"enabled": false, "failsafe": true, "link_ok": true,
            "wifi": true, "wifi_rssi": -52},
  "battery_v": null,
  "heading_deg": null,
  "loop_hz": 49.8,
  "loop_overruns": 0,
  "free_mem": 102344,
  "ctl_seq": 5821,
  "ctl_age_ms": 18,
  "drive": {"vx": 0.0, "vy": 0.0, "omega": 0.0},
  "outputs": {"front_left": 0.0, "back_left": 0.0,
              "front_right": 0.0, "back_right": 0.0},
  "rx": {"ok": 12043, "invalid": 0, "stale": 3, "tx_err": 0},
  "wdt_trips": 1,
  "commands_running": [],
  "subsystems": 0,
  "actions_held": [],
  "actions_unbound": {}
}
```
`battery_v` is the pack voltage from the INA226's VBUS input (§18) and
`heading_deg` comes from the MAG3110; each is `null` while its sensor is
not answering. They are present-but-null rather than absent so the PC's
plots have a stable schema to bind to.

**Trace** (latency diagnostics, right after each telemetry message, its
own datagram): per-tick and per-frame tables - §24 has the schema.

**Log** (event-driven, sent as they occur, rate-limited to ~50/s with
drop-oldest on overflow so a burst can't starve telemetry):
```json
{"type": "log", "t_ms": 58201, "level": "INFO", "msg": "wifi reconnected"}
```

`t_ms` is milliseconds since Pico power-on (not wall clock) throughout,
per the requirement that everything be relative to Pico boot time — the
PC app is responsible for any wall-clock correlation it wants to do.

**Control** (fixed-rate, proposed **50Hz**, PC→Pico). Protocol 2 (§25):
button edges are numbered `events`, each repeated in several frames;
protocol 1's `actions_pressed` / `actions_released` lists are still read
when a frame has no `events`.
```json
{
  "type": "control",
  "seq": 5821,
  "pc_t_ms": 91820,
  "enabled": true,
  "drive": {"vx": 0.4, "vy": -0.1, "omega": 0.0},
  "actions_held": ["intake_toggle"],
  "events": [[812, "score", 1], [813, "elevator_l4", 0]]
}
```
`pc_t_ms` is also how the robot tells a late frame (§25): over
`FRAME_MAX_LATE_MS` later than the best case, it is dropped.

Format: newline-delimited JSON for all three message kinds. At 50Hz of a
small dict, JSON encode/decode is trivial for the RP2350 (dual Cortex-M33
@ 150MHz) and the human-readability is worth it for debugging over a
flaky hotspot link — this can be swapped for a packed binary
(`ustruct`) format later if profiling ever shows it's actually a
bottleneck, without changing anything above this layer.

## 9. Open items before implementation

- ~~Confirm the Right TB6612FNG PWM A wiring.~~ **Resolved 2026-08**: the
  physical-pin-3 entry was a documentation error. PWM A is physical pin 4
  (GP2), IN A2 is pin 5 (GP3), IN A1 is pin 6 (GP4). See §11 for the new
  problem this surfaced.
- ~~Confirm both TB6612's STBY pins are tied high.~~ **Resolved 2026-08**:
  both are tied to VCC. There is no software standby control, so
  `Motor.stop()` must mean "drive both IN pins to the same level", not
  "assert standby".
- Decide the exact `bindings.json` schema once real mechanism actions
  exist. Partially settled: the file's *shape* is now fixed (drive-axis
  mapping, deadband, curve, physical->logical action map), but the set of
  logical action names is still empty pending real mechanisms.

## 10. Deviations and additions made during implementation

Recorded here rather than left to drift from the code.

- **Three modules added to the Pico side** beyond the planned layout,
  each a piece of glue the plan implied but did not name:
  `clock.py` (wrap-safe monotonic ms — `time.ticks_ms()` wraps and cannot
  go on the wire directly), `control_state.py` (the shared state object
  §6 describes but did not locate), and `robot_container.py` (the
  logical->command binding surface §5 requires).
- **`NullMotor`** exists in `hal/motor.py`. It is a no-op test double,
  not a hardware driver: it makes the failsafe and telemetry paths
  observable during Phase 1 while honouring "no concrete motor driver".
- **Manual IP override** added to the PC's connection panel, because the
  discovery beacon depends on hotspot broadcast forwarding that not every
  phone provides (§3).
- **Edge detection moved entirely to the PC.** `bindings.py` computes
  pressed/released and ships them as name lists. The Pico never reasons
  about button state, and a dropped packet costs at most one frame of
  edges.
- **Sequence-restart handling.** A restarted PC app sends a low sequence
  number that is indistinguishable from a reordered packet. The Pico
  breaks the tie on time, not magnitude: a low sequence arriving after
  more than `WATCHDOG_TIMEOUT_MS` of silence is a new session and
  resyncs; within that window it is stale and is dropped.
- **Input-lag changes (§25):** the robot hosts its own WiFi network by
  default (`WIFI_MODE`), ticks when a frame lands instead of every 20 ms,
  sends telemetry in steps, drops frames more than 100 ms late, and the
  protocol is version 2 (numbered, repeated button events). §3's
  discovery and §7's watchdog are unchanged; a late frame counts as no
  frame.
- **Enabling has preconditions on the PC side.** The toggle refuses to
  arm without both a live telemetry link and a detected controller, and
  force-disables on link loss, controller disconnect, robot address
  change, and app close. This is a UI-level convenience, not a safety
  mechanism — the Pico's watchdog remains the only thing that actually
  makes the robot safe.

## 11. ~~PWM slice collision~~ — RESOLVED 2026-08

Right PWM A was moved from GP2 to **GP5** (physical pin 7). The four
motor PWM pins now sit on slices 2B, 6B, 1A and 5A — four distinct
slices, no shared compare registers. GP2 is free.
`constants.check_pwm_conflicts()` stays in place as a regression guard
and is clean; the host test suite asserts both that it passes now and
that it would still catch the old GP2/GP18 pairing.

The original analysis is kept below for the record.

### Original finding

Resolving the PWM A question created a new one. On RP2350A (Pico 2 W,
GPIO0-29) the PWM block maps GPIOs to slices as
`slice = (gpio // 2) % 8, channel = gpio % 2` — the same wraparound
pattern as RP2040. Two GPIOs sixteen apart therefore land on the same
slice *and* the same channel, sharing one compare register.

`GP2` (Right PWM A, the newly corrected pin) and `GP18` (Left PWM A) are
both **slice 1, channel A**. They cannot hold different duty cycles, so
back-right and front-left would be locked to the same speed — which
defeats mecanum entirely.

Nothing in Phase 1 depends on this (no concrete motor driver exists), and
`constants.check_pwm_conflicts()` logs a WARN at every boot until it is
resolved. Recommended fix: move Right PWM A from **GP2 to GP5** (physical
pin 7, slice 2 channel B), which keeps the right driver's signals in one
contiguous physical block (pins 4-7) and leaves every PWM pin on a
distinct slice.

Note for whoever wires this: GP26 (Left PWM B) and GP27 are slice 5
channels A and B. Sharing a slice across *different* channels is fine —
duty cycles stay independent, only the frequency is shared, and all four
motors run at `PWM_FREQ_HZ` anyway. Sharing a slice *and* channel is the
failure mode.


## 12. Drivetrain (Phase 2)

### Frame convention

WPILib's, so it transfers: **+vx forward** (away from the driver),
**+vy left**, **+omega counter-clockwise**, heading increasing CCW. The
DualSense reports +y downward and +x rightward, so `left_y` and `right_x`
are both inverted in `bindings.json` to land in this frame. Getting this
consistent matters more than which convention is chosen — a sign error
here is a robot that strafes the wrong way only when field-oriented is
on, which is a miserable thing to debug on the floor.

### Kinematics

Normalized inverse mecanum, X-roller:

```
front_left  = vx - vy - omega        back_left  = vx + vy - omega
front_right = vx + vy + omega        back_right = vx - vy + omega
```

Then desaturated by the largest magnitude if any wheel exceeds 1.0.
Desaturation divides **all four together**, never per-wheel: scaling
wheels independently changes the direction the robot travels, not just
its speed.

The normalized form is used rather than WPILib's m/s form because track
width and wheelbase are unmeasured. The cost is that `omega` is in
arbitrary units rather than rad/s, which only matters for odometry — and
there are no encoders, so there is no odometry either way.

### Field-oriented control

The translation vector is rotated from the field frame into the robot
frame before kinematics:

```
vx_robot =  vx*cos(θ) + vy*sin(θ)
vy_robot = -vx*sin(θ) + vy*cos(θ)      θ = heading − field_forward
```

`omega` is never transformed — spinning is spinning in either frame.

`field_forward` is captured from the **first trustworthy magnetometer
reading after power-on**, not from the first reading: an unhealthy sample
would bake a wrong reference in permanently. It is re-capturable at any
time from the `reset_field_forward` action, which is the standard fix for
accumulated heading error.

Fallback is automatic and honest. If the magnetometer is missing or
unhealthy, the drivetrain reverts to robot-oriented and says so in
`field_frame_active`. A robot steered in a frame that is silently wrong
is worse than one steered in an honest one.

### Speed matching (resolved — the layer stays, the mismatch is gone)

**Historical note, kept because the layer it produced is still in the
code.** The first drivetrain had mismatched gearboxes: 120 RPM on the
right, 330 on the left. Equal duty cycles therefore produced a robot that
curved rather than driving straight, and on a mecanum base a wheel-speed
disagreement does not merely bias the heading — it breaks translation,
because translation *is* the ratio between wheel speeds. With no
encoders, the only correction available was to hold the fast pair back to
the slow pair's ceiling, which cost the left wheels roughly two thirds of
their range.

**All four corners are now 500 RPM motors.** Every `speed_scale` is
1.0, the compensation is a no-op, and the robot keeps its full speed.

The layer is deliberately still here, for two reasons: a mismatch can
return with the next spare motor, and `set()`'s contract — a fraction of
the **robot's** top speed, not the motor's — is the right contract either
way.

```
duty = min_duty + |speed| * speed_scale * (1 - min_duty)
speed_scale = robot_max_rpm / this_motor_max_rpm      (1.0 everywhere today)
robot_max_rpm = min(MOTOR_FREE_RPM.values())
```

It lives in the motor rather than the drivetrain because the drivetrain
thinks in wheel speeds and per-motor characterization is a property of
the motor. `SPEED_MATCH_ENABLED` stays `True`: with equal RPMs it changes
nothing, and leaving it on means an unequal entry in `MOTOR_FREE_RPM`
is compensated automatically rather than silently making the robot curve.

`MOTOR_MIN_DUTY`, the stiction floor, is *not* obsolete along with the
mismatch. It was doubly important when the left wheels lived below 36%
duty, but every N20 has a duty below which it will not start under load,
and the drivetrain's move to 2S changes where that floor sits. Still
measured per motor, still 0.0 until it is.

Caveat, unchanged: duty→RPM is assumed linear. That is decent mid-range
and poor near zero, which is what the stiction term patches. Without
encoders this cannot be better than the numbers in `constants.py`.

### Magnetometer honesty

Heading comes from `atan2` of two axes, so the robot must be roughly
level; there is no accelerometer to tilt-compensate with. Three error
sources, in order of severity:

1. **Hard iron** — fixed offset from the motors' steel and magnets. Large
   (tens of degrees uncalibrated) but correctable, which is what
   `MAG_HARD_IRON` and the in-robot calibration routine are for.
2. **Current-dependent distortion** — the field from motor current scales
   with throttle, so calibration cannot remove it. Shows up as heading
   drifting while driving hard and settling when stopped. Physical
   mounting distance is the only real fix.
3. **Environment** — steel benches, laptops, magnets. The magnitude
   window (`MAG_FIELD_MIN_LSB`/`MAX_LSB`) catches gross cases and marks
   the reading unhealthy rather than returning a confident wrong number.

Heading is low-passed on the **unit vector**, not the angle: averaging
degrees across the ±180° seam produces a heading pointing backwards.

### Files added

```
pico/hal/tb6612.py            # concrete motor driver + build_drive_motors()
pico/hal/mag3110.py           # magnetometer, filtering, calibration
pico/subsystems/drivetrain.py # kinematics, FOC, subsystem lifecycle
pico/commands/drive_command.py# DriveCommand + heading utilities
```

`subsystems/` and `commands/` are new top-level packages, mirroring
WPILib's layout. This is a **deviation from the README's original
instruction** to put subsystem code under `command_based/`, made
deliberately: `command_based/` holds the framework, and mixing
robot-specific mechanisms into it would blur exactly the boundary the
project is trying to keep. The constraint that actually matters —
`comms/` never touching mechanism code — is unchanged and still enforced
by the host test suite. README updated to match.


## 13. Postmortem — "the motor that only turned one way"

Worth reading before debugging any motor channel, because the failure
mode was convincing and the diagnosis path had a hole in it.

### Symptom

`back_right` drove forward normally and did nothing in reverse. A
multimeter showed **0V across the motor** in the dead direction. The
motor turned freely by hand. Continuity from Pico to driver checked out
repeatedly.

### Actual cause

`IN A2` was wired to **physical pin 3**, which on a Pico 2 W is a **GND
pin**, not a GPIO. The input was therefore tied low permanently.

Trace it: forward is IN1=H, IN2=L, which works fine because IN2 is
supposed to be low. Reverse wants IN1=L, IN2=H — but IN2 is strapped to
ground, so you get IN1=L + IN2=L, which is coast. Coast reads 0V across
the motor. One motor, one wrong pin, and it looks exactly like a dead
H-bridge.

The fix was moving that wire to a real GPIO. Two TB6612s were replaced
before this was found.

### Why the debugging went wrong

- **The 0V reading was read as "nothing is happening".** On a TB6612,
  0V across the motor is a *state* — coast (L/L) or short brake (H/H) —
  not an absence of one. Both are what a stuck IN pin produces.
- **Continuity cannot find this.** Continuity proves the wire reaches the
  driver. It says nothing about what else that node touches. A wire to a
  GND pin passes continuity perfectly.
- **"Fault follows the channel" was assumed to mean a bad chip.** It
  means a bad *channel*, and a channel includes its wiring. The
  instruction that drew that conclusion (SETUP §7b step 3) was wrong to
  jump straight to the chip.
- **A stale documentation error propagated.** The very first
  `PROJECT_CONTEXT.md` flagged "physical pin 3 is a GND pin" as an open
  question. It was later declared a transcription error and closed — but
  the physical wire really was on pin 3 the whole time.

### Rules adopted

1. **Physical pin numbers are first-class.** The pinout CSV leads with
   `physical_pin`, and GND/power pins are called out explicitly.
2. **0V across a motor is a diagnosis, not a dead end.** It means L/L or
   H/H on the IN pins. Go read the IN pins.
3. **Probe the pad, not the pin, and measure to 3V3 and GND, not just
   for continuity.** `motor_bench.readback()` exists for this: it
   commands each IN pin and reads the actual pad level back, which
   catches a pin held by something outside the Pico.
4. **Suspect wiring before silicon.** Replacing a part is the expensive
   hypothesis; test it last.

### Still unexplained

One observation was never accounted for: after a power cycle the channel
worked correctly **exactly once**, then reverted until the next reboot.
A hard strap to ground does not explain that, and no mechanism was ever
confirmed. It may have been a marginal joint alongside the wiring error.
If anything like it reappears on the rewired robot, do not assume it is
the same bug — it is a separate, unsolved one.

## 14. What the rewire (rev 2026-09) changes in firmware

`docs/hardware/pinout.csv` rev 2026-10 is **as built** — the harness in
front of you. Items 1 and 2 are **done** (2026-10, see §15); the rest are
not, except where marked done below. In order:

1. ~~**`constants.py` pin numbers**~~ — **done.** Every motor PWM pin
   moved; the drivetrain PWM pins are now GP2/GP19/GP4/GP5 (front right
   was GP3 until it turned out damaged, §16). The whole map was
   transcribed, not just the drivetrain.
2. ~~**Direction pins move to an MCP23017 I2C expander.**~~ — **done.**
   `TB6612Motor` takes output-bit objects instead of constructing
   `Pin(in1)`/`Pin(in2)`, so a direction bit can live on a native Pin or
   an expander port. The PWM path did not change.
   Safety note that makes this acceptable: **with PWM at 0 a TB6612
   channel cannot drive, whatever its IN pins hold** (it short-brakes, or
   coasts if both are low), so `Motor.stop()` and the whole failsafe path
   stay entirely on Pico-native pins and keep working even if the I2C bus
   dies.
3. ~~**New subsystems**~~ — **done except the status LEDs.** Intake,
   straightinator and the RSL in step 1 (§17); elevator, arm and gripper
   in step 2 (§18).
4. ~~**Servo support**~~ — **done** (`hal/servo.py`, §18). The two elevator servos are
   continuous-rotation (so they take a *speed*, not an angle) while the
   arm servo is a positional 9g (which takes an angle). They should not
   share one class. They are also on different supplies now (elevator on
   2S, arm on the BEC), which does not change the signal — 50Hz, 1–2ms,
   3.3V logic either way — but does change how fast the elevator servos
   actually turn for a given pulse.
5. ~~**`MOTORS` grows past the drivetrain.**~~ — **done** (§17). `constants.MOTORS` was
   currently drivetrain-only and is consumed by `build_drive_motors()`;
   splitting drivetrain from mechanism motors is cleaner than one flat
   dict.
6. **Rail-dependent constants must be re-measured.** The rewire puts the
   drivetrain on 2S and the mechanism motors on 5V (see
   `PROJECT_CONTEXT.md` § Power), so `MOTOR_FREE_RPM` and
   `MOTOR_MIN_DUTY` no longer describe every motor's rail. Two
   consequences: the drivetrain's values must come from a 2S bench run,
   not the current ones; and if mechanism motors ever join those dicts,
   they belong in a separate group, because the values are only
   comparable within a rail. Speed matching itself is unaffected — it is
   a ratio between two motors on the same rail.
7. **INA226: elevator current only — settled, and it shapes the driver.**
   **Done** (`hal/ina226.py`, §18): all three points below are how it was
   built.
   The shunt goes in series with the 2S feed to the elevator servos and
   carries nothing else; VBUS taps the pack directly for voltage. The
   drivetrain is deliberately outside the shunt path, because a shunt
   carrying both could not tell a stalled elevator servo from a hard turn
   and the travel limits depend on exactly that distinction. Three things
   follow for the driver:
   - **Read bus voltage and shunt current as separate values; ignore the
     POWER register.** It multiplies two different nodes in this layout.
   - **Calibration is a wiring fact, not a default.** Full-scale
     differential is ±81.92mV, so the fitted shunt sets the range: 0.01Ω
     gives 8.2A at 0.25mA/LSB. The value lives in `constants.py` with the
     other hardware characterization, and a stock 0.1Ω module would
     saturate at 0.82A — inside the range the limits must see.
   - **A current threshold can be a real end stop.** Because the shunt is
     isolated to the elevator, "current over X for Y ms → stop and mark
     the limit" is sound. It must still be a subsystem-level rule, not a
     comms-level one, and it must not be the *only* protection: the
     encoder gives position, current gives contact, and losing the I2C
     bus must fail to "no limit sensing, elevator disabled" rather than
     to "limits never trip".
8. ~~**The status LEDs are active low; the RSL is active high.**~~ —
   **done** (`hal/rgb_led.py`, §19): built already off, polarity from
   `constants.RGB_ACTIVE_LOW`. Both RGB
   LEDs are common anode (commons on 3V3), so a leg lights when its pin
   goes low and every duty must be inverted. The trap is that
   `duty_u16(0)` is full brightness, so the six LED pins must be driven
   high early in boot — before anything that can raise — or a crash during
   init leaves both LEDs on at 100%. The RSL, being a discrete LED, is the
   opposite polarity. Whatever drives the LEDs should take the polarity as
   configuration rather than hard-coding it, because the two conventions
   now coexist and the RSL must stay in sync with the same state the
   failsafe uses.

## 15. Direction pins on the MCP23017 (Phase 3, items 1-2)

What was built to make the drivetrain match the rev 2026-10 harness, and
the decisions behind it.

### The pin map

`constants.py` holds the whole as-built map, transcribed from
`pinout.csv`: all four TB6612s, the servos, both RGB LEDs (with
`RGB_ACTIVE_LOW = True`) and the RSL (`RSL_ACTIVE_LOW = False`), encoder,
LDR and the three I2C addresses. Pins without code yet are there anyway,
so the guards can see the whole map. PWM pins are ints (GPIO numbers);
direction pins are the CSV's own spelling, `"GPA0"`..`"GPB7"`, so the two
files can be read side by side.

Three guards, because a hand transcription is exactly where a §13-style
mistake gets in:

- `check_pin_claims()` at boot — no GPIO or expander bit claimed twice,
  nothing on a radio-owned GPIO (23/24/25/29).
- `check_pwm_conflicts()` at boot — now every PWM output, not only the
  motors, and both slice rules: shared compare register (the RGB red pair
  is the one allowed exception, listed in `PWM_SHARED_OK`) and shared
  frequency (a 20kHz motor can never sit on a 50Hz servo slice).
- `tools/test_logic.py` reads `pinout.csv` and fails on any entry that
  disagrees with `constants.py`.

`check_pwm_neighbours()` is gone: it compared a motor's PWM slice with its
own direction pins, and direction pins are no longer on the Pico.

### The output-bit contract

`hal/output_bit.py`: an output bit is anything with machine.Pin's
`value(level)` / `value()` shape and a `label` ("GP4", "MCP GPA0").
`make_output(spec, expander)` builds a `NativeBit` from an int or an
`ExpanderBit` from a bit name. `TB6612Motor` only ever sees this shape,
so moving a direction pin between the Pico and the expander is a
`constants.py` edit.

One difference the motor has to respect: a native write cannot fail, an
expander write can.

### Failure semantics

These are the load-bearing decisions; they are also what the host tests
pin down, and both were mutation-tested.

- **`stop()` never depends on the bus, and never raises.** It zeroes PWM
  first — which alone stops the channel — then sets the brake/coast IN
  levels best-effort, swallowing `OSError`. If it raised,
  `Motor.stop_all()` would abort at that motor and leave the rest
  running.
- **A failed direction write makes the motor refuse to drive.** If
  `set()` cannot write IN1/IN2, the latch may still hold the *previous*
  direction, and applying duty would drive the wheel backwards. The
  motor holds PWM at 0, reports duty 0, and counts `direction_faults`.
  It does not raise: the control loop's exception handler would log at
  50Hz and drown every other log line.
- **While the expander is unhealthy, every write is refused** — even one
  that matches the latch — until `MCP23017_RETRY_MS` has passed. The
  retry is a full `init()`, not a register write, because a chip that was
  reset comes back with every pin an input. The window also bounds what
  a stuck bus costs: one I2C timeout per window, not one per write per
  tick.
- **Health is reported once per edge.** The drivetrain logs ERROR when
  the expander drops and INFO when it returns, and the expander's
  `mcp_ok` / `mcp_writes` / `mcp_errors` / `mcp_error` go into telemetry
  (`mcp_ok` and `mcp_errors` are on the PC's state grid).
- **Boot with the expander missing still boots.** `init()` never raises;
  the robot comes up, logs why it cannot drive, and keeps retrying.

### Init and bus traffic

`init()` writes OLAT = 0 *before* IODIR = outputs, so no pin ever becomes
an output holding a stale latch (after a soft reboot the chip keeps
whatever the last run left). All 16 pins become outputs, spares
included, all low — every channel coasting until its motor is
constructed, which then short-brakes it.

The driver keeps a shadow of OLAT and writes only when a bit changes, so
steady driving costs no I2C time; a reversal costs two one-byte writes.
There is no periodic resync of the shadow: the chip's RESET is tied to
3V3 and it shares the Pico's supply, so it should not reset without the
Pico resetting too. If wheels ever stop responding while `mcp_ok` stays
TRUE, that assumption is the first thing to doubt.

### Who owns the bus

`RobotContainer.setup_shared_hardware()` builds the I2C bus and the
expander once, before any subsystem, and passes them in: the bus carries
the magnetometer, the expander and the INA226, and the expander carries
direction pins for all seven motors, so neither belongs to the
drivetrain. `Drivetrain` no longer constructs its own `I2C`.

### Files added or changed

```
pico/hal/mcp23017.py          # expander driver + ExpanderBit (new)
pico/hal/output_bit.py        # NativeBit, make_output() (new)
pico/hal/tb6612.py            # IN pins as output bits; failure rules above
pico/robot_container.py       # owns the I2C bus + expander
pico/subsystems/drivetrain.py # takes bus + expander; logs expander edges
pico/constants.py             # rev 2026-10 pin map + guards
tools/motor_bench.py          # IN pins via the expander; mb.bus()
```

## 16. Postmortem — "front right goes to full speed at any command"

The second time a single motor channel fooled the obvious tests. Read
alongside §13.

### Symptom

Through the driver station, front right went to full speed at the
slightest stick movement and stopped at zero; the other three wheels
were proportional. `mb.sweep()` passed: every wheel, both directions.

### What it was

**GP3's output stage is damaged: it drives high but not low.** Told to
output low it sat at ~2.5V. As a 20 kHz PWM output it therefore spent the
"off" part of every cycle at ~2.5V instead of 0V, and the TB6612 read the
line as permanently high — so speed came from the direction pins alone:
any non-zero command meant full speed, zero meant brake. The cause of the
damage is unknown. GP3 has a history: under the old harness it was
driven as a direction pin through the §13 period.

Fixed by moving front-right PWM to **GP19 (physical pin 25)**, the same
PWM slice and channel (1B), and moving encoder B from GP19 to the spare
GP20 (pin 26). `constants.DAMAGED_GPIO` lists GP3, and
`check_pin_claims()` refuses any use of it.

**Confirmed by the fix:** the isolation test (unsolder the wire at the
TB6612 and drive the bare pin low) was skipped in favour of the rewire,
but on GP19 front right is proportional like the other three wheels
(2026-10b). The same wire, driver and motor work from a healthy pin, so
the RIGHT TB6612 was never at fault — GP3 was the whole story.

### How it was found, and what misled

1. **Firmware ruled out first.** A host simulation gave all four wheels
   identical duties, and a register dump on the robot showed slice 1
   exactly as intended (`TOP=7499` = 20 kHz, `B=1875` = 25%, not
   inverted). The firmware was asking for the right thing.
2. **A meter on DC volts reads PWM as its average.** At 25% duty both
   ends of the line read ~2.5V instead of ~0.8V — the wire was fine, the
   signal on it was not.
3. **The decisive test was static:** `Pin(3, Pin.OUT, value=0)` read
   ~2.5V; `value=1` read 3.3V. An output that cannot reach 0V is the pin.
4. **Red herring: RP2350 floating inputs.** A pin read as an input with
   nothing driving it (or with only the internal pull-down) can float to
   ~2.2V and read `1` — a known RP2350 erratum. That produced a `1` in one
   readback and `0` in the next, and it briefly suggested an external
   source holding the line high. On this chip, an input reading `1` is
   not proof that something outside drives the pin.

### Rules adopted

1. **Test motors at partial duty, not only full.** At 100% duty there is
   no "off" phase, so a pin that cannot drive low looks perfect.
   `SETUP.md` §6b step 0 now runs `mb.sweep(duty=0.25)` too.
2. **To test a suspect output, drive it statically low and high and
   measure.** It is the cheapest test that separates "pin" from
   "everything downstream".
3. **Do not trust a floating-input readback on an RP2350.** Drive the
   pin, or measure it with a meter, instead.
4. **A broken pin is recorded in the pin map, not just worked around.**
   `DAMAGED_GPIO` makes the guard reject it, so nobody "tidies" a wire
   back onto it later.

## 17. Coral path, state machine and RSL (Phase 3, step 1)

Behaviour specified by the human before any code was written (2026-10);
the decisions and the reasons behind them are recorded here. After the
first drive test the human moved intake and unjam from R2/R1 to **L2/L1**
(muscle memory) and tuned the speeds, reverse time and drop fraction in
`constants.py`; the text below uses the current buttons.

### The RSL, and the onboard LED as its twin

FRC convention: solid while disabled, blinking while enabled. The Pico's
onboard LED does exactly the same thing at exactly the same time.

- **It follows the effective state.** `main.control_tick` calls
  `SignalLight.update(self.enabled, t)` right after the failsafe decides
  `enabled` - never with `ControlState.enabled`, which is only what the PC
  asked for. When the link goes stale while the PC still says ENABLED,
  the light goes solid on the same tick the motors are zeroed. This is
  the rule ROADMAP set for the RSL ("driven from the same state the
  failsafe uses, not a separate flag"), and a test enforces it.
- **The two lights cannot drift.** One pattern is computed per tick and
  every output is written from it in the same call. Each output remembers
  what it last showed, so a write that failed is retried on the next tick.
  The only difference is latency: the RSL is a GPIO, the onboard LED sits
  behind the CYW43 radio chip and trails it by microseconds.
- **Enabling is visible at once.** Each enable starts with an OFF phase.
- **The blink rate is a placeholder.** FRC publishes none. WPILib's status
  light reference says only "Blinking - Robot On and Enabled", and the
  roboRIO generates the blink inside its closed FPGA image. WPILib's
  open-source HAL has no number either (checked 2026-10: the SystemCore
  and simulation `HAL_GetRSLState` are stubs). Community advice is to film
  a real RSL and count frames. `RSL_ON_MS` / `RSL_OFF_MS` started as a
  500 / 500 (1 Hz) placeholder; the human set **200 / 200** on the robot
  (2026-10) and confirmed it as the correct timing.

### Intake and straightinator: one subsystem

They always run together, so `subsystems/intake.py` owns both motors.
The scheduler hands both to one command at a time; no command can drive
one without deciding what the other does. Positive speed pulls coral in;
`MECHANISM_INVERTED` corrects wiring, and speeds are 0..1 magnitudes whose
direction comes from the action (`check_fractions()` warns at boot about a
negative one rather than silently clamping it).

`constants.MOTORS` was split into `DRIVE_MOTORS` and `MECHANISM_MOTORS`.
`MOTOR_FREE_RPM` / `MOTOR_MIN_DUTY` / `MOTOR_INVERTED` stay drivetrain-only:
mechanisms are not speed-matched and run on a different rail, so their
numbers would not be comparable anyway.

### Who wins when commands collide

Source of truth: the docstring of `commands/coral_commands.py`. In short:

| Situation | Result |
|---|---|
| Coral flagged while L2 intakes | The pickup reverse interrupts L2 |
| L2 pressed during the pickup reverse | Ignored - the reverse is not interruptible |
| L2 still held when the reverse ends | No resume: an interrupted held binding needs a fresh press, and the robot is no longer EMPTY anyway |
| L2 pressed in any state but EMPTY | Ignored (one coral at a time) |
| L1 and L2 together | L1 wins - unjam is not interruptible |
| L1 pressed during the pickup reverse | Waits for the reverse, then takes over |
| Force EMPTY (D-pad left; D-pad down until 2026-10) | Always: from any state, enabled or not, mid-reverse included |

The held-binding detail is load-bearing and now documented on
`RobotContainer.bind_held`: once a held command has been scheduled it
counts as used until the button is released, so a command interrupted
while its button is still held is not restarted. A schedule that is
*refused* is retried every tick while held. Bindings are polled in order,
so when one held command replaces another the replacement can start one
tick (20 ms) late.

### The state machine: seven states, not six

`EMPTY, HANDOFF, CORAL_IN_GRIPPER, L1, L2, L3, L4` (`state_machine.py`).
The human proposed six - no state for "coral in the cradle but not in the
gripper", because with no algae a coral should never rest in the cradle.
Agreed for a *resting* state, but the handoff itself takes time and can
be interrupted, so HANDOFF was added (decided together, 2026-10) to mean
"a coral is in the cradle and the handoff is pending or running". The
reason is that nothing else can remember it. The cradle flags a coral
once, on arrival, and the gripper has no sensor. If the robot is disabled
mid-handoff, or a grab misses, the state machine is the only record that
a coral is waiting.

Implemented in step 1: `EMPTY -> HANDOFF` on a flag, the pickup reverse on
every flag in EMPTY and HANDOFF, L2 only in EMPTY, and `reset()` (force
EMPTY) cancelling everything the machine started. The state survives
disable on purpose: disabling the robot does not move the coral. Step 2
added `HANDOFF -> CORAL_IN_GRIPPER` (the handoff routine, restarted after
the homing that follows a re-enable) and every L1-L4 transition - the
complete table is in §18.

### Cradle detection: a drop against ambient, not a threshold

No LED lights the cradle, so the photoresistor sees room light, and no
fixed reading means "coral". `DropDetector` (`subsystems/cradle.py`) keeps
a running baseline of ambient that follows the light **up quickly** (250 ms
time constant) and **down slowly** (5 s). A coral's shadow arrives within a
few ticks, long before the baseline can follow, so it is measured against
the room as it was a moment earlier. A room dimming slowly is tracked and
never flagged. That asymmetry is what makes it a spike detector.

- **Flag:** reading below `ambient * (1 - CRADLE_DROP_FRACTION)` for
  `CRADLE_DROP_MS` continuously - the two knobs the human asked for.
- **Once per coral:** after a flag the detector latches until the light
  has been back above the line for `CRADLE_REARM_MS`, so a coral sitting
  in the cradle is one coral, and a wiggle is not a second one.
- **Honest when it can't see:** below `CRADLE_MIN_AMBIENT` the room is too
  dark to cast a shadow; detection pauses and `cradle_dark` says why.
- **Only acted on while enabled:** flags are drained every tick (one
  raised while disabled never fires late), but only acted on while
  enabled - coral only moves when the robot does, and people handling a
  disabled robot shade the cradle. A flag while disabled is still logged,
  so the sensor can be tested by hand.
- **Median of 5 ADC reads per tick:** no filter cap is fitted, and a
  single sample landing on a motor's switching edge can't move a median.

Known limit: a sustained shadow over the cradle looks exactly like a coral.
`CRADLE_DROP_MS` filters out brief ones; nothing in software can tell a
long one apart. A dedicated LED shining at the sensor would remove the
problem, if it becomes one.

### Telemetry added

`rsl_on` (state), `robot_state`, `robot_state_ms`, `intake_mode`,
`intake_duty`, `cradle_raw`, `cradle_ambient`, `cradle_line`,
`cradle_drop`, `cradle_flag`, `cradle_dark`, `cradle_count`. The driver
station shows the state ones in its grid and plots raw / ambient / line,
which is the tuning view for the cradle.

### Files added

```
pico/state_machine.py           # the 7-state machine
pico/subsystems/intake.py       # intake + straightinator
pico/subsystems/cradle.py       # DropDetector + Cradle subsystem
pico/commands/coral_commands.py # L2 / L1 / pickup reverse / reset
pico/hal/signal_light.py        # RSL + onboard LED
pico/hal/light_sensor.py        # median-filtered ADC read
tools/test_coral.py             # unit + whole-robot tests for all of it
tools/fakes.py                  # shared test doubles
```


## 18. Elevator, arm, gripper and routines (Phase 3, step 2)

The scoring end. Behaviour specified by the human in writing before any
code (2026-10, "Claude Elevator Prompt"), with their Arduino bench sketch
(`Pose_Playback.ino`) as the starting point: its decoder, closed loop and
homing numbers carry over unchanged, so a count or a current means on the
robot what it meant on the bench. Where the spec was silent, the decision
taken is listed at the end of this section; the human has confirmed or
corrected each one (2026-10).

### Hardware model

- **Elevator servos** (2x TK320MG, continuous rotation, 2S, through the
  INA226 shunt). A continuous servo's pulse sets *speed*: the stop pulse
  is stop, stop ± `ELEVATOR_SERVO_RANGE_US` is full speed. The two face
  each other, so one runs mirrored (`ELEVATOR_SERVO_INVERTED`), and each
  has its own trimmable stop pulse (`ELEVATOR_SERVO_STOP_US`).
  `ContinuousServo` is a `Motor`, so `Motor.stop_all()` - DISABLED, the
  link watchdog, every crash handler - zeroes it like any other motor.
  **"Stopped" means the stop pulse, never "no pulse"**: a digital servo
  that loses its signal may keep doing what it was last told. Positive
  elevator speed is UP.
- **Encoder** (mouse scroll wheel, GP18/GP20). Decoded exactly as the
  bench sketch did: every valid Gray-code transition counts ±1, a
  two-state jump (a missed edge) counts nothing and is reported as
  `elevator_skipped`. It runs in a **hard** pin interrupt, because a soft
  one waits for the Python VM and a garbage collection can make it drop
  edges; the price is a handler that must never allocate. The RP2350's
  PIO decoder needs adjacent pins, which these are not.
- **INA226.** Current is computed from the raw shunt-voltage register
  divided by `INA226_SHUNT_OHMS`, not from the chip's CURRENT register,
  whose calibration value can be wrong or lost and then reads a confident
  wrong number. Full scale is ±81.92 mV, so the stock 0.1 Ω "R100" shunt
  (the one the bench sketch ran with) pins at 0.82 A; a pinned reading
  is flagged `ina_clipped`, and `check_fractions()` warns at boot if a
  current threshold is at or above the clip (it could never trip). A
  failed read marks the sensor unhealthy and it is retried at most every
  `INA226_RETRY_MS`. Pack voltage (VBUS) is now the `battery_v` telemetry.
- **Arm** (TowerPro 9g, positional, 5 V BEC). The pulse sets an angle,
  mapped like Arduino's `Servo.write()` (544-2400 µs over 0-180°) so the
  bench angles carry over. There is no position feedback, so routines get
  an arm *speed* by walking the commanded angle toward the target at
  `speed x ARM_MAX_DEG_PER_S`, and "arrived" means the command reached the
  target `ARM_SETTLE_MS` ago. The arm is **limp from power-on until its
  first command**, and that first command jumps straight to the target
  (where it physically is, is unknown) with a full sweep's time allowed.
  Stopping means holding: while disabled nothing new is sent, and a
  positional servo holds its last angle.
- **Gripper** (roller, GRIPPER TB6612 channel A). Signed speed: + pulls a
  coral in, - pushes it out. `MECHANISM_INVERTED["gripper"]` fixes wiring.

### Closed loop and holding

The bench sketch's controller, unchanged: within
`ELEVATOR_TOLERANCE_COUNTS` the servos stop; otherwise speed is the error
over `ELEVATOR_PROP_BAND_COUNTS`, clamped to ±1, scaled by the move's
speed cap, and never below `ELEVATOR_MIN_DRIVE` (stiction). Holding is the
same loop: `HoldCommand` is the scoring end's default command, so whenever
nothing else owns it the elevator is pushed back to its target if it
sags. Every command that moves the scoring end requires all three of
elevator, arm and gripper, so exactly one is in charge at any moment: a
routine, homing, a pose move, or Hold.

### Homing

`HomeCommand`: the elevator drives down at `HOMING_SPEED` and, **at the
same time**, the arm swings to `HOMING_ARM_ANGLE` (or
`HOMING_ARM_ANGLE_WITH_CORAL` when the robot is in any state but EMPTY).
Moving them together was the human's call: the time saved is worth the
risk of the arm meeting something on the way down. The bottom is a
current spike: at or above
`HOMING_CURRENT_A` continuously for `HOMING_CURRENT_MS`. Then the servos
stop and that encoder count becomes 0. No spike within
`HOMING_TIMEOUT_MS` faults the elevator, and homing refuses to start
without a working current sensor (it could never find the bottom).

It runs on every enable by the operator (not when the link comes back -
§21), after every scoring routine, on the home button
(D-pad down) in any state, and as a routine step written
`Step(elevator=HOME)` (below). Afterwards a robot holding a coral (CORAL_IN_GRIPPER, L1-L4)
goes to CORAL_IN_GRIPPER, HANDOFF restarts its handoff (still waiting out
`HANDOFF_DELAY_MS` if the coral was flagged mid-homing), and EMPTY stays
EMPTY - each in its pose. While homing runs, level and score buttons are
refused, and forcing a state changes the state but does not cut it short.

### The safety latch

Outside homing, current at or above `SAFETY_CURRENT_A` for
`SAFETY_CURRENT_MS` means the elevator is jammed or over-travelled.
`Elevator.trip()` stops the servos on that tick, forgets home and latches
`elevator_fault` with the first reason (the root cause). The same latch
catches everything else that leaves the elevator unable to sense its
limits or reach its targets:

| Fault | Why it latches |
|---|---|
| current spike while moving or holding | jam or over-travel - the spec's failsafe |
| no current reading for `INA226_STALE_MS` while moving | no limit sensing means no moving (§14 item 7) |
| homing without a healthy INA226 | it could never find the bottom |
| homing with no spike within `HOMING_TIMEOUT_MS` | wrong direction, or a threshold it cannot reach |
| a routine step not done within its timeout | it is not getting where it is told |

While it is latched **nothing on the scoring end moves**: the servos sit
at their stop pulse, the arm is frozen where it was (Hold stops walking
it), level and score buttons are refused with "the elevator is not
ready", and **re-enabling does not re-home** - the operator is told
instead. Only the home button clears it, and it homes straight after (pressed
while disabled, it clears the fault and homing runs on enable). Nothing
clears it automatically, as the spec asks.

### Routines: a table of steps

A routine is a list of `Step`s; each step is one moment of synchronized
motion. Everything a step names starts together, and the step is over
when everything it named has arrived and at least `time_ms` has passed.

```python
Step(elevator=10, elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.0)
```

Fields: `elevator` (counts, or `HOME` - below), `elevator_speed` (0..1 cap), `arm` (deg),
`arm_speed` (0..1), `gripper` / `intake` / `straightinator` (-1..1),
`time_ms`, `timeout_ms`. **A field left out keeps doing what it was
doing:** the elevator keeps holding its last target, the gripper keeps
spinning.
One executor, `RoutineCommand`, plays them all: one definition of
"arrived", one timeout rule (`ELEVATOR_MOVE_TIMEOUT_MS + time_ms` unless
the step says otherwise; a timeout faults the elevator), one progress
readout (`routine` telemetry, e.g. `handoff 2/3`). Ended early - faulted or
interrupted - it stops the gripper and anything else it started; finished
normally, its last outputs stand until the next command, and every
routine the state machine runs is followed by a pose or by homing, which
set them.

**`Step(elevator=HOME)`** runs the homing sequence as that step's elevator
move: down at `HOMING_SPEED` to the current spike, the encoder re-zeroed,
then holding at 0. The step arrives once that is done and whatever else
it names has arrived, so the arm and gripper move during it like any
other step. It times out after `HOMING_TIMEOUT_MS` (+ `time_ms`). Added at
the human's request after the first robot test: the handoff goes to the
bottom anyway, so homing there re-zeroes the encoder for free. Cut short,
it stops the elevator - un-homed, so forcing a state afterwards homes
before it moves to the pose.

**Why a table, not WPILib composition.** The human left the structure open
and asked for routines that are easy to add, change and remove, with
control of every element. `Sequence(Parallel(Elev(10, 1), Arm(0, 1)),
...)` is more general, but for these routines it is worse to live with: a
table reads one line per moment with every field named, so tuning a speed
is changing one number; "what does the gripper do in the next step" has
one answer (unchanged unless the step says so) instead of depending on
whether a member command ends; and one executor gives every routine the
same arrival, timeout, fault and progress behaviour. Nothing is lost:
`RoutineCommand` is an ordinary `Command` and composes with the
scheduler's groups if a table ever cannot say something.

All the numbers live in **`pico/routines.py`**, the file to edit: a
`Pose(elevator, arm)` per resting state, `HANDOFF`, and `SCORE` (one
routine per level). A plain transition between resting states is a
one-step move to the new pose at `POSE_ELEVATOR_SPEED` /
`POSE_ARM_SPEED`, with the gripper at `GRIPPER_HOLD_SPEED` in the coral
states and off in EMPTY. `check_routines()` checks every pose and step
against the elevator's travel and the arm's limits at boot (and the host
tests require it clean).

### The state machine, complete

`state_machine.py`. The state changes when the robot *commits* to a
transition - pressing Triangle makes the state L4 while the elevator is
still climbing - and score waits until the pose is actually reached.

| From | Event | To | What runs |
|---|---|---|---|
| any | enable | unchanged until homing ends | homing (not if the elevator is faulted) |
| any | the link comes back, still ENABLED (§21) | unchanged | **no homing**: HANDOFF restarts its handoff, any other state its pose |
| EMPTY | cradle flags a coral | HANDOFF | pickup reverse at once; the handoff `HANDOFF_DELAY_MS` later |
| HANDOFF | handoff routine done | CORAL_IN_GRIPPER | its pose |
| CORAL_IN_GRIPPER | X / O / Square / Triangle | L1 / L2 / L3 / L4 | that level's pose |
| L1-L4 | another level's button | that level | its pose |
| L1-L4 | the same level's button again | CORAL_IN_GRIPPER | its pose |
| L1-L4, at the pose | R2 (score) | EMPTY | that level's scoring routine, then homing, then EMPTY's pose |
| any | home (D-pad down) | after homing: as above | clears an elevator fault, homes |
| any | force EMPTY (D-pad left) | EMPTY | cancels what the machine started (not homing); EMPTY's pose |
| any | force CORAL_IN_GRIPPER (D-pad up) | CORAL_IN_GRIPPER | the same, into CORAL_IN_GRIPPER's pose |
| any | force HANDOFF (D-pad right) | HANDOFF | the same, then the handoff at once (after homing, if homing) |
| HANDOFF | cradle flags a coral | unchanged | pickup reverse only - a second coral is spat out |
| CORAL_IN_GRIPPER, L1-L4 | cradle flags a coral | unchanged | **nothing** - ignored (logged INFO) |

Refused, with the reason logged: a level button in EMPTY or HANDOFF, while
homing or a routine runs, or with the elevator not homed or faulted (a
level button during a plain pose move retargets it); score anywhere but a
level, before the pose is reached, or with the elevator not ready.
Disabled mid-routine, the state stays where it was - disabling does not
move a coral - and the enable's homing picks it up: an interrupted
handoff restarts from step 1, an interrupted score returns to
CORAL_IN_GRIPPER (the coral may not have left). After a link drop there
is no homing (§21): the handoff restarts, a score goes back to its
level's pose. The cradle is ignored
while a coral is in the gripper: on the robot, the arm and gripper moving
over it shaded it into false flags (the human's request, 2026-10).

### Controls (`pc/input/bindings.json`)

| Button | Action | Notes |
|---|---|---|
| X / O / Square / Triangle | `elevator_l1` .. `elevator_l4` | pressed again: back to CORAL_IN_GRIPPER |
| R2 | `score` | only at a level's pose |
| D-pad down | `home_elevator` | any state; also clears a fault while disabled |
| D-pad up | `force_coral_in_gripper` | any state, also while disabled |
| D-pad right | `force_handoff` | any state, also while disabled (since 2026-10, §21) |
| D-pad left | `reset_state` (force EMPTY) | any state, also while disabled |
| R1 (held) | `reverse_gripper` | the gripper out at `GRIPPER_EJECT_SPEED`, in any state |
| L3 (held - the left stick's click) | `forward_gripper` | the gripper in at `GRIPPER_FORWARD_SPEED`, in any state (the human, 2026-11) |
| L2 / L1 (held) | `intake_coral` / `unjam_coral` | moved from R2/R1 by the human after the first drive test |
| R3 | `toggle_field_oriented` | moved here by the spec; the robot boots robot-oriented since 2026-10 (`FIELD_ORIENTED_DEFAULT`) |

The D-pad was rearranged after the first robot test (2026-10): down had
been force EMPTY and up home, which the human found confusing.

**R1, the gripper override.** For a coral the state machine does not
know is there: while R1 is held the gripper runs out, whatever the state
and whatever is running. `ReverseGripperCommand` requires nothing, so it
never interrupts the routine, homing or Hold that owns the scoring end -
it overrides only the gripper's output (`Gripper.set_override`), and on
release the gripper returns to the speed that command last asked for.
The state does not change, and it does nothing while disabled.

**L3, the same in the other direction** (asked for by the human,
2026-11): while L3 is held the gripper runs in - its normal direction, the
way the handoff turns it - at `GRIPPER_FORWARD_SPEED`, the same way as R1:
any state, on top of any routine (a score's push-out included), nothing
else changes. Both are `GripperOverrideCommand`s; the gripper keeps their
overrides in press order, so with both held **the one pressed last
wins**, and letting go of it hands the gripper to the other.

**Force CORAL_IN_GRIPPER** is force EMPTY's twin: for a handoff that
"failed" but grabbed the coral anyway, or a coral loaded by hand. Pressed
while disabled it sets the state, moves nothing, and the enable's homing
then uses the with-coral arm angle.

The handoff starts by itself `HANDOFF_DELAY_MS` after the cradle flags a
coral (0 = at once, overlapping the pickup reverse) - or at once on
**force HANDOFF** (D-pad right, §21), for a coral the cradle missed.

### Decided where the spec was silent - confirmed by the human (2026-10)

1. **Routine format:** step tables (above).
2. **Homing moves the arm and the elevator together.** First written as
   arm-then-down; the human chose simultaneous - worth the risk for the
   time saved.
3. **The with-coral homing angle is used in every state but EMPTY,**
   HANDOFF included: an interrupted handoff may have the coral half
   grabbed.
4. **A fault freezes the arm too,** not just the elevator; and the other
   four faults in the table above use the same latch.
5. **Re-enabling a faulted robot does not home it.** The home button is the only
   way back, enabled or not.
6. **"Pressing twice"** is read as pressing the current level's button
   again (a quick double-tap does the same thing), and "the CORAL IN
   CRADLE position" as CORAL_IN_GRIPPER - there is no cradle pose.
7. **Forcing a state does not cancel homing**; homing ends in its pose
   anyway.
8. **`HANDOFF_DELAY_MS` = 300**, just after the 250 ms pickup reverse.
9. **`GRIPPER_HOLD_SPEED` = 0**: the gripper is off while holding a coral.
10. **`ELEVATOR_MOVE_TIMEOUT_MS` = 8000**, the bench sketch's value.
11. **A preloaded coral:** by hand, force CORAL_IN_GRIPPER while
    disabled. Anything automatic belongs to the proposed DS-side "Game
    Option" (a simulated FRC match), not yet specified - `ROADMAP.md`.

### Telemetry added

`elevator_pos`, `elevator_target`, `elevator_mode`, `elevator_homed`,
`elevator_fault`, `elevator_current`, `elevator_speed`,
`elevator_skipped`, `arm_angle`, `arm_target`, `gripper_duty`, `ina_ok`,
`ina_clipped`, `ina_error`, `routine`, `at_pose`, `gripper_override`;
`battery_v` now comes from the INA226. The driver station plots servo
current against position (and, since 2026-10, the target and the
commanded speed - §21), which is the tuning view for homing and the
latch, and shows `elevator_fault` in red, naming the button bound to
`home_elevator`, while it is latched.

The driver station's state values outgrew one grid - rows fell off the
bottom of the screen - so since 2026-10 they live in `pc/ui/state_view.py`:
the robot's state, the routine and the elevator fault always in view, the
rest in scrolling tabs (Robot, Scoring, Coral path, Drive, System) in the
left column; the plots and the log share the right column with a
draggable divider. Enter disables as well as Space, as in the FRC DS.

### Files added

```
pico/routines.py                    # poses + handoff + scoring routines: THE file to edit
pico/subsystems/elevator.py         # closed loop, homing, the safety latch
pico/subsystems/arm.py              # ramped positional servo, time-based arrival
pico/subsystems/gripper.py          # the roller
pico/commands/routine.py            # Pose, Step, Routine, RoutineCommand, check_routines
pico/commands/elevator_commands.py  # HomeCommand, HoldCommand, RequestCommand
pico/hal/servo.py                   # ContinuousServo (a Motor), PositionalServo
pico/hal/quadrature.py              # hard-IRQ quadrature decoder
pico/hal/ina226.py                  # servo current + pack voltage
tools/test_elevator.py              # unit tests + the whole robot against a simulated elevator
tools/elevator_bench.py             # on the Pico: jog, neutral trim, watch, arm, home
pc/ui/state_view.py                 # the DS state values: header + tabs (2026-10)
```

## 19. Status LEDs and controller feedback (Phase 3, step 3)

Specified by the human (2026-10) as a table - every state, routine, action
and warning mapped to a colour and blink - plus three wishes: a rainbow
while disabled ("for the cool factor"), the handoff's colour to win over
the homing inside it, and the DualSense to mirror the LEDs and rumble when
the robot takes a coral.

### What the LEDs show

`constants.STATUS_LEDS` is the table, verbatim from the human's sheet:
name -> ((r, g, b), blink Hz), 0 Hz = solid. Their convention: solid = a
state, 4 Hz = an action, 10 Hz = a routine, 20 Hz = a warning.
`status_leds.choose()` picks one entry; the first that applies wins:

| Condition | Shows |
|---|---|
| disabled (the effective state, after the failsafe - like the RSL) | the rainbow |
| elevator fault latched | ELEVATOR_STOPPED: orange, 20 Hz |
| state HANDOFF - all of it: the delay, the pickup reverse, a homing before the routine, the routine's own HOME step | HANDOFF: red, 10 Hz |
| a scoring routine | L1..L4_SCORING: the level's colour, 10 Hz |
| homing (outside HANDOFF) | HOMING: yellow-green, 10 Hz |
| L2 intaking or L1 unjamming | INTAKE: purple, 4 Hz |
| otherwise | the state, solid: EMPTY blue, CORAL_IN_GRIPPER red, L1 light blue, L2 yellow, L3 green, L4 teal |

The state machine tells the LEDs what it is doing through
`RobotStateMachine.activity()` ("homing", "handoff", "scoring", "pose" or
None) - every command it starts carries its kind - rather than through
command names, which are the human's to edit in `routines.py`.

**The rainbow** is the colour wheel at full saturation, once round every
`STATUS_RAINBOW_MS` (6 s). Both LEDs always show the same colour - the two
red legs share one PWM compare register (§14 item 8), so the hardware could
not show two different hues anyway; the "scroll" is through time.

**Drawing.** `color_at(pattern, t)` is pure; blinks are ON for the first
half of every period, on the robot's clock (ms since boot) rather than
restarted at each change, so the driver station can draw the same phase.
The pattern is chosen in the control tick and drawn by its own task
(`main.task_status_lights`) every `STATUS_LED_PERIOD_MS` (10 ms): at the
control loop's 20 ms a 20 Hz blink cannot be drawn evenly. That task is
cosmetic - an error in it is logged once and never touches control.
`STATUS_LED_BRIGHTNESS` scales everything, lightbar included.

**Hardware** (`hal/rgb_led.py`): every PWM is created already at "off"
(duty 65535, common anode), so no leg flashes on at boot - the
"drive them high early" rule - and the lights are built right after the
RSL, before anything that could raise. Each leg takes its own frequency:
LED 1's blue shares slice 4 with the gripper motor and runs at its
20 kHz. A light that cannot be built is logged, never fatal.

### The controller mirrors them

The robot sends the pattern it chose in telemetry, `status_led`: name,
colour, blink Hz, rainbow period, brightness. `pc/input/feedback.py` draws
it with the same rule (a host test compares the two functions value for
value), so the robot stays the one source of truth. It draws on the
**robot's** clock, estimated from telemetry `t_ms` - the least-delayed
packet wins, a reboot resets it - so blinks and the rainbow keep the
LEDs' phase to within the WiFi + Bluetooth latency, not just their colour.
With no telemetry for a second the robot's own watchdog has disabled it,
so the lightbar shows the disabled rainbow, as the robot does.

pygame 2.6 can rumble but has no lightbar call, so
`ControllerReader.set_led` calls `SDL_JoystickSetLED` through ctypes in
the copy of SDL that pygame itself loaded - it has to be that copy: the
joystick handle belongs to it. The colour is sent only when it changes.
`SDL_JOYSTICK_HIDAPI_PS5_RUMBLE=1` is set before SDL starts, because a
DualSense over Bluetooth takes lightbar and rumble commands only in SDL's
enhanced report mode.

### Rumble when the robot takes a coral

The state machine counts EMPTY -> HANDOFF as `corals_accepted` (a flag the
state machine ignores is not counted). When the count goes up the driver
station rumbles the controller for `rumble_on_coral_ms` (1000) at
`rumble_strength` (1.0) - the "feedback" section of `bindings.json`, where
`mirror_status_leds` also lives; Ctrl+R reloads it. A counter rather than
a state change, so a lost telemetry packet cannot lose a rumble; the first
value seen and a drop (a reboot) only reset the count. It rumbles when
the cradle flags the coral - the handoff routine itself starts
`HANDOFF_DELAY_MS` later.

### Decided where the spec was silent

The human reported step 3 "worked as intended" on the robot (2026-10)
and asked for no change to these.

1. **L1 (unjam) also shows INTAKE**, not just L2: both are the operator
   running the intake. The automatic pickup reverse only ever happens in
   HANDOFF, where red wins.
2. **The whole HANDOFF state is red**, not only the routine: the 300 ms
   before it, and the homing that runs first after a re-enable mid-handoff.
3. **Disabled is always the rainbow**, a latched elevator fault included -
   the DS shows the fault, and the LEDs turn orange on enable.
4. **R1's (and L3's) gripper override has no colour of its own**: the
   LEDs keep showing the state.
5. **The rumble starts when the cradle flags the coral**, 300 ms before
   the handoff routine itself starts.
6. **The two LEDs always show the same thing**: the shared red register
   makes anything else impossible.

### Telemetry added

`status_led` (the pattern), `activity`, `corals_accepted`. The driver
station's Robot tab shows the pattern as a colour swatch with its name.

### Files added

```
pico/status_leds.py        # choose + draw + StatusLights (the two LEDs)
pico/hal/rgb_led.py        # one RGB LED: active low, built off, writes on change
pc/input/feedback.py       # lightbar mirror (robot clock) + rumble on a coral
tools/test_status.py       # choose / draw / driver / DS feedback / Pico-vs-DS parity
```

## 20. The Game option: a simulated FRC match (driver station)

Specified by the human (2026-10). Entirely on the driver station except
one robot action; the robot never knows it is in a match.

### The match

| From Start | Phase | The robot | Sound (`pc/Game Sounds`) |
|---|---|---|---|
| 0 s | countdown, 5 s | DISABLED; set to `GAME_PRELOAD_STATE` (the preloaded coral) | `Count Down.wav` at 1, 2, 3, 4 s |
| 5 s | "autonomous", 15 s | ENABLED - the driver drives | `Auto Start Sound.wav` |
| 20 s | between periods, 5 s | DISABLED | `Auto End And Game End.wav` |
| 25 s | teleop, 2:15 | ENABLED | `TeleOp Start Sound.wav` |
| 2:15 - 0:20 | endgame | - | `Endgame Alert.wav` |
| 2:15 | over | DISABLED; "Restart game" | `Auto End And Game End.wav` |

The countdown follows the spec literally: one sound on every second of
the five, the fifth being the auto start - four beeps, then the start.
**"Autonomous" is the driver driving**: the README's hard rule - no
autonomous logic - stands; the period only exists for the match's shape.
The DS enables and disables exactly as the button does (the same
`EnableToggle`, the same control frames). Every enable homes the elevator,
so the robot homes at the start of both periods - as on any operator
enable.

**A stick held through the countdown** drives the robot the moment it
enables: the game runs first in each DS tick and the frame it enables
carries the sticks as they are held. Presses are not queued (a press
while disabled never fires late), but held buttons take effect at once.

**The preloaded coral**: where it is is `GAME_PRELOAD_STATE` in
`pico/constants.py` (since 2026-10, §21): `"CORAL_IN_GRIPPER"` - the
default, in the gripper - or `"HANDOFF"`, in the cradle (the first
version's only choice). The DS sends the action `game_preload_coral` -
not on any button - which forces that state while disabled
(`RobotStateMachine.preload_coral`), so the auto enable homes (with the
with-coral arm angle) and then either rests in CORAL_IN_GRIPPER's pose or
runs the handoff. No pickup reverse and no rumble: nothing arrived. One
UDP frame can be lost, so it is resent every 250 ms during the countdown
until telemetry shows the robot in the state its `game_preload_state`
telemetry names (HANDOFF from firmware that does not send it); if it
never does, the DS logs a warning. The Game box shows that state before
Start ("starts in CORAL_IN_GRIPPER").

### Safety rules (game/controller.py)

- **Any disable the game did not ask for ends the game** - Space, Enter,
  DISABLE, clicking ENABLED, the link or the controller lost, the app
  closing - in any phase, the countdown and the pause included. A game is
  never paused: it would otherwise re-enable the robot at teleop by
  itself after the operator stopped it. `EnableToggle.disableRequested`
  announces every such disable; the game's own go through
  `game_set_enabled` and are not announced.
- **While a game runs only the game enables**: clicking the enable button
  is refused, with the reason on the hint line. Disabling is never locked.
- **It will not start** without a link and a controller, or with the
  elevator's safety latch set (only the home button clears that). If a
  period cannot be enabled - the controller went away meanwhile - the game
  ends there.
- The Start / Abort / Restart button never takes keyboard focus, so the
  kill keys can never start a game.

### Layout

`pc/game/match.py` is the timeline - pure, the timings at the top (FRC's)
- and `pc/game/controller.py` runs it against the enable switch, the
sounds and telemetry, with no Qt, so a whole match runs in the host tests
on a fake clock, and end to end against the simulated robot.
`pc/game/sounds.py` plays the .wav files with pygame's mixer: no audio, or
a missing file, is a log line and silence, never a stopped match.
`pc/ui/game_panel.py` is the view: phase, clock (amber in the endgame),
and Start / Abort / Restart, under the enable button.

### Also in this change

`FIELD_ORIENTED_DEFAULT = False`: the robot boots robot-oriented, the
human's preference; R3 still toggles. And the enable button's hint line
("last change: ...") is no longer wiped every tick.

### Files added

```
pc/game/match.py        # the timeline, phases, sounds - pure
pc/game/controller.py   # runs a match: enable, sounds, the preloaded coral, the safety rules
pc/game/sounds.py       # pygame mixer, best effort
pc/ui/game_panel.py     # the Game box in the DS
pc/Game Sounds/         # the human's .wav files
tools/test_game.py      # the timeline + controller on a fake clock
```

## 21. After the second robot test (2026-10)

Four reports from the robot, all driven by the human's tests.

### No homing when the link comes back

The log showed `link stale (250ms) - failsafe, motors zeroed`,
`state -> DISABLED`, `link acquired`, `state -> ENABLED`,
`homing (enabled)`: a WiFi blip, and the re-enable homed the elevator
with nobody expecting it - which can catch the elevator or arm on
something. The human's rule: **in this case and only this case**, the
enable does not home.

`main.py` tracks `disabled_by_link`: set when the watchdog's failsafe is
what disabled the robot, cleared by any frame that says disabled. If the
robot re-enables while it is set, nobody chose to enable - the driver
station was still asking for ENABLED when frames arrived again - and
`RobotContainer.poll(enabled, resumed)` passes that to
`RobotStateMachine.on_tick`. The encoder counted all along, so home is
still good, and the robot carries on:

| When the link dropped | When it comes back |
|---|---|
| resting in a pose, or moving to one | that state's pose (L4 stays L4) |
| scoring | back to the level's pose - the coral may still be there |
| the handoff | the handoff restarts from step 1 |
| homing (any kind) | homing carries on: the elevator is un-homed, nothing else could move |
| elevator faulted | nothing, as on any enable |

Everything else homes as before: the operator's enable, the first enable
after boot, the Game option's periods. The driver station disables itself
after 1 s without telemetry (`EnableToggle.set_link_ok`), and that
disable reaches the robot first when frames return - so only a blip
shorter than about a second resumes; no time limit was needed on the
robot (decided where the spec was silent).

### Force HANDOFF (D-pad right)

The cradle sometimes misses a coral (the human is tuning it and has added
onboard lights for the LDR). `force_handoff` forces HANDOFF the way D-pad
up forces CORAL_IN_GRIPPER: from any state, also while disabled; the
handoff starts at once - not `HANDOFF_DELAY_MS` later, the coral has been
sitting there - or after the homing in progress, or after the enable's
homing. Pressed during a handoff it restarts it from step 1. No pickup
reverse and no rumble: nothing was seen arriving (decided where the spec
was silent).

### The game's preloaded coral: in the gripper, or in the cradle

`GAME_PRELOAD_STATE = "CORAL_IN_GRIPPER"` (the human's request), with
`"HANDOFF"` one edit away: the human called the gripper start untested
and, the way the robot is built, a little risky. Any other value is
reported by `check_fractions()` at boot and preloads HANDOFF, the tested
one. Telemetry carries `game_preload_state` so the driver station waits
for the right state (§20).

### The elevator "goes down a bit" after reaching a level

The human's plot: current high through the climb, a sharp current peak
exactly at the top of the position trace, then the position drops a
couple of counts and stays - with the current back to idle. Read from
that plot:

- **Idle current after the drop means the servos are stopped**, so the
  loop considers itself on target (within `ELEVATOR_TOLERANCE_COUNTS`).
  A carriage that had sagged below the target would be pushed back up,
  and draw current.
- **The current peak at the position peak is the servos reversing.** The
  climb coasted past the target by more than the tolerance; the loop
  drove it back down (gravity helping), stopped at the edge of the
  tolerance band, and it settled there.
- So the robot ends where the pose says; it is the peak that is too
  high. "Sometimes" fits: how far it coasts depends on the load, the arm,
  a coral, the battery.

A scratch model (the real `Elevator.control()` against a carriage that
lags its command by 0.1-0.15 s - invented physics, plausibility only)
gives exactly that: 6 -> 20 peaks at 22 and settles at 21 with the
shipped loop (`ELEVATOR_PROP_BAND_COUNTS = 4`, pose speed 1.0 - full
speed until 4 counts out, still 0.5 at 2 counts out); with a band of 8 it
stops at 20 without overshooting.

Not changed yet - the human's tuning, and the cause is an inference from
one plot. The driver station's elevator plot now also draws the target
(dashed) and the commanded speed (purple, -1..1), so the next capture
settles it: a position above the dashed line followed by a negative
speed is this overshoot. The proposed fix is tuning, not code:
`ELEVATOR_PROP_BAND_COUNTS` 4 -> 8 (slow down earlier), and if the levels
then sit lower than wanted, raise those poses by a count or two - they may
have been judged against the overshoot.

**Resolved (2026-10, the human):** the elevator was oscillating around the
setpoint; `ELEVATOR_PROP_BAND_COUNTS` 4 -> 8 fixed it, as proposed. The
poses were retuned afterwards along with the handoff (shorter routine,
`HANDOFF_DELAY_MS` 0) - see `ROADMAP.md`.

### Files changed

```
pico/main.py                 # disabled_by_link; poll(enabled, resumed)
pico/robot_container.py      # force_handoff binding; resumed passed through
pico/state_machine.py        # resume without homing; force_handoff; preload_state()
pico/constants.py            # GAME_PRELOAD_STATE (+ its check)
pc/input/bindings.json       # dpad_right -> force_handoff
pc/game/controller.py        # waits for the robot's game_preload_state
pc/ui/game_panel.py          # "starts in ..." before Start
pc/ui/telemetry_view.py      # elevator target + commanded speed
```

## 22. Export to PlotJuggler (driver station)

Asked for by the human while chasing the elevator's drop after a level
(§21): the driver station's plots scroll forever, are small, and cannot be
paused, zoomed or rearranged, and values cannot be added or removed. So
the driver station records the session and hands it to
[PlotJuggler](https://plotjuggler.io), which does all of that.

**Export to PlotJuggler...** (above the plots) opens a small window: *What
do you want to export?* - the last 30, 60, 120 or 240 seconds, or the
whole session. **Export** writes a CSV to `pc/exports/` (gitignored),
named with the wall-clock time and the choice
(`dwarfrc_2026-10-09_14-32-05_last60s.csv`); **Open folder** opens it.
Using it: `docs/SETUP.md` §6g.

### File format: CSV - decided

| | CSV | MCAP | ULog / rosbag |
|---|---|---|---|
| PlotJuggler support | built-in "DataLoad CSV", every build, every OS | plugin (3.8+), not in every build | plugins for PX4 / ROS data |
| driver station needs | nothing new | the `mcap` package | a ROS / PX4 writer |
| different rates in one file | yes - an empty cell is skipped, not zero | yes | yes |
| text (state names) | yes - loads as a string series | yes | awkward |
| open elsewhere | Excel, pandas, a text editor | no | no |

CSV wins on everything this project needs. Its costs: a bigger file than
a binary log (an hour of telemetry is tens of MB, 60 s well under 1 MB),
and choosing `time` as the time column when loading (PlotJuggler
remembers it). The three loader behaviours the design leans on - empty
cells skipped, a text column read as strings, the time column sorted -
were checked against PlotJuggler's own `csv_parser.cpp`, and
`tools/test_export.py` reads every exported file back with a port of that
parser.

### What is exported - everything, including what is added later

Nothing is listed: a value is exported because it is in a message. Every
telemetry key, nested or not, becomes a column named by its path
(`elevator_pos`, `state/enabled`, `outputs/front_left`), so a key the
firmware adds tomorrow is in tomorrow's export with no change here. The
driver station's own values are one dict, `DriverStation._ds_sample()` in
`pc/app.py`, exported as `ds/...`; a new driver-station value is one line
there. The robot's log and the driver station's log are `log/robot/...`
and `log/ds/...` (the line as text, the level as 0-3, so warnings can be
plotted next to the elevator).

Enabled is there twice, on purpose: `state/enabled` is the robot's
effective state after its failsafe, `ds/enabled` is what the driver
station asked for. The two disagree exactly when the link is the problem.

Types: numbers as they are, bools as 1/0, None as an empty cell (a gap);
text as `<path>/text` plus `<path>/code`, a number per distinct text so a
state change plots as a step (codes in order of first appearance, stable
for the whole driver-station session, `None` = 0); a list of names as one
0/1 column per name (`commands_running/HomingCommand`); a list of numbers
as one column per index (`status_led/rgb/0`). Left out deliberately:
counters and ages that change every frame on the driver station (packets
sent, beacon age) - they would defeat the change-only recording and the
rows carry them anyway - and the raw controller axes, which the robot
never sees; `ds/drive` is what the sticks became.

### Time: the Pico's clock, on the driver station's axis

`time` is seconds since the driver station started. A telemetry message
is stamped with the Pico's `t_ms` when taken and arrives 15 to several
hundred ms later, so plotting it at arrival would bunch and stretch the
very shape being debugged. Each robot message is placed at
`t_ms + offset`, where the offset comes from the least-delayed messages:
the best one in every 30 s of robot time is an anchor, and the offset is
a straight line between anchors. That follows the drift between the two
crystals (tens of ppm) without ever kinking the spacing, which is the
Pico's own to within 0.01 ms in the tests. A reboot restarts `t_ms` and
starts a new set of anchors. `ds/telemetry_delay_ms` is each message's
delay over the best case: the link's health on the same axis.

### Memory, and the control loop

Recording costs about 0.9 KB per telemetry message (compressed JSON; a
parsed message would be ~10 KB) - ~32 MB an hour. The driver station's
values are stored only when they change, plus the last tick before each
change so a step exports as a step. Past 256 MB the oldest records go,
and "whole session" then says how far back it reaches.

The export reads the compressed records twice - once to find the
columns, once to write - so its own memory stays flat (2 MB for ten
minutes) instead of holding every row. It runs on a worker thread and its
window is not modal: the 50 Hz
control tick keeps running while a file is written, so exporting never
starves the robot's link watchdog. Space and Enter still disable from the
export window, and none of its buttons take keyboard focus.

### Files

```
pc/recording/recorder.py     # records the session: telemetry, logs, DS values
pc/recording/plotjuggler.py  # flatten, robot time, CSV - pure Python, no Qt
pc/ui/export_dialog.py       # the window; the export on a worker thread
pc/app.py                    # the button; _ds_sample(); recorder hooks
pc/ui/log_view.py            # localMessage: DS log lines, before the level filter
tools/test_export.py         # host tests, incl. a port of PlotJuggler's CSV reader
```

## 23. Battery warnings (driver station)

Asked for by the human ahead of switching from the lab supply to 2S LiPo
packs (2026-10). The driver station judges the pack from telemetry's
`battery_v` (the INA226's VBUS, which taps the pack directly) and shows a
**Battery** box under the enable button. `pc/battery.py` is the logic,
pure and host-tested (`tools/test_battery.py`); `pc/ui/battery_view.py`
draws it. No firmware change.

**It never disables the robot, at any voltage** - the human's rule. The
driver decides when to stop; the test suite checks that nothing in the
battery path touches the enable switch.

| Level | Per cell (pack) | Shows |
|---|---|---|
| OK | above 3.50 V (7.00 V) | the voltage |
| LOW | under 3.50 V (7.00 V) | orange banner: finish up, about a minute left |
| CRITICAL | under 3.30 V (6.60 V) | flashing red banner + `Battery Voltage Alarm.mp3`, looped |
| storage | 3.75-3.90 V (7.50-7.80 V), resting | green: safe to store for weeks |

The box always shows volts per cell (pack / 2 - the robot cannot see the
balance lead, so a weak cell hides in the average) and the pack voltage.

Why these numbers: a LiPo is flat through most of its charge, then falls
off a cliff below ~3.5 V/cell, and is damaged below ~3.0. This robot draws
0.2 A idle and 2 A at most, so it sags only ~0.1 V on the pack, and the
thresholds are set for that light load. 3.30 leaves margin over 3.0 for a
reading that sags again when the robot moves. The storage band is where
chargers' storage mode aims (3.80-3.85). They are constants at the top of
`pc/battery.py`; the pack's datasheet wins.

**Current spikes.** A level is judged on the *highest* reading of the
last 5 s, not the latest. A dip is downward, so it never moves the
highest reading: only a pack that stayed low for the whole window counts.
Nothing is judged until a full window has arrived after (re)connecting.

**Latch.** LOW and CRITICAL stay until the reading reaches 3.75 V/cell (a
charged pack) or the link is lost for 2 s (robot off; judged afresh after
reconnecting). Without it, a stopped LiPo bouncing back 0.1-0.15 V/cell
would clear the warning and bring it back on the next move. The alarm
loops until then - including while disabled, since the idle 0.2 A still
drains the pack. Unplugging the battery stops it.

**Storage** needs the pack resting: the robot disabled for 10 s, so only
the idle draw is on it. In the band while enabled (or disabled less than
10 s) the box says to stay disabled and check.

The level, the judged voltage, storage and resting are exported to
PlotJuggler as `ds/battery/...` (§22).

## 24. Latency diagnostics - what is recorded for chasing input lag

Asked for by the human (2026-10) before a dedicated session on input
lag, which had become bad enough to make precise scoring hard: make sure
every number that could explain it is in the PlotJuggler export (§22).
This section is the handoff - what is recorded, how to read it, and
what was noticed while adding it. **Nothing here changes behaviour.**
`constants.TRACE_ENABLED = False` removes all of it on the robot.

### The path a stick movement takes, and where each step is measured

| Step | Measured by | Columns |
|---|---|---|
| DS tick runs (should be every 20 ms) | DS tick trace, every tick | `ds/tick/interval_ms`, `ds/tick/dur_ms` |
| controller read | DS tick trace | `ds/tick/poll_ms`, raw `ds/tick/left_x` ... `r2` |
| DS busy drawing between ticks | DS tick trace | `ds/tick/handler_ms` (time in telemetry/log/trace handlers since the last tick) |
| frame sent | DS tick trace | `ds/tick/seq`, `ds/tick/sent`, shaped `ds/tick/vx` `vy` `omega` |
| WiFi, PC -> Pico | robot receive trace, every frame | `trace/rx/uplink_ms` (one way, real) |
| waiting for the receive task | robot receive trace | `trace/rx/burst_n` (2+ = queued behind another), `trace/rx_poll_gap_max_ms`, `trace/rx_burst_max` |
| frame used or dropped as stale | robot receive trace | `trace/rx/accepted` |
| control tick acts on it | robot tick trace, every tick | `trace/tick/input_age_ms` (DS send -> the tick that used it), `trace/tick/seq`, `trace/tick/age_ms` |
| control loop health | robot tick trace | `trace/tick/late_ms` (held past its slot by other tasks), `trace/tick/dur_us` |
| what the robot commanded | robot tick trace | `trace/tick/vx` `vy` `omega`, `trace/tick/duty_fl` ... `duty_br`, `trace/tick/elevator_pos` `elevator_speed`, `trace/tick/arm_angle` |
| WiFi, Pico -> PC | telemetry | `ds/telemetry_delay_ms` (one way, real) |
| radio | telemetry + trace | `state/wifi_rssi`, `trace/wifi_rssi`, `trace/wifi_pm` (power-save mode actually in force) |
| telemetry cost | telemetry | `tel_bytes`, `tel_us` (previous message's size and build+send time), `trace/bytes`, `trace/us`, `logs_queued`, `logs_dropped` |

Plus what was already there: `loop_hz`, `loop_overruns`, `ctl_age_ms`,
`ctl_seq`, `rx/*` counters, `free_mem`, `state/enabled`, `ds/enabled`.

`input_age_ms` is the headline: how old the operator's command was when
the robot acted on it. A tick is 20 ms, so ~uplink + 0-20 ms is healthy;
anything else is lag, and the other columns say where it came from.

### How it travels

**Robot.** `comms/link.py` records a row per control frame read (Pico read
time, seq, the PC's send time from the frame, accepted, place in the
drain). `main.py` records a row per control tick (start, lateness,
duration, the frame in force and its PC send time, the command, the
duties, the elevator and arm). Both go out in a separate **`trace`
message** right after each telemetry message - not inside telemetry,
which is already 2.2 KB (two IP fragments) and would have become three.
A trace is ~1.1 KB, one packet. Rows are capped
(`TRACE_TICK_ROWS`, `TRACE_RX_ROWS`) when there is no PC to send to.

```json
{"type": "trace", "seq": 812, "t_ms": 81230, "bytes": 1106, "us": 1800,
 "rx_poll_gap_max_ms": 3, "rx_burst_max": 1, "rx_dropped": 0,
 "wifi_pm": 10555714, "wifi_rssi": -52, "tick_dropped": 0,
 "rx":   {"cols": ["t_ms", "seq", "pc_t_ms", "accepted", "burst_n"], "rows": [[...], ...]},
 "tick": {"cols": ["t_ms", "late_ms", "dur_us", "seq", "pc_t_ms", "age_ms", "enabled",
                   "vx", "vy", "omega", "duty_fl", "duty_fr", "duty_bl", "duty_br",
                   "elevator_pos", "elevator_speed", "arm_angle"], "rows": [[...], ...]}}
```

**Driver station.** `app.py` records a row per tick (`TRACE_COLS`), in
batches of 10, and the trace message as it arrives. The live window shows
none of it.

**Export.** A `{"cols", "rows"}` table in any message becomes one CSV row
per row, at that row's own time (`t_ms` = robot clock, `ds_ms` = DS clock)
- so robot ticks, frames and DS ticks are all 50 Hz in the file. A row
with both `t_ms` and `pc_t_ms` gets the difference: `uplink_ms` /
`input_age_ms`.

### One-way delays, both ways

The receive rows carry the PC's send time of each frame, so the export
now has timings in both directions and finds the clock offset NTP's way:
per 30 s block, offset = (least downlink sample - least uplink sample) / 2.
Both one-way delays are then real numbers, exact when the fastest uplink
equals the fastest downlink; otherwise each is off by half their
difference (tested: within 1.5 ms on a synthetic session with drift,
jitter and a lag spike). Firmware without the trace falls back to §22's
method, which counts the fastest downlink as zero.

### Noticed while adding this - suspects, not findings

Since checked against two exports, and acted on: §25.

Unverified; for the lag session to confirm or rule out with the data:

- **Telemetry is 2.2 KB**, so every message is two IP fragments; losing
  either loses both, and the Pico's stack and the hotspot do the
  reassembly work 10 times a second on the same radio as the control
  frames. `tel_bytes` / `tel_us` measure it.
- **The DS tick is a default `QTimer`** (CoarseTimer). On Windows that
  can mean ~15.6 ms granularity, so a "20 ms" tick may land at 16 or 31.
  `ds/tick/interval_ms` and `ds/timer` show it.
- **Plots and the log redraw on the DS's only thread.** pyqtgraph
  `setData(list(deque))` for ~10 series at 10 Hz, rich-text log appends,
  state tabs - all between control ticks. `ds/tick/handler_ms` shows it.
- **The Pico applies a frame at the next tick**, up to 20 ms after it is
  read, by design; and the receive task polls every `RX_POLL_MS` (2 ms)
  only when asyncio lets it - `late_ms`, `rx_poll_gap_max_ms` and
  `burst_n` show when it cannot.
- **Each control tick talks I2C** (magnetometer, INA226, expander writes
  on a direction change); `dur_us` shows its cost and its spikes.
- **WiFi power save** is set off at boot, but nothing checked it took;
  `trace/wifi_pm` now reports the mode in force (0xA11140 = off).

## 25. Input lag: what was measured, what changed (2026-10)

The lag session §24 prepared for. Two exports from the robot, then the
human's decisions on the plan, then the changes below. **Running on the
robot, reported working by the human (2026-11)**; no export of it yet, so
the numbers in "What the next export should show" are still to be
checked. Before the robot: the host tests, the real firmware on
MicroPython's unix port with real UDP frames, and the real driver station
(offscreen) against the real firmware over loopback.

### What the exports showed

| | 2026-10-19, phone hotspot | 2026-10-23, same, laptop tuned |
|---|---|---|
| command age when acted on (`input_age_ms`) p50 / p90 / p99 / max | 40 / 99 / 1061 / 2123 ms | 26 / 51 / 77 / 158 ms |
| stalls over 150 ms in 120 s | 21, two of ~2 s (watchdog tripped 7 times) | none in the window |
| WiFi PC -> robot p50 / p90 | 21 / 51 ms | 14 / 34 ms |
| telemetry build + send (`tel_us`), trace (`trace/us`) | 23 ms, 7.4 ms | 23 ms, 7.7 ms |
| robot loop (`loop_hz`), ticks held 20+ ms | 43 Hz, 20 % | 43 Hz, 20 % |
| receive task's longest gap (`rx_poll_gap_max_ms`) p50 | 36 ms | 37 ms |
| DS tick interval mean, share over 45 ms | 31 ms, 22 % | 24 ms, ~10 % |
| `free_mem` low point | 320 bytes | 1 KB |

"Laptop tuned": on mains, Best performance, the WiFi adapter's power
saving off, Windows background scanning off (`netsh wlan set autoconfig
enabled=no`). The stalls also went away while the phone was recording
video, and the untuned run was not recorded, so which change ended them
is not known. Pings during the tuned run: the phone answered in 2-4 ms
throughout, the robot in 4-6 ms with spikes to 131 ms - and **the robot
alone went silent twice, for ~25 s each** (outside the export's window,
cause unknown: the phone-to-Pico hop or the Pico itself).

Reading it:

- **The ~2 s stalls were the WiFi, both directions at once** - telemetry
  stopped reaching the PC while control frames stopped reaching the
  robot. When it unstuck, four frames came at once and they were the
  *oldest* ones (the Pico's UDP queue holds four and keeps the first): the
  robot re-enabled and started homing on 2-second-old commands.
- **Telemetry held the robot's loop for 30 ms, ten times a second.**
  Everything else waited: 20 % of ticks started 20-60 ms late, the
  receive task went unread for 36 ms at a time, and the loop ran at 43 Hz.
- **Every frame then waited for the next 20 ms tick**, ~10 ms on average.
- **The driver station drew between ticks.** Its 50 Hz tick came every
  ~110-150 ms late - after each telemetry message, when Qt repainted the
  five antialiased plots - on a CoarseTimer, which on Windows lands on a
  ~16 ms grid. `handler_ms` did not show it: the painting happens after
  the handler returns.

### What changed

| Problem | Change | Where | Setting |
|---|---|---|---|
| stalls, a phone in the path | the robot is the WiFi network; the PC joins it | `comms/link.py` | `WIFI_MODE` "ap" / "sta", `AP_SSID`, `AP_CHANNEL`, `AP_PASSWORD` in secrets.py |
| acting on 2 s old commands | frames more than 100 ms late are dropped | `control_state.FrameLateness` | `FRAME_MAX_LATE_MS` |
| a lost frame loses a button press | presses and releases are numbered events, sent in 5 frames, applied once (protocol 2) | `pc/protocol.EdgeEvents`, `ControlState.apply` | `pc/protocol.EDGE_REPEAT`, `EDGE_MAX_AGE_MS` |
| telemetry holds the loop 30 ms | built, encoded and sent a provider at a time, yielding in between; compact JSON | `telemetry.py` | - |
| every frame waits for a slot | the control tick runs when a fresh frame lands | `main.TickPacer` | `TICK_ON_FRAME`, `TICK_MIN_GAP_MS`, `TICK_FALLBACK_MS` |
| the receive task polls | it sleeps on the socket and the datagram wakes it | `comms/link.py` `_readable` | `RX_WAIT_ON_SOCKET` |
| garbage collection lands anywhere | collected right after a tick when memory is low | `main._collect_garbage` | `GC_COLLECT_BELOW` |
| DS drawing delays the tick | two plots (battery, cradle), redrawn twice a second, no antialiasing; the others dropped - the human: PlotJuggler made them redundant | `pc/ui/telemetry_view.py` | `REDRAW_MS` |
| DS timer on a 16 ms grid | `Qt.PreciseTimer` | `pc/app.py` | - |

### The tick runs when a frame lands

`TickPacer` decides, `task_control` waits: as soon as the receive task
has put a fresh frame in `ControlState` (`ControlState.fresh`, and it
rings `Link.notify`), the tick runs - never sooner than `TICK_MIN_GAP_MS`
(5) after the previous one, never later than `TICK_FALLBACK_MS` (25) when
no frame comes, so the watchdog, the RSL and the sensors run with no
driver station at all. With the driver station sending, the robot ticks
at its rate; `loop_hz` follows it. Mechanism code already measured its
own time between ticks (the arm, the cradle, the debounces), which is
what makes an uneven tick safe; the one fixed-period gate,
`MAG_READ_PERIOD_MS`, went from 20 to 15 so a tick at 19 ms still reads
the magnetometer. `TICK_ON_FRAME = False` brings back the fixed 20 ms
tick.

The receive task parks on the socket in MicroPython's own IO queue
(`asyncio.core._io_queue.queue_read`, exactly what its streams do), so a
datagram wakes it within the scheduler's poll. Checked on MicroPython
1.24.1. If a firmware update ever broke it, the robot would receive
nothing and stay disabled; `RX_WAIT_ON_SOCKET = False` goes back to
polling every `RX_POLL_MS`.

Trace columns: `trace/tick/woke` (1 a frame started the tick, 0 the
fallback), `trace/tick/gc_us`. `trace/rx_poll_gap_max_ms` is now the gap
between wake-ups, so it reads the frame spacing (~20 ms) rather than
starvation; `trace/rx/burst_n` 2+ still means a frame waited. `late_ms` is now measured from when the
tick was due (the frame's arrival, or the fallback); `loop_overruns`
counts ticks held more than `TICK_LATE_MS` (10) past that.

### Telemetry in steps

The message is the same - same keys, same values, so the driver station
and the export needed nothing - but it is encoded one provider at a time
(`protocol.fields`), with `await asyncio.sleep_ms(0)` after each, and the
pieces joined into one datagram (`protocol.join_fields`; a key in two
pieces decodes as the later one, the same rule as `dict.update`). The
loop is held for one provider at a time instead of the whole message.
`type`, `seq` and `t_ms` are encoded last, so `t_ms` is when it was sent.
Values from different providers can now be a tick apart. JSON is compact
(no spaces), ~8 % fewer bytes. New keys: `tel_block_us` (the longest step
of the previous message), `gc_count`, `gc_us_max`; the trace carries
`block_us`. Still 2 KB, still two IP fragments - telemetry only, never
the control path.

### Late frames

The Pico reads `pc_t_ms` from each frame. Its read time minus that is
the clocks' offset plus the frame's delay; the least seen is the offset
plus the best-case delay, so anything above it is time the frame spent
stuck. Over `FRAME_MAX_LATE_MS` (100) the frame is dropped and counted
(`rx/late`); with only late frames arriving, the watchdog stops the robot
as for silence. The least may rise 1 ms/s (`FRAME_DRIFT_MS_PER_S`) for
crystal drift; a new session (the existing sequence resync) starts the
measurement again, and so does a frame more than 10 s late
(`FRAME_RELEARN_LATE_MS`, counted in `rx/relearn`) - no network holds a
frame that long, so it means the PC's clock moved. No clock sync and
nothing sent back; frames without a send time (protocol 1) are never
dropped. `trace/rx/late_ms` is each frame's figure.

### Button events (protocol 2)

```json
{"type":"control","seq":5821,"pc_t_ms":91820,"enabled":true,
 "drive":{"vx":0.4,"vy":-0.1,"omega":0.0},"actions_held":["intake_coral"],
 "events":[[812,"score",1],[813,"elevator_l4",0]]}
```

`events` replaces `actions_pressed` / `actions_released`: `[number,
action, 1 pressed | 0 released]`. The driver station numbers every edge
(numbers only go up) and sends each in `EDGE_REPEAT` (5) frames, never
once older than `EDGE_MAX_AGE_MS` (100); the robot applies each number
once (`ControlState.last_eid`, reset with a new session). One lost frame
used to lose a press; now it takes five in a row, which the watchdog
would see. A frame with no `events` is read the protocol-1 way, so the
host tests' and an old driver station's frames still work; the beacon's
`proto` is 2, and a driver station that sees another number says so in
its log.

### The robot's own network

`WIFI_MODE = "ap"`: the Pico brings up `AP_SSID` ("DwarFRC", WPA2,
`AP_PASSWORD` from `secrets.py`, channel `AP_CHANNEL`) and runs its DHCP
server; it is 192.168.4.1, the PC gets an address from it, the beacon goes
to 192.168.4.255. Everything above the socket is unchanged - discovery,
the manual address, the sequence rules. No password of 8+ characters and
the network does not start, with an ERROR in the log every 10 s: an open
network would let anyone nearby drive the robot. The task supervises the
network and brings it up again if it ever drops. Telemetry: `wifi` (up),
`wifi_clients` (devices joined); `wifi_rssi` is null - the PC is the one
to ask. `"sta"` is the phone hotspot exactly as before. Joining from
Windows, and making the network Private so the firewall lets telemetry
in: `docs/SETUP.md` §2 and §5.

### Not done

- **The driver station's control path on its own thread** (step 2 of the
  plan): only if the next export still shows its tick held up.
- **The controller read stalls** (`ds/tick/poll_ms` up to 276 ms, then
  66 ms) - unexplained; a wired controller was the planned test, but the
  controller was never on Bluetooth.
- **The robot's ~25 s silences** in the 2026-10-23 pings - outside the
  export, so nothing to go on. If they recur on the robot's own network,
  the robot's log (`wifi`, `wifi_clients`) will say whether its network
  went down.
- Telemetry stays 2 KB, and fragmented.

### What the next export should show

On the robot's own network, driving normally: `trace/tick/input_age_ms`
around the WiFi delay plus 0-5 ms (median under 15 ms), `trace/tick/woke`
1 on nearly every tick, `trace/tick/late_ms` mostly 0, `loop_hz` ~50,
`tel_block_us` a few ms instead of `tel_us` 23 ms in one block,
`ds/tick/interval_ms` close to 20, and `rx/late` 0 unless the WiFi stalled.

### Files

```
pico/main.py               # TickPacer, task_control, _collect_garbage, trace columns
pico/telemetry.py          # send_snapshot / send_trace in steps
pico/comms/link.py         # the robot's own network, waking on the socket, notify
pico/comms/protocol.py     # dumps/fields/join_fields, events
pico/control_state.py      # FrameLateness, events, fresh
pico/constants.py          # WIFI_MODE, AP_*, TICK_*, RX_WAIT_ON_SOCKET, GC_*, FRAME_*
pico/secrets.example.py    # AP_PASSWORD
pc/protocol.py             # protocol 2, EdgeEvents, beacon_proto
pc/network/link.py         # sends events
pc/network/discovery.py    # protocolMismatch
pc/ui/telemetry_view.py    # two plots, slow redraw
pc/app.py                  # PreciseTimer, the mismatch warning
tools/test_network.py      # host tests for all of the above
```
