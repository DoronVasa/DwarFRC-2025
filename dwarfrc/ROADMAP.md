# Roadmap

## Status: BUILT. Every mechanism, the status LEDs and the DS Game option working (2026-10). The DS exports sessions to PlotJuggler.

The driver station, link, failsafe and mecanum drivetrain all run on the
real robot. Bring-up step 1 (wheel directions) is done — the motor that
"only turned one way" was a wire on a GND pin, see `ARCHITECTURE.md` §13.

**Mechanical and electrical are both COMPLETE.** All soldering is done and
the harness matches `docs/hardware/pinout.csv` rev 2026-10 — intake,
straightinator, elevator, gripper arm, two RGB status LEDs and the RSL.

**First power-up passed, 2026-10.** `docs/FIRST_POWERUP.md` parts 1, 3 and
4 are all clean: rails correct, nothing shorted, nothing hot, stays
DISABLED, and `i2c.scan()` returns all three devices — so the MCP23017
expander, MAG3110 and INA226 are alive and addressable. Nothing physical is
blocking any of the work below.

Pico software is managed in **Thonny** (`docs/SETUP.md` §1).

Everything remaining is software. **The drivetrain works on the new
harness (2026-10b):** driven from the driver station, all four wheels
respond proportionally and in the right direction. `constants.py` holds the
rev 2026-10b pin map and the direction pins run through the MCP23017.
**Steps 1 and 2 of the mechanisms (coral path, state machine, RSL;
elevator, arm, gripper, routines) work on the robot.** **Step 3 (the RGB
status LEDs, mirrored on the controller's lightbar, and a rumble when the
robot takes a coral) is written and host-tested** and waits for its
bring-up (`docs/SETUP.md` §6e). Every mechanism now has code.

## Resolved before implementation

- [x] Human review of `docs/ARCHITECTURE.md` — accepted 2026-08.
      Deviations made during implementation are recorded in that file's
      §10 rather than left to drift.
- [x] Right TB6612FNG PWM A open question — was a documentation error.
      PWM A is physical pin 4 (GP2), IN A2 pin 5 (GP3), IN A1 pin 6
      (GP4). `docs/hardware/pinout.csv` corrected.
- [x] Both TB6612 STBY pins confirmed tied to VCC. Consequence:
      `Motor.stop()` means "drive both IN pins to the same level", never
      "assert standby" — there is no standby line to assert.

## Phase 1 — infrastructure (complete)

- [x] Pico: `constants.py` with pins/IDs/gains/timeouts, plus
      `check_pwm_conflicts()` boot self-check.
- [x] Pico: `comms/protocol.py` (message encode/decode + inbound
      validation that coerces anything questionable to the safe value).
- [x] Pico: `comms/link.py` (UDP socket, beacon broadcast, WiFi connect +
      reconnect backoff).
- [x] Pico: `comms/watchdog.py` (staleness detection, edge reporting).
- [x] Pico: `command_based/command.py`, `subsystem.py`, `scheduler.py`
      (base classes, plus Instant/Run/Wait/Sequential/Parallel groups —
      the parallel group is the mechanism for the synchronized
      multi-mechanism motion `PROJECT_CONTEXT.md` requires).
- [x] Pico: `hal/motor.py` (Motor interface + registry; no concrete
      driver).
- [x] Pico: `telemetry.py` (log/telemetry streaming, token-bucket rate
      limit, drop-oldest overflow).
- [x] Pico: `machine.WDT` hardware watchdog wired into the main loop.
- [x] PC: `protocol.py` (mirrors Pico's).
- [x] PC: `network/link.py` (QUdpSocket control send, telemetry recv).
- [x] PC: `network/discovery.py` (beacon listener, IP tracking).
- [x] PC: `input/controller.py` (SDL GameController API preferred, raw
      pygame joystick fallback).
- [x] PC: `input/bindings.py` + `bindings.json` (physical→logical config
      layer, drive-axis shaping, edge detection).
- [x] PC: `ui/enable_toggle.py` (DISABLED default, refuses to arm without
      link + controller, Space kills).
- [x] PC: `ui/connection_status.py` (+ manual IP override).
- [x] PC: `ui/telemetry_view.py` (pyqtgraph plots + state grid).
- [x] PC: `ui/log_view.py` (capped scrollback, level filter).
- [x] PC: `app.py` (always-on-top window, 50Hz control tick).
- [x] Smoke test procedure written — `docs/SETUP.md` §6. **Not yet run
      against real hardware.**

### Added beyond the original list

Each is glue the plan implied but did not name. Recorded in
`docs/ARCHITECTURE.md` §10.

- `pico/clock.py` — wrap-safe monotonic ms since boot.
- `pico/control_state.py` — the shared object comms writes and the
  scheduler reads; the enforcement point for the comms/mechanism split.
- `pico/robot_container.py` — logical action → command bindings, empty of
  real bindings until mechanisms exist.
- `hal.NullMotor` — a no-op test double, not a driver, so the failsafe
  and telemetry paths are observable in Phase 1.

### Verified in host-side testing

Logic tests pass for: protocol validation and coercion, UDP reorder
rejection, sequence-restart resync, watchdog timing and edge reporting,
motor clamping and `stop_all`, scheduler requirement arbitration and
disabled-state cancellation, command groups, action binding modes, and
PC-side deadband/curve/edge shaping. A loopback run against a fake Pico
on real sockets confirmed beacon discovery, 10Hz telemetry, 50Hz
monotonic control frames, and auto-DISABLE on link loss, controller loss,
and robot address change.

Two bugs were found and fixed this way: sequence-restart detection keyed
on magnitude instead of elapsed time, and the Qt always-on-top flag name.

## Resolved before Phase 2

- [x] PWM slice collision — Right PWM A moved GP2 → **GP5** (slice 2B).
      All four motor PWM pins now on distinct slices.
      `check_pwm_conflicts()` is clean and stays as a regression guard.
- [x] TB6612 logic VCC confirmed on 3V3(OUT), STBY tied to VCC.
- [x] `docs/hardware/pinout.csv` regenerated from the corrected source.

## Phase 2 — drivetrain (written, not yet driven)

- [x] `hal/tb6612.py` — concrete `TB6612Motor` (PWM + IN1/IN2, short
      brake on stop) and `build_drive_motors()`.
- [x] `hal/mag3110.py` — magnetometer driver, wrap-safe unit-vector
      filtering, magnitude-based health check, hard-iron calibration.
- [x] `subsystems/drivetrain.py` — normalized mecanum kinematics,
      field-oriented transform, automatic robot-oriented fallback.
- [x] `commands/drive_command.py` — `DriveCommand` as the drivetrain's
      default command, plus heading reset / frame toggle / calibration.
- [x] **Speed matching** for the original 330 vs 120 RPM gear mismatch.
      Now a no-op — all four corners are 500 RPM — but kept, because the
      contract it enforces makes any future mismatch self-correcting.
- [x] Stiction feedforward hooks (`MOTOR_MIN_DUTY`) — plumbed, values
      still 0.0 until measured on the robot.
- [x] Heading, drive frame, wheel duties and magnetometer health added to
      telemetry and to the PC's state grid; the heading plot now shows
      heading *relative to the captured forward*.
- [x] Host tests: kinematics, desaturation, FOC rotation at every angle,
      heading wrap, speed-match RPM equality, stiction monotonicity,
      TB6612 pin truth table, and drivetrain integration including
      magnetometer-failure fallback.

### Bring-up, before the first enable (`docs/SETUP.md` §6b)

- [ ] Verify wheel directions → set `MOTOR_INVERTED` (currently a guess:
      right side inverted, unverified).
- [ ] Verify heading sign → confirm or flip `MAG_HEADING_SIGN`.
- [ ] Run hard-iron calibration → paste `MAG_HARD_IRON` / `MAG_SOFT_IRON`
      into `constants.py`.
- [ ] Verify field-oriented behaviour with a 90° hand-rotation test.
- [ ] Measure and set `MOTOR_MIN_DUTY` per motor.
- [ ] Run the §6 smoke test against real hardware (still never done).

## Phase 3 — catch the firmware up to the built robot (IN PROGRESS)

The hardware is done, so nothing here is blocked on anything physical.
Do them in order; each depends on the one before.

- [x] **`docs/FIRST_POWERUP.md` — done, 2026-10.** Powered without
      incident and the I2C bus scans all three devices.

- [x] **Rebuild `constants.py` from `pinout.csv` (rev 2026-10) — done.**
      The whole map, not just the drivetrain: all four TB6612s (direction
      pins as `"GPA0"`-style expander bit names), servos, both RGB LEDs
      with their polarity, the RSL, encoder, LDR and I2C addresses. The
      stale-header warning is gone, and so are `MAG3110_INT` (GP28 is an
      LED now) and `check_pwm_neighbours()` (meaningless once direction
      pins left the Pico). Two boot guards cover the map:
      `check_pin_claims()` (no GPIO or expander bit claimed twice, no
      radio pin) and `check_pwm_conflicts()`, extended to every PWM
      output and to the shared-frequency rule. `tools/test_logic.py`
      reads `pinout.csv` and fails if any entry disagrees.
- [x] **MCP23017 driver + direction-bit abstraction — done.**
      `hal/mcp23017.py` and `hal/output_bit.py`. `TB6612Motor` takes
      output-bit objects for IN1/IN2, so a bit can be native or
      expander-backed with no other change. PWM stays native and
      `stop()` stays native-only: PWM=0 means the channel cannot drive,
      whatever the IN pins hold. A failed direction write makes the motor
      *refuse* to drive (the latch may hold the old direction), the
      expander retries with a full re-init every `MCP23017_RETRY_MS`, and
      the drivetrain logs the loss and recovery once each. Design in
      `ARCHITECTURE.md` §15. `motor_bench.py` drives the IN pins through
      the expander, gained `mb.bus()`, and reaches the mechanism channels
      as `'mech.a'` etc.

  The two items above are all the §6b drivetrain bring-up depends on, so
  it can happen now, ahead of the servo work.

- [x] **GP3 found damaged, 2026-10b.** Front right ran full speed at any
      command: GP3 drives high but cannot drive low. Front-right PWM moved
      to GP19 (same slice and channel), encoder B to GP20; GP3 is in
      `constants.DAMAGED_GPIO` and refused by the boot guard.
      `ARCHITECTURE.md` §16.
- [x] **Drivetrain driving on the new harness — 2026-10b.** Driven from
      the driver station on the rev 2026-10b wiring: all four wheels
      proportional and turning the right way, so `MOTOR_INVERTED`
      (all-`False`) holds on the new harness, and front right behaving on
      GP19 confirms the §16 diagnosis — the pin was the whole fault.
- [x] **`MAG_HEADING_SIGN` and hard-iron calibration** on the new
      harness - done, reported by the human (2026-10).
- [ ] **Rest of the `docs/SETUP.md` §6b bring-up**, not yet recorded as
      done on the new harness: the 90° field-oriented check and
      `MOTOR_MIN_DUTY` on 2S.

### The rest of Phase 3, in the order chosen (2026-10b)

Three steps, decided by the human. **Each mechanism's behaviour is
described by the human before its code is written** — the design is
theirs, not inferred from the hardware.

**Step 1 — Intake, Straightinator, Coral Cradle, plus the RSL and the
state machine.** The RSL was pulled forward from step 3 at the human's
request (2026-10). **Works on the robot (2026-10)** - "the changes work
perfectly" - with a first round of tuning done. Design in
`ARCHITECTURE.md` §17; bring-up in `docs/SETUP.md` §6c. On the robot the
human moved intake / unjam from R2 / R1 to **L2 / L1** (muscle memory),
and tuned the speeds, the reverse and the cradle in `constants.py`; the
items below say what was first built.

- [x] **`constants.MOTORS` split** into `DRIVE_MOTORS` and
      `MECHANISM_MOTORS`; `build_mechanism_motors()` builds the latter.
      `MOTOR_FREE_RPM` / `MOTOR_MIN_DUTY` / `MOTOR_INVERTED` stay
      drivetrain-only; mechanisms invert via `MECHANISM_INVERTED`.
- [x] **Intake + straightinator** — one subsystem, because they always
      run together. L2 held intakes (first built as R2, intake 0.2,
      straightinator 1.0), but only while the robot is EMPTY. L1 held
      unjams (both reverse, own speeds). All speeds and inversions in
      `constants.py`.
- [x] **Coral cradle** — the photoresistor flags a coral by a sudden
      *drop* against running ambient light, not a fixed threshold (no LED
      lights the cradle). The two knobs: `CRADLE_DROP_FRACTION` (how far)
      and `CRADLE_DROP_MS` (how long).
- [x] **Pickup reverse** — on every coral flag, both run backwards for
      `PICKUP_REVERSE_MS` (first 1 s, now 250 ms), to spit out a second
      coral. L2 cannot interrupt it.
- [x] **State machine, 7 states** — EMPTY, HANDOFF, CORAL_IN_GRIPPER,
      L1-L4. HANDOFF was added to the human's six after discussion: the
      cradle flags a coral once and the gripper has no sensor, so only a
      state can remember an interrupted handoff. Step 1 implements
      EMPTY -> HANDOFF; **force EMPTY** (D-pad down then, D-pad left
      since 2026-10) returns to EMPTY from any state, at any time,
      enabled or not.
- [x] **RSL** — solid when disabled, blinking when enabled, driven from
      the failsafe's effective state; the Pico's onboard LED is its exact
      twin.
- [x] Logical actions in `bindings.json` (L2 `intake_coral`, L1
      `unjam_coral`, D-pad down - now left - `reset_state`) and the
      driver station's state grid and cradle plot.

On the robot, still to do (`docs/SETUP.md` §6c):

- [x] Directions: `MECHANISM_INVERTED` for both motors (the intake is
      inverted).
- [x] First round of cradle tuning in the real room
      (`CRADLE_DROP_FRACTION` 0.7, `CRADLE_DROP_MS` 100 ms).
- [x] `UNJAM_*` speeds tuned on the robot and working (the human,
      2026-10).
- [x] RSL rate: `RSL_ON_MS` / `RSL_OFF_MS` = 200 / 200, set on the robot
      and confirmed by the human as the correct timing (2026-10).

**Step 2 — Elevator, Arm, Gripper.** The scoring end, and the step with
all the new hardware support. Specified by the human in writing
(2026-10, with their Arduino bench sketch `Pose_Playback.ino` as the
starting point). **Written and host-tested, not yet run on the robot.**
Design in `ARCHITECTURE.md` §18; bring-up in `docs/SETUP.md` §6d.

- [x] **Servo HAL.** Two kinds that do not share a class: the elevator's
      TK320MGs are continuous-rotation (a *speed*; a `Motor`, so every stop
      path covers them), the arm's 9g is positional (an *angle*; limp
      until its first command).
- [x] **Elevator encoder** — hard-IRQ quadrature on GP18/GP20, decoded
      exactly as the bench sketch did.
- [x] **INA226** driver: elevator servo current (shunt volts over the
      fitted resistor) for homing and the latch, and pack voltage as
      `battery_v`.
- [x] **Elevator** subsystem — the bench sketch's closed loop, current-
      sensed homing, and a **safety latch**: a current spike, a lost
      sensor, a failed homing or a routine timeout stops the scoring end
      until the operator presses home (`ARCHITECTURE.md` §14 item 7).
- [x] **Arm** (ramped, time-based arrival) and **Gripper** roller
      (GRIPPER TB6612 A).
- [x] **Homing** on every enable, after every score and on the home button -
      down to the current spike, the arm swinging to its homing angle at
      the same time (the human's call: time saved over caution).
- [x] **Routines as step tables** in `pico/routines.py`: one pose per
      resting state, the handoff, a scoring routine per level.
- [x] **Every state transition** (`ARCHITECTURE.md` §18 has the table)
      and the controls: X / O / Square / Triangle for L1-L4 (again = back
      to CORAL_IN_GRIPPER), R2 to score, a button to home, the handoff
      automatic after `HANDOFF_DELAY_MS`, field-oriented toggle moved to
      R3.

On the robot, still to do (`docs/SETUP.md` §6d):

- [x] **First robot test and tuning round, 2026-10** - "went
      surprisingly good". Encoder direction, top of travel (47), homing
      angles, the latch (0.8 A for 750 ms), every pose, the handoff and
      the L2-L4 scoring routines tuned on the robot.
- [x] INA226 shunt confirmed as **0.1 Ω** (`INA226_SHUNT_OHMS`, the human,
      2026-10). It clips at 0.82 A, so every current threshold must stay
      under that - `check_fractions()` warns at boot if one does not.
- [x] The L1 scoring routine - a working routine, not the placeholder
      (the human, 2026-10).
- [x] **Changes from the first test (2026-10):** R1 held runs the
      gripper out in any state (`GRIPPER_EJECT_SPEED`); a "force
      CORAL_IN_GRIPPER" button; the D-pad rearranged (down = home, up =
      force CORAL_IN_GRIPPER, left = force EMPTY); the cradle ignored
      while a coral is in the gripper; `Step(elevator=HOME)` so the
      handoff re-zeroes the encoder at the bottom; the driver station's
      state values in tabs that scroll, and Enter disables as well as
      Space. `ARCHITECTURE.md` §18.
- [x] Decisions in `ARCHITECTURE.md` §18 "Decided where the spec was
      silent" confirmed by the human (2026-10); homing changed to move
      the arm and the elevator together. A preloaded coral: force
      CORAL_IN_GRIPPER while disabled, for now; anything automatic
      belongs to the Game option below (it preloads into the cradle).

**Step 3 — Status LEDs.** (The RSL moved to step 1.) Specified by the
human as a table (2026-10). **Works on the robot** ("worked as
intended", 2026-10). Design in `ARCHITECTURE.md` §19; bring-up in
`docs/SETUP.md` §6e.

- [x] **RGB status LEDs (x2)** — every state, routine, action and warning
      by colour and blink (`constants.STATUS_LEDS`, the human's table):
      solid = state, 4 Hz = action, 10 Hz = routine, 20 Hz = warning. A
      rainbow while disabled. The whole HANDOFF state shows the handoff,
      homing inside it included. Built already off (common anode), LED 1's
      blue at the gripper slice's 20 kHz, drawn every 10 ms on their own
      task so a 20 Hz blink is even.
- [x] **The DualSense mirrors them** - lightbar colour, blink and rainbow,
      drawn on the robot's clock from the pattern in telemetry.
- [x] **Rumble when the robot takes a coral** - 1 s
      (`rumble_on_coral_ms` in `bindings.json` "feedback").

On the robot, still to do (`docs/SETUP.md` §6e):

- [x] Reported working on the robot by the human ("worked as
      intended", 2026-10).

**The Game option (2026-10)** - a simulated FRC match on the driver
station, specified by the human. **Works on the robot** (2026-10: "all of
the crucial software is now done, tested on the robot, and working").
`ARCHITECTURE.md` §20; how to run one in `docs/SETUP.md` §6f.

- [x] A 5 s countdown with the human's sounds, 15 s of "autonomous" -
      the driver drives, so the no-autonomous-code rule stands - 5 s
      disabled, 2:15 of teleop with the endgame alert 20 s before the
      end, then disabled and "Restart game".
- [x] The match starts with a coral preloaded in the cradle: HANDOFF,
      the handoff after the first enable's homing. Since the second test,
      `GAME_PRELOAD_STATE` chooses - the gripper (shipped) or the cradle.
- [x] A stick held through the countdown drives at the first enable.
- [x] Any disable the game did not ask for ends it; only the game
      enables while it runs.
- [x] The robot boots robot-oriented (`FIELD_ORIENTED_DEFAULT = False`).
- [x] Run a match with the robot and the real sounds.

**After the second robot test (2026-10)** - four reports from the human.
`ARCHITECTURE.md` §21.

- [x] **No homing when the link comes back.** A WiFi blip disables the
      robot (the watchdog); re-enabled by the link returning - nobody
      chose to enable - it carries on without homing: its pose, or the
      handoff restarted. Every other enable still homes.
- [x] **Force HANDOFF on D-pad right**, for a coral the cradle missed.
- [x] **`GAME_PRELOAD_STATE`**: the game starts with the coral in the
      gripper (CORAL_IN_GRIPPER, shipped) or in the cradle (HANDOFF).
- [ ] Run a match with `GAME_PRELOAD_STATE = "CORAL_IN_GRIPPER"` on the
      robot - untested, and a little risky the way the robot is built.
- [x] **The elevator drops a little after reaching a level:** read from
      the human's plot as an overshoot pulled back to the target. The
      driver station's elevator plot now shows the target and the
      commanded speed.
- [x] **Fixed (2026-10, the human):** the elevator was oscillating
      around its setpoint. `ELEVATOR_PROP_BAND_COUNTS` 4 -> 8 cured it.
      With the robot working well, the human then retuned for speed:
      `HOMING_SPEED` 1.0, `GRIPPER_HOLD_SPEED` 0, `HANDOFF_DELAY_MS` 0, a
      shorter handoff routine and new EMPTY / L2-L4 poses
      (`pico/routines.py`).
- [x] **Export to PlotJuggler (2026-10)** - asked for by the human because
      the driver station's plots cannot be paused, zoomed or rearranged.
      The driver station records the whole session (every telemetry
      message, both logs, its own values) and writes the last 30 / 60 /
      120 / 240 s or all of it as a CSV for PlotJuggler: every value,
      including any added later, with robot samples on the Pico's own
      clock. `ARCHITECTURE.md` §22; how to use it in `docs/SETUP.md` §6g;
      host-tested in `tools/test_export.py`. Not yet run against the real
      robot.

**Battery warnings (2026-10)** - asked for ahead of the switch from the
lab supply to 2S LiPo packs. `ARCHITECTURE.md` §23; `docs/SETUP.md` §6h.

- [x] Volts per cell and pack in a Battery box; orange LOW (3.50 V/cell),
      flashing red CRITICAL (3.30) with `Battery Voltage Alarm.mp3`, green
      storage text (3.75-3.90, resting). Judged on the highest reading of
      5 s, so a motor spike never alarms; warnings latch until another
      pack. Never disables the robot. Host-tested in
      `tools/test_battery.py`.
- [ ] First run on a real pack: check the thresholds against the pack's
      datasheet, and that the LOW-to-CRITICAL time is about a minute.

**L3 holds the gripper in (2026-11)** - asked for by the human: the
mirror of R1. `ARCHITECTURE.md` §18.

- [x] L3 (left stick click) held: the gripper runs IN at
      `GRIPPER_FORWARD_SPEED` in any state, over any routine; with R1 also
      held the later press wins. Host-tested in `tools/test_elevator.py`.

**Latency diagnostics (2026-10)** - input lag has become bad enough to
make precise scoring hard; a dedicated session will chase it. This step
only makes sure the data is there. `ARCHITECTURE.md` §24.

- [x] Robot: a row per control tick and per control frame received, sent
      as a separate `trace` message (one packet); telemetry size/cost,
      log queue, WiFi power-save mode. DS: a row per tick (timer rate,
      tick cost, controller poll, time spent drawing, raw sticks).
      Export: 50 Hz rows, real one-way delays both ways (NTP-style
      offset), `input_age_ms`. Host-tested in `tools/test_latency.py`.
- [x] Record a session on the robot showing the lag, and hand the export
      to the lag session. Two exports (2026-10-19, -23) plus pings.
- [x] Find and fix the lag - written, `ARCHITECTURE.md` §25. Host-tested
      in `tools/test_network.py`; the firmware's loop also run on
      MicroPython 1.24.1 (unix port) with real UDP frames, and the real
      driver station against the real firmware over loopback.
      - [x] The robot makes its own WiFi network, "DwarFRC" (`WIFI_MODE`);
            the phone hotspot is one setting away.
      - [x] The control tick runs when a fresh frame lands (fallback
            25 ms); the receive task sleeps on the socket.
      - [x] Telemetry built and sent a provider at a time; compact JSON;
            garbage collection right after a tick.
      - [x] Frames over 100 ms late dropped.
      - [x] Protocol 2: button presses and releases numbered and repeated
            in 5 frames, applied once.
      - [x] Driver station: battery and cradle plots only, redrawn twice a
            second; PreciseTimer.
- [x] On the robot: set `AP_PASSWORD`, upload `pico/`, join DwarFRC -
      working (the human, 2026-11).
- [ ] Record an export on DwarFRC and compare it with §25 "What the next
      export should show".
- [ ] Only if that export still shows it: the driver station's control
      path on its own thread; the controller-read stalls (`poll_ms`).

### Verified in host-side testing (Phase 3 so far)

**Step 1 (`tools/test_coral.py`).** The RSL pattern and its
lockstep with the onboard LED; the intake's wiring, directions, speeds
and inversion; the drop detector against a coral, a flicker, a shallow
dip, a room dimming over a minute, a wiggling coral and a dark room, with
both knobs proven to come from `constants.py`; the state machine; and the
whole robot driven through `main.Robot.control_tick` with real control
frames - L2, L1 and force EMPTY (then on D-pad down) in every combination above, the pickup
reverse's length and speeds, detection ignored while disabled, the state
surviving disable, and the RSL going solid the moment the failsafe trips
while the PC still asks for ENABLED. Eight deliberate mutations of the
rules (L2 able to cut the reverse short, L2 ignoring the state, the RSL
following the PC's request, and so on) each make the suite fail.

**Step 2 (`tools/test_elevator.py`).** Unit tests for the quadrature
decoder (driven through its real interrupt handler), both servo kinds,
the INA226 driver against a fake chip (current maths, clipping, the
manufacturer check, retry backoff), the spike detector, the elevator's
closed loop, homing and every fault, the arm's ramp and arrival, the
gripper, the routine player and the pose/routine checks. Then the whole
robot, driven by control frames against a **simulated elevator**: the
servo pulses move a carriage between hard stops, the carriage turns the
real decoder's pins, and a stalled servo draws current through the fake
INA226 the real driver reads. Every transition in `ARCHITECTURE.md` §18
runs end to end - enable homing, the handoff step by step, levels,
double-press, retargeting, scoring and the homing after it, home from
every kind of state, a jam, a lost sensor, over-travel, a homing timeout,
disables and forced states in the middle of routines, a coral flagged during
homing, a second coral, R1's override, the forced states, a HOME step,
and finally the human's shipped routines played through the simulator.
The behaviour tests run on a fixed profile of the spec's starting values,
so tuning `constants.py` / `routines.py` cannot break them; the shipped
values are checked to be valid and to complete in the simulator. 47
deliberate mutations of the rules (the latch
never tripping or tripping during homing, re-enable re-homing a fault,
score allowed while moving, the handoff jumping its delay, the decoder
table, a servo's inversion, ...) each make the suite fail. Re-running
step 1's rules against it found one gap - a second coral flagged while
one is in the gripper - now covered.

**Items 1-2:**

Both suites now run from any directory — they had a path to an old
sandbox hardcoded, so neither ran from a fresh clone — and `test_drive.py`
no longer carries the stale pin assertion that failed after the
"Drivetrain Working!" constants change. New coverage: every pin in
`constants.py` against `pinout.csv`; each pin guard shown to catch the
mistake it exists for; the MCP23017 init order, bit numbering, port
selection and write-on-change; motors driving through a fake expander;
and the bus dying mid-drive — direction write refused, PWM held at 0,
`stop()`/`stop_all()` unaffected, no bus traffic inside the retry window,
re-init on recovery, one log line per edge, and a full
`RobotContainer.setup()` booting with nothing on the bus. The two safety
behaviours were mutation-tested: removing either makes the suite fail.
All firmware also compiles under `mpy-cross` (MicroPython 1.29).

### Power rails for the rewire (decided 2026-09b)

Two rails, not one. Full detail in `docs/PROJECT_CONTEXT.md` § Power and
`docs/hardware/pinout.csv`.

- [x] **Elevator servos (2x TK320MG) come off 2S directly**, not the BEC.
      They are 2S-rated, so the BEC only added loss — and this moves the
      largest stall load off the Pico's rail. The arm's 9g servo stays on
      the BEC; it is a 4.8-6V part.
- [x] **Drivetrain TB6612 VM (LEFT + RIGHT) comes off 2S directly.** The
      N20s are 6V motors run overvolted on purpose: the extra speed is
      wanted and bench testing says they survive it.
- [x] MECH and GRIPPER TB6612 VM stay on the 5V BEC. VM is per driver —
      do not bus all four together.
- [x] **Wired, 2026-10.** Not yet verified under power — the rail checks
      in `docs/FIRST_POWERUP.md` are the confirmation, and they are meter
      measurements taken before the battery ever goes on.
- [ ] Bulk caps (100-470uF + 0.1uF) at the LEFT/RIGHT drivers' VM pins.

### Hardware risks carried into Phase 3

- [ ] **GP3 is damaged and the cause is unknown.** If another pin starts
      behaving like it (a PWM channel that ignores duty), run the static
      low/high test from `SETUP.md` §7 on it before anything else, and
      consider whether the Pico itself should be replaced.

- [ ] **BEC current headroom.** Much improved — the BEC now feeds the
      Pico, three mechanism motors and one 9g servo, not seven motors and
      three servos. Still measure stall current; a browning-out BEC
      resets the Pico, and the intake or straightinator can still stall.
- [ ] **Drivetrain thermals on 2S.** Stall current scales with the rail
      and the TB6612's thermal shutdown is the only protection. Feel the
      LEFT/RIGHT drivers after the first hard drive, and don't hold a
      wheel against a wall.
- [ ] **Re-measure `MOTOR_FREE_RPM` and `MOTOR_MIN_DUTY` on 2S.** They
      describe the motor on its rail; the current values came from a
      different one. A higher supply also breaks stiction at a lower
      duty, so expect the low end of the usual N20 range.
- [ ] Elevator travel limits depend on current sensing. Until that works,
      the elevator can drive itself into its own end stops.
- [ ] **No filter cap on the LDR.** The recommended 100nF from GP26 to GND
      was deliberately skipped. If the coral reading is unusable, try a
      software median first, then fit the cap — the symptom that says
      "pickup, not sensor" is a reading that is steady with motors stopped
      and jumps when the drivetrain spins up. The 10k divider resistor is
      also an untuned starting value. See the LDR note in
      `harness_build_guide.csv`.
- [x] **INA226 scope — decided.** The shunt sits in the elevator servos'
      2S feed and carries nothing else; VBUS taps the pack for voltage.
      The drivetrain is deliberately outside the shunt path, which is what
      makes a current threshold mean one thing. See `ARCHITECTURE.md` §14
      item 7 and `PROJECT_CONTEXT.md` § Power.
- [x] **Shunt resistor - decided: 0.1 Ω stays** (the human, 2026-10).
      It saturates at 0.82 A, so the latch and homing thresholds live
      under that (the latch is 0.8 A); a stall reads as a pinned 0.82 A,
      which still trips them. `check_fractions()` warns if a threshold is
      ever set past the clip. A 0.01 Ω or 0.02 Ω part remains the fix if
      a threshold ever needs to be higher.
- [ ] **Elevator servo speed changed with the rail.** Continuous-rotation
      servos turn faster on a higher supply, so any rigging or travel
      timing calibrated on 5V is wrong now.

## Phase 4 — candidates (not scoped)

- [ ] Encoders. Everything about the speed matching is open-loop and
      assumes duty ∝ RPM. Encoders would replace the whole compensation
      layer with closed-loop velocity control and make the assumption
      unnecessary.
- [x] ~~Replace the mismatched right-hand N20s.~~ **Done.** Four 500 RPM
      motors are fitted, `MOTOR_FREE_RPM` is equal across the board, every
      `speed_scale` is 1.0 and the robot has its full top speed back.
- [ ] Measure `WHEEL_DIAMETER_M`, `TRACK_WIDTH_M`, `WHEEL_BASE_M` — only
      needed for real odometry or m/s setpoints.
- [x] ~~Battery telemetry.~~ **Done in step 2:** the INA226's VBUS taps
      the pack directly, so no divider is needed (VSYS/3 on GP29 is
      unusable while WiFi is up on the Pico 2 W anyway).
- [ ] Heading-hold: hold an angle when the rotation stick is centred.
      Straightforward once heading is trusted, and would mask some of the
      current-dependent magnetic drift.

## Deliberately deferred / not detailed

- Manipulator subsystem *design* beyond what Phase 3 lists — the
  hardware exists and is wired, but each subsystem is designed when its
  turn comes, not ahead of it.
- `bindings.json` action names for the mechanisms — the file's *shape* is
  fixed and the drivetrain's three actions are bound; mechanism actions
  are added with their subsystems.
- Packed binary (`ustruct`) protocol — JSON is not close to being the
  bottleneck. Revisit only if profiling says otherwise.
- Any autonomous logic — out of scope for this project, permanently.

## Conventions for whoever picks this up

- Check `docs/ARCHITECTURE.md`'s Status line before treating its design
  as settled, and record deviations in that file's §10 rather than
  letting docs and code drift apart.
- Keep `docs/PROJECT_CONTEXT.md` and this file in sync with reality —
  update the checklists above as items land.
- New mechanism code goes in `command_based/` and `hal/`. If a change
  makes anything under `comms/` import from either, that change is wrong.
