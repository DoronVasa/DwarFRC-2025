# DwarFRC — AI-facing README

Read this file first. It exists so an AI agent (or human) entering this
repo cold doesn't have to re-derive context or re-read the whole history
to be useful.

## Read order

1. `docs/PROJECT_CONTEXT.md` — hardware, goals, constraints. What this
   robot is and what it's for.
2. `docs/ARCHITECTURE.md` — the system design: protocol, libraries,
   telemetry schema, failsafe behavior. Reviewed and accepted; §10 lists
   deviations made during implementation, §13 a postmortem worth reading
   before debugging any motor, §14 what the rewire changed in firmware,
   §17-§18 how the mechanisms behave and why. Check its "Status" line at
   the top before assuming it's final.
3. `ROADMAP.md` — what's built, what's next, what's explicitly deferred.
   Check this before proposing new work — it may already be scoped or
   deliberately out of scope.
4. `docs/hardware/pinout.csv` — the as-built connection map and the ONLY
   place to get a pin number from. Rev 2026-10. Bare "what connects to
   what", nothing else; it leads with **physical** pin numbers because a
   wire on a GND pin is what caused the §13 bug. Never trust a pin number
   remembered from a summary table.
   - `docs/hardware/harness_build_guide.csv` is its long form — resistor
     values, power rails, chip support pins, the reasoning, and the
     as-built solder order. Read it when you need *why*, or when you are
     putting iron to the robot. The two files are kept in agreement.
5. `docs/SETUP.md` — only if you are actually bringing hardware up:
   flashing, deploying, running, smoke test, troubleshooting.
6. `docs/FIRST_POWERUP.md` — the pre-flight check, passed 2026-10. Worth
   reading for its postmortem on measuring resistance across assembled
   electronics, which cost an afternoon and a de-soldered 3V3 line.

## Current state (read this first)

**The robot is fully built and has been powered on successfully.**
Mechanical and electrical are COMPLETE as of 2026-10, the harness matches
`docs/hardware/pinout.csv` rev 2026-10, and `docs/FIRST_POWERUP.md` passed:
rails correct, nothing shorted, nothing hot, it stays DISABLED, and the I2C
bus answers on all three addresses (MAG3110 0x0E, MCP23017 0x20, INA226
0x40). **What remains is software and testing — every problem from here is a
software problem.**

Phases 1-2 (driver station, UDP link, watchdog failsafe, field-oriented
mecanum drivetrain) worked on the robot's *previous* harness. The rewire
added an intake, straightinator, elevator, roller gripper arm, two status
RGB LEDs and an RSL.

**The drivetrain works on the new harness** (2026-10b): `constants.py`
holds the rev 2026-10b pin map (checked against `pinout.csv` by the host
tests), the direction pins run through the MCP23017, and all four wheels
drive correctly from the driver station. **Phase 3 step 1 works on the
robot** (2026-10, first round of tuning done): the coral path (intake and
straightinator held on L2/L1, the cradle detecting coral by a drop in
ambient light, the automatic reverse), the robot's 7-state state machine
(force EMPTY on D-pad left), and the RSL with the onboard LED as its twin
(`ARCHITECTURE.md` §17). **Phase 3 step 2 works on the robot too:** the
elevator (two continuous servos, the encoder, current-sensed homing and a
safety latch), the arm, the gripper, the handoff and scoring routines,
and every L1-L4 transition (`ARCHITECTURE.md` §18). **So does Phase 3
step 3:** the RGB status LEDs (a colour and blink for every state,
routine, action and warning; a rainbow while disabled), mirrored on the
DualSense's lightbar, and a rumble when the robot takes a coral
(`ARCHITECTURE.md` §19). **So does the driver station's Game option:** a
simulated FRC match - countdown, 15 s of driver-controlled "autonomous",
teleop, the human's sounds - starting with a coral preloaded
(`ARCHITECTURE.md` §20; `docs/SETUP.md` §6f). After the second robot
test (`ARCHITECTURE.md` §21): no homing when the robot re-enables
because the link came back, force HANDOFF on D-pad right, the game's
preload state in `GAME_PRELOAD_STATE` (now the gripper - untested on the
robot), and the elevator's "drop after a level" read as an overshoot,
with a tuning fix proposed. **Input lag (2026-10, `ARCHITECTURE.md`
§25):** the robot now makes its own WiFi network, "DwarFRC", which the
PC joins (no phone hotspot; `docs/SETUP.md` §2 and §5), acts on a control
frame the moment it lands, sends telemetry in steps, drops frames over
100 ms late, and repeats button presses (protocol 2 - the firmware and the
driver station must come from the same checkout). Written and tested on
the host, on MicroPython's unix port and against the real driver station
over loopback - **not yet on the robot**. `ROADMAP.md` Phase 3 sets the order. **Each mechanism's behaviour is specified by the human
before it is written** — ask, don't infer it from the hardware.

Five things a new agent should not re-derive:

- The component list needs 36 GPIO and the Pico 2 W has 26. The 14 motor
  direction pins therefore live on an **MCP23017 I2C expander**, leaving
  22 native pins used and 3 spare — none of which can carry an independent
  PWM. See `PROJECT_CONTEXT.md` § "The GPIO budget problem". **GP3 on this
  Pico is damaged** (drives high, cannot drive low) and is unconnected;
  `constants.DAMAGED_GPIO` keeps anything from claiming it.
  `ARCHITECTURE.md` §16.
- **No stop path may depend on the I2C bus.** A TB6612 channel with PWM
  at 0 cannot drive, and PWM is on native Pico pins, so `Motor.stop()`,
  DISABLED and the link watchdog all work with the expander dead.
  Conversely a motor whose direction write fails must *refuse* to drive —
  the expander may still latch the old direction. `ARCHITECTURE.md` §15.
- A motor that drove one way and read 0V the other cost a long debug and
  two needlessly replaced TB6612s. It was a wire on a **GND pin**. Read
  `ARCHITECTURE.md` §13 before debugging any motor channel.
- **Both RGB LEDs are common anode, so every LED leg is ACTIVE LOW** —
  duties invert, and `duty_u16(0)` means *full brightness*, not off. The
  RSL is a discrete LED and stays active high. Drive the six LED pins
  high early in boot or they blaze on. See the LED section of
  `harness_build_guide.csv`.
- **There are two power rails, split per device.** The drivetrain drivers'
  VM and the two elevator servos run from the 2S pack directly; the Pico,
  the mechanism drivers' VM and the arm servo run from the 5V BEC. The
  drivetrain's 6V N20s are overvolted deliberately. Never assume a
  component is on the BEC — check the CSV. See `PROJECT_CONTEXT.md`
  § Power.

## What this project is, in one paragraph

A hobby FRC-Reefscape-inspired mini robot (Raspberry Pi Pico 2 W brain;
mecanum drivetrain, intake, straightinator, elevator and roller gripper
arm; 4 TB6612FNG H-bridges, 3 servos, MAG3110 magnetometer, INA226
current sensor) controlled
teleoperated over WiFi from a PC driver-station app, built by someone
already fluent in FRC's command-based framework and Driver Station
conventions — so architecture choices deliberately mirror that model
(Constants, Subsystem/Command/Scheduler, ENABLED/DISABLED) rather than
inventing a new one.

## Hard constraints an agent must not violate

- **Never write autonomous logic.** This robot is permanently
  teleoperated by design, not by current limitation.
- **DISABLED must actively zero motor outputs**, not merely stop
  updating them. Don't "optimize" this into a no-op when disabled.
- **Default state on connect/reconnect is DISABLED.** Never make ENABLED
  the default, even for testing convenience.
- **The Pico must zero motors on its own if the PC link goes stale** —
  don't make safety depend on the PC reliably sending a DISABLED frame.
- **The RSL shows the effective state, after the failsafe** — never what
  the PC asked for. The onboard LED is its exact twin. People around the
  robot trust that light; it must never blink while the motors are held
  zeroed. `ARCHITECTURE.md` §17.
- **An elevator fault is cleared only by the operator (home, D-pad down).** A
  current spike, a lost current sensor, a failed homing or a routine
  timeout stops the scoring end and latches `elevator_fault`. Never clear
  it automatically — not on enable, not on a timer, not when the sensor
  comes back. The human asked for that as an extra precaution.
  `ARCHITECTURE.md` §18.
- **Communication/command-receiving code must not directly drive
  mechanisms.** `comms/` only ever updates shared state. Subsystems go in
  `pico/subsystems/`, commands in `pico/commands/`, hardware drivers in
  `pico/hal/`; `command_based/` holds the framework base classes only and
  should not accumulate robot-specific code.
- Check `ROADMAP.md` before adding a mechanism. All the hardware now
  exists and every mechanism has code.
- **Don't "simplify" the speed-matching layer**, even though it is
  currently a no-op. All four corners are 500 RPM now, so every scale is
  1.0 — but the first drivetrain had 330 vs 120 RPM gearboxes and a
  mecanum base whose wheels disagree curves instead of translating.
  `TB6612Motor.set()` takes a fraction of the *robot's* top speed, not
  the motor's, on purpose, and that contract is what makes an unequal
  entry in `MOTOR_FREE_RPM` self-correcting rather than a mystery.

## Repo layout

```
docs/
  PROJECT_CONTEXT.md      # hardware, goals, constraints
  ARCHITECTURE.md          # protocol, libraries, schema, failsafe design
  SETUP.md                  # flashing, deploying, smoke test, troubleshooting
  FIRST_POWERUP.md           # pre-flight check (passed 2026-10) + its postmortem
  hardware/pinout.csv         # as-built connection map: source of truth for pins
  hardware/harness_build_guide.csv  # the long form: resistors, rails, reasoning
ROADMAP.md                     # status + next tasks
README.md                       # this file

tools/                   # host tests (run anywhere) + motor_bench.py,
                         # elevator_bench.py (on the Pico)

pico/                    # MicroPython firmware
  main.py                # boot + 50Hz control loop + asyncio task wiring
  constants.py            # pins, ports, rates, timeouts — the only place for them
  clock.py                 # wrap-safe monotonic ms since boot
  control_state.py          # shared state object; the comms/mechanism seam
  robot_container.py         # builds the I2C bus + expander, subsystems, bindings
  state_machine.py           # EMPTY / HANDOFF / CORAL_IN_GRIPPER / L1-L4
  routines.py                 # poses, the handoff and scoring routines
  status_leds.py              # the two RGB status LEDs: what they show, and drawing it
  telemetry.py                # telemetry snapshots + rate-limited logs
  secrets.example.py           # copy to secrets.py (gitignored)
  comms/                        # protocol.py, link.py, watchdog.py
  command_based/                 # framework only: command, subsystem, scheduler
  subsystems/                      # drivetrain.py, intake.py, cradle.py,
                                   # elevator.py, arm.py, gripper.py
  commands/                         # drive_command.py, coral_commands.py,
                                    # routine.py (the routine player),
                                    # elevator_commands.py (homing, hold)
  hal/                               # motor.py (ABC), tb6612.py, mag3110.py,
                                     # mcp23017.py (direction pins), output_bit.py,
                                     # signal_light.py (RSL), light_sensor.py,
                                     # servo.py, quadrature.py, ina226.py,
                                     # rgb_led.py

pc/                      # PySide6 driver station
  app.py                 # always-on-top window, 50Hz control tick
  protocol.py             # mirrors pico/comms/protocol.py
  requirements.txt
  network/                 # link.py (control/telemetry), discovery.py (beacon)
  input/                    # controller.py, bindings.py, bindings.json,
                            # feedback.py (lightbar mirror, rumble)
  battery.py                # the pack's state: LOW / CRITICAL / storage
  recording/                # recorder.py (the whole session, compressed),
                            # plotjuggler.py (the CSV export: columns, robot time)
  game/                     # the Game option: match.py (timeline), controller.py,
                            # sounds.py; the .wav files are in "Game Sounds/"
  ui/                        # enable_toggle, connection_status, telemetry_view (plots),
                             # state_view (state values, tabbed), log_view,
                             # game_panel (the Game box), export_dialog
                             # (Export to PlotJuggler), battery_view
```

## Where things live, when you need to change something

| To change... | Edit |
|---|---|
| a pin, rate, or timeout | `pico/constants.py` — nowhere else |
| what a pin is physically wired to | `docs/hardware/pinout.csv` first (detail: `harness_build_guide.csv`), then `constants.py`, then run `tools/test_logic.py` — it fails if the two disagree |
| a motor direction pin | `constants.*_DRIVER` — `"GPA0"`-style names are MCP23017 bits; an int would put it back on a Pico pin, no other change |
| how to get code onto the Pico | Thonny — `docs/SETUP.md` §3 and §8 |
| which button does what | `pc/input/bindings.json` — no firmware change |
| stick feel (deadband, curve, scale) | `pc/input/bindings.json` |
| what a logical action does | `pico/robot_container.py` |
| a message field | all three: both `protocol.py` files and `ARCHITECTURE.md` §8 |
| a mechanism | `pico/subsystems/` + `pico/commands/` — never `comms/` |
| motor gearing / speed matching | `constants.MOTOR_FREE_RPM`, `SPEED_MATCH_ENABLED` — rail-dependent, re-measure after a rail change |
| which rail a load runs on | `docs/hardware/harness_build_guide.csv` § POWER — wiring, not code |
| heading sign or calibration | `constants.MAG_*` |
| intake / straightinator speeds, reverse time, inversion | `constants.py` "coral path" — every speed a 0..1 fraction |
| how the cradle decides "coral" | `constants.CRADLE_DROP_FRACTION` / `CRADLE_DROP_MS` — `docs/SETUP.md` §6c |
| who wins between L1, L2 and the auto-reverse | `pico/commands/coral_commands.py` (docstring is the source of truth) |
| the robot's states and their transitions | `pico/state_machine.py` |
| a pose, the handoff, a scoring routine | `pico/routines.py` — one line per step; format in `pico/commands/routine.py` |
| homing (speed, arm angles, current spike) | `constants.py` "homing" |
| what counts as a jam (the safety latch) | `constants.SAFETY_CURRENT_A` / `SAFETY_CURRENT_MS` |
| elevator servo direction, trim, travel | `constants.py` "elevator" — `docs/SETUP.md` §6d |
| the INA226 shunt resistor | `constants.INA226_SHUNT_OHMS` — read it off the board |
| RSL blink timing | `constants.RSL_ON_MS` / `RSL_OFF_MS` |
| a status LED colour or blink rate, the rainbow, brightness | `constants.STATUS_LEDS` / `STATUS_RAINBOW_MS` / `STATUS_LED_BRIGHTNESS` |
| what wins when several apply (fault, handoff, scoring...) | `pico/status_leds.py` `choose()` |
| the controller's lightbar mirror, the coral rumble (length, strength) | `pc/input/bindings.json` "feedback" |
| the match timings (countdown, auto, pause, teleop, endgame) | `pc/game/match.py`, top of the file |
| a match sound | the .wav in `pc/Game Sounds/` (names in `pc/game/match.py` `SOUNDS`) |
| field-oriented or robot-oriented at boot | `constants.FIELD_ORIENTED_DEFAULT` (False: robot-oriented) |
| what Export to PlotJuggler writes | nothing, for a telemetry key - every key is exported. A driver-station value: `DriverStation._ds_sample()` in `pc/app.py`. The rules: `pc/recording/plotjuggler.py`, `ARCHITECTURE.md` §22 |
| battery warning / alarm / storage thresholds, how long a dip is ignored | top of `pc/battery.py` (`ARCHITECTURE.md` §23) |
| what the latency trace records | robot: `main.Robot.TICK_COLS`, `comms/link.py` `RX_COLS`; DS: `DriverStation.TRACE_COLS`; on/off and caps: `constants.TRACE_*` (`ARCHITECTURE.md` §24) |
| the robot's own WiFi network or the phone hotspot; its name, channel | `constants.WIFI_MODE` / `AP_SSID` / `AP_CHANNEL`; the password is `AP_PASSWORD` in `secrets.py` (`docs/SETUP.md` §2) |
| when the control tick runs (on each frame, or a fixed 20 ms) | `constants.TICK_ON_FRAME` / `TICK_MIN_GAP_MS` / `TICK_FALLBACK_MS` (`main.TickPacer`, `ARCHITECTURE.md` §25) |
| how late a control frame may be before it is dropped | `constants.FRAME_MAX_LATE_MS` |
| how many frames repeat each button press | `pc/protocol.py` `EDGE_REPEAT` / `EDGE_MAX_AGE_MS` |
| which plots the driver station shows, how often they redraw | `pc/ui/telemetry_view.py` (`REDRAW_MS`) |
| how far back the export offers, or the memory cap | `pc/recording/plotjuggler.py` `WINDOWS`, `pc/recording/recorder.py` `MAX_BYTES` |

## Conventions

- **Pico-side work is done in [Thonny](https://thonny.org)** — editing,
  uploading, the REPL and firmware flashing. No `mpremote`, no `rshell`, no
  command-line deploy. `docs/SETUP.md` §1 has the setup and the three
  Thonny behaviours that cause confusion; §8 is the everyday workflow. When
  writing instructions for this project, write them as Thonny actions.
  The PC driver station is a normal Python app and is unaffected.
- **Thonny's Stop button is not a motor kill switch.** It halts Python, but
  PWM is hardware and holds its last duty, and `HW_WDT_ENABLED` is `False`.
  Pulling power is the only guaranteed stop.
- Pico-side pins/IDs/gains/timeouts live in `pico/constants.py` only —
  no magic numbers scattered through mechanism code.
- Protocol messages are newline-delimited JSON; message kinds are
  `control`, `telemetry`, `log`, `beacon` — see `docs/ARCHITECTURE.md`
  §8 for exact fields before adding a new field or message kind.
- Pico-side timestamps are milliseconds since power-on, never wall
  clock, throughout the protocol and logs. Use `clock.now_ms()`, not
  `time.ticks_ms()` — the latter wraps and can't go on the wire.
- Command lifecycle methods are camelCase (`initialize`, `execute`,
  `isFinished`, `end`) to match WPILib. That is the one deliberate PEP 8
  deviation in the project; everything else is snake_case.
- Ports: 5800 control (Pico listens), 5801 telemetry+log (PC listens),
  5802 beacon (PC listens, broadcast).
- This is a planning-first project: check whether the relevant doc's
  design is still "proposed" vs. reviewed/decided before treating it as
  settled, and update the docs when a decision changes rather than
  letting them drift from the code.
