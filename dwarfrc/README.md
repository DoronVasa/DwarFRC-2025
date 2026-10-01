# DwarFRC — AI-facing README

Read this file first. It exists so an AI agent (or human) entering this
repo cold doesn't have to re-derive context or re-read the whole history
to be useful.

## Read order

1. `docs/PROJECT_CONTEXT.md` — hardware, goals, constraints. What this
   robot is and what it's for.
2. `docs/ARCHITECTURE.md` — the system design: protocol, libraries,
   telemetry schema, failsafe behavior. Reviewed and accepted; §10 lists
   deviations made during implementation and §11 an open hardware issue.
   Check its "Status" line at the top before assuming it's final.
3. `ROADMAP.md` — what's built, what's next, what's explicitly deferred.
   Check this before proposing new work — it may already be scoped or
   deliberately out of scope.
4. `docs/hardware/pinout.csv` — the raw pin-level source of truth, and
   the ONLY place to get a pin number from. Rev 2026-09. It leads with
   **physical** pin numbers because a wire on a GND pin is what caused
   the §13 bug. Never trust a pin number remembered from a summary table.
5. `docs/SETUP.md` — only if you are actually bringing hardware up:
   flashing, deploying, running, smoke test, troubleshooting.

## Current state (read this first)

Phases 1-2 are **working on the real robot**: driver station, UDP link,
watchdog failsafe, and a field-oriented mecanum drivetrain.

The robot is now being **rewired to pinout rev 2026-09**, which adds an
intake, straightinator, elevator, roller gripper arm and status LEDs. The
firmware in `pico/` still matches the OLD wiring. Phase 3 in `ROADMAP.md`
is the work to catch it up — start there.

Two things a new agent should not re-derive:

- The component list needs 36 GPIO and the Pico 2 W has 26. The 14 motor
  direction pins therefore live on an **MCP23017 I2C expander**, leaving
  22 native pins used and 4 spare — none of which can carry an independent
  PWM. See `PROJECT_CONTEXT.md` § "The GPIO budget problem".
- A motor that drove one way and read 0V the other cost a long debug and
  two needlessly replaced TB6612s. It was a wire on a **GND pin**. Read
  `ARCHITECTURE.md` §13 before debugging any motor channel.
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
- **Communication/command-receiving code must not directly drive
  mechanisms.** `comms/` only ever updates shared state. Subsystems go in
  `pico/subsystems/`, commands in `pico/commands/`, hardware drivers in
  `pico/hal/`; `command_based/` holds the framework base classes only and
  should not accumulate robot-specific code.
- Check `ROADMAP.md` before adding a mechanism. The drivetrain exists as
  of Phase 2; nothing else does, and no manipulator hardware is built.
- **Don't "simplify" the speed-matching layer**, even though it is
  currently a no-op. All four corners are 500 RPM now, so every scale is
  1.0 — but the first drivetrain had 330 vs 120 RPM gearboxes and a
  mecanum base whose wheels disagree curves instead of translating.
  `TB6612Motor.set()` takes a fraction of the *robot's* top speed, not
  the motor's, on purpose, and that contract is what makes an unequal
  entry in `MOTOR_FREE_RPM` self-correcting rather than a mystery.

## Repo layout

Phase 1 is built. No motor has been driven yet — there is still no
concrete motor driver.

```
docs/
  PROJECT_CONTEXT.md      # hardware, goals, constraints
  ARCHITECTURE.md          # protocol, libraries, schema, failsafe design
  SETUP.md                  # flashing, deploying, smoke test, troubleshooting
  hardware/pinout.csv        # raw pin-level source of truth
ROADMAP.md                     # status + next tasks
README.md                       # this file

pico/                    # MicroPython firmware
  main.py                # boot + 50Hz control loop + asyncio task wiring
  constants.py            # pins, ports, rates, timeouts — the only place for them
  clock.py                 # wrap-safe monotonic ms since boot
  control_state.py          # shared state object; the comms/mechanism seam
  robot_container.py         # logical action -> command bindings (none yet)
  telemetry.py                # telemetry snapshots + rate-limited logs
  secrets.example.py           # copy to secrets.py (gitignored)
  comms/                        # protocol.py, link.py, watchdog.py
  command_based/                 # framework only: command, subsystem, scheduler
  subsystems/                      # drivetrain.py
  commands/                         # drive_command.py
  hal/                               # motor.py (ABC), tb6612.py, mag3110.py

pc/                      # PySide6 driver station
  app.py                 # always-on-top window, 50Hz control tick
  protocol.py             # mirrors pico/comms/protocol.py
  requirements.txt
  network/                 # link.py (control/telemetry), discovery.py (beacon)
  input/                    # controller.py, bindings.py, bindings.json
  ui/                        # enable_toggle, connection_status, telemetry_view, log_view
```

## Where things live, when you need to change something

| To change... | Edit |
|---|---|
| a pin, rate, or timeout | `pico/constants.py` — nowhere else |
| what a pin is physically wired to | `docs/hardware/pinout.csv` |
| which button does what | `pc/input/bindings.json` — no firmware change |
| stick feel (deadband, curve, scale) | `pc/input/bindings.json` |
| what a logical action does | `pico/robot_container.py` |
| a message field | all three: both `protocol.py` files and `ARCHITECTURE.md` §8 |
| a mechanism | `pico/subsystems/` + `pico/commands/` — never `comms/` |
| motor gearing / speed matching | `constants.MOTOR_FREE_RPM`, `SPEED_MATCH_ENABLED` — rail-dependent, re-measure after a rail change |
| which rail a load runs on | `docs/hardware/pinout.csv` § POWER — wiring, not code |
| heading sign or calibration | `constants.MAG_*` |

## Conventions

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
