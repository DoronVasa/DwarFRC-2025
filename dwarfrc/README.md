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
4. `docs/hardware/pinout.csv` — the raw pin-level source of truth. Don't
   trust pin numbers memorized from `PROJECT_CONTEXT.md`'s summary table
   if this file has been updated since.
5. `docs/SETUP.md` — only if you are actually bringing hardware up:
   flashing, deploying, running, smoke test, troubleshooting.

## What this project is, in one paragraph

A hobby mecanum-drive mini robot (Raspberry Pi Pico 2 W brain, 4 DC
motors via 2 TB6612FNG H-bridges, MAG3110 magnetometer) controlled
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
- **Don't "simplify" the speed-matching layer.** The left and right N20s
  have different gear ratios (330 vs 120 RPM), so equal duty cycles make
  the robot curve. `TB6612Motor.set()` takes a fraction of the *robot's*
  top speed, not the motor's, on purpose.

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
| which button does what | `pc/input/bindings.json` — no firmware change |
| stick feel (deadband, curve, scale) | `pc/input/bindings.json` |
| what a logical action does | `pico/robot_container.py` |
| a message field | all three: both `protocol.py` files and `ARCHITECTURE.md` §8 |
| a mechanism | `pico/subsystems/` + `pico/commands/` — never `comms/` |
| motor gearing / speed matching | `constants.MOTOR_FREE_RPM`, `SPEED_MATCH_ENABLED` |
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
