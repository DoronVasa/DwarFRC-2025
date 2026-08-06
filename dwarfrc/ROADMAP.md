# Roadmap

## Status: Phase 1 complete (2026-08). Phase 2 blocked on one hardware fix.

`docs/ARCHITECTURE.md` was reviewed and accepted, and Phase 1 is
implemented in `pico/` and `pc/`. No motor has been driven yet — there is
still no concrete motor driver, by design.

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

## Blocking Phase 2

- [ ] **Resolve the PWM slice collision.** `GP2` (Right PWM A) and `GP18`
      (Left PWM A) are both slice 1 channel A on RP2350A and share a
      compare register, so back-right and front-left cannot hold
      different speeds. Recommended: move Right PWM A to **GP5**
      (physical pin 7, slice 2B) and update `RIGHT_DRIVER["pwm_a"]`.
      `check_pwm_conflicts()` warns at boot until then. See
      `docs/ARCHITECTURE.md` §11.
- [ ] Confirm TB6612 logic VCC is on 3V3(OUT), not the 5V rail
      (`docs/PROJECT_CONTEXT.md` § Power).
- [ ] Run the §6 smoke test against real hardware.

## Phase 2 — first real subsystem (not started)

- [ ] Drivebase subsystem: concrete `TB6612Motor` (PWM + IN1/IN2, brake
      on stop), mecanum kinematics, wire the `drive` axes from the
      control message into a real `DriveCommand` as the drivebase's
      default command.
- [ ] Per-motor inversion values in `constants.MOTOR_INVERTED` —
      currently all `False` and unverified, since nothing has spun.
- [ ] MAG3110 heading integration into telemetry (`heading_deg` is
      already present-but-null in the schema, so the plot binds already).
- [ ] Measure and fill in `WHEEL_DIAMETER_M`, `TRACK_WIDTH_M`,
      `WHEEL_BASE_M` — currently `None` placeholders.
- [ ] Battery telemetry: needs a divider wired to a free ADC pin
      (`constants.BATTERY_ADC_PIN` is `None`). VSYS/3 on GP29 is not
      usable while WiFi is up on the Pico 2 W.

## Deliberately deferred / not detailed

- Manipulator mechanisms (arm, elevator, etc.) — no hardware exists yet,
  so no subsystem design beyond the generic base classes.
- `bindings.json` action names — the file's *shape* is now fixed, but the
  set of logical actions stays empty until real mechanisms exist. The
  `demo_action` entry is a placeholder to prove the path end-to-end and
  should be deleted once real actions land.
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
