# Project context

A hobby mini robot inspired by FRC Reefscape, built during school break by a
student who is already familiar with FRC's command-based framework and
Driver Station conventions. This doc is the durable reference for hardware,
goals, and constraints — read it before making architecture decisions.

## Hardware

- Footprint: 4.66in x 5.33in, roughly 1kg total weight.
- Brain: Raspberry Pi Pico 2 W (RP2350).
- Drivebase: 4x DC motors, mecanum drive, via 2x TB6612FNG dual H-bridge
  drivers (one driver per side, independent left/right control).
- Sensor: MAG3110 magnetometer, I2C.
- No manipulator hardware yet (no arm/elevator/etc.) — will be added later.
  The architecture must scale to a dozen+ additional motors/mechanisms and
  support synchronized multi-mechanism trajectories (e.g. elevator + arm
  moving together) without a rewrite.
- Fully teleoperated. No autonomous logic, ever, in this project's scope.

Full pin-level detail lives in `docs/hardware/pinout.csv` (copied from the
project's pinout spreadsheet) — treat that file, not this doc, as the
source of truth for exact pin numbers. Summary:

| Signal | GPIO | Notes |
|---|---|---|
| I2C0 SDA | GP0 | MAG3110 |
| I2C0 SCL | GP1 | MAG3110 |
| MAG3110 INT | GP28 | Data-ready interrupt, unused for now |
| Right TB6612FNG — PWM A | GP2 | Phys pin 4. ⚠ slice collision, see below |
| Right TB6612FNG — in A2 | GP3 | Phys pin 5 |
| Right TB6612FNG — in A1 | GP4 | Phys pin 6 |
| Right TB6612FNG — in B1 | GP11 | |
| Right TB6612FNG — in B2 | GP12 | |
| Right TB6612FNG — PWM B | GP13 | |
| Left TB6612FNG — PWM A | GP18 | |
| Left TB6612FNG — in A1 | GP20 | |
| Left TB6612FNG — in A2 | GP19 | |
| Left TB6612FNG — in B1 | GP21 | |
| Left TB6612FNG — in B2 | GP22 | |
| Left TB6612FNG — PWM B | GP26 | Also ADC0; ADC unused here |
| Both TB6612FNG — STBY | 3V3 | Tied to VCC — no software standby |

Motor-to-driver-channel mapping:

| Motor | Driver channel |
|---|---|
| Back right | Right TB6612FNG, channel A |
| Front right | Right TB6612FNG, channel B |
| Back left | Left TB6612FNG, channel B |
| Front left | Left TB6612FNG, channel A |

**STBY (resolved 2026-08):** both TB6612 STBY pins are tied directly to
VCC, so both chips are permanently out of standby and there is no
software standby control. Consequence for firmware: `Motor.stop()` must
mean "drive IN1 and IN2 to the same level" (short brake or coast), never
"assert standby" — there is no standby line to assert.

**Right TB6612FNG PWM A (resolved 2026-08):** the physical-pin-3 entry was
a documentation error, not a wiring trick. The actual wiring is PWM A on
physical pin 4 (GP2), IN A2 on pin 5 (GP3), IN A1 on pin 6 (GP4) — the
whole block was recorded one pin off. The pinout CSV has been corrected.

### Open hardware question — PWM slice collision (blocking for Phase 2)

Correcting the above surfaced a real electrical constraint. On RP2350A
(Pico 2 W, GPIO0-29) PWM slices map as
`slice = (gpio // 2) % 8, channel = gpio % 2`, wrapping every 16 GPIOs.

**GP2 (Right PWM A) and GP18 (Left PWM A) are both slice 1, channel A.**
They share a single compare register, so back-right and front-left cannot
be given different speeds — which breaks mecanum.

One of the two must move. Recommended: Right PWM A from **GP2 to GP5**
(physical pin 7, slice 2 channel B), keeping the right driver's signals
on physical pins 4–7 and putting all four PWM pins on distinct slices.

Free GPIOs, with slice/channel: GP5 [2B], GP6 [3A], GP7 [3B], GP8 [4A],
GP9 [4B], GP10 [5A — collides with GP26], GP14 [7A], GP15 [7B],
GP16 [0A], GP17 [0B], GP27 [5B — shares slice 5 with GP26 but a different
channel, which is fine: independent duty, shared frequency].
GP23/24/25/29 are reserved by the CYW43 radio; do not use them.

Not blocking for Phase 1 (no concrete motor driver exists yet).
`constants.check_pwm_conflicts()` logs a WARN at every boot until it is
resolved.

## Power

The plan is to run the whole robot from 5V (subject to change).

- **VM (motor supply) at 5V** is fine — TB6612 accepts 2.5–13.5V, and
  VSYS on the Pico 2 W accepts 1.8–5.5V.
- **VCC (logic supply) should be 3.3V, not 5V.** The Pico's GPIOs swing
  to 3.3V. The TB6612's datasheet VIH minimum is 2.0V, so 3.3V signals
  will register even with VCC at 5V, but the margin is thinner than it
  needs to be and the conventional wiring is to match VCC to the
  controller's logic level. Tie VCC to the Pico's 3V3(OUT) (pin 36).
  This matters more than usual here because STBY is tied to VCC — that
  line's level follows whatever VCC is.
- Confirm which rail the TB6612 VCC pins are currently on before running
  motors.

## Networking

- The Pico connects to the phone's mobile hotspot as a WiFi station.
- The PC joins the same hotspot and talks to the Pico over that network.
- No fixed/static IP is assumed — the phone hotspot's DHCP server may
  reassign addresses, so the link design includes a discovery beacon
  rather than a hardcoded Pico IP (see `ARCHITECTURE.md`).

## Software goals (two-sided framework)

1. **PC side** — a driver-station-style always-on-top app: ENABLED/
   DISABLED toggle (fail-safe default DISABLED), PS5 (DualSense)
   controller input, a configurable button→action mapping layer, and a
   live telemetry/log viewer (graphs, state/enum display, booleans, raw
   scrollback). Logging streams continuously regardless of enabled state.
2. **Pico side** — MicroPython firmware, infrastructure-only for this
   pass: `Constants` as single source of truth, a motor/mechanism base
   architecture that will scale to 12+ motors and a command/subsystem
   pattern (FRC-style) for synchronized multi-mechanism movement later,
   WiFi connection with reconnect, and a watchdog that zeroes motors if
   the PC link goes stale — independent of whether the PC ever sends
   DISABLED.

## Explicit non-goals for the current pass

- No actual drivebase driving logic.
- No concrete motor-control implementation (base classes/interfaces only).
- No autonomous logic, ever.
- No mechanism/subsystem code beyond the extensible base classes.

## Working agreement

This is a planning-first project. Architecture and docs are reviewed by
the human before implementation begins. See `ROADMAP.md` for what's next
and its current status.
