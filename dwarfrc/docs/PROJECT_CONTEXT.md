# Project context

A hobby mini robot inspired by FRC Reefscape, built during school break by a
student who is already familiar with FRC's command-based framework and
Driver Station conventions. This doc is the durable reference for hardware,
goals, and constraints — read it before making architecture decisions.

## Hardware

Rev 2026-09. **`docs/hardware/pinout.csv` is the source of truth for pin
numbers** — this section is a summary and can drift.

- Footprint: 4.66in x 5.33in, roughly 1kg.
- Brain: Raspberry Pi Pico 2 W (RP2350A). 26 usable GPIO
  (GP0-GP22, GP26-GP28); GP23/24/25/29 belong to the CYW43 radio.
- Fully teleoperated. No autonomous logic, ever.

### Mechanisms

| Mechanism | Actuation | Sensing |
|---|---|---|
| Drivetrain | 4x N20 via 2x TB6612FNG, mecanum | MAG3110 heading |
| Intake | 1x DC motor (reversible) | — |
| Straightinator | 1x DC motor (reversible), grippy wheels | — |
| Coral Cradle | passive | photoresistor (blocked = coral present) |
| Elevator | 2x TK320MG continuous-rotation servo, 2-stage rigged | mouse-wheel quadrature encoder + INA226 current for travel limits |
| Roller Gripper Arm | 1x TowerPro 9g servo (angle) + 1x DC motor (rollers) | — |

Intake and Straightinator share one TB6612; the gripper roller has its
own (channel B unused). The Straightinator forces coral of any incoming
orientation perpendicular to the intake, then feeds the cradle.

### The GPIO budget problem, and the expander

The component list needs **33 GPIO**. The Pico 2 W has **26**. That is
not a near miss and no amount of pin shuffling closes it.

Resolution: the **14 motor direction pins move to an MCP23017 I2C
expander** (address 0x20, on the existing I2C bus, so it costs zero
Pico pins). That brings native usage to **19 pins with 7 spare**.

Direction pins are the right thing to move: they are pure digital, they
change rarely (only on a reversal), and I2C latency at 400kHz is tens of
microseconds against a 20ms control tick. Speed control stays on native
PWM.

The safety property that makes this sound: **PWM=0 short-brakes a TB6612
channel regardless of its IN pins.** So `Motor.stop()`, the disabled
state and the watchdog failsafe all operate purely on Pico-native pins
and keep working even if the I2C bus fails completely.

A 74HC595 shift register (3 pins, SPI-speed, write-only) would also work
if an MCP23017 is not to hand.

### PWM slice allocation

On RP2350A, `slice = (gpio // 2) % 8, channel = gpio % 2`, so **GP n and
GP n+16 share a slice and channel** and cannot hold different duties.
Worse, **both channels of a slice share one frequency** — which is why
motors (20kHz), servos (50Hz) and the RGB LED (1kHz) are kept on
separate slices:

| Slice | Frequency | Users |
|---|---|---|
| 1, 2, 3, 4 | 20 kHz | 7 motor PWM pins |
| 5, 7 | 50 Hz | 3 servos |
| 0, 6 | 1 kHz | RGB LED |

`constants.check_pwm_conflicts()` guards the first rule at boot.

### MAG3110 interrupt pin — not wired, deliberately

Asked and answered: **skip it.** The firmware polls at 20ms and the
sensor outputs at 80Hz, so a sample is always fresh and DRDY would only
tell us something we already know. It would buy nothing and cost a pin.
(There are 7 spare pins now, so it *could* be wired — but there is still
no reason to.)

### Power

2S LiPo (7.4V nominal, 8.4V full) → ESC BEC used as a 5V supply only; no
BLDC motors are fitted.

- 5V BEC → Pico **VSYS (physical pin 39)**, never VBUS (pin 40). The
  Pico's VBUS→VSYS schottky means feeding VSYS is the documented way to
  run it with USB also connected, which is needed for serial debugging.
- 5V BEC → all four TB6612 **VM**, and all three servos.
- TB6612 **VCC** and **STBY** → Pico **3V3(OUT)**, pin 36. Not 5V.
- Battery positive → INA226 **VBUS** for pack voltage telemetry.
- N20s are 5V parts: run VM from the BEC, not 2S directly.

**Open risk — BEC current.** Seven motors and three servos on one ESC
BEC is a lot; most deliver 1.5-3A. Two TK320MG under load plus a stalled
N20 can exceed that, and a browning-out BEC takes the Pico down with it.
Measure stall current before trusting it. A separate UBEC for the servos
is the safe move.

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

## Explicit non-goals

- No autonomous logic, ever. This is permanent, not a current limitation.
- No mechanism code written speculatively ahead of the hardware existing.

## Working agreement

This is a planning-first project. Architecture and docs are reviewed by
the human before implementation begins. See `ROADMAP.md` for what's next
and its current status.
