# Project context

A hobby mini robot inspired by FRC Reefscape, built during school break by a
student who is already familiar with FRC's command-based framework and
Driver Station conventions. This doc is the durable reference for hardware,
goals, and constraints — read it before making architecture decisions.

## Hardware

Rev 2026-10, **AS BUILT AND POWERED**: mechanical assembly and all
soldering are complete, and first power-up passed
(`docs/FIRST_POWERUP.md`) — rails correct, nothing shorted, and all three
I2C devices answering. **`docs/hardware/pinout.csv` is the source of truth
for pin numbers** — this section is a summary and can drift;
`harness_build_guide.csv` is the long form with rails and resistors.

- Footprint: 4.66in x 5.33in, roughly 1kg.
- Brain: Raspberry Pi Pico 2 W (RP2350A). 26 usable GPIO
  (GP0-GP22, GP26-GP28); GP23/24/25/29 belong to the CYW43 radio.
- Fully teleoperated. No autonomous logic, ever.

### Mechanisms

All of it is physically built. None of it except the drivetrain has
firmware, and the drivetrain's firmware predates the rewire.

| Mechanism | Actuation | Sensing |
|---|---|---|
| Drivetrain | 4x N20 via 2x TB6612FNG, mecanum | MAG3110 heading |
| Intake | 1x DC motor (reversible) | — |
| Straightinator | 1x DC motor (reversible), grippy wheels | — |
| Coral Cradle | passive | photoresistor on ambient light, no filter cap fitted. No LED shines on it, so a coral is detected as a sudden drop against the room's light, not a fixed threshold (`ARCHITECTURE.md` §17) |
| Elevator | 2x TK320MG continuous-rotation servo (2S-powered), facing each other (one runs mirrored), continuous-rigged | mouse-wheel quadrature encoder on the powertrain for position + INA226 current for the travel limits (homing, jam detection) |
| Roller Gripper Arm | 1x TowerPro 9g servo (angle) + 1x DC motor (rollers) | — |

Intake and Straightinator share one TB6612; the gripper roller has its
own (channel B unused). The Straightinator forces coral of any incoming
orientation perpendicular to the intake, then feeds the cradle.

### The GPIO budget problem, and the expander

The component list needs **36 GPIO** (two RGB LEDs, one pin per leg).
The Pico 2 W has **26**. That is not a near miss and no amount of pin
shuffling closes it.

Resolution: the **14 motor direction pins move to an MCP23017 I2C
expander** (address 0x20, on the existing I2C bus, so it costs zero
Pico pins). That brings native usage to **22 pins with 4 spare** — 3
since 2026-10b, when GP3 turned out to be damaged and front-right PWM
moved to GP19 (see "A damaged pin" below).

Direction pins are the right thing to move: they are pure digital, they
change rarely (only on a reversal), and I2C latency at 400kHz is tens of
microseconds against a 20ms control tick. Speed control stays on native
PWM.

The safety property that makes this sound: **with PWM at 0 a TB6612
channel cannot drive, whatever its IN pins hold** (it short-brakes, or
coasts if both are low). So `Motor.stop()`, the disabled state and the
watchdog failsafe all operate purely on Pico-native pins and keep working
even if the I2C bus fails completely. The converse rule matters as much:
a motor whose direction write fails refuses to drive, because the latch
may still hold the old direction. Implemented as of 2026-10 —
`ARCHITECTURE.md` §15.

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
| 1, 2, 3 | 20 kHz | 6 motor PWM pins |
| 4 | 20 kHz | gripper roller PWM (4A) + LED 1 blue (4B) |
| 5, 7 | 50 Hz | 3 servos |
| 0, 6 | 1 kHz | the other 5 RGB legs |

`constants.check_pwm_conflicts()` guards both rules at boot, for every
PWM output in the map (the red pair is the one listed exception), and
`constants.check_pin_claims()` catches a GPIO or expander bit claimed
twice.

### Status LEDs — common anode, active low

Two RGB LEDs (identical colour on both, one Pico pin per leg) plus the
RSL. Confirmed on the bench: the RGB LEDs light only with the supply
positive on the common leg, so both commons go to **3V3**, not ground,
and a leg turns on when its GPIO goes **low**.

Three firmware consequences, all easy to get wrong once:

- Invert every duty — write `65535 - duty`.
- `duty_u16(0)` holds the pin low, which is **full brightness**. An
  uninitialised PWM or a brightness variable defaulting to 0 blasts both
  LEDs on. Drive all six LED pins high early in boot.
- **The RSL is active *high*** — it is a discrete LED wired anode to
  GPIO. So the RGB legs and the RSL have opposite polarity in the same
  subsystem.

The commons stay on 3V3 rather than 5V even though 5V would give green
and blue the headroom they lack: a pin driven high would sit only 1.7V
below a 5V anode (close enough to red's 2.0V to glow faintly instead of
going off), and with the Pico unpowered its high-impedance pins would let
5V back-feed through the LEDs into the pads and the 3V3 rail.

Two consequences of how tight this is, both load-bearing:

- **LED 1's blue leg runs at 20 kHz**, not 1 kHz, because slice 4's
  frequency is already set by the gripper roller. Brightness depends on
  duty, not frequency, so this is invisible — but it is why that one leg
  cannot move to the 1 kHz group.
- **The two LEDs' red legs share one compare register** (GP12 and GP28
  are both slice 6 channel A). They output the same duty in hardware,
  which is exactly what is wanted here — identical colour, current split
  across two pads — but it means red can *never* differ between the two
  LEDs. Green and blue are independent channels and firmware writes them
  twice with the same value.

Of the three spare pins, **none can carry an independent PWM**: GP11 and
GP27 sit on the 50 Hz servo slice, and GP21 shares a compare register
with back-right. They are digital-or-ADC only. If a future mechanism
needs real PWM, the expander or a PCA9685 is the answer, not a spare pin.

### A damaged pin: GP3

**GP3 on this Pico drives high but cannot drive low** (found 2026-10b):
told to output low it sits near 2.5V, so as a PWM output it reads as
"always on" to the TB6612 whatever the duty. It is unconnected, listed in
`constants.DAMAGED_GPIO`, and the boot guard refuses any use of it.

Front-right PWM moved to **GP19 (pin 25)**, which is the *same slice and
channel* as GP3 (1B) — the one move that changes nothing else in the PWM
plan. That displaced the elevator encoder's B input, a plain digital
input, to the former spare **GP20 (pin 26)**. Never configure GP3 as PWM:
it would share 1B's compare register with front right. Diagnosis and
lessons are in `ARCHITECTURE.md` §16.

### MAG3110 interrupt pin — not wired, deliberately

Asked and answered: **skip it.** The firmware polls at 20ms and the
sensor outputs at 80Hz, so a sample is always fresh and DRDY would only
tell us something we already know. It would buy nothing and cost a pin.
(There are 3 spare pins, so it *could* be wired — but there is still no
reason to.)

### Power

**Two rails, revised 2026-09b.** The pack feeds the high-current loads
directly; the ESC BEC's 5V is for the Pico and the small stuff. (The ESC
is used as a BEC only — no BLDC motors are fitted.)

| Load | Rail |
|---|---|
| LEFT + RIGHT TB6612 **VM** (drivetrain) | **2S direct** |
| Elevator servos, 2x TK320MG | **2S direct, through the INA226 shunt** |
| INA226 VBUS (pack voltage telemetry) | **2S direct** |
| Pico **VSYS**, physical pin 39 | 5V BEC |
| MECH + GRIPPER TB6612 **VM** | 5V BEC |
| Arm angle servo, TowerPro 9g | 5V BEC |
| TB6612 **VCC** + **STBY**, all four drivers | Pico 3V3(OUT), pin 36 |
| MCP23017 / MAG3110 / INA226 VDD | 3V3 |

Both splits are per-device: **VM is per driver** (two drivers on the pack,
two on the BEC) and **V+ is per servo** (two on the pack, one on the BEC).
`docs/hardware/harness_build_guide.csv` lists them individually, along with
the ground rule and the bulk-capacitance note. This is wired as described;
the rail checks in `docs/FIRST_POWERUP.md` confirm it with a meter before
the battery ever goes on.

- 5V into **VSYS (pin 39)**, never VBUS (pin 40). The Pico's VBUS→VSYS
  schottky means feeding VSYS is the documented way to run it with USB
  also connected, which is needed for serial debugging. The pack must
  never reach VSYS — it is a 1.8–5.5V input.
- **The drivetrain is deliberately overvolted.** The N20s are 6V motors
  on a rail that reaches 8.4V, roughly 1.4x. The extra speed is wanted
  and bench testing says the motors survive it. The costs are real and
  accepted: free speed and stall current both up ~1.4x, faster brush
  wear, and more heat in the two drivetrain TB6612s (1.2A continuous,
  3.2A peak per channel, thermal shutdown the only protection — don't
  hold a wheel stalled against a wall). `MOTOR_FREE_RPM` and
  `MOTOR_MIN_DUTY` are properties of the motor *on its rail*; anything
  measured at 5V does not carry over. Speed matching is unaffected —
  it works on ratios, and one shared rail scales all four equally.
- **The elevator servos are 2S parts, so the BEC buys nothing.** Running
  them from the pack also keeps the single largest stall load off the
  Pico's rail. The arm's 9g servo is a 4.8–6V part and stays on the BEC —
  2S would destroy it.
- **The INA226 shunt sits in the elevator servos' feed, and only there.**
  See below — it is the one part of the power layout that exists for a
  firmware reason rather than an electrical one.
- **Bulk capacitance at the drivetrain drivers' VM pins** (100–470µF
  electrolytic plus 0.1µF ceramic). Four motors now switch on the pack,
  which is also the BEC's input.
- **All grounds common**, back to a Pico GND pin. This stops being a
  formality once VM and VCC sit at different voltages — the IN/PWM
  signals are referenced to it.

**Residual risk — BEC current.** Much improved: the BEC now feeds the
Pico, three mechanism motors and one 9g servo, which most 1.5-3A BECs
handle. Still measure stall current before trusting it, because a
browning-out BEC takes the Pico down with it and the intake or
straightinator can still stall.

**New risk — pack noise.** The drivetrain's switching current is now on
the pack rail, which is also the BEC's input. Hence the bulk caps at the
drivetrain drivers' VM pins.

### What the INA226 measures, and what it deliberately does not

One chip, two independent measurements, wired to two different places:

| INA226 input | Wired to | Reads |
|---|---|---|
| Shunt (IN+ / IN−) | in series with the **2S feed to the elevator servos**, high side | elevator servo current, **and nothing else** |
| VBUS | **battery positive, direct** | pack voltage |

The drivetrain, the mechanism motors, the arm servo and the Pico are all
outside the shunt path by design. That isolation is the whole point: the
elevator's travel limits are current-sensed, and a shunt carrying the
drivetrain as well could not tell a stalled elevator servo from a hard
turn — four accelerating N20s are the louder load by a wide margin, so
every aggressive drive would read as an end stop. Keeping the shunt on
the servo feed alone means a current threshold in firmware means exactly
one thing.

Two consequences worth knowing before wiring:

- **The chip's POWER register is meaningless here** and should be ignored.
  It multiplies bus voltage by shunt current, and those are two different
  nodes in this layout. Read bus voltage and shunt current separately.
  This is a deliberate trade — one chip covering both jobs is worth
  losing a register the project has no use for.
- **The shunt resistor on a stock breakout is the wrong value.** The
  INA226's full-scale differential is ±81.92mV, so the common 0.1Ω
  "R100" module saturates at 0.82A — below the stall current the travel
  limits need to see. Fit **0.01Ω** (8.2A full scale, 0.25mA/LSB) or
  0.02Ω (4.1A, 0.125mA/LSB), and set the firmware's calibration register
  to match. Common-mode limit is 36V, so 2S is well inside spec.
  *Update 2026-10:* the human's Arduino bench sketch ran on the stock
  0.1Ω module with its thresholds (0.7A) under the clip, which works for
  *detecting* contact - a stall just reads as a pinned 0.82A. The
  firmware computes current from the shunt voltage and
  `constants.INA226_SHUNT_OHMS` (no calibration register involved), flags
  a pinned reading, and warns at boot about a threshold the shunt cannot
  reach. Which resistor is fitted on the robot is still to be read off
  the board (`docs/SETUP.md` §6d).

## Networking

- **Since 2026-10 the Pico makes its own WiFi network ("DwarFRC") and the
  PC joins it** - one hop through the air, no phone in between, decided by
  the human during the input-lag work (`ARCHITECTURE.md` §25). The Pico is
  always 192.168.4.1 on it; the PC gets an address from the Pico.
- The original setup is still one setting away (`constants.WIFI_MODE =
  "sta"`): the Pico joins the phone's mobile hotspot as a WiFi station
  and the PC joins the same hotspot.
- No fixed/static IP is assumed by the driver station either way — a
  hotspot's DHCP server may reassign addresses, so the link design
  includes a discovery beacon rather than a hardcoded Pico IP (see
  `ARCHITECTURE.md`).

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

## Toolchain

- **Pico side: [Thonny](https://thonny.org)**, for everything — editing,
  uploading, the REPL and flashing MicroPython. There is no command-line
  deploy path for this project; `docs/SETUP.md` §1 and §8 are written as
  Thonny actions and instructions for this robot should be too.
- **PC side: a normal Python environment** running `pc/app.py` (PySide6 +
  pygame). Unaffected by Thonny holding the Pico's serial port, since the
  two sides talk over WiFi.
- **Host-side tests** in `tools/` run under CPython on the PC, not on the
  Pico — `mp_stubs.py` shims the MicroPython modules.

## Working agreement

This is a planning-first project. Architecture and docs are reviewed by
the human before implementation begins. See `ROADMAP.md` for what's next
and its current status.
