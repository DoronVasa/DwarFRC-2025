# First power-up

## ✅ PASSED — 2026-10. Parts 1, 3 and 4 all clean.

The robot has been powered on. Nothing smoked, nothing got hot, the I2C bus
answered on all three addresses, and it stayed DISABLED. **Part 2 was
effectively covered by the rail debugging below rather than run as written.**

What this confirms, and it is a lot: the 3V3 and 5V rails are correct, the
MCP23017 (0x20), MAG3110 (0x0E) and INA226 (0x40) are all alive and
addressable, nothing is shorted, and the Pico survives the harness. Every
remaining problem on this robot is a software problem.

The list below is kept for the next rebuild, repair, or anyone wiring a
second one. **Read "What this cost us the first time" at the bottom before
using the resistance checks — the original wording of them was misleading
and burned an afternoon.**

---

Being nervous here is the correct instinct, so this list is deliberately
short: it covers the mistakes that actually destroy something, and skips
the ones that just mean "it doesn't work yet". Fifteen minutes with a
multimeter, then you get to turn it on.

**The one thing worth internalising:** every step below is *meter only*,
no power. A mistake found with a meter costs nothing. The same mistake
found by applying power costs a Pico, or a servo, or an afternoon.

---

## Part 1 — four measurements that prevent dead parts

Battery **disconnected**, Pico **unplugged from USB**, meter in
continuity/resistance mode.

- [x] **No short between the rails.** Probe 2S+ to GND, 5V to GND, 3V3 to
      GND. **Do not expect "open" — see the trap below.** You want *no
      dead short*: a few ohms, symmetric in both probe directions, is the
      fault. Tens to hundreds of ohms, asymmetric, is normal.
      *Measured 2026-10: Pico 3V3→GND ≈ 40Ω, robot 3V3 net ≈ 300Ω one way
      and 1110Ω the other. Both fine.*

      > **THE TRAP.** Assembled electronics are full of semiconductors, and
      > a multimeter's resistance mode biases them into conduction. A
      > reading of tens of ohms on a 3V3 rail is normal and means nothing
      > on its own. Two cheap ways to tell a real short from silicon:
      >
      > 1. **Reverse the probes.** A solder bridge reads the same both
      >    ways. Silicon does not.
      > 2. **Check Ohm's law.** Lab supply across the rail at 0.5V, then
      >    1.0V, current-limited to 50mA. A real resistor doubles its
      >    current when you double the volts. *Measured 2026-10: 0.6mA at
      >    0.5V, 17mA at 1.0V — 28x for a 2x change, decisively not a
      >    resistor.*
- [x] **The rails are not shorted *to each other*.** 2S+ to 5V, 5V to
      3V3, 2S+ to 3V3. Same standard: a few symmetric ohms is a bridge.
      This catches a solder bridge between adjacent power pins.
- [x] **Pin 39 vs pin 40.** Confirm the BEC's 5V lands on **VSYS (39)**,
      not VBUS (40). Count the pins on the board.
- [x] **Nothing on a GND pin that shouldn't be.** Physical pins
      3, 8, 13, 18, 23, 28, 33, 38 are ground. Trace each wire that
      *isn't* a ground return and confirm it lands on a real GPIO. This
      is the bug from `ARCHITECTURE.md` §13 that cost two TB6612s.

If all four pass, you cannot destroy the robot by applying power. The
rest is just whether it works.

## Part 2 — rails, with power but no Pico  *(not run as written, 2026-10)*

Connect the battery. Pico still **unplugged and not connected to the 5V
rail** if you can easily isolate it; if not, skip to Part 3 and accept a
slightly higher pucker factor.

- [ ] **5V rail reads 4.8–5.2V.**
- [ ] **2S rail reads 7.4–8.4V**, at LEFT and RIGHT TB6612 VM.
- [ ] **Elevator servo V+ reads pack voltage**, and **arm servo V+ reads
      ~5V**. These two are the easiest pair to swap, and 2S on the 9g
      servo kills it.

Disconnect the battery again.

## Part 3 — first boot, USB only  ✅ *passed 2026-10*

USB plugged in, **battery disconnected**. The Pico runs from USB, and
nothing that moves has power. All of this happens in **Thonny** (see
`SETUP.md` §1).

- [x] **It boots.** The Thonny **Shell** shows the banner and no PWM
      conflict warnings. If Thonny attached while `main.py` was running it
      will have interrupted it — press **Ctrl-D** in the Shell to soft
      reboot and watch it start cleanly.
- [x] **3V3 reads 3.3V**, and TB6612 VCC/STBY reads 3.3V on all four
      drivers.
- [x] **`i2c.scan()` returns `[14, 32, 64]`** — that's 0x0E (MAG3110),
      0x20 (MCP23017), 0x40 (INA226). All three, or stop and fix it
      first; nothing downstream works without the expander.

In the Thonny Shell:

```python
from machine import I2C, Pin
print(I2C(0, sda=Pin(0), scl=Pin(1), freq=400000).scan())
```

- [x] **Keep a hand near the USB cable** the first time you apply battery
      power in Part 4. Unplugging it is your off switch — and the only real
      one, since Thonny's Stop button halts Python without stopping PWM.

## Part 4 — battery on, wheels off the ground  ✅ *passed 2026-10*

**Robot on blocks, wheels clear.** When this was run the firmware still
matched the old harness (`constants.py` was updated afterwards, 2026-10),
so wrong behaviour was expected — that's software, not smoke.

- [x] **Battery on. Count to five.** Nothing hot, nothing smells, no
      LED blazing at full brightness, no clicking servo. If anything on
      that list happens, pull the battery — don't investigate it live.
- [x] **Touch each TB6612** after a minute idle. Warm is fine. Too hot to
      hold means a channel is shorted or a motor is stalled.
- [x] **It stays DISABLED.** Nothing should move on its own. If a motor
      twitches or runs at boot, pull the battery: that's a direction pin
      floating or a PWM pin initialised wrong.

That's it. You have not broken anything, and from here on every problem
is a software problem.

### Baselines worth recording when you repeat this

Not yet captured — worth grabbing next time the robot is powered, because
every future "something feels wrong" gets compared against them:

- [ ] Total current at the 5V input, idle and DISABLED.
- [ ] 3V3 holding 3.3V with every robot load connected.
- [ ] Each TB6612's case temperature after a minute idle.

For reference from the 2026-10 bring-up: a Pico 2 W alone, radio awake with
`WIFI_POWER_SAVE = False`, drew about **90mA at the 5V input**. Higher than
the ~25mA you might assume when budgeting the BEC.

---

## Things that will look broken and aren't

Worth reading before you start, so none of these spook you:

- **Both RGB LEDs blaze on at boot.** Expected until the firmware is
  updated. They're common anode / active low, so an uninitialised PWM
  sits at duty 0 = pin low = full brightness. Harmless.
- **The RSL behaves backwards relative to the RGBs.** Also expected —
  the RSL is active high and the RGB legs are active low.
- **Wheels spin the wrong way, or the wrong wheel responds.** If you are
  running firmware from before 2026-10, `constants.py` is the old harness
  and this is expected. With current firmware the pin map matches, but
  `MOTOR_INVERTED` has not been re-verified on the new harness yet — a
  wheel spinning backwards is a `SETUP.md` §6b step 1 job, not a wiring
  fault.
- **The coral reading jitters when motors run.** No filter cap was
  fitted. See the LDR note in `harness_build_guide.csv` — software
  median first, cap second.
- **Heading is wildly wrong.** Hard-iron calibration hasn't been run on
  the assembled robot. It's a bring-up step, not a fault.

## If something does go wrong

- **Pull the battery first, diagnose second.** Nothing here is worth
  debugging while energised.
- **A motor drives one way and reads 0V the other** → read
  `ARCHITECTURE.md` §13 before replacing anything. 0V across a motor is a
  *state* (coast or brake), not an absence of one, and last time it was a
  wire on a GND pin, not a dead chip.
- **Something is hot** → that channel's two outputs are shorted together
  or to a rail. Meter it cold.
- **The I2C scan is missing a device** → check that device's VDD and GND
  first, then its address pins. A missing 0x20 means no direction control
  at all.

## Then what

`ROADMAP.md` Phase 3 is the software work, in dependency order. Its first
two items — `constants.py` from `pinout.csv`, and the MCP23017
direction-bit abstraction — are done, so `SETUP.md` §6b, the drivetrain
bring-up, is next on the robot.

---

## What this cost us the first time

Recorded because the mistake was in *this document*, and the next person
deserves not to repeat it.

The original wording of Part 1 said the rails "should read high resistance
(not a beep, not a few ohms)". On a fully assembled board that is wrong.
Four TB6612s, the MCP23017, MAG3110, INA226, two LED commons and the Pico's
own regulator all sit on the 3V3 net, and every one of them presents
semiconductor paths that a multimeter's resistance mode biases into
conduction. The rail read ~40Ω, the continuity beeper sounded, and that
looked exactly like a solder bridge.

It wasn't. Chasing it meant de-soldering the 3V3 line, an evening of
measurements, and a genuine scare about a dead Pico. What finally settled it
in three minutes was Ohm's law: **0.6mA at 0.5V but 17mA at 1.0V** — 28x the
current for 2x the voltage. A resistor cannot do that; only a semiconductor
junction can. The apparent "resistance" of that path varied from 833Ω to
59Ω depending purely on the test voltage, which is why the number was
meaningless from the start.

Lessons, in order of usefulness:

1. **Resistance readings on assembled electronics are nearly worthless.**
   Reach for linearity or for current-under-power instead.
2. **Reverse the probes before anything else.** Thirty seconds, and
   asymmetry alone rules out a solder bridge.
3. **A current-limited supply is the right instrument**, and the limit must
   be set above the real load. A 200mA limit on a Pico whose radio pulls
   ~200mA during association creates a brownout-retry loop that looks
   identical to a short.
4. **Rule out the firmware before suspecting the hardware.** Holding BOOTSEL
   at power-on keeps `main.py` and the radio out of the measurement.
5. **Don't reach for the iron until a measurement has actually distinguished
   two hypotheses.** De-soldering was the expensive hypothesis, tested first.
