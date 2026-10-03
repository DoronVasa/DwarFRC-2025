# First power-up

Mechanical and electrical are done. Nothing has been powered on yet.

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

- [ ] **No short between the rails.** Probe 2S+ to GND, 5V to GND, 3V3 to
      GND. All three should read high resistance (not a beep, not a few
      ohms). A dead short here is the one thing that can vent a LiPo.
- [ ] **The rails are not shorted *to each other*.** 2S+ to 5V, 5V to
      3V3, 2S+ to 3V3. All should be open. This catches a solder bridge
      between adjacent power pins.
- [ ] **Pin 39 vs pin 40.** Confirm the BEC's 5V lands on **VSYS (39)**,
      not VBUS (40). Count the pins on the board.
- [ ] **Nothing on a GND pin that shouldn't be.** Physical pins
      3, 8, 13, 18, 23, 28, 33, 38 are ground. Trace each wire that
      *isn't* a ground return and confirm it lands on a real GPIO. This
      is the bug from `ARCHITECTURE.md` §13 that cost two TB6612s.

If all four pass, you cannot destroy the robot by applying power. The
rest is just whether it works.

## Part 2 — rails, with power but no Pico

Connect the battery. Pico still **unplugged and not connected to the 5V
rail** if you can easily isolate it; if not, skip to Part 3 and accept a
slightly higher pucker factor.

- [ ] **5V rail reads 4.8–5.2V.**
- [ ] **2S rail reads 7.4–8.4V**, at LEFT and RIGHT TB6612 VM.
- [ ] **Elevator servo V+ reads pack voltage**, and **arm servo V+ reads
      ~5V**. These two are the easiest pair to swap, and 2S on the 9g
      servo kills it.

Disconnect the battery again.

## Part 3 — first boot, USB only

USB plugged in, **battery disconnected**. The Pico runs from USB, and
nothing that moves has power.

- [ ] **It boots.** Serial shows the banner and no PWM conflict warnings.
- [ ] **3V3 reads 3.3V**, and TB6612 VCC/STBY reads 3.3V on all four
      drivers.
- [ ] **`i2c.scan()` returns `[14, 32, 64]`** — that's 0x0E (MAG3110),
      0x20 (MCP23017), 0x40 (INA226). All three, or stop and fix it
      first; nothing downstream works without the expander.

```python
from machine import I2C, Pin
print(I2C(0, sda=Pin(0), scl=Pin(1), freq=400000).scan())
```

- [ ] **Keep a hand near the USB cable** the first time you apply battery
      power in Part 4. Unplugging it is your off switch.

## Part 4 — battery on, wheels off the ground

**Robot on blocks, wheels clear.** The firmware still matches the old
harness (`constants.py` has not been updated yet), so expect wrong
behaviour — that's software, not smoke.

- [ ] **Battery on. Count to five.** Nothing hot, nothing smells, no
      LED blazing at full brightness, no clicking servo. If anything on
      that list happens, pull the battery — don't investigate it live.
- [ ] **Touch each TB6612** after a minute idle. Warm is fine. Too hot to
      hold means a channel is shorted or a motor is stalled.
- [ ] **It stays DISABLED.** Nothing should move on its own. If a motor
      twitches or runs at boot, pull the battery: that's a direction pin
      floating or a PWM pin initialised wrong.

That's it. You have not broken anything, and from here on every problem
is a software problem.

---

## Things that will look broken and aren't

Worth reading before you start, so none of these spook you:

- **Both RGB LEDs blaze on at boot.** Expected until the firmware is
  updated. They're common anode / active low, so an uninitialised PWM
  sits at duty 0 = pin low = full brightness. Harmless.
- **The RSL behaves backwards relative to the RGBs.** Also expected —
  the RSL is active high and the RGB legs are active low.
- **Wheels spin the wrong way, or the wrong wheel responds.**
  `constants.py` is still the old harness. Every motor pin moved and the
  direction pins are on the expander now. Nothing is miswired; the
  firmware just hasn't been told.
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

`ROADMAP.md` Phase 3 is the software work, in dependency order: rebuild
`constants.py` from `pinout.csv`, then the MCP23017 direction-bit
abstraction, then everything else. `SETUP.md` §6b is the drivetrain
bring-up once the firmware matches the harness.
