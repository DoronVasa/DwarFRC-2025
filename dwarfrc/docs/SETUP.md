# Setup

Start-to-finish for a machine and a Pico that have never run this before.
Order matters: the robot side is brought up first and verified over USB
serial, so that when the PC side fails you know it is the PC side.

**If the robot has never been powered on, stop and read
`docs/FIRST_POWERUP.md` first.** This file assumes power has been applied
safely at least once. Motors move from §6b onward.

---

## 0. Before anything — the wiring check

The harness is built to `docs/hardware/pinout.csv` rev 2026-10 and every
PWM pin was verified on a distinct slice before soldering, so the boot log
should be free of PWM warnings. If one appears, `constants.py` and the
physical wiring have diverged — and right now they *have*, deliberately:
the firmware still holds the pre-rewire pins until Phase 3 lands.

### Rail check — meter in hand, before the first power-on

(The fuller version of this, plus the short-circuit checks that come
before it, is `docs/FIRST_POWERUP.md`. This table is the summary.)

The robot runs on **two rails**, and which one a device gets is decided
per device. Getting it backwards destroys something. Pack connected, Pico
**unplugged from USB**:

| Point | Expect | If it's wrong |
|---|---|---|
| LEFT and RIGHT TB6612 VM | pack, 7.4–8.4V | drivetrain drivers belong on 2S |
| MECH and GRIPPER TB6612 VM | ~5V | those motors are not overvolted |
| Elevator servo V+ (both) | pack, 7.4–8.4V | — |
| Arm servo V+ | ~5V | **stop** — 2S destroys a 9g servo |
| Pico VSYS, pin 39 | ~5V from the BEC | **stop** — VSYS is 1.8–5.5V; the pack kills the Pico |
| TB6612 VCC / STBY, all four | 3.3V | re-land on 3V3(OUT), pin 36 |

Then confirm grounds are common back to a Pico GND pin — pack minus, BEC
minus, all four drivers, all three servos. With VM and VCC now at
different voltages this is not a formality; the IN/PWM signals are
referenced to it. (And re-read the GND warning at the bottom of the CSV
before landing any IN wire.)

Only then plug in USB.

**Motors will move from here on.** Everything in Phase 1 was safe by
construction because no motor driver existed. That is no longer true.
Put the robot on blocks with the wheels clear of the bench before the
first enable.

---

## 1. Flash MicroPython on the Pico 2 W

The Pico 2 W needs a **RP2350** build. An RP2040 Pico W build will not
boot on it.

1. Download the latest Pico 2 W firmware `.uf2` from
   <https://micropython.org/download/RPI_PICO2_W/>. Version 1.24 or
   newer — earlier builds predate solid RP2350 support.
2. Hold **BOOTSEL**, plug the USB cable in, release. A drive named
   `RP2350` appears.
3. Drag the `.uf2` onto it. The board reboots on its own.

Verify:

```bash
pip install mpremote
mpremote connect list          # find the port: COMx on Windows, /dev/ttyACM0 on Linux
mpremote connect COM5 exec "import sys; print(sys.implementation)"
```

You want to see `MicroPython` and a version ≥ 1.24. If `mpremote` cannot
see the port on Windows, the board is probably still in BOOTSEL mode —
unplug and replug without holding the button.

---

## 2. Configure WiFi credentials

`pico/constants.py` imports credentials from `secrets.py`, which is
gitignored so they never end up in the repo.

```bash
cd pico
cp secrets.example.py secrets.py
# edit secrets.py: WIFI_SSID and WIFI_PASSWORD
```

Two things about phone hotspots specifically:

- Use a **2.4GHz** hotspot. The CYW43 radio on the Pico 2 W is 2.4GHz
  only. On most Android phones this is a hotspot setting; on iPhone,
  turn on "Maximize Compatibility".
- The SSID and password are case-sensitive and a trailing space pasted
  into the string will fail with no useful error.

---

## 3. Copy the firmware to the Pico

`main.py` runs automatically at boot, so copying it is the deployment
step — there is no separate "install".

```bash
# from the repo root
mpremote connect COM5 fs cp -r pico/. :
```

If your `mpremote` is older and rejects `-r`, create the directories and
copy explicitly:

```bash
mpremote connect COM5 fs mkdir :comms
mpremote connect COM5 fs mkdir :command_based
mpremote connect COM5 fs mkdir :hal
mpremote connect COM5 fs cp pico/*.py :
mpremote connect COM5 fs cp pico/comms/*.py :comms/
mpremote connect COM5 fs cp pico/command_based/*.py :command_based/
mpremote connect COM5 fs cp pico/hal/*.py :hal/
```

Check what landed:

```bash
mpremote connect COM5 fs ls
mpremote connect COM5 fs ls :comms
```

### Watch it boot

```bash
mpremote connect COM5 repl
```

Press **Ctrl-D** to soft-reboot. Expected output, roughly:

```
[       0] INFO  boot: dwarfrc-pico proto=1
[       1] WARN  PWM slice 1A claimed by both right.pwm_a (GP2) and left.pwm_a (GP18) - duty cycles are locked together
[       2] INFO  hw wdt armed 1500ms
[       5] INFO  wifi connecting to your-hotspot
[    2140] INFO  wifi up ip=192.168.43.112 bcast=192.168.43.255
[    2141] WARN  link stale (250ms) - failsafe, motors zeroed
```

That last line is correct and expected: the PC is not running yet, so the
link is stale, so the failsafe is holding outputs at zero. **Write down
the IP** — you may need it for the manual override in step 6.

A note on the REPL: the hardware watchdog is armed at boot with a 1500ms
timeout and cannot be disabled once started on RP2. If you drop to the
REPL and stop the main loop, the board will reset itself after ~1.5s.
That is the watchdog doing its job. To poke around interactively, set
`HW_WDT_ENABLED = False` in `constants.py`, re-copy, and remember to set
it back.

---

## 4. Set up the PC driver station

Python 3.10 or newer.

```bash
python -m venv .venv
# Windows:
.venv\Scripts\activate
# macOS/Linux:
source .venv/bin/activate

pip install -r pc/requirements.txt
```

Plug in the DualSense — USB is fine and is one less variable than
Bluetooth for a first run. Verify Python can see it:

```bash
python -c "import pygame; pygame.init(); pygame.joystick.init(); print(pygame.joystick.get_count(), [pygame.joystick.Joystick(i).get_name() for i in range(pygame.joystick.get_count())])"
```

You want a count of at least 1. If it is 0, the controller is not
reaching SDL and no amount of app-side configuration will fix it.

---

## 5. Join the same network and run

Put the PC on the same phone hotspot as the Pico, then:

```bash
cd pc
python app.py
```

The window opens always-on-top, dark, and **DISABLED**. It will stay
DISABLED and refuse to arm until it has both a telemetry link and a
detected controller — the toggle tells you which is missing.

**Windows Firewall will prompt on first run.** Allow Python on **Private
networks**. If you miss the prompt, no telemetry ever arrives, because
inbound UDP on 5801 and 5802 is being dropped. To fix it after the fact:

```powershell
# run as Administrator
New-NetFirewallRule -DisplayName "DwarFRC DS" -Direction Inbound -Protocol UDP -LocalPort 5801,5802 -Action Allow -Profile Private
```

---

## 6. Smoke test

This is the Phase 1 acceptance test. Work down it in order; each step
exercises one layer.

| # | Do this | Expect |
|---|---|---|
| 1 | Launch `app.py` with the Pico powered | Discovery shows a green "beacon Nms ago"; Pico address populates |
| 2 | Watch the Connection panel | Telemetry "receiving"; last packet under ~150ms |
| 3 | Watch the Log panel | Pico's boot lines appear, including the PWM WARN |
| 4 | Watch the State grid | `enabled` FALSE, `failsafe` FALSE, `link_ok` TRUE, `loop_hz` ≈ 50 |
| 5 | Check the plots | Loop rate scrolls steadily near 50Hz. Battery and heading are empty — no hardware yet, this is correct |
| 6 | Click DISABLED to enable | Button turns green; `enabled` goes TRUE in telemetry within ~100ms |
| 7 | Move the left stick | `drive` values in the State grid track the stick. `outputs` stays all-zero — no motors exist |
| 8 | Press ✕ | `actions_held` shows `demo_action`; `actions_unbound` counts it, since the Pico deliberately binds nothing yet |
| 9 | Press **Space** | Instantly DISABLED; `drive` snaps to zero |
| 10 | Enable, then unplug the controller | Auto-DISABLES, reason shown under the button |
| 11 | Enable, then power-cycle the Pico | PC auto-DISABLES on link loss, then rediscovers and reconnects on its own. Robot comes back DISABLED |
| 12 | Enable, then kill `app.py` | On the Pico's serial: `link stale (250ms) - failsafe, motors zeroed` within ~250ms |

Step 12 is the important one. It is the whole safety argument: the robot
protects itself when the PC vanishes, without the PC having gotten a
chance to say anything.

---

## 6b. Drivetrain bring-up

Do this once, in order, with the robot **on blocks**. Each step sets a
constant that the next step depends on.

### 1. Wheel direction and assignment

Enable with the sticks centred, then push the left stick fully forward
and watch each wheel individually.

- Any wheel spinning **backward** → flip its entry in
  `constants.MOTOR_INVERTED`.
- Any wheel responding to the **wrong corner** → the driver channel
  mapping is off; check `constants.MOTORS` against the CSV.

Confirm with a strafe: stick fully **left** should give front-left and
back-right spinning backward, front-right and back-left forward. If
forward works but strafe does not, the roller orientation is wrong — the
top rollers should form an **X** when viewed from above, not a diamond.

### 2. Heading sign

Watch `heading_deg` in the telemetry grid and rotate the robot
**counter-clockwise** by hand. It must go **up**. If it goes down, flip
`MAG_HEADING_SIGN` in `constants.py`.

### 3. Hard-iron calibration

Hold **Create** (the small button to the LEFT of the touchpad — the DS4 called it Share; the DualSense does not label it at all) and rotate the robot slowly through at least two full
turns, then release. The log prints `MAG_HARD_IRON` and `MAG_SOFT_IRON`
values — paste both into `constants.py` and redeploy.

If it reports "calibration discarded", the robot did not turn far enough
for the field vector to sweep a full circle. Turn further, more slowly.

Do this **on the floor where you will actually drive**, not on a steel
workbench, and re-run it if you move the magnetometer or add metal to the
chassis.

### 4. Field-oriented check

Point the robot away from you, press **Options** (the small button to the RIGHT of the touchpad) to set forward, then
rotate the robot 90° by hand and push the stick forward. It should still
drive away from you, not sideways. If it drives the wrong way round, the
heading sign from step 2 is still inverted.

Press **Triangle** to toggle field-oriented off if you ever want plain
robot-oriented driving; the telemetry grid shows which frame is live.

### 5. Stiction floor (last, and worth the trouble)

Every N20 has a duty below which it will not start under load, and below
it small stick inputs produce nothing at all. (This mattered doubly on
the old mismatched drivetrain, where speed matching capped the left
wheels near 36% duty. All four motors are 500 RPM now, so the whole range
is available — but the floor is still there.)

For each motor: command progressively larger values and note the duty at
which it *just* starts turning under the robot's own weight. Put that
number in `constants.MOTOR_MIN_DUTY`. Typical N20 values are 0.10-0.25;
expect the low end of that now the drivetrain is on 2S, since the motor
sees more volts at the same duty. Set it slightly **below** what you
measured — too high makes the robot lurch off centre instead of easing
away.

Both this and `MOTOR_FREE_RPM` are properties of the motor **on its
rail**, so redo them after any rail change — values from the old 5V
wiring do not carry over. While you are here, put a finger on the LEFT
and RIGHT TB6612s after a hard run: stall current scales with the rail
and their thermal shutdown is the only protection they have.

### What "working" looks like

Stick forward → the robot tracks straight, no curve. If it curves toward
the right, the speed match is not doing its job: check that
`MOTOR_FREE_RPM` matches the motors actually installed — all four are
500 RPM now, so every duty should read the same for a straight-ahead
stick. A curve with equal `MOTOR_FREE_RPM` entries is mechanical or an
inversion, not speed matching.

---

## 7. Troubleshooting

**No beacon, but the Pico's serial shows WiFi up.**
Most likely your hotspot drops broadcast traffic between clients (Android
hotspots and anything with AP client isolation commonly do). Type the
Pico's IP from step 3 into the manual override field in the Connection
panel and press Apply. Everything else works normally — discovery is a
convenience, not a dependency.

**Beacon arrives but no telemetry.**
The Pico learns where to send telemetry from the source address of your
control frames, so this usually means your control frames are not
arriving. Check the firewall (step 5), and confirm the PC is on the
hotspot and not on wired Ethernet or a different WiFi.

**`loop_hz` well below 50, or `loop_overruns` climbing.**
Something in the tick is taking too long. Check `free_mem` in the State
grid for a slow leak, and confirm `WIFI_POWER_SAVE = False` in
`constants.py` — with power save on, the radio parks between beacons and
adds tens to hundreds of milliseconds of latency.

**Sticks do the wrong thing, or a trigger acts like a stick.**
The app prefers SDL's GameController API, which gets DualSense mapping
right. If the Connection panel shows backend `pygame-joystick` instead of
`sdl2-gamecontroller`, it fell back to raw indices — fix
`fallback_axis_map` / `fallback_button_map` in `pc/input/bindings.json`
and press **Ctrl+R** in the app to reload without restarting.

**One motor only turns one way, and reads 0V in the other direction.**
0V across the motor is a *state*, not an absence of one: a TB6612 reads
0V when both IN pins are high (short brake) or both are low (coast). So
one IN pin is stuck. **Check what that wire is physically landed on
first** — physical pins 3, 8, 13, 18, 23, 28, 33 and 38 are GND, and an
IN wire on any of them is tied low forever. That is exactly this bug, and
it cost two needlessly replaced TB6612s. Then use `tools/motor_bench.py`
— see §7b.

**Robot curves instead of driving straight.**
With four matched 500 RPM motors every wheel duty should be equal for a
straight-ahead stick, so check the four duties in the telemetry grid
first. If they are equal, the cause is mechanical (a dragging wheel, a
loose grub screw, roller orientation) or an inversion, not speed
matching. If they are *not* equal, `MOTOR_FREE_RPM` has an entry that
does not match the motor fitted — the compensation is doing its job on
bad data. (On the old mismatched drivetrain this looked different: the
left wheels sat at ~0.36 when the right showed 1.00, and both reading
1.00 meant matching was off.)

**Robot drives straight but will not strafe.**
Mecanum roller orientation. Viewed from above, the top rollers must form
an X. Two wheels swapped diagonally is the usual cause.

**Heading drifts while driving, settles when stopped.**
Current-dependent magnetic distortion from the motors. Calibration cannot
fix this because it scales with throttle. Move the magnetometer further
from the motors and their leads, or press **Options** to re-zero when it
matters. Watch `mag_field` — large swings under throttle confirm it.

**`mag_ok` FALSE and `mag_rejected` climbing.**
The field magnitude is outside the sane window, so readings are being
refused rather than trusted. Usually a steel bench or a magnet nearby.
The robot falls back to robot-oriented drive on its own.

**Pico keeps rebooting.**
The hardware watchdog resets the board if the main loop stops feeding it
for 1500ms. Either the control loop is genuinely hanging, or you stopped
it at the REPL. See the note in step 3.

**`ImportError: no module named 'comms'` on the Pico.**
The directories did not copy. Run `mpremote connect COM5 fs ls :comms`
and re-copy the tree.

---

## 7b. A motor that only turns one way

The decisive question is whether the Pico is driving both IN pins, so
work outward from the pin and stop as soon as a step fails.

`tools/motor_bench.py` drives one channel directly — no scheduler, no
watchdog, no inversion, no speed matching:

```bash
mpremote connect COM5 fs cp tools/motor_bench.py :
mpremote connect COM5 repl
>>> import motor_bench as mb
>>> mb.pins()                     # confirm the pin map matches the wiring
>>> mb.levels('back_right')       # steps IN1/IN2, PWM off, 6s per state
>>> mb.spin('back_right')         # full duty both directions
```

### Step 1 — does the Pico toggle both IN pins?

Run `mb.levels(...)` and probe the two header pins against GND. For
`back_right` those are **pin 6 (GP4 = IN1)** and **pin 5 (GP3 = IN2)**.
Across the four states each pin must read 3.3V twice and 0V twice.

- **A pin reads 3.3V in every state** → that is the fault. A stuck-high
  IN pin gives exactly your symptom: the direction that wants it low
  becomes IN1=H + IN2=H, which is a short brake, which is 0V across the
  motor. Look for a solder bridge to 3V3 near that pin.
- **Both toggle correctly** → the Pico and the firmware are fine.
  Continue to step 2.

### Step 2 — does the toggle reach the driver?

Same test, but probe the TB6612's own **IN A1 / IN A2 pads** instead of
the header. If the header toggles and the pad does not, the fault is in
between.

Worth knowing: **a continuity test cannot find this.** Continuity proves
the wire connects the two points; it says nothing about whether that node
is *also* shorted to something else. With the board powered off, measure
resistance from the IN pad to 3V3 and to GND — a healthy TB6612 input is
high-impedance to both. A few hundred ohms to 3V3 is your bridge.

### Step 3 — is it the driver chip or the motor?

If both IN pads toggle correctly and the output still will not drive both
ways, one half-bridge is likely damaged. Move the motor's leads to the
other channel on the same driver:

```
>>> mb.swap_test('back_right', 'front_right')
```

- Fault follows the **motor** → the motor, despite turning by hand.
- Fault stays with the **channel** → the channel. That means the driver
  chip **or its wiring**, and wiring is far more likely.
  **Do not replace the chip yet.** In the one real occurrence of this,
  the chip was fine twice over and the actual fault was an IN wire landed
  on physical pin 3, which is a GND pin. Before desoldering anything:
  recount the physical pin each IN wire lands on against
  `docs/hardware/pinout.csv`, and with the board powered off measure the
  IN pad's resistance to both GND and 3V3. A few ohms to either is your
  answer. See `ARCHITECTURE.md` §13.

### Step 4 — a fault that resets on power-cycle is not a fault in the metal

If the channel works on the **first** run after a power cycle and then
misbehaves on every run after, stop looking at the wiring. Hardware
faults do not heal on reboot and then re-break after exactly one use.
Something is being left in a bad state by the previous run.

Two tests separate the causes, and neither needs a soldering iron:

```
>>> mb.repeat('back_right', 3)     # three runs, no reboot between
>>> mb.readback('back_right')      # commands each IN pin, reads the pad back
>>> mb.spin_nopwm('back_right')    # both directions, PWM peripheral never used
```

`readback()` is the useful one for a stuck pin: `Pin.value()` on an
output reads the *actual pad level*, so "commanded 0, reads 1" means
something outside the Pico is holding the pin up — the one thing a
continuity test cannot see.

`spin_nopwm()` holds the PWM pin statically high instead of modulating
it. The TB6612 does not care: a constant high is simply 100% duty. So it
exercises the same H-bridge with three plain GPIOs and the PWM peripheral
never initialised. **If both directions work here repeatably but
`spin()` fails on its second run, the fault is the PWM peripheral or its
state, not the wiring and not the chip.**

Note `constants.check_pwm_neighbours()`, which lists channels whose PWM
pin shares a PWM slice with one of its own direction pins. `back_right`
is the only channel where the PWM pin shares a slice with **IN1** — and
IN1 stuck high is exactly what produces "drives one way, brakes the
other". That should be harmless in theory, since function select is
per-pin. If `spin_nopwm()` is clean and `spin()` is not, it is worth
moving Right PWM A to **GP8** or **GP14** (both on slices no other motor
pin touches) and re-testing.

### A quick software cross-check

Flip `MOTOR_INVERTED['back_right']` and redeploy. If the *working*
direction flips but it still only turns one way, the firmware is
commanding both directions correctly and the fault is downstream — which
rules out software without touching a probe. If nothing changes at all,
the new constants did not reach the Pico.

---

## 8. Everyday commands

```bash
# redeploy firmware after an edit
mpremote connect COM5 fs cp -r pico/. : && mpremote connect COM5 reset

# watch robot serial output
mpremote connect COM5 repl

# run the driver station
cd pc && python app.py

# reload bindings.json without restarting the app
# (Ctrl+R in the app window)
```
