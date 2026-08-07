# Setup

Start-to-finish for a machine and a Pico that have never run this before.
Order matters: the robot side is brought up first and verified over USB
serial, so that when the PC side fails you know it is the PC side.

Nothing here makes a motor move. There is no concrete motor driver yet
(Phase 2), so the worst outcome of a mistake at this stage is a Pico that
reboots.

---

## 0. Before anything — the wiring check

Two items are unresolved in hardware and worth confirming while the robot
is on the bench rather than after it misbehaves.

Both are now resolved: Right PWM A is on **GP5**, all four motor PWM
pins are on distinct slices, and TB6612 STBY is tied to VCC. The boot log
should be free of PWM warnings — if one appears, `constants.py` and the
physical wiring have diverged.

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

Hold **Share** and rotate the robot slowly through at least two full
turns, then release. The log prints `MAG_HARD_IRON` and `MAG_SOFT_IRON`
values — paste both into `constants.py` and redeploy.

If it reports "calibration discarded", the robot did not turn far enough
for the field vector to sweep a full circle. Turn further, more slowly.

Do this **on the floor where you will actually drive**, not on a steel
workbench, and re-run it if you move the magnetometer or add metal to the
chassis.

### 4. Field-oriented check

Point the robot away from you, press **Options** to set forward, then
rotate the robot 90° by hand and push the stick forward. It should still
drive away from you, not sideways. If it drives the wrong way round, the
heading sign from step 2 is still inverted.

Press **Triangle** to toggle field-oriented off if you ever want plain
robot-oriented driving; the telemetry grid shows which frame is live.

### 5. Stiction floor (last, and worth the trouble)

The left wheels are capped at ~36% duty by speed matching, which puts
their whole usable range near the bottom of the motor's response. Without
a stiction floor, small stick inputs produce nothing at all.

For each motor: command progressively larger values and note the duty at
which it *just* starts turning under the robot's own weight. Put that
number in `constants.MOTOR_MIN_DUTY`. Typical N20 values are 0.10-0.25.
Set it slightly **below** what you measured — too high makes the robot
lurch off centre instead of easing away.

### What "working" looks like

Stick forward → the robot tracks straight, no curve. If it curves toward
the right, the speed match is not doing its job: check that
`MOTOR_FREE_RPM` matches the gearboxes actually installed, and that
`speed_match` reads TRUE in telemetry.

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

**Robot curves instead of driving straight.**
Speed matching is either off or wrong. Check `speed_match` in the
telemetry grid, and confirm `MOTOR_FREE_RPM` reflects the gearboxes
actually fitted. With 330 vs 120 RPM the left wheels should show a duty
of roughly 0.36 when the right show 1.00 — if both read 1.00, matching is
disabled.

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
