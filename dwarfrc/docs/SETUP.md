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

**PWM slice collision (blocking for Phase 2, not for this setup).**
`GP2` (Right PWM A) and `GP18` (Left PWM A) are both PWM slice 1
channel A on RP2350A, which means they share one compare register and
cannot hold different duty cycles. Recommended fix is to move Right PWM A
from GP2 to **GP5** (physical pin 7). If you rewire, change
`RIGHT_DRIVER["pwm_a"]` in `pico/constants.py` to `5`. The firmware logs
a `WARN` at every boot until this is resolved; that warning is expected
right now and is the system working as intended.

**TB6612 VCC rail.** Confirm the logic VCC pins go to the Pico's
3V3(OUT) (physical pin 36), not to the 5V rail. VM (motor supply) at 5V
is fine. See `docs/PROJECT_CONTEXT.md` § Power for why.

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
