# Setup

Start-to-finish for a machine and a Pico that have never run this before.
Order matters: the robot side is brought up first and verified over USB
serial, so that when the PC side fails you know it is the PC side.

Pico-side work happens in **Thonny** throughout — §1 sets it up.

First power-up is done (`docs/FIRST_POWERUP.md`, passed 2026-10), so this
file picks up from a robot that powers on safely. Motors move from §6b
onward, and note that **Thonny's Stop button does not stop a motor** — see
§1.

---

## 0. Before anything — the wiring check

The harness is built to `docs/hardware/pinout.csv` rev 2026-10 and every
PWM pin was verified on a distinct slice before soldering, so the boot log
should be free of pin and PWM warnings. `constants.py` holds the same
map, and `tools/test_logic.py` fails if the two ever disagree — so a
warning at boot means someone edited one without the other.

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

## 1. Thonny, and flashing MicroPython

**All Pico-side work on this project is done in [Thonny](https://thonny.org).**
Editing, uploading, the REPL and firmware flashing all happen there — there
is no `mpremote`, no `rshell`, no command-line deploy step. Instructions
throughout this file are written as Thonny actions.

### One-time Thonny setup

1. Install Thonny and open it.
2. **Tools → Options → Interpreter**.
3. Interpreter: **MicroPython (Raspberry Pi Pico)**.
4. Port: pick the Pico (`COMx` on Windows, `/dev/ttyACM0` on Linux). Leaving
   it on "Try to detect automatically" is fine with only one board plugged in.
5. **View → Files**. You get two panes: your computer's files on top, **
   Raspberry Pi Pico** underneath. That bottom pane is the board's flash.

### Flashing MicroPython

The Pico 2 W needs an **RP2350** build. An RP2040 Pico W build will not boot
on it.

In Thonny: **Tools → Options → Interpreter → "Install or update
MicroPython (UF2)"**. Hold **BOOTSEL**, plug the USB cable in, release —
Thonny detects the board and offers a target/variant list. Pick
**Raspberry Pi Pico 2 W**, version 1.24 or newer (earlier builds predate
solid RP2350 support), and install.

Manual alternative if that dialog gives trouble: download the `.uf2` from
<https://micropython.org/download/RPI_PICO2_W/>, hold BOOTSEL while
plugging in, and drag the file onto the `RP2350` drive that appears. The
board reboots itself.

Verify — in the Thonny **Shell** pane:

```python
import sys; print(sys.implementation)
```

You want `MicroPython` and a version ≥ 1.24. If the Shell shows nothing and
Thonny cannot connect, the board is probably still in BOOTSEL mode: unplug
and replug without holding the button, then **Stop/Restart** (the red
button) to reconnect.

### Three Thonny facts that will save you confusion

- **Connecting interrupts the running program.** Thonny sends a Ctrl-C when
  it attaches, so `main.py` stops. To run the robot normally again, press
  **Ctrl-D** in the Shell (soft reboot) or the **Stop/Restart** button —
  either re-runs `main.py` from the top.
- **Thonny holds the serial port exclusively.** Nothing else can read it
  while Thonny is connected. This does not affect the PC driver station,
  which talks over WiFi, but it does mean you cannot have two Thonnys or a
  separate terminal on the port.
- **F5 runs a local file on the board without saving it to flash.** Useful
  for trying something, and a trap if you forget: the change disappears on
  reboot unless you upload it.

### ⚠ The STOP button is NOT a kill switch for motors

Pressing **Stop/Restart** or Ctrl-C halts Python. It does **not** stop the
motors: PWM is a hardware peripheral, so each channel keeps outputting its
last duty cycle after the code that set it has stopped. `HW_WDT_ENABLED` is
`False` in `constants.py`, so the hardware watchdog will not rescue you
either.

**Pulling power is the only real kill switch.** Keep the battery lead or the
USB cable where you can grab it whenever wheels are spinning.

---

## 2. Configure WiFi credentials

**The robot makes its own WiFi network**, called **DwarFRC**, and the PC
joins it - no phone hotspot in between (`ARCHITECTURE.md` §25). The robot
is always `192.168.4.1` on it. `constants.WIFI_MODE = "ap"` selects this;
`"sta"` goes back to joining a phone hotspot (end of this section).

`pico/constants.py` imports the password from `secrets.py`, which is
gitignored so it never ends up in the repo.

1. In Thonny, open `pico/secrets.example.py` from the top (computer) pane,
   **File → Save as…**, name it `secrets.py` (same folder).
2. Set `AP_PASSWORD` to a password of **8 characters or more**. Anyone who
   joins DwarFRC can drive the robot, so not `12345678`. Without it the
   network does not start, and the Shell says `own network not started:
   set AP_PASSWORD`.
3. It gets uploaded to the board along with everything else in §3.

The channel is `constants.AP_CHANNEL` (6). If a crowded room makes the
link lag, try 1 or 11.

**Going back to the phone hotspot:** set `WIFI_MODE = "sta"` in
`constants.py`, fill in `WIFI_SSID` and `WIFI_PASSWORD` in `secrets.py`,
and upload both. Two things about phone hotspots:

- Use a **2.4GHz** hotspot. The CYW43 radio on the Pico 2 W is 2.4GHz
  only. On most Android phones this is a hotspot setting; on iPhone,
  turn on "Maximize Compatibility".
- The SSID and password are case-sensitive and a trailing space pasted
  into the string will fail with no useful error.

---

## 3. Upload the firmware to the Pico

`main.py` runs automatically at boot, so uploading it *is* the deployment
step — there is no separate install.

**The board's filesystem must mirror `pico/` exactly**, with the same
subdirectory names. The imports depend on it: `from comms import protocol`
needs a real `comms/` directory on the board.

In Thonny, with **View → Files** open:

1. In the **top (computer) pane**, navigate into `pico/`.
2. Select everything — the loose `.py` files *and* the `comms`,
   `command_based`, `subsystems`, `commands` and `hal` folders.
3. Right-click → **Upload to /**.

Thonny recreates the folders on the board as it copies. If your version
only uploads loose files and skips directories, do it the long way: in the
**Raspberry Pi Pico** pane, right-click → **New directory…** for each of
`comms`, `command_based`, `subsystems`, `commands`, `hal`, then open each
local folder and upload its contents into the matching one.

What should end up on the board:

```
main.py  constants.py  clock.py  control_state.py  robot_container.py
state_machine.py  routines.py  status_leds.py  telemetry.py  secrets.py
comms/          protocol.py  link.py  watchdog.py
command_based/  command.py  subsystem.py  scheduler.py
subsystems/     drivetrain.py  intake.py  cradle.py  elevator.py  arm.py
                gripper.py
commands/       drive_command.py  coral_commands.py  routine.py
                elevator_commands.py
hal/            motor.py  tb6612.py  mag3110.py  mcp23017.py  output_bit.py
                signal_light.py  light_sensor.py  servo.py  quadrature.py
                ina226.py  rgb_led.py
```

Check it by eye in the Pico pane — and make sure **`secrets.py` is there**,
since a missing one leaves `constants.py` falling back to `CHANGE_ME` and
the WiFi never associates.

Two upload habits worth keeping:

- **Upload the file you edited, not the whole tree**, once you are iterating.
  Right-click the single file → Upload to /. Faster, and it avoids
  accidentally reverting something you changed on the board.
- **`__init__.py` files matter.** If a package folder has one in `pico/`, it
  needs to be on the board too, or the import fails.

### Watch it boot

Press **Ctrl-D** in the Shell (soft reboot). `main.py` restarts and its
output appears in the Shell.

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

## 5. Join the robot's network and run

Power the robot. About two seconds after boot the Shell (if Thonny is
connected) says `own network "DwarFRC" up on channel 6 - join it from the
PC`.

**Join DwarFRC from the PC, the first time:**

1. Click the WiFi icon at the bottom right of the screen and pick
   **DwarFRC**.
2. Tick **Connect automatically**, then **Connect**, and type the
   `AP_PASSWORD` from `secrets.py`.
3. Windows says **No internet** - that is correct, the robot is not the
   internet. If you need the internet while driving, plug your phone into
   the PC with a USB cable and turn on **USB tethering** on the phone: the
   internet comes over the cable while the WiFi talks to the robot.
4. **Make the network Private** - otherwise Windows Firewall drops the
   robot's telemetry and the driver station never sees it: Settings →
   Network & internet → Wi-Fi → **DwarFRC** (or "Manage known networks" →
   DwarFRC) → **Network profile type: Private**.
5. If the PC keeps hopping back to another WiFi network that has internet,
   untick "Connect automatically" on that other network.

From then on the PC joins DwarFRC by itself whenever the robot is on,
including after the robot reboots (give it a few seconds).

Then start the driver station:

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
| 3 | Watch the Log panel | Pico's boot lines appear, including `MCP23017 online at 0x20` and `MAG3110 online`. No WARN about pins or PWM slices |
| 4 | Watch the State panel, and the robot | `enabled` FALSE, `failsafe` FALSE, `link_ok` TRUE, `loop_hz` ≈ 50. The RSL **and the Pico's onboard LED** are both solid |
| 5 | Check the plots | The battery and the cradle plots redraw twice a second. `loop_hz` in the System tab is ≈ 50 while the driver station is sending (the robot ticks on each frame), ≈ 40 with no driver station |
| 6 | Click DISABLED to enable | Button turns green; `enabled` goes TRUE in telemetry within ~100ms. The RSL and onboard LED go dark at once, then blink together |
| 7 | Move the left stick — **robot on blocks** | `drive` values in the State panel (Drive tab) track the stick, `wheel_duty` follows, the wheels turn. `mcp_ok` stays TRUE |
| 8 | Press **Triangle** | Log shows `drive frame -> robot-oriented`; press again to switch back |
| 9 | Press **Space** | Instantly DISABLED; `drive` snaps to zero |
| 10 | Enable, then unplug the controller | Auto-DISABLES, reason shown under the button |
| 11 | Enable, then power-cycle the Pico | PC auto-DISABLES on link loss. The PC's WiFi drops with the robot's network and rejoins DwarFRC by itself a few seconds after boot; the driver station rediscovers the robot. Robot comes back DISABLED |
| 12 | Enable, then kill `app.py` | On the Pico's serial: `link stale (250ms) - failsafe, motors zeroed` within ~250ms. The RSL stops blinking and goes solid at the same moment |

Step 12 is the important one. It is the whole safety argument: the robot
protects itself when the PC vanishes, without the PC having gotten a
chance to say anything.

---

## 6b. Drivetrain bring-up

Do this once, in order, with the robot **on blocks**. Each step sets a
constant that the next step depends on.

**Redo all of it on the rev 2026-10 harness** — results from the old
wiring do not carry over. Every IN pin now goes through the MCP23017 and
the drivers were re-landed, so `MOTOR_INVERTED` is unverified again, and
the drivetrain moved to 2S, so `MOTOR_MIN_DUTY` must be re-measured.

### 0. Before the firmware drives anything

Upload `tools/motor_bench.py` (§7b) and, in the Shell, before `main.py`
has run (or after Ctrl-C):

```python
import motor_bench as mb
mb.bus()      # MAG3110, MCP23017 and INA226 must all say "ok"
mb.pins()     # each wheel's PWM pin and its two expander bits
mb.sweep()    # each wheel in turn, forward then reverse, full duty
mb.sweep(duty=0.25)   # the same at quarter speed
```

`sweep()` names each motor before driving it. Every wheel must turn both
ways, and the wheel that moves must be the one named. **At `duty=0.25`
every wheel must turn visibly slower** — a full-duty sweep cannot tell a
working PWM line from one that is stuck high, which is exactly how the
GP3 fault (`ARCHITECTURE.md` §16) got past the first sweep. A wheel that turns
one way only is §7b; the wrong wheel moving is a lead or channel swap —
check it against `pinout.csv` before touching `constants.MOTORS`.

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

## 6c. Coral path bring-up (intake, straightinator, cradle)

Robot on blocks, no coral yet. Upload the files in §3, then work down.

### 1. Directions

Hold **L2**. Both the intake and the straightinator must pull coral **in**
(toward the cradle). Any motor pushing outward gets flipped in
`constants.MECHANISM_INVERTED` - never with a negative speed, which
`check_fractions()` reports at boot. To check one motor on its own from
the Shell: `mb.spin('intake', duty=0.3)` or `mb.spin('straightinator',
duty=0.3)` (§7b).

The speeds are all in `constants.py`, section "coral path", each a 0..1
fraction: `INTAKE_SPEED` / `STRAIGHTINATOR_SPEED` for L2, the
`PICKUP_REVERSE_*` pair and `PICKUP_REVERSE_MS` for the automatic reverse,
the `UNJAM_*` pair for L1.

### 2. Tune the cradle

The cradle has no LED of its own; it watches ambient room light and flags
a coral when the light **drops** suddenly and stays down. The bottom plot
in the driver station shows it: **white** is the light reading, **green**
is ambient (the running baseline), **red** is the drop line. A coral is
flagged when white stays under red for `CRADLE_DROP_MS`.

1. Watch the plot with the cradle empty. White and green should sit
   together; `cradle_dark` must be FALSE (if it is TRUE the room is too
   dark for this method - more light, or lower `CRADLE_MIN_AMBIENT`).
2. Place a coral in the cradle by hand, the way it arrives. White should
   fall well below red. Detection is ignored while DISABLED, but the log
   still says `cradle flagged a coral while disabled - ignored`, which is
   the quickest way to test the sensor.
3. Adjust the two knobs in `constants.py`, section "cradle":
   - **Not flagging** → the drop is too shallow: lower
     `CRADLE_DROP_FRACTION` (0.5 means "half as bright as the room").
   - **Flagging on shadows** (a hand passing, leaning over the robot) →
     raise `CRADLE_DROP_FRACTION`, or raise `CRADLE_DROP_MS` so brief
     shadows are ignored.

A sustained shadow over the cradle will always look like a coral - that is
the limit of ambient-light sensing, not a bug to tune away.

### 3. The full sequence

Enabled, still on blocks:

| Do this | Expect |
|---|---|
| Hold L2 | Both pull in. `intake_mode` = intake, `robot_state` = EMPTY |
| Feed a coral while holding L2 | When it reaches the cradle: both reverse for `PICKUP_REVERSE_MS`, then stop. `robot_state` → HANDOFF. The log says `state EMPTY -> HANDOFF` |
| Keep holding L2 | Nothing. L2 is ignored in any state but EMPTY |
| Hold L1 | Both reverse at the unjam speeds, in any state, for as long as you hold it |
| Press D-pad left (force EMPTY) | `robot_state` → EMPTY. Works at any time, enabled or not |
| Release L2, press it again | Intaking again |

With step 2 on the board, a flagged coral is handed to the gripper
automatically `HANDOFF_DELAY_MS` later - but only once the elevator has
homed. Until its bring-up (§6d) is done, expect the log to say
`handoff waiting: the elevator is ...` and the robot to wait in HANDOFF
until **D-pad left** (force EMPTY).

### 4. The RSL

Disabled: the RSL and the Pico's onboard LED are both solid. Enabled: both
blink, in step. The rate is `RSL_ON_MS` / `RSL_OFF_MS` in
`constants.py`: 200 / 200, the timing chosen on the robot (2026-10). FRC
publishes no official rate.

---

## 6d. Scoring end bring-up (elevator, arm, gripper)

Work down in order: each step's numbers are needed by the next. The
elevator servos run straight off the 2S pack and can break the mechanism,
so keep a hand near the power switch and start with the carriage
mid-travel. **Thonny's Stop does not stop a continuous servo** - it keeps
running at its last pulse. `eb.stop()` sends both to their stop pulse;
pulling power always works.

### 0. The bench tool

In Thonny: stop `main.py` (Ctrl-C in the Shell), upload
`tools/elevator_bench.py` to `/`, then in the Shell:

```
>>> import elevator_bench as eb
>>> eb.status()
```

It prints the encoder count, the servo current, the pack voltage and the
I2C scan, which must include 0x40. If the current reads `n/a` the INA226
is not answering, and nothing below works without it: it is how the
elevator finds the bottom and notices a jam.

After editing `constants.py`: upload it, press Ctrl-D (soft reboot - this
starts `main.py`), Ctrl-C to stop it, and import `eb` again.

### 1. The shunt resistor

Read the marking on the INA226 board's shunt resistor - "R100" = 0.1 Ω
(the stock module, and what the bench sketch used), "R020" = 0.02 Ω,
"R010" = 0.01 Ω - and set `INA226_SHUNT_OHMS` to it. A wrong value scales
every current reading, so homing and the latch would trip at the wrong
current. With 0.1 Ω the sensor pins at 0.82 A (`ina_clipped` turns red),
so every current threshold must stay under that; `check_fractions()` warns
at boot if one does not.

### 2. Stop trim

```
>>> eb.neutral(3)
```

Both servos sit at their stop pulse for 3 s; it prints how far the
carriage moved. If it crept, watch which horn turns and nudge that
servo's `ELEVATOR_SERVO_STOP_US` entry by a few µs until it stays put.

### 3. Directions

```
>>> eb.jog(0.3, 300)
```

A positive speed must move the carriage **up**, and the printed count
must be positive.

| What happened | Fix in `constants.py` |
|---|---|
| Up, count positive | nothing - done |
| Down | flip **both** entries of `ELEVATOR_SERVO_INVERTED` |
| Didn't move, servos straining, current high | they fight each other: flip **one** entry |
| Up, but the count went negative (`WRONG WAY`) | flip `ELEVATOR_ENCODER_INVERTED` |

Jog again after each change. `eb.watch(5)` prints count and current every
100 ms - turn the mechanism by hand and the count must follow, with
`skipped` staying at or near 0.

### 4. Homing

```
>>> eb.home()
```

The homing sequence on its own: down at `HOMING_SPEED`, the arm sent to
`HOMING_ARM_ANGLE` at the same time, until the current holds above
`HOMING_CURRENT_A` for
`HOMING_CURRENT_MS`. It prints the peak current it saw. Compare it with a
free-running move down (`eb.jog(-0.75, 1000)`, which prints its peak too):
`HOMING_CURRENT_A` belongs between the two, `HOMING_CURRENT_MS` long
enough that the surge of starting is not taken for the bottom, and
`HOMING_SPEED` slow enough not to slam the stop.

### 5. Top of travel

After `eb.home()` (so 0 is the bottom), jog up in short steps -
`eb.jog(0.4, 300)` - until the carriage is just short of the top, then
`eb.status()`. Set `ELEVATOR_MAX_COUNTS` a little below that count; every
target is clamped to it. 60 is a placeholder.

### 6. Arm and gripper

`eb.arm(90)` sends the arm to 90°. Check that the whole range is safe with
the carriage at the bottom, or set `ARM_MIN_ANGLE` / `ARM_MAX_ANGLE` to the
safe part - every target is clamped to it. This is also where to find the
angles for the poses and the two homing angles.

The gripper: `mb.spin('gripper', duty=0.3)` (`motor_bench`, §7b) must pull
a coral **in**; if not, flip `MECHANISM_INVERTED["gripper"]`.

### 7. Under `main.py`

Ctrl-D to boot `main.py`, connect the driver station, elevator clear.

1. **Enable.** The log says `homing (enabled)`: the carriage goes down
   to the stop while the arm swings to its homing angle, `elevator
   homed`, and it settles in EMPTY's pose. `elevator_homed` TRUE, `elevator_pos` 0.
2. **The latch.** Watch the *Elevator* plot (current, commanded speed, position, target) over
   a few moves, a coral held at L4 included. `SAFETY_CURRENT_A` held for
   `SAFETY_CURRENT_MS` must sit above every normal move's peak and below a
   stall. If a normal move trips it (`elevator_fault` goes red), raise one
   of them - never past what a stall reads.
3. **Poses.** Edit `pico/routines.py` and re-upload it. L1, L2 and L4 are
   placeholders; EMPTY, CORAL_IN_GRIPPER and L3 are from the spec.
4. **The handoff.** Feed a coral: `routine` steps through `handoff 1/3` to
   `3/3`, then CORAL_IN_GRIPPER. Tune the steps until it grabs every time.
5. **Scoring.** The shipped scoring routines only spit the coral out
   where the robot stands (gripper -1 for 600 ms). Write the real ones in
   `SCORE`.

### 8. The full sequence

| Do this | Expect |
|---|---|
| Enable | Homes - down to the stop, the arm moving at the same time - then EMPTY's pose |
| Feed a coral (hold L2) | HANDOFF and the pickup reverse; `HANDOFF_DELAY_MS` later the handoff; then CORAL_IN_GRIPPER |
| Triangle | `robot_state` L4 at once; the elevator climbs to L4's pose |
| R2 while it is still climbing | Nothing; the log says `score ignored: still moving` |
| R2 at the pose | The L4 scoring routine, then EMPTY, then it homes again |
| X / O / Square / Triangle at a level | That level; the same level's button again returns to CORAL_IN_GRIPPER |
| D-pad down | Homes, from any state; holding a coral, it ends in CORAL_IN_GRIPPER |
| D-pad left | EMPTY at once, from any state (force EMPTY) |
| D-pad up | CORAL_IN_GRIPPER at once, from any state (force CORAL_IN_GRIPPER) - also while disabled, for a coral loaded by hand |
| D-pad right | HANDOFF at once, and the handoff starts (force HANDOFF) - for a coral the cradle missed; also while disabled, then it runs after the enable's homing |
| Pull the hotspot's plug for a moment while enabled | `link stale` then `link acquired`: the robot re-enables **without homing** and carries on (`link back - resuming ...`). Disable before the link returns, or wait over a second (the driver station disables itself), and the next enable homes as usual |
| Hold R1 | The gripper runs out at `GRIPPER_EJECT_SPEED`, whatever the state; nothing else moves or changes |
| Hold L3 (click the left stick) | The gripper runs in at `GRIPPER_FORWARD_SPEED`, whatever the state - even during a score's push-out; nothing else moves or changes. Hold R1 too and the button pressed last wins |
| Darken the cradle while holding a coral | Nothing - the cradle is ignored in CORAL_IN_GRIPPER and L1-L4 |
| Block the carriage mid-move (a stick, not fingers) | After `SAFETY_CURRENT_MS` it stops and `elevator_fault` turns red. Nothing on the scoring end moves - not even after re-enabling - until home (D-pad down) |

---

## 6e. Status LEDs and the controller

Upload `status_leds.py` and `hal/rgb_led.py` with the rest (§3), and
restart the driver station so it picks up `pc/input/feedback.py` and the
"feedback" section of `bindings.json`.

### 1. The LEDs

1. **Boot, disabled.** Both LEDs scroll slowly through every colour - one
   trip round in `STATUS_RAINBOW_MS` (6 s). Neither should ever flash
   white or full on at power-up. A leg that is always on or always off is
   wiring, or `RGB_ACTIVE_LOW`.
2. **One colour at a time**, without the rest of the firmware: Ctrl-C to
   stop `main.py`, then in the Shell

   ```
   >>> from status_leds import StatusLights
   >>> s = StatusLights(); s.select("L3"); s.update(0)
   ```

   Any name in `constants.STATUS_LEDS` works (`"HANDOFF"`, `"EMPTY"`...).
   `s.update(t)` draws it at time `t` ms, so a blinking one is lit at
   `t=0`. Both LEDs must show the same colour.
3. **Too bright?** `STATUS_LED_BRIGHTNESS` (0..1) scales everything, the
   lightbar too.

### 2. On the robot

| Do this | The LEDs (and the lightbar) |
|---|---|
| Disabled | Rainbow |
| Enable | Yellow-green, fast blink (homing), then solid blue (EMPTY) |
| Hold L2 (or L1) | Purple, 4 Hz |
| A coral in the cradle | Red, fast blink, for the whole handoff - its homing included - and the controller rumbles for 1 s |
| Handoff done | Solid red (CORAL_IN_GRIPPER) |
| X / O / Square / Triangle | Solid light blue / yellow / green / teal |
| R2 at a level | That level's colour, fast blink, then yellow-green (homing), then blue |
| Block the carriage until the latch trips | Orange, very fast (20 Hz) until home |

The colours, blink rates and the rainbow's speed are all in
`constants.py` "status lights"; which one wins when several apply is
`choose()` in `pico/status_leds.py`. The Robot tab of the driver station
shows the pattern the robot chose (`status_led`) with a colour swatch.

### 3. The controller

The DualSense's lightbar shows the same colour and blink, about in step
with the robot (it is drawn on the robot's clock, so only the WiFi and
Bluetooth delay separates them). With the driver station not connected it
shows the rainbow, since a robot without its link is disabled. The rumble
comes when the robot accepts a coral (EMPTY -> HANDOFF), not for a dip the
robot ignores. Settings, in `bindings.json`:

```
"feedback": {"mirror_status_leds": true, "rumble_on_coral_ms": 1000, "rumble_strength": 1.0}
```

Ctrl+R in the driver station reloads them.

---

## 6f. Running a game

The **Game** box under the enable button runs a simulated FRC match. It
needs the robot connected and the controller in, and no elevator fault
(press home first). The match starts with a coral preloaded where
`GAME_PRELOAD_STATE` in `pico/constants.py` says - the Game box shows it
before Start ("starts in ..."):

- `"CORAL_IN_GRIPPER"` (shipped): put the coral **in the gripper**. Not
  yet tried on the robot - watch the first auto enable's homing closely.
- `"HANDOFF"`: put it in the **cradle**; the robot hands it off.

Then press **Start game**:

| Time | What happens |
|---|---|
| 0-5 s | GET READY 5..1, the robot disabled and set to the preload state; a beep at 1, 2, 3 and 4 s |
| 5 s | Auto start sound, ENABLED for 15 s of "autonomous" - you drive. It homes (the arm at the with-coral angle), then rests in CORAL_IN_GRIPPER's pose - or, from HANDOFF, hands the coral off |
| 20 s | Auto end sound, DISABLED for 5 s |
| 25 s | Teleop start sound, ENABLED for 2:15 - it homes again, as on every enable |
| 0:20 left | Endgame alert; the clock turns amber |
| 0:00 | Game end sound, DISABLED; **Restart game** |

Hold the stick before the start and the robot moves the moment it
enables. **Space, Enter, DISABLE or Abort game end the game at once** -
it is never paused, so it never re-enables by itself afterwards; so do
losing the link or the controller. While a game runs the enable button
is locked: only the game enables.

The sounds are the .wav files in `pc/Game Sounds/`; the timings are at
the top of `pc/game/match.py`. No sound? The log says why (no audio
device, or a missing file) - the match runs regardless.

## 6g. Looking at a session in PlotJuggler

The driver station's plots scroll and cannot be paused or zoomed. For a
real look - the elevator overshooting a level, a link blip, a handoff that
went wrong - export the session and open it in
[PlotJuggler](https://plotjuggler.io) (free; Windows installer on its
GitHub releases page, `sudo snap install plotjuggler` on Linux).

The driver station records from the moment it starts, so export *after*
the thing happened - no need to arm anything first.

1. Click **Export to PlotJuggler...** (above the plots).
2. Choose how far back: the last 30, 60, 120 or 240 seconds, or the whole
   session. Click **Export**. The robot keeps running while it writes;
   Space and Enter still disable it from this window.
3. **Open folder** shows the file in `pc/exports/`, named with the time and
   the choice, e.g. `dwarfrc_2026-10-09_14-32-05_last60s.csv`.
4. In PlotJuggler, load the file with its data **Load** button (the
   exact menu differs between PlotJuggler versions). In the CSV dialog pick
   **`time`** as the time column, OK. It remembers that choice.
5. Drag values from the list on the left onto a plot. Right-click a plot to
   split it; scroll to zoom, drag to pan; the cursor shows every value at
   one moment.

For the elevator's "drop after a level", one plot each:

| Plot | Values |
|---|---|
| position | `elevator_pos`, `elevator_target` |
| what the loop asks | `elevator_speed` |
| what the servos draw | `elevator_current` |
| what the robot was doing | `robot_state/code`, `elevator_mode/code`, `state/enabled` |

A position above the target followed by a negative speed is the overshoot
`ARCHITECTURE.md` §21 describes. Save the arrangement once as a
PlotJuggler layout; next time load the new CSV and then the layout - the
column names do not change between exports.

What is in the file (`ARCHITECTURE.md` §22 has the rules): every telemetry
value under its own name; text as `<name>/text` (read it at the cursor)
and `<name>/code` (plot it as steps); `state/enabled` (the robot, after
its failsafe) and `ds/enabled` (what the driver station asked for);
`ds/...` for the driver station's own values, `ds/telemetry_delay_ms` for
the link; and both logs as `log/robot/text`, `log/ds/text` with a plottable
`.../level` (0 DEBUG, 1 INFO, 2 WARN, 3 ERROR) - plot it with the dots
style to see where warnings fall.

For **input lag** (`ARCHITECTURE.md` §24 lists every column, §25 what was
fixed and what the numbers were): plot
`trace/tick/input_age_ms` (how old the command was when the robot acted
on it), `trace/rx/uplink_ms` and `ds/telemetry_delay_ms` (WiFi each way),
`trace/tick/late_ms` and `trace/tick/dur_us` (the robot's loop),
`ds/tick/interval_ms` and `ds/tick/handler_ms` (the driver station's), and
`ds/tick/left_x` against `trace/tick/duty_fl` to see a stick move reach a
wheel. These are 50 Hz rows; plot them with the dots style. Since §25:
`trace/tick/woke` is 1 for a tick a frame started (0: the 25 ms fallback),
`trace/rx/late_ms` how much later than the best case each frame came
(over 100: dropped, counted in `rx/late`), `tel_block_us` the longest the
telemetry held the robot's loop, and `gc_us_max` the longest garbage
collection.

Robot values sit on the **Pico's** clock (each sample when it was taken,
not when WiFi delivered it), so their spacing is exact even over a jittery
hotspot. A value the firmware adds later is exported with no change to the
driver station.

## 6h. Running on the 2S battery

The **Battery** box under the enable button shows volts per cell (the
pack voltage over two) and the pack voltage. On the lab supply it simply
shows the supply.

- **Orange, BATTERY LOW** - about a minute left. Finish what you are doing
  and stop.
- **Flashing red, BATTERY CRITICAL, and the alarm** - stop now; the pack
  is being damaged. The alarm keeps going, even disabled (the robot still
  draws 0.2 A idle), until the battery is unplugged or a charged one is in.
- **Nothing disables the robot for a low battery.** Stopping is your call.

Brief dips when the motors start never trigger these: the box judges the
highest reading of the last 5 seconds, and says "measuring..." for the
first 5 seconds after connecting. Once a warning shows it stays, even
when the voltage bounces back after you stop - a resting LiPo always
does, and it has not recharged.

**Discharging to storage.** Drive the robot (or leave it on, enabled or
not) until the box shows the storage range, then **disable and wait 10
seconds**: a reading taken while driving is sagged. Green *Storage
voltage - safe to store for weeks* (3.75-3.90 V/cell) means unplug it now.
Thresholds are at the top of `pc/battery.py` (`ARCHITECTURE.md` §23).

---

## 7. Troubleshooting

**DwarFRC does not show up in the PC's WiFi list.**
Connect Thonny and look at the Shell: `own network not started: set
AP_PASSWORD` means `secrets.py` has no password of 8+ characters (§2).
No message at all - `main.py` is not running (§3). Still nothing: the PC
may only be looking at 5 GHz; DwarFRC is 2.4 GHz on channel
`AP_CHANNEL`.

**Joined DwarFRC, but no beacon and no telemetry.**
The network is probably **Public**: make it Private (§5 step 4). Then
check the firewall rule in §5. Typing `192.168.4.1` in the driver
station's address field skips discovery, but telemetry still needs the
firewall open.

**The log says the robot's firmware speaks another protocol, and buttons
do nothing.**
The driver station and the firmware are from different versions of the
repo - since protocol 2 (`ARCHITECTURE.md` §25) button presses travel
differently. Upload the whole `pico/` folder from the same checkout as the
driver station (§3).

**The robot stops for a moment and `rx/late` goes up.**
Frames are arriving more than 100 ms late, and the robot drops them
rather than act on old commands (`ARCHITECTURE.md` §25). Something
stalled the WiFi: distance, a crowded channel (try another
`AP_CHANNEL`), or the PC's WiFi powersaving (Device Manager → the WiFi
adapter → Power Management).

**L2 does nothing.**
Check `robot_state` in the State panel. Intake only runs in EMPTY: one coral
at a time. If a coral fell out or a detection was false, press **D-pad
left** (force EMPTY), then release and press L2 again. If `robot_state` is EMPTY and
`intake_mode` stays `stopped`, check `mcp_ok` - the mechanism motors'
direction pins are on the expander too.

**The elevator does nothing; level buttons are ignored.**
Look at `elevator_homed`, `elevator_fault` and `robot_state`. A level
button needs a coral in the gripper (CORAL_IN_GRIPPER or a level) and a
homed elevator with no fault, and nothing else running; every refusal is
logged with its reason.

**`elevator_fault` is red.**
It says why. Only **home (D-pad down)** clears it (it re-homes straight after);
re-enabling does not. `current spike` - something jammed, or
`SAFETY_CURRENT_A` / `_MS` sit below what a normal move draws (§6d step 7).
`current sensor lost` / `cannot home` - the INA226 stopped answering:
check `ina_ok` and the I2C scan. `homing timed out` - the carriage never
made its spike: it went the wrong way (§6d step 3), or `HOMING_CURRENT_A`
is above what a stall reads (a 0.1 Ω shunt never reads above 0.82 A).
`... step N timed out` - a routine target it cannot reach, often a pose
above the real top of travel.

**The elevator reaches a level, then drops a count or two and stays.**
Most likely an overshoot being pulled back, not a sag (`ARCHITECTURE.md`
§21): in the *Elevator* plot the position goes above the dashed target,
the purple speed goes negative, and it settles within
`ELEVATOR_TOLERANCE_COUNTS` of the target with the current back to idle.
Raise `ELEVATOR_PROP_BAND_COUNTS` (4 -> 8) so it slows down earlier; if
the levels then sit lower than you want, raise those poses in
`routines.py`. Settled *below* the target by more than the tolerance with
the speed at 0 is something else - send the plot.

**The carriage creeps or bobs when it should be still.**
Stop trim (§6d step 2). Holding pushes a sagging carriage back, so one
that bobs around a target is the hold fighting creep.

**`elevator_skipped` climbs while the elevator moves.**
The encoder is missing edges - the wheel is spinning too fast or
bouncing. Positions will drift; slow the elevator or check the encoder's
mounting.

**Thonny's Stop left the elevator running.**
Continuous servos keep their last pulse. `eb.stop()` from the Shell
(after `import elevator_bench as eb`), or pull power.

**A status LED shows the wrong colour, or one leg never lights.**
Run step 2 of §6e for each name. A leg wrong on both LEDs is the software
or `RGB_ACTIVE_LOW`; on one LED only, it is that LED's wiring. Note the
two reds are one PWM register: a red that differs between the two LEDs is
wiring by definition.

**The controller's lightbar does not follow the robot.**
Check `mirror_status_leds` in `bindings.json`, and that `status_led` is
changing in the Robot tab. On Windows, **Steam** takes over a DualSense's
lightbar while it runs with "PlayStation Controller Support" on - close
Steam or turn that off for this controller. Over Bluetooth the lightbar
and rumble need SDL's enhanced reports, which the driver station requests
at start; if they still do nothing, try USB to tell the two apart.

**No rumble when a coral comes in.**
`rumble_on_coral_ms` must be above 0. The rumble follows
`corals_accepted` in the Robot tab, which counts only corals the robot
takes (EMPTY -> HANDOFF): a dip while a coral is in the gripper is
ignored, and so is anything while disabled.

**The robot reverses when there is no coral (false cradle flags).**
Something is shading the cradle long enough to look like a coral. See
§6c step 2: raise `CRADLE_DROP_FRACTION` or `CRADLE_DROP_MS`. Watch the
cradle plot while it happens.

**No beacon, but the Pico's serial shows WiFi up** (phone hotspot, `WIFI_MODE
= "sta"`; on the robot's own network see the DwarFRC entries above).
Most likely your hotspot drops broadcast traffic between clients (Android
hotspots and anything with AP client isolation commonly do). Type the
Pico's IP from step 3 into the manual override field in the Connection
panel and press Apply. Everything else works normally — discovery is a
convenience, not a dependency.

**Beacon arrives but no telemetry.**
The Pico learns where to send telemetry from the source address of your
control frames, so this usually means your control frames are not
arriving. Check the firewall (step 5), and confirm the PC is on DwarFRC
(or the hotspot) and not on wired Ethernet or a different WiFi.

**`loop_hz` well below 50, or `loop_overruns` climbing.**
The robot ticks on each control frame, so `loop_hz` follows the driver
station: ~50 while it sends, ~40 (the 25 ms fallback) without it. Below
that while the driver station runs, something is holding the loop -
`loop_overruns` counts ticks held over `TICK_LATE_MS`. Check
`tel_block_us` and `gc_us_max` (System tab), `free_mem` for a slow leak,
and confirm `WIFI_POWER_SAVE = False` in `constants.py` — with power save
on, the radio parks between beacons and adds tens to hundreds of
milliseconds of latency.

**Sticks do the wrong thing, or a trigger acts like a stick.**
The app prefers SDL's GameController API, which gets DualSense mapping
right. If the Connection panel shows backend `pygame-joystick` instead of
`sdl2-gamecontroller`, it fell back to raw indices — fix
`fallback_axis_map` / `fallback_button_map` in `pc/input/bindings.json`
and press **Ctrl+R** in the app to reload without restarting.

**`mcp_ok` FALSE, or the log says `MCP23017 lost` — and nothing drives.**
The direction expander is not answering, so every motor refuses to drive
(by design: with its direction unknown, duty could drive a wheel
backwards). From the Shell, `mb.bus()` (§7b): a missing 0x20 alone points
at the expander's VDD, GND or RESET (RESET must be tied to 3V3); all three
devices missing points at SDA/SCL or a bus held low. The firmware retries
every 500ms on its own and logs `MCP23017 answering again` when it
recovers.

**One motor goes to full speed at any non-zero command; the others are
proportional.** Its PWM line reads as always high, so only the direction
pins control it. Confirm with `mb.spin('<motor>', duty=0.25)`; it will
still run flat out. Then, in the Shell, drive that motor's PWM pin
statically and measure it with a meter: `Pin(n, Pin.OUT, value=0)` must
read ~0V and `value=1` ~3.3V. A low that sits well above 0V means the
Pico pin itself cannot drive low — this is what happened to GP3
(`ARCHITECTURE.md` §16). Don't diagnose this with an input readback: on
the RP2350 a floating input can read `1` on its own.

**One motor only turns one way, and reads 0V in the other direction.**
0V across the motor is a *state*, not an absence of one: a TB6612 reads
0V when both IN pins are high (short brake) or both are low (coast). So
one IN pin is stuck. **Check what that wire is physically landed on
first.** IN wires now run from the MCP23017 to the TB6612, so check both
ends against the expander table in `pinout.csv`. On the old harness an IN
wire sat on Pico physical pin 3, which is GND (as are 8, 13, 18, 23, 28,
33 and 38), and that cost two needlessly replaced TB6612s. Then use
`tools/motor_bench.py` — see §7b.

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
The directories did not upload. Look in Thonny's **Raspberry Pi Pico** pane:
if `comms/` is missing, or is there but empty, re-upload per §3 — creating
the directory manually first if Thonny skipped it. A loose `protocol.py`
sitting in the board's root instead of inside `comms/` produces exactly
this error.

---

## 7b. A motor that only turns one way

The decisive question is whether both IN pins actually toggle, so work
outward from the source and stop as soon as a step fails. Since rev
2026-10 the IN pins come from the MCP23017, not the Pico; PWM is still a
Pico pin.

`tools/motor_bench.py` drives one channel directly — no scheduler, no
watchdog, no inversion, no speed matching:

Upload `tools/motor_bench.py` to the board in Thonny (right-click →
**Upload to /**), then in the **Shell**:

```python
import motor_bench as mb
mb.bus()                      # the expander (0x20) must answer first
mb.pins()                     # confirm the pin map matches the wiring
mb.levels('back_right')       # steps IN1/IN2, PWM off, 6s per state
mb.spin('back_right')         # full duty both directions
```

`mb.spin()` turns a wheel. Robot on blocks, and remember Ctrl-C stops the
*script*, not the PWM — pull power if it misbehaves.

### Step 1 — does the expander toggle both IN pins?

Run `mb.levels(...)` and probe the expander's two output pins against
GND. For `back_right` those are **MCP GPA6 (IN1)** and **MCP GPA7
(IN2)** — `mb.pins()` lists every channel's. Across the four states each
pin must read 3.3V twice and 0V twice.

- **A pin reads 3.3V in every state** → that is the fault. A stuck-high
  IN pin gives exactly your symptom: the direction that wants it low
  becomes IN1=H + IN2=H, which is a short brake, which is 0V across the
  motor. Look for a solder bridge to 3V3 near that pin.
- **Both toggle correctly** → the expander and the firmware are fine.
  Continue to step 2.

### Step 2 — does the toggle reach the driver?

Same test, but probe the TB6612's own **IN A1 / IN A2 pads** instead of
the expander pins. If the expander pin toggles and the pad does not, the
fault is in between.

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
  check both ends of each IN wire (expander pin and TB6612 pad) against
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

`readback()` is the useful one for a stuck pin: it reads the MCP23017's
GPIO register, which reports the *actual pin level* rather than the
latch, so "commanded 0, reads 1" means something outside the expander is
holding the pin up — the one thing a continuity test cannot see.

`spin_nopwm()` holds the PWM pin statically high instead of modulating
it. The TB6612 does not care: a constant high is simply 100% duty. So it
exercises the same H-bridge with three plain GPIOs and the PWM peripheral
never initialised. **If both directions work here repeatably but
`spin()` fails on its second run, the fault is the PWM peripheral or its
state, not the wiring and not the chip.**

(An earlier version of this section suspected `back_right`'s PWM pin
sharing a PWM slice with its own IN1. That can no longer happen — the IN
pins are on the expander — and `check_pwm_neighbours()` is gone with it.)

### A quick software cross-check

Flip `MOTOR_INVERTED['back_right']` and redeploy. If the *working*
direction flips but it still only turns one way, the firmware is
commanding both directions correctly and the fault is downstream — which
rules out software without touching a probe. If nothing changes at all,
the new constants did not reach the Pico.

---

## 8. Everyday workflow

Pico side, all in Thonny:

| Task | How |
|---|---|
| Redeploy after an edit | Right-click the changed file in the computer pane → **Upload to /**, then **Ctrl-D** in the Shell |
| Watch robot output | The **Shell** pane is the serial console. Ctrl-D restarts `main.py` |
| Restart the robot code | **Ctrl-D** (soft reboot) or the **Stop/Restart** button |
| Interrupt a running program | **Ctrl-C** in the Shell — remember this does **not** stop motors |
| Try code without deploying | Open the local file, press **F5**. Runs in RAM; gone on reboot |
| Stop the motors | **Pull power.** Nothing in software is a guaranteed stop |

PC side, in a terminal:

```bash
# run the driver station
cd pc && python app.py

# reload bindings.json without restarting the app
# (Ctrl+R in the app window)
```

Note the division: the Pico is managed entirely through Thonny, the driver
station is a normal Python app on your PC. The two talk over WiFi, so
Thonny holding the serial port does not interfere with the driver station.
