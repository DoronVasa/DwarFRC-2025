# Host-side tests

Run the firmware's pure logic under CPython, with `mp_stubs.py` shimming
`machine` / `network` / MicroPython's `time`. Not a simulator — it checks
the maths and the driver's pin mapping, which is where sign errors hide.

```bash
python3 tools/test_logic.py    # pin map vs pinout.csv, pin guards, protocol,
                               # watchdog, scheduler, bindings
python3 tools/test_drive.py    # kinematics, FOC, speed matching, TB6612,
                               # MCP23017 + I2C failure behaviour, boot, bench
python3 tools/test_coral.py    # RSL, intake, cradle detector, state machine,
                               # and the whole robot driven by control frames
python3 tools/test_elevator.py # encoder, servos, INA226, elevator, arm, gripper,
                               # routines, and the whole robot vs a simulated elevator
python3 tools/test_status.py   # status LEDs (what shows when, drawing, driver) and the
                               # DS's lightbar mirror + rumble; Pico vs DS drawing parity
python3 tools/test_game.py     # the DS Game option: the match timeline and controller
                               # on a fake clock (a whole match also runs end to end
                               # against the simulated robot in test_elevator.py)
python3 tools/test_battery.py  # the DS battery warnings: levels, spikes ignored, a whole
                               # discharge, the latch, storage, never disabling
python3 tools/test_latency.py  # latency traces: the robot's receive/tick rows and trace
                               # message, and an export checked against known clocks
python3 tools/test_network.py  # the input-lag fixes: telemetry sent in steps, the tick
                               # on frame arrival (the real control loop, virtual clock),
                               # late frames dropped, repeated button events, the
                               # robot's own WiFi network on a fake network module
python3 tools/test_export.py   # the DS's Export to PlotJuggler: every telemetry and DS
                               # value has a column, robot time, the windows, the
                               # recorder, and each file read back the way PlotJuggler
                               # reads it (a port of its CSV parser)
```

They run from any directory and exit non-zero on a failure. Needs Python 3
only; the PC-side checks import `pc/input/bindings.py`, which has no Qt
dependency; `test_export.py` imports `pc/recording/`, which has none
either.

Worth re-running after any change to the drivetrain maths, the speed
matching, the axis conventions in `bindings.json` — and **after any edit
to `constants.py` or `pinout.csv`**: `test_logic.py` reads the CSV and
fails if a single pin disagrees.

`test_coral.py` builds the real `main.Robot` on a fake I2C bus and drives
it tick by tick with control frames and a hand-moved clock, the way the PC
would - so L1/L2/force EMPTY, the cradle, the failsafe and the RSL are all
exercised through the production control loop, not a re-implementation of
it. Its cradle-detector tests run on a fixed set of cradle values, so
tuning `CRADLE_DROP_FRACTION` and friends never breaks them. Test doubles
shared by the suites live in `fakes.py`.

`test_elevator.py` does the same against a **simulated elevator**
(`Plant`): every tick it reads the two servo pulses, moves a carriage
between hard stops, turns the real quadrature decoder's pins to match, and
puts stall current through a fake INA226 chip (`fakes.FakeINA226` on a
`FakeBus`) when a servo pushes against something - so homing, the safety
latch and every routine run end to end through the real drivers. Tests
that change a tuning value do it with `patched(...)` and put it back.
Its behaviour tests run on a fixed **test profile** (the spec's starting
values), so tuning `constants.py` or `routines.py` never breaks them;
the shipped values are checked separately - valid at the top, and played
through the simulator (handoff, every level, scoring) at the end.

`test_drive.py` drives the motors through a fake MCP23017 on a fake I2C
bus (`FakeMCPBus`), including a bus that dies mid-drive. That is where the
two rules in `ARCHITECTURE.md` §15 are pinned down: `stop()` never needs
the bus, and a motor whose direction write fails refuses to drive.

`motor_bench.py` and `elevator_bench.py` are different: they run **on the
Pico**, not the host. `motor_bench.py` drives one TB6612 channel directly
with no scheduler, watchdog, inversion or speed matching, so a multimeter
can separate software faults from wiring faults. Since rev 2026-10 it drives the IN pins through the
MCP23017, so the expander has to answer first — `mb.bus()` checks all
three I2C chips. Channels are named by motor (`'back_right'`) or as
`'driver.channel'` (`'mech.a'`, `'mech.b'`, `'gripper.a'`), so the
mechanism motors can be checked before they have firmware. See
`docs/SETUP.md` §6b step 0 and §7b.

```bash
# In Thonny: right-click motor_bench.py -> Upload to /
# then, in the Shell:
#   import motor_bench as mb
>>> import motor_bench as mb; mb.pins()
```

`elevator_bench.py` is the bench sketch's manual jogging on the robot:
the elevator servos, encoder, INA226 and arm driven through the same HAL
classes the firmware uses, with no scheduler or state machine. Every jog
stops on a current spike and is capped at 3 s. It is how §6d of
`docs/SETUP.md` sets the stop trim, the directions, the homing current and
the top of travel.

```bash
# In Thonny: Ctrl-C (stop main.py), right-click elevator_bench.py -> Upload to /
>>> import elevator_bench as eb; eb.status()
>>> eb.jog(0.3, 300)    # + = up; prints counts moved and peak current
```
