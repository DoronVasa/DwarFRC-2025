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
```

They run from any directory and exit non-zero on a failure. Needs Python 3
only; the PC-side checks import `pc/input/bindings.py`, which has no Qt
dependency.

Worth re-running after any change to the drivetrain maths, the speed
matching, the axis conventions in `bindings.json` — and **after any edit
to `constants.py` or `pinout.csv`**: `test_logic.py` reads the CSV and
fails if a single pin disagrees.

`test_coral.py` builds the real `main.Robot` on a fake I2C bus and drives
it tick by tick with control frames and a hand-moved clock, the way the PC
would - so R1/R2/D-pad down, the cradle, the failsafe and the RSL are all
exercised through the production control loop, not a re-implementation of
it. Test doubles shared by the suites live in `fakes.py`.

`test_drive.py` drives the motors through a fake MCP23017 on a fake I2C
bus (`FakeMCPBus`), including a bus that dies mid-drive. That is where the
two rules in `ARCHITECTURE.md` §15 are pinned down: `stop()` never needs
the bus, and a motor whose direction write fails refuses to drive.

`motor_bench.py` is different: it runs **on the Pico**, not the host. It
drives one TB6612 channel directly with no scheduler, watchdog, inversion
or speed matching, so a multimeter can separate software faults from
wiring faults. Since rev 2026-10 it drives the IN pins through the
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
