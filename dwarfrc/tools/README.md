# Host-side tests

Run the firmware's pure logic under CPython, with `mp_stubs.py` shimming
`machine` / `network` / MicroPython's `time`. Not a simulator — it checks
the maths and the driver's pin mapping, which is where sign errors hide.

```bash
python3 tools/test_logic.py    # protocol, watchdog, scheduler, bindings
python3 tools/test_drive.py    # kinematics, FOC, speed matching, TB6612
```

Worth re-running after any change to the drivetrain maths, the speed
matching, or the axis conventions in `bindings.json`.
