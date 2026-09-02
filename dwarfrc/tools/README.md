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

`motor_bench.py` is different: it runs **on the Pico**, not the host. It
drives one TB6612 channel directly with no scheduler, watchdog, inversion
or speed matching, so a multimeter can separate software faults from
wiring faults. See `docs/SETUP.md` §7b.

```bash
mpremote connect COM5 fs cp tools/motor_bench.py :
mpremote connect COM5 repl
>>> import motor_bench as mb; mb.pins()
```
