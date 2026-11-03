"""
DwarFRC - Pico-side constants. Single source of truth.

No other Pico-side module may contain a magic number for a pin, ID, gain,
rate or timeout. If mechanism code needs a number, it goes here first.

Timing convention: every *_MS value is milliseconds. Every timestamp on
this side is milliseconds since power-on (see clock.now_ms), never wall
clock.
"""

# --------------------------------------------------------------- identity
DEVICE_ID = "dwarfrc-pico"
PROTOCOL_VERSION = 2               # 2: button events (ARCHITECTURE.md section 25)

# --------------------------------------------------------------- wifi
# "ap": the robot makes its own WiFi network, AP_SSID, and the PC joins
# it - one hop through the air instead of two, and no phone in between
# (ARCHITECTURE.md section 25, docs/SETUP.md section 2). The robot is
# always 192.168.4.1 on it. "sta": the robot joins WIFI_SSID (the phone
# hotspot), as before.
WIFI_MODE = "ap"
AP_SSID = "DwarFRC"
# 2.4 GHz channel 1, 6 or 11 - try another if a crowded room makes it lag.
AP_CHANNEL = 6
# Credentials live in secrets.py (gitignored). See secrets.example.py.
try:
    from secrets import WIFI_SSID, WIFI_PASSWORD
except ImportError:  # pragma: no cover - first-run convenience
    WIFI_SSID = "CHANGE_ME"
    WIFI_PASSWORD = "CHANGE_ME"
# The robot's own network's password, 8+ characters. No default on
# purpose: anyone who joins can drive the robot. Without it, the network
# does not start and the log says why.
try:
    from secrets import AP_PASSWORD
except ImportError:
    AP_PASSWORD = None

WIFI_HOSTNAME = "dwarfrc"
# Power save off: the CYW43 default (PM_POWERSAVE) parks the radio between
# beacons and adds tens to hundreds of ms of latency, which is fatal for a
# 50Hz control link. Costs current; worth it.
WIFI_POWER_SAVE = False
WIFI_CONNECT_TIMEOUT_MS = 15000
WIFI_BACKOFF_MS = (1000, 2000, 5000, 10000)  # last value repeats forever
WIFI_POLL_MS = 250

# --------------------------------------------------------------- ports
# 5800-5810 is the FRC team-use block; borrowed here for familiarity.
CONTROL_PORT = 5800      # Pico listens  <- PC sends control frames
TELEMETRY_PORT = 5801    # PC listens    <- Pico sends telemetry + logs
DISCOVERY_PORT = 5802    # PC listens    <- Pico broadcasts beacons

# --------------------------------------------------------------- rates
CONTROL_LOOP_HZ = 50
CONTROL_LOOP_PERIOD_MS = 20      # the fixed tick, when TICK_ON_FRAME is False
# The control tick runs the moment a fresh control frame arrives, not at
# the next 20 ms slot - that wait was 10 ms of input lag on average
# (ARCHITECTURE.md section 25). False: the fixed 50 Hz tick, as before.
TICK_ON_FRAME = True
TICK_MIN_GAP_MS = 5              # never two ticks closer than this
TICK_FALLBACK_MS = 25            # no fresh frame this long: tick anyway (failsafe, RSL, sensors)
TICK_LATE_MS = 10                # a tick held longer than this past its time counts in loop_overruns
TELEMETRY_PERIOD_MS = 100        # 10Hz snapshot
BEACON_PERIOD_MS = 1000          # ~1Hz discovery broadcast
# The receive task sleeps on the socket and the datagram wakes it.
# False: it polls every RX_POLL_MS instead - the fallback if a firmware
# update ever breaks the wake (the robot would never see a frame, and so
# stay disabled).
RX_WAIT_ON_SOCKET = True
RX_POLL_MS = 2                   # UDP drain interval, polling only
# Garbage collection runs right after a tick once free memory falls under
# this, instead of wherever an allocation runs out (mid-receive). The heap
# is ~340 KB and the firmware allocates ~0.45 MB/s, so about twice a second.
GC_COLLECT_BELOW = 48 * 1024

# --------------------------------------------------------------- failsafe
# ~12 missed control frames at 50Hz. Generous for hotspot jitter, still
# far below "operator notices the robot kept moving".
WATCHDOG_TIMEOUT_MS = 250
# A control frame that arrives this much later than the best case is
# dropped - acting on a stale command is worse than not acting (a stalled
# radio once delivered frames 2 s old). Measured on the Pico from the PC's
# send time in the frame (control_state.FrameLateness). The best case may
# rise FRAME_DRIFT_MS_PER_S, for clock drift (~0.05 ms/s); a frame later
# than FRAME_RELEARN_LATE_MS is not a network, it is the PC's clock moving,
# and the measurement starts again.
FRAME_MAX_LATE_MS = 100
FRAME_DRIFT_MS_PER_S = 1.0
FRAME_RELEARN_LATE_MS = 10000
# Hardware watchdog. Deliberately much longer than the software one: it
# exists only to recover from an outright firmware hang, never as the
# primary safety mechanism. Motors default off at boot, so a reset is safe.
HW_WDT_TIMEOUT_MS = 1500
HW_WDT_ENABLED = False            # set False while debugging at the REPL

# --------------------------------------------------------------- latency traces
# Diagnostics for input lag (ARCHITECTURE.md section 24). Each telemetry
# message carries every control tick since the last one (tick_trace) and
# every control frame received (rx_trace), so the driver station's export
# sees 50 Hz timing, not 10 Hz. Rows beyond these caps (no PC to send to)
# drop the oldest. False sends neither - the robot behaves the same.
TRACE_ENABLED = True
TRACE_TICK_ROWS = 10             # 5 ticks per telemetry period, with slack
TRACE_RX_ROWS = 25               # 5 frames per period; bursts after a stall

# --------------------------------------------------------------- logging
LOG_QUEUE_MAX = 64               # drop-oldest beyond this
LOG_MAX_PER_SEC = 50             # token bucket; bursts cannot starve telemetry
LOG_LEVELS = ("DEBUG", "INFO", "WARN", "ERROR")
LOG_MIN_LEVEL = "INFO"
LOG_TO_CONSOLE = True            # also print() over USB serial

# ===========================================================================
# PIN MAP - rev 2026-10b, AS BUILT. Transcribed from docs/hardware/pinout.csv,
# which stays the source of truth: if a wire moves, the CSV changes first and
# this block follows it, never the other way round. Comments give the
# PHYSICAL header pin, because a wire on a GND pin is what ARCHITECTURE.md
# section 13 is about. check_pin_claims() and check_pwm_conflicts() below
# guard the two rules a typo here would break.
# ===========================================================================

# --------------------------------------------------------------- i2c bus
# One bus, three devices. Pullups are on the MAG and MCP breakouts already.
I2C0_ID = 0
I2C0_SDA = 0                     # physical pin 1
I2C0_SCL = 1                     # physical pin 2
I2C0_FREQ = 400000
MAG3110_ADDR = 0x0E              # magnetometer. INT pin deliberately not wired
MCP23017_ADDR = 0x20             # GPIO expander: all 14 motor direction pins
INA226_ADDR = 0x40               # elevator servo current + pack voltage

# If the expander stops answering, motors refuse to drive (their direction
# is unknown) and the driver retries no more often than this, so a dead or
# stuck bus costs one I2C timeout per retry window rather than one per
# direction write per tick.
MCP23017_RETRY_MS = 500

# --------------------------------------------------------------- sensors
ELEVATOR_ENCODER_A = 18          # physical pin 24. Mouse-wheel quadrature,
ELEVATOR_ENCODER_B = 20          # physical pin 26. internal pullups; COMMON->GND
                                 # (was GP19 until 2026-10b - see RIGHT_DRIVER)
CORAL_LDR_ADC_PIN = 26           # physical pin 31, ADC0. Blocked = coral present

# Battery voltage comes from the INA226's VBUS input, which taps the pack
# directly (main.read_battery). There is no ADC divider: VSYS/3 on the
# Pico 2 W is behind GP29, shared with the CYW43 radio and not safely
# readable while WiFi is up - and VSYS is the BEC's regulated 5V, which
# would read flat while the pack sags.

# --------------------------------------------------------------- motors
PWM_FREQ_HZ = 20000              # above audible; TB6612 tolerates up to 100kHz

# TB6612FNG wiring. Four drivers, all with STBY tied to VCC, so there is no
# software standby - Motor.stop() zeroes PWM and sets the IN pins, it never
# asserts standby.
#
# PWM pins are Pico GPIO numbers (ints). Direction pins are NOT Pico pins:
# they are MCP23017 bit names, "GPA0".."GPB7", spelled exactly as the CSV
# spells them. hal.output_bit.make_output() turns either form into an
# object with .value(), so a direction bit could move back to a native pin
# by writing an int here and nothing else would change.
#
# The safety property that makes the expander acceptable: with PWM at 0 a
# TB6612 channel cannot drive, whatever its IN pins hold. Every stop path
# therefore works on native PWM pins alone and survives the I2C bus dying.
LEFT_DRIVER = {                  # VM on 2S
    "name": "left",
    "pwm_a": 2,                  # physical pin 4  - front left
    "ain1": "GPA0",
    "ain2": "GPA1",
    "pwm_b": 4,                  # physical pin 6  - back left
    "bin1": "GPA2",
    "bin2": "GPA3",
}

RIGHT_DRIVER = {                 # VM on 2S
    "name": "right",
    "pwm_a": 19,                 # physical pin 25 - front right. NOT GP3:
                                 # damaged, see DAMAGED_GPIO. Same slice
                                 # and channel (1B), so nothing else moved.
    "ain1": "GPA4",
    "ain2": "GPA5",
    "pwm_b": 5,                  # physical pin 7  - back right
    "bin1": "GPA6",
    "bin2": "GPA7",
}

MECH_DRIVER = {                  # VM on the 5V BEC
    "name": "mech",
    "pwm_a": 6,                  # physical pin 9  - intake
    "ain1": "GPB0",
    "ain2": "GPB1",
    "pwm_b": 7,                  # physical pin 10 - straightinator
    "bin1": "GPB2",
    "bin2": "GPB3",
}

GRIPPER_DRIVER = {               # VM on the 5V BEC. Channel B unused.
    "name": "gripper",
    "pwm_a": 8,                  # physical pin 11 - gripper roller
    "ain1": "GPB4",
    "ain2": "GPB5",
    "pwm_b": None,
    "bin1": None,
    "bin2": None,
}

DRIVERS = (LEFT_DRIVER, RIGHT_DRIVER, MECH_DRIVER, GRIPPER_DRIVER)

# Logical motor name -> (driver name, channel). Channel is "a" or "b".
# Two groups, because they live on different rails (drivetrain on 2S,
# mechanisms on the 5V BEC) and only the drivetrain is speed-matched:
# MOTOR_FREE_RPM / MOTOR_MIN_DUTY / MOTOR_INVERTED below describe the
# drivetrain only, and a number for one group means nothing for the other.
DRIVE_MOTORS = {
    "front_left": ("left", "a"),
    "back_left": ("left", "b"),
    "front_right": ("right", "a"),
    "back_right": ("right", "b"),
}

MECHANISM_MOTORS = {
    "intake": ("mech", "a"),
    "straightinator": ("mech", "b"),
    "gripper": ("gripper", "a"),
}

# Per-motor inversion. On a mirrored drivebase one side is normally
# inverted; which side depends on how the leads are landed, so these are
# unverified until each wheel has been watched individually.
# All-False verified on the rev 2026-10b harness by driving the robot
# from the driver station (all four wheels turn the right way).
# BRING-UP: see docs/SETUP.md "Drivetrain bring-up" for the one-wheel-at-
# a-time procedure that sets these correctly.
MOTOR_INVERTED = {
    "front_left": False,
    "back_left": True,
    "front_right": True,
    "back_right": True,
}

# Motor brake behaviour on stop(). True = short brake (both IN pins high),
# False = coast. Brake is the safer default: a disabled robot should not
# keep rolling. Note the TB6612 short-brakes during the PWM off-time
# regardless, which is what makes low-duty control reasonably linear.
MOTOR_BRAKE_ON_STOP = True

# --------------------------------------------------------------- speed match
# Free speed per motor, ON THE RAIL THAT MOTOR RUNS ON. Rev 2026-09b puts
# the drivetrain on the 2S pack (7.4V nom / 8.4V full) and leaves the
# mechanism motors on the 5V BEC - these are 6V N20s, overvolted on
# purpose; see docs/PROJECT_CONTEXT.md "Power". Free speed scales with
# supply voltage, so numbers from a 5V bench run do not carry over, and
# values for motors on different rails are not comparable.
# These are the numbers everything else is derived from - when all four
# match, set them equal (or flip SPEED_MATCH_ENABLED to False) and
# nothing else changes. Matching is a ratio between two motors on one
# rail, so the rail itself cancels out.
MOTOR_FREE_RPM = {
    "front_left": 500.0,
    "back_left": 500.0,
    "front_right": 500.0,
    "back_right": 500.0,
}

# When True, every wheel is scaled to the speed of the SLOWEST wheel so
# the robot tracks straight, because a mecanum base whose wheels disagree
# does not translate, it curves.
# All four motors match today, so every scale is 1.0 and this is a no-op.
# It stays True on purpose: leaving it on means an unequal entry above is
# compensated automatically instead of silently curving the robot.
SPEED_MATCH_ENABLED = True

# Stiction feedforward: the duty at which each motor *just* starts to
# turn under load. Measured, not guessed - 0.0 means "not yet measured",
# which is safe but makes low-speed control mushy. Rail-dependent like
# MOTOR_FREE_RPM: a higher supply breaks stiction at a lower duty, so
# measure these on 2S for the drivetrain. See docs/SETUP.md.
MOTOR_MIN_DUTY = {
    "front_left": 0.0,
    "back_left": 0.0,
    "front_right": 0.0,
    "back_right": 0.0,
}

# Mechanical / kinematic constants - still unmeasured. The drivetrain
# uses the normalized mecanum form, which does not need them; they are
# only required for real odometry or m/s setpoints.
WHEEL_DIAMETER_M = None
TRACK_WIDTH_M = None
WHEEL_BASE_M = None

# --------------------------------------------------------------- magnetometer
MAG_ENABLED = True
MAG_WHO_AM_I = 0xC4
MAG_READ_PERIOD_MS = 15          # every control tick (they are ~20 ms apart, not exactly)
MAG_STALE_MS = 300               # no good sample in this long -> unhealthy

# Heading sign and zero. The magnetic vector rotates opposite to the
# robot in the body frame, so CCW-positive heading needs a sign flip.
# BRING-UP: rotate the robot counter-clockwise. If heading_deg goes DOWN,
# flip this sign.
MAG_HEADING_SIGN = -1.0
MAG_HEADING_OFFSET_DEG = 0.0     # mounting rotation of the sensor vs chassis

# Hard-iron offsets in raw LSB, subtracted before computing heading.
# Produced by the in-robot calibration routine (hold the calibrate
# binding and spin the robot slowly through two full turns); the values
# it prints go here.
MAG_HARD_IRON = {"x": -1167.0, "y": 1070.0}
MAG_SOFT_IRON = {"x": 1.0206, "y": 0.9802}

# Heading low-pass, applied to the unit vector so it is wrap-safe.
# 1.0 = no filtering, lower = smoother and laggier.
MAG_FILTER_ALPHA = 0.30

# Disturbance rejection. MAG3110 is 0.10 uT/LSB and Earth's field is
# 25-65 uT, so a sane horizontal magnitude is roughly 150-800 LSB.
# Outside this the reading is being swamped - by motor current, a magnet,
# or a steel table - and heading is not trustworthy.
MAG_FIELD_MIN_LSB = 120.0
MAG_FIELD_MAX_LSB = 1200.0

# --------------------------------------------------------------- drive
# Robot-oriented at boot - the human's preference (2026-10); R3 toggles
# field-oriented. Field-oriented falls back to robot-oriented automatically
# if the magnetometer is missing or unhealthy - a robot you cannot steer
# is worse than one steered in the wrong frame.
FIELD_ORIENTED_DEFAULT = False

# --------------------------------------------------------------- input shaping
# The PC already applies deadband and response curve before transmitting.
# These are a second, Pico-side clamp: never trust a remote input blindly.
DRIVE_AXIS_LIMIT = 1.0
DRIVE_MIN_OUTPUT = 0.0           # below this magnitude, output is zeroed


# --------------------------------------------------------------- coral path
# Intake + straightinator (MECH TB6612, 5V BEC). They always run together.
# Every *_SPEED is a fraction of full duty, 0..1. The DIRECTION comes from
# the action (L2 pulls in, the pickup reverse and L1 push out), never from
# the sign of these numbers; check_fractions() warns at boot if one is
# outside 0..1.
#
# Inversion: True flips that motor's direction. BRING-UP: hold L2 on blocks
# and watch each motor - anything pushing coral OUT gets flipped here.
# The gripper: + must pull a coral IN (see "gripper" below).
MECHANISM_INVERTED = {
    "intake": True,
    "straightinator": False,
    "gripper": False,
}

# L2 held: pull coral in. Only while the robot is EMPTY.
INTAKE_SPEED = 0.4
STRAIGHTINATOR_SPEED = 1.0

# The moment the cradle flags a coral, both run backwards for this long -
# so if two coral came in at once, the first stays in the cradle and the
# second is spat back out. L2 cannot interrupt it.
PICKUP_REVERSE_MS = 250
PICKUP_REVERSE_INTAKE_SPEED = 0.4
PICKUP_REVERSE_STRAIGHTINATOR_SPEED = 0.5

# L1 held: manual unjam, both backwards. Separate from the pickup reverse
# on purpose. Starting values only - nobody has tuned these yet.
UNJAM_INTAKE_SPEED = 0.4
UNJAM_STRAIGHTINATOR_SPEED = 1.0

# --------------------------------------------------------------- cradle
# Coral detection by a DROP in ambient light, not a fixed threshold: no LED
# shines on the cradle, so "dark" depends on the room. The firmware keeps a
# running estimate of ambient (the baseline) and flags a coral when the
# photoresistor reading falls well below it and stays there.
# Higher reading = brighter (LDR to 3V3, 10k to GND, junction on GP26).
#
# The two knobs that define the "spike":
CRADLE_DROP_FRACTION = 0.2       # how far below ambient: 0.5 = half as bright
CRADLE_DROP_MS = 100             # ...and for how long, continuously
#
# Tuning for the baseline itself - leave these alone unless the plot says
# otherwise. Ambient follows the light DOWN slowly, so a coral's sudden
# shadow is measured against the room as it was a moment ago, while a
# room slowly dimming is not mistaken for a coral. It follows UP quickly,
# so the cradle is ready again soon after a coral leaves it.
CRADLE_BASELINE_FALL_MS = 5000   # time constant going darker
CRADLE_BASELINE_RISE_MS = 250    # time constant going brighter
CRADLE_REARM_MS = 300            # light back above the drop line this long
                                 # before another coral can be flagged
CRADLE_MIN_AMBIENT = 1500        # below this (of 65535) the room is too dark
                                 # to see a shadow: detection pauses, and
                                 # telemetry says so (cradle_dark)
CRADLE_SAMPLES = 5               # ADC reads per tick, median taken

# --------------------------------------------------------------- servos
# 50 Hz, 1-2 ms pulses, 3.3V signal on all three. V+ differs per servo
# (elevator on 2S through the INA226 shunt, arm on the BEC) - that is
# wiring, not code. Slices 5 and 7 are therefore 50 Hz: nothing else may
# PWM on them, which is why spares GP11 and GP27 are digital-only.
SERVO_FREQ_HZ = 50
ARM_SERVO_PIN = 10               # physical pin 14 - TowerPro 9g, takes an ANGLE
ELEVATOR_SERVO_L_PIN = 14        # physical pin 19 - TK320MG, takes a SPEED
ELEVATOR_SERVO_R_PIN = 15        # physical pin 20 - TK320MG, takes a SPEED

# --------------------------------------------------------------- elevator
# Two TK320MG continuous-rotation servos that face each other, so one runs
# mirrored. The pulse sets SPEED: the stop pulse is stop, stop +/- RANGE is
# full speed. Positive elevator speed = UP.
# BRING-UP with tools/elevator_bench.py: jog up - if the carriage goes down
# flip BOTH entries; if the two servos fight each other flip ONE.
ELEVATOR_SERVO_INVERTED = {"left": False, "right": True}
# Stop pulse per servo. A servo that creeps at "stop" needs its own trimmed
# (eb.neutral() holds both at stop so you can see it).
ELEVATOR_SERVO_STOP_US = {"left": 1500, "right": 1500}
ELEVATOR_SERVO_RANGE_US = 500

# Position is in encoder counts from home (0 = bottom). The decoder counts
# every valid quadrature transition exactly as the bench sketch did, so
# bench numbers carry over. Counts must RISE as the elevator rises.
ELEVATOR_ENCODER_INVERTED = True
ELEVATOR_MAX_COUNTS = 47         # top of travel; targets clamp here. MEASURE IT.

# Closed loop, from the bench sketch: within TOLERANCE is "arrived", speed
# ramps down over PROP_BAND, and never drops below MIN_DRIVE (stiction).
ELEVATOR_TOLERANCE_COUNTS = 1
ELEVATOR_PROP_BAND_COUNTS = 8
ELEVATOR_MIN_DRIVE = 0.3
ELEVATOR_MOVE_TIMEOUT_MS = 8000  # a routine step slower than this faults (bench: 8000)

# --------------------------------------------------------------- homing
# The elevator DOWN at HOMING_SPEED - the arm swinging to its homing angle
# at the same time - until the servo current stays at or above
# HOMING_CURRENT_A for HOMING_CURRENT_MS: the bottom hard stop. That spot
# becomes count 0.
# Runs on every enable, after every scoring routine, and on the home
# button (D-pad down), and as any routine step written Step(elevator=HOME).
# Starting values from the bench sketch; re-tune on 2S with the current plot.
HOMING_SPEED = 1
HOMING_ARM_ANGLE = 180            # arm while homing, robot EMPTY
HOMING_ARM_ANGLE_WITH_CORAL = 90 # arm while homing, coral possibly held
HOMING_CURRENT_A = 0.7
HOMING_CURRENT_MS = 80
HOMING_TIMEOUT_MS = 10000        # no spike by then: fault

# --------------------------------------------------------------- safety
# Any OTHER current spike - outside homing - stops the elevator and latches
# a fault. Only the home button clears it, and that re-homes: never automatic.
# Held longer than the homing spike so a start-up surge is not a jam.
SAFETY_CURRENT_A = 0.8
SAFETY_CURRENT_MS = 750

# --------------------------------------------------------------- INA226
# Current = shunt voltage / INA226_SHUNT_OHMS, the resistor actually fitted
# (read it off the board: "R100" = 0.1). The chip measures +/-81.92 mV, so
# a 0.1 ohm shunt pins at 0.82 A: every current threshold must stay below
# that or it can never trip - check_fractions() warns if one does not.
INA226_SHUNT_OHMS = 0.1
INA226_RETRY_MS = 500            # a lost sensor is retried this often
INA226_STALE_MS = 100            # moving with no reading this long = fault

# --------------------------------------------------------------- arm
# TowerPro 9g positional servo. Angles map to pulses the way Arduino's
# Servo library does (544-2400 us), so the bench sketch's angles carry over.
ARM_MIN_US = 544
ARM_MAX_US = 2400
ARM_MIN_ANGLE = 0                # every target is clamped to these
ARM_MAX_ANGLE = 180
# No position feedback: the firmware moves the commanded angle at
# (speed x ARM_MAX_DEG_PER_S) and calls it arrived ARM_SETTLE_MS after the
# command gets there.
ARM_MAX_DEG_PER_S = 600
ARM_SETTLE_MS = 150

# --------------------------------------------------------------- gripper
# Roller on GRIPPER TB6612 channel A. Speeds in routines are SIGNED: +
# pulls a coral in, - pushes it out. In a coral-holding pose it runs at
# GRIPPER_HOLD_SPEED (0 = off).
GRIPPER_HOLD_SPEED = 0.0
# R1 held: the gripper runs OUT at this speed (0..1) in any state, on top of
# whatever the scoring end is doing - for a coral the state machine does not
# know is there. Nothing else changes: not the state, not the elevator.
GRIPPER_EJECT_SPEED = 1.0
# L3 held: the gripper runs IN - its normal direction, as in the handoff -
# at this speed (0..1), the same way: any state, on top of whatever is
# running, nothing else changes. Both held: the one pressed last wins.
GRIPPER_FORWARD_SPEED = 1.0

# --------------------------------------------------------------- handoff
# Cradle flags a coral -> the pickup reverse runs -> HANDOFF_DELAY_MS after
# the flag, the handoff routine starts (pico/routines.py). 0 = at once,
# overlapping the reverse. Default: just after PICKUP_REVERSE_MS.
HANDOFF_DELAY_MS = 0

# --------------------------------------------------------------- game
# The driver station's Game option starts every match with a preloaded
# coral. Where it is, and so the state the robot starts the match in:
#   "CORAL_IN_GRIPPER"  in the gripper. The auto enable homes with the
#                       with-coral arm angle, then the robot sits in
#                       CORAL_IN_GRIPPER's pose. UNTESTED on the robot, and
#                       a little risky the way it is built (2026-10).
#   "HANDOFF"           in the cradle. The auto enable homes, then the
#                       handoff runs. Tested.
GAME_PRELOAD_STATE = "CORAL_IN_GRIPPER"

# --------------------------------------------------------------- status lights
# Both RGB LEDs are COMMON ANODE: a leg lights when its pin goes LOW, so
# every duty is inverted and duty_u16(0) is FULL brightness. The RSL is a
# discrete LED wired the other way round, active high. Whatever drives
# these reads the polarity from here instead of hard-coding it.
RGB_PWM_FREQ_HZ = 1000
RGB_ACTIVE_LOW = True
RGB1_PINS = {"r": 12, "g": 13, "b": 9}     # physical pins 16, 17, 12
RGB2_PINS = {"r": 28, "g": 16, "b": 17}    # physical pins 34, 21, 22
# LED 1's blue leg shares slice 4 with the gripper roller, whose 20 kHz
# sets the slice frequency. Brightness follows duty, so this is invisible.
RGB1_BLUE_FREQ_HZ = PWM_FREQ_HZ
# The two red legs (GP12, GP28) are both slice 6 channel A: one compare
# register, so they ALWAYS show the same duty. That is intended - see
# PWM_SHARED_OK below. Green and blue must be written twice.

# What the two status LEDs show (status_leds.py): name -> ((r, g, b), blink
# Hz), 0 Hz = solid. From the human's table (2026-10). Convention: solid =
# a state, 4 Hz = an action, 10 Hz = a routine, 20 Hz = a warning. The
# first that applies wins: disabled (the rainbow), ELEVATOR_STOPPED,
# HANDOFF (the whole state - homing inside it included), a level's
# SCORING routine, HOMING, INTAKE (L2 or L1 running the intake), then the
# state itself. The driver station mirrors all of it on the controller.
STATUS_LEDS = {
    "EMPTY":            ((0, 0, 255), 0),       # blue
    "INTAKE":           ((255, 0, 255), 4),     # purple
    "HANDOFF":          ((255, 0, 0), 10),      # red
    "CORAL_IN_GRIPPER": ((255, 0, 0), 0),       # red
    "L1":               ((0, 128, 255), 0),     # light blue
    "L1_SCORING":       ((0, 128, 255), 10),
    "L2":               ((255, 255, 0), 0),     # yellow
    "L2_SCORING":       ((255, 255, 0), 10),
    "L3":               ((0, 255, 0), 0),       # green
    "L3_SCORING":       ((0, 255, 0), 10),
    "L4":               ((0, 255, 255), 0),     # teal
    "L4_SCORING":       ((0, 255, 255), 10),
    "HOMING":           ((128, 255, 0), 10),    # bright yellow-green
    "ELEVATOR_STOPPED": ((255, 100, 0), 20),    # orange: the safety latch
}
# Disabled: every colour in turn, once round the wheel in this long.
STATUS_RAINBOW_MS = 6000
STATUS_LED_BRIGHTNESS = 1.0      # 0..1, scales every colour (controller too)
# The LEDs are redrawn this often, on their own task: the 50 Hz control
# tick is too coarse to draw a 20 Hz blink evenly.
STATUS_LED_PERIOD_MS = 10
RSL_PIN = 22                     # physical pin 29. Plain digital - NEVER PWM it:
RSL_ACTIVE_LOW = False           # slice 3A would output the intake's duty.

# The Pico's own onboard LED mirrors the RSL exactly. On a Pico 2 W it
# hangs off the CYW43 radio chip, not a GPIO, so it is addressed by name.
ONBOARD_LED_PIN = "LED"

# RSL pattern, as on an FRC robot: solid ON while disabled, blinking while
# enabled. FRC publishes no blink rate - WPILib's docs say only "blinking",
# and the roboRIO generates it inside its closed FPGA image (checked
# 2026-10, see ARCHITECTURE.md section 17). 200 / 200 is the timing the
# human chose on the robot and confirmed as correct (2026-10).
# Each enable starts with an OFF phase, so enabling is visible at once.
RSL_ON_MS = 200
RSL_OFF_MS = 200

# Unclaimed, for reference only: GP11, GP21, GP27. None of them can carry
# an independent PWM (see PROJECT_CONTEXT "PWM slice allocation").

# --------------------------------------------------------------- helpers
# GPIOs the Pico 2 W's CYW43 radio owns. Never claimable from here.
RADIO_GPIO = (23, 24, 25, 29)

# GPIOs on THIS board that are physically broken. GP3 drives high but not
# low (found 2026-10b, ARCHITECTURE.md section 16): as a PWM output it
# averages ~2.5V whatever the duty, and the TB6612 reads that as "always
# on". It is unconnected and check_pin_claims() refuses any use of it.
# A replacement Pico would make this empty again.
DAMAGED_GPIO = (3,)

# Compare registers shared on purpose. Any other pair of PWM outputs on
# the same slice AND channel is a bug: their duties are locked together.
PWM_SHARED_OK = (("rgb1.r", "rgb2.r"),)


def pwm_slice(gpio):
    """Return (slice, channel) for a GPIO on RP2350A (Pico 2 / Pico 2 W).

    GPIO0-29 map to 8 slices in the same pattern as RP2040: two GPIOs 16
    apart land on the same slice *and* the same channel, and therefore
    share a compare register - they cannot hold different duty cycles.
    """
    return (gpio // 2) % 8, "AB"[gpio % 2]


# Every speed that must be a 0..1 fraction (see the coral path section).
SPEED_FRACTIONS = (
    "INTAKE_SPEED", "STRAIGHTINATOR_SPEED",
    "PICKUP_REVERSE_INTAKE_SPEED", "PICKUP_REVERSE_STRAIGHTINATOR_SPEED",
    "UNJAM_INTAKE_SPEED", "UNJAM_STRAIGHTINATOR_SPEED",
    "HOMING_SPEED", "ELEVATOR_MIN_DRIVE", "GRIPPER_EJECT_SPEED",
    "GRIPPER_FORWARD_SPEED",
)


def check_fractions():
    """Return warnings for tuning values outside their legal range. A
    negative speed would silently reverse an action, so it is reported
    rather than quietly clamped."""
    problems = []
    g = globals()
    for name in SPEED_FRACTIONS:
        value = g[name]
        if not 0.0 <= value <= 1.0:
            problems.append("%s = %r is outside 0..1 - direction comes from "
                            "the action, not the sign" % (name, value))
    if not 0.0 < CRADLE_DROP_FRACTION < 1.0:
        problems.append("CRADLE_DROP_FRACTION = %r must be between 0 and 1"
                        % CRADLE_DROP_FRACTION)
    if RSL_ON_MS <= 0 or RSL_OFF_MS <= 0:
        problems.append("RSL_ON_MS and RSL_OFF_MS must both be positive")
    if not -1.0 <= GRIPPER_HOLD_SPEED <= 1.0:
        problems.append("GRIPPER_HOLD_SPEED = %r is outside -1..1"
                        % GRIPPER_HOLD_SPEED)
    # A threshold the INA226 can never read is a limit that never trips.
    clip_a = 0.08192 / INA226_SHUNT_OHMS
    for name in ("HOMING_CURRENT_A", "SAFETY_CURRENT_A"):
        if globals()[name] >= clip_a:
            problems.append("%s = %r A but a %r ohm shunt reads at most "
                            "%.2f A - it can never trip"
                            % (name, globals()[name], INA226_SHUNT_OHMS,
                               clip_a))
    for name, entry in STATUS_LEDS.items():
        try:
            (r, g, b), hz = entry
            ok = all(0 <= c <= 255 for c in (r, g, b)) and hz >= 0
        except (TypeError, ValueError):
            ok = False
        if not ok:
            problems.append("STATUS_LEDS[%r] = %r: want ((r, g, b) 0..255, "
                            "blink Hz >= 0)" % (name, entry))
    if not 0.0 <= STATUS_LED_BRIGHTNESS <= 1.0 or STATUS_RAINBOW_MS <= 0:
        problems.append("STATUS_LED_BRIGHTNESS must be 0..1 and "
                        "STATUS_RAINBOW_MS positive")
    if not ARM_MIN_ANGLE <= HOMING_ARM_ANGLE <= ARM_MAX_ANGLE or not (
            ARM_MIN_ANGLE <= HOMING_ARM_ANGLE_WITH_CORAL <= ARM_MAX_ANGLE):
        problems.append("a HOMING_ARM_ANGLE is outside ARM_MIN/MAX_ANGLE")
    if GAME_PRELOAD_STATE not in ("CORAL_IN_GRIPPER", "HANDOFF"):
        problems.append("GAME_PRELOAD_STATE = %r: want \"CORAL_IN_GRIPPER\" "
                        "or \"HANDOFF\" - the game will preload HANDOFF"
                        % (GAME_PRELOAD_STATE,))
    return problems


def pwm_outputs():
    """Every PWM output in the pin map, as [(label, gpio, freq_hz)]."""
    outputs = []
    for drv in DRIVERS:
        for ch in ("a", "b"):
            gpio = drv["pwm_%s" % ch]
            if gpio is not None:
                outputs.append(("%s.pwm_%s" % (drv["name"], ch), gpio,
                                PWM_FREQ_HZ))
    for label, gpio in (("arm_servo", ARM_SERVO_PIN),
                        ("elevator_servo_l", ELEVATOR_SERVO_L_PIN),
                        ("elevator_servo_r", ELEVATOR_SERVO_R_PIN)):
        outputs.append((label, gpio, SERVO_FREQ_HZ))
    for led, pins in (("rgb1", RGB1_PINS), ("rgb2", RGB2_PINS)):
        for leg in ("r", "g", "b"):
            freq = RGB_PWM_FREQ_HZ
            if led == "rgb1" and leg == "b":
                freq = RGB1_BLUE_FREQ_HZ
            outputs.append(("%s.%s" % (led, leg), pins[leg], freq))
    return outputs


def check_pwm_conflicts():
    """Return human-readable warnings for the two PWM slice rules.

    1. Two outputs on the same slice AND channel share a compare register
       and cannot hold different duties (unless listed in PWM_SHARED_OK).
    2. Both channels of a slice share one frequency, so a 20 kHz motor
       and a 50 Hz servo can never share a slice.
    """
    conflicts = []
    by_slot = {}
    by_slice = {}
    for label, gpio, freq in pwm_outputs():
        slot = pwm_slice(gpio)
        tag = "%s (GP%d)" % (label, gpio)

        first = by_slot.get(slot)
        if first is None:
            by_slot[slot] = (label, tag)
        elif ((first[0], label) not in PWM_SHARED_OK
              and (label, first[0]) not in PWM_SHARED_OK):
            conflicts.append(
                "PWM slice %d%s claimed by both %s and %s - duty cycles "
                "are locked together" % (slot[0], slot[1], first[1], tag))

        first = by_slice.get(slot[0])
        if first is None:
            by_slice[slot[0]] = (freq, tag)
        elif first[0] != freq:
            conflicts.append(
                "PWM slice %d runs %s at %dHz and %s at %dHz - both channels "
                "of a slice share one frequency" % (
                    slot[0], first[1], first[0], tag, freq))
    return conflicts


def pin_claims():
    """Every native GPIO the pin map uses, as [(label, gpio)]."""
    claims = [("i2c.sda", I2C0_SDA), ("i2c.scl", I2C0_SCL),
              ("rsl", RSL_PIN),
              ("elevator_encoder_a", ELEVATOR_ENCODER_A),
              ("elevator_encoder_b", ELEVATOR_ENCODER_B),
              ("coral_ldr", CORAL_LDR_ADC_PIN)]
    claims.extend((label, gpio) for label, gpio, _ in pwm_outputs())
    for label, spec in direction_bits():
        if isinstance(spec, int):
            claims.append((label, spec))
    return claims


def direction_bits():
    """Every TB6612 direction input in the pin map, as [(label, spec)].
    A spec is a native GPIO (int) or an MCP23017 bit name ("GPA0")."""
    bits = []
    for drv in DRIVERS:
        for key in ("ain1", "ain2", "bin1", "bin2"):
            spec = drv[key]
            if spec is not None:
                bits.append(("%s.%s" % (drv["name"], key), spec))
    return bits


def check_pin_claims():
    """Return warnings for a pin map that cannot be what is wired: a GPIO
    or expander bit claimed twice, a GPIO the radio owns, or one listed
    as damaged."""
    problems = []
    seen = {}
    for label, gpio in pin_claims():
        if gpio in RADIO_GPIO or not 0 <= gpio <= 29:
            problems.append("%s claims GP%d, which is not a usable GPIO on "
                            "a Pico 2 W" % (label, gpio))
        if gpio in DAMAGED_GPIO:
            problems.append("%s claims GP%d, which is damaged on this board "
                            "(see DAMAGED_GPIO)" % (label, gpio))
        if gpio in seen:
            problems.append("GP%d claimed by both %s and %s"
                            % (gpio, seen[gpio], label))
        else:
            seen[gpio] = label
    seen = {}
    for label, spec in direction_bits():
        if isinstance(spec, int):
            continue
        if spec in seen:
            problems.append("expander %s claimed by both %s and %s"
                            % (spec, seen[spec], label))
        else:
            seen[spec] = label
    return problems

