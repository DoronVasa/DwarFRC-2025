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
PROTOCOL_VERSION = 1

# --------------------------------------------------------------- wifi
# Credentials live in secrets.py (gitignored). See secrets.example.py.
try:
    from secrets import WIFI_SSID, WIFI_PASSWORD
except ImportError:  # pragma: no cover - first-run convenience
    WIFI_SSID = "CHANGE_ME"
    WIFI_PASSWORD = "CHANGE_ME"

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
CONTROL_LOOP_PERIOD_MS = 20      # scheduler tick + failsafe evaluation
TELEMETRY_PERIOD_MS = 100        # 10Hz snapshot
BEACON_PERIOD_MS = 1000          # ~1Hz discovery broadcast
RX_POLL_MS = 2                   # UDP drain interval

# --------------------------------------------------------------- failsafe
# ~12 missed control frames at 50Hz. Generous for hotspot jitter, still
# far below "operator notices the robot kept moving".
WATCHDOG_TIMEOUT_MS = 250
# Hardware watchdog. Deliberately much longer than the software one: it
# exists only to recover from an outright firmware hang, never as the
# primary safety mechanism. Motors default off at boot, so a reset is safe.
HW_WDT_TIMEOUT_MS = 1500
HW_WDT_ENABLED = False            # set False while debugging at the REPL

# --------------------------------------------------------------- logging
LOG_QUEUE_MAX = 64               # drop-oldest beyond this
LOG_MAX_PER_SEC = 50             # token bucket; bursts cannot starve telemetry
LOG_LEVELS = ("DEBUG", "INFO", "WARN", "ERROR")
LOG_MIN_LEVEL = "INFO"
LOG_TO_CONSOLE = True            # also print() over USB serial

# --------------------------------------------------------------- i2c / sensors
I2C0_SDA = 0
I2C0_SCL = 1
I2C0_FREQ = 400000
MAG3110_INT = 28
MAG3110_ADDR = 0x0E

# Battery sensing: no divider is wired to an ADC pin in the current
# hardware. VSYS/3 on Pico 2 W is behind GP29, which is shared with the
# CYW43 radio, so it is not safely readable while WiFi is up - and VSYS
# is the BEC's regulated 5V, which would read flat while the pack sags.
# Rev 2026-09 wires an INA226 across the pack instead, which is the real
# answer; these two settings go away with it (see ROADMAP Phase 3).
BATTERY_ADC_PIN = None
BATTERY_DIVIDER_RATIO = 3.0

# ---------------------------------------------------------------------------
# *** STALE: EVERY PIN NUMBER BELOW IS THE OLD (PRE-REWIRE) HARNESS. ***
# docs/hardware/pinout.csv rev 2026-10 is the source of truth and the robot
# IS ALREADY SOLDERED TO IT. Nothing here has been updated to match yet:
#   - all seven motor PWM pins moved
#   - the 14 direction pins are no longer Pico pins at all; they live on an
#     MCP23017 at 0x20, so RIGHT_DRIVER/LEFT_DRIVER's ain1/ain2/bin1/bin2
#     stop being GPIO numbers and become expander bits
#   - two more TB6612s (mechanism + gripper), three servos, TWO RGB LEDs
#     (common anode, active low), the RSL (active high), an elevator encoder,
#     a photoresistor and an INA226 do not appear here at all
# Do not "fix" one pin in isolation: this block and the CSV must move
# together, and TB6612Motor needs the direction-bit abstraction first.
# See ROADMAP Phase 3 and ARCHITECTURE section 14.
# ---------------------------------------------------------------------------

# --------------------------------------------------------------- motors
PWM_FREQ_HZ = 20000              # above audible; TB6612 tolerates up to 100kHz

# TB6612FNG wiring, per the SUPERSEDED rev 2026-08 pinout (see header above).
# STBY on both drivers is tied to VCC, so there is no software standby
# control - Motor.stop() must drive the IN pins, never assert standby.
#
# PWM slices after the GP2 -> GP5 rewire: GP5=2B, GP13=6B, GP18=1A,
# GP26=5A. All four are on distinct slices; check_pwm_conflicts() is
# clean and stays in place as a regression guard.
RIGHT_DRIVER = {
    "name": "right",
    "pwm_a": 5,
    "ain1": 4,
    "ain2": 6,
    "pwm_b": 13,
    "bin1": 11,
    "bin2": 12,
}

LEFT_DRIVER = {
    "name": "left",
    "pwm_a": 18,
    "ain1": 20,
    "ain2": 19,
    "pwm_b": 26,
    "bin1": 21,
    "bin2": 22,
}

DRIVERS = (RIGHT_DRIVER, LEFT_DRIVER)

# Logical motor name -> (driver name, channel). Channel is "a" or "b".
MOTORS = {
    "front_left": ("left", "a"),
    "back_left": ("left", "b"),
    "front_right": ("right", "a"),
    "back_right": ("right", "b"),
}

# Per-motor inversion. On a mirrored drivebase one side is normally
# inverted; which side depends on how the leads are landed, so these are
# unverified until each wheel has been watched individually.
# BRING-UP: see docs/SETUP.md "Drivetrain bring-up" for the one-wheel-at-
# a-time procedure that sets these correctly.
MOTOR_INVERTED = {
    "front_left": False,
    "back_left": False,
    "front_right": False,
    "back_right": False,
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
MAG_READ_PERIOD_MS = 20          # every control tick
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
MAG_HARD_IRON = {"x": -448.0, "y": 853.0}
MAG_SOFT_IRON = {"x": 0.926, "y": 1.0868}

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
# Field-oriented by default. Falls back to robot-oriented automatically
# if the magnetometer is missing or unhealthy - a robot you cannot steer
# is worse than one steered in the wrong frame.
FIELD_ORIENTED_DEFAULT = True

# --------------------------------------------------------------- input shaping
# The PC already applies deadband and response curve before transmitting.
# These are a second, Pico-side clamp: never trust a remote input blindly.
DRIVE_AXIS_LIMIT = 1.0
DRIVE_MIN_OUTPUT = 0.0           # below this magnitude, output is zeroed


# --------------------------------------------------------------- helpers
def pwm_slice(gpio):
    """Return (slice, channel) for a GPIO on RP2350A (Pico 2 / Pico 2 W).

    GPIO0-29 map to 8 slices in the same pattern as RP2040: two GPIOs 16
    apart land on the same slice *and* the same channel, and therefore
    share a compare register - they cannot hold different duty cycles.
    """
    return (gpio // 2) % 8, "AB"[gpio % 2]


def check_pwm_conflicts():
    """Return a list of human-readable PWM slice collision warnings."""
    claimed = {}
    conflicts = []
    for drv in DRIVERS:
        for key in ("pwm_a", "pwm_b"):
            gpio = drv[key]
            slot = pwm_slice(gpio)
            label = "%s.%s (GP%d)" % (drv["name"], key, gpio)
            if slot in claimed:
                conflicts.append(
                    "PWM slice %d%s claimed by both %s and %s - duty cycles "
                    "are locked together" % (slot[0], slot[1], claimed[slot], label)
                )
            else:
                claimed[slot] = label
    return conflicts


def check_pwm_neighbours():
    """Report motor channels whose PWM pin shares a PWM *slice* with one of
    its own direction pins.

    In theory this is harmless: a GPIO's function select is per-pin, so a
    pin used as plain output is not affected by its slice neighbour being
    used for PWM. In practice it puts two signals of the same channel on
    one peripheral block, and it is the first thing worth ruling out if a
    channel misbehaves in a way that follows the pin rather than the
    hardware. Informational, not an error.
    """
    notes = []
    drivers = dict((d["name"], d) for d in DRIVERS)
    for motor, (driver_name, channel) in MOTORS.items():
        drv = drivers[driver_name]
        suffix = "a" if channel == "a" else "b"
        pwm = drv["pwm_%s" % suffix]
        for key in ("in1", "in2"):
            other = drv["%s%s" % (suffix, key)]
            if pwm_slice(pwm)[0] == pwm_slice(other)[0]:
                notes.append(
                    "%s: PWM GP%d (slice %d%s) shares a slice with %s GP%d "
                    "(slice %d%s)" % (
                        motor, pwm, pwm_slice(pwm)[0], pwm_slice(pwm)[1],
                        key.upper(), other, pwm_slice(other)[0],
                        pwm_slice(other)[1]))
    return notes
