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
# CYW43 radio, so it is not safely readable while WiFi is up.
# TODO(hardware): wire a divider from the 5V rail to a free ADC pin
# (GP27 = ADC1 or GP28 = ADC2) if battery telemetry is wanted.
BATTERY_ADC_PIN = None
BATTERY_DIVIDER_RATIO = 3.0

# --------------------------------------------------------------- motors
PWM_FREQ_HZ = 20000              # above audible; TB6612 tolerates up to 100kHz

# TB6612FNG wiring. STBY on both drivers is tied to VCC (confirmed in
# hardware), so there is no software standby control.
#
# TODO(hardware): GP2 and GP18 are BOTH PWM slice 1 channel A on RP2350A.
# They share one compare register, so back_right and front_left cannot be
# given different speeds. Move Right PWM A from GP2 to GP5 (slice 2B) and
# update RIGHT_DRIVER["pwm_a"] below. check_pwm_conflicts() warns at boot
# until this is resolved. Not load-bearing in Phase 1 (no concrete motor
# driver exists yet) - blocking for Phase 2.
RIGHT_DRIVER = {
    "name": "right",
    "pwm_a": 2,    # <-- conflicts with left pwm_a; see TODO above
    "ain1": 4,
    "ain2": 3,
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
    "front_right": ("right", "b"),
    "back_right": ("right", "a"),
}

# Per-motor inversion, applied by the concrete driver in Phase 2. Left
# side is typically inverted on a mirrored drivebase; unverified until a
# motor actually spins, so all False for now.
MOTOR_INVERTED = {
    "front_left": False,
    "back_left": False,
    "front_right": False,
    "back_right": False,
}

# Mechanical / kinematic constants (Phase 2 - placeholders, unmeasured).
WHEEL_DIAMETER_M = None
TRACK_WIDTH_M = None
WHEEL_BASE_M = None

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
