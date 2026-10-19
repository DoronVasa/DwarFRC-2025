"""
DwarFRC firmware entry point.

Boot order matters: motors are constructed stopped, the failsafe is armed
before any network task starts, and the control loop treats "have not
heard from the PC yet" identically to "PC went away". There is no window
in which a stale or absent link leaves outputs live.

Tasks:
  task_wifi       connect + supervise, backoff retry, forever
  task_receive    drain UDP, update ControlState only
  task_beacon     1Hz discovery broadcast
  task_telemetry  10Hz snapshot
  task_logs       drain the log queue, rate-limited
  control_loop    50Hz: failsafe -> scheduler -> hardware WDT feed
"""

try:
    import asyncio
except ImportError:
    import uasyncio as asyncio

import gc
import machine
import sys

import constants
from clock import now_ms, ticks_us, us_since
from comms.link import Link
from comms.watchdog import LinkWatchdog
from command_based import scheduler as scheduler_module
from control_state import ControlState
from hal.motor import Motor
from hal.signal_light import SignalLight
from status_leds import StatusLights, choose_for
import routines
from commands.routine import check_routines
from robot_container import RobotContainer
from telemetry import Telemetry


class Robot:
    def __init__(self):
        self.state = ControlState()
        self.telemetry = Telemetry()
        self.link = Link(self.state, self.telemetry)
        self.telemetry.attach(self.link)
        self.watchdog = LinkWatchdog()
        self.scheduler = scheduler_module.get_instance()
        self.container = RobotContainer(self.scheduler, self.state,
                                        self.telemetry)

        self.wdt = None
        self.signal_light = None      # built first thing in setup()
        self.status_lights = None     # ...and the status LEDs straight after
        self.enabled = False          # effective state, after failsafe
        self.failsafe = True          # starts true: nothing heard yet
        # The robot is disabled because the LINK dropped, and nothing has
        # said "disabled" since. If it re-enables, that is the link coming
        # back, not the operator: the state machine resumes without homing.
        self.disabled_by_link = False
        self.loop_hz = 0.0
        self._loop_count = 0
        self._loop_window_start = now_ms()
        self._loop_overruns = 0
        self.tick_trace = []          # latency diagnostics, see _trace_tick
        self.tick_trace_dropped = 0

        self._register_telemetry()

    # ------------------------------------------------------------- setup
    def _register_telemetry(self):
        t = self.telemetry
        t.add_state_provider(lambda: {
            "enabled": self.enabled,
            "failsafe": self.failsafe,
            "link_ok": not self.watchdog.tripped,
            "wifi": self.link.connected,
            "wifi_rssi": self.link.rssi(),
            "rsl_on": self.signal_light.lit if self.signal_light else None,
        })
        t.add_provider(lambda: {
            "loop_hz": round(self.loop_hz, 1),
            "loop_overruns": self._loop_overruns,
            "ctl_seq": self.state.seq,
            "ctl_age_ms": self.state.age_ms(now_ms()),
            "drive": {
                "vx": round(self.state.vx, 3),
                "vy": round(self.state.vy, 3),
                "omega": round(self.state.omega, 3),
            },
            "outputs": Motor.outputs(),
            "rx": {
                "ok": self.state.frames_rx,
                "invalid": self.state.frames_invalid,
                "stale": self.state.frames_stale_dropped,
                "tx_err": self.link.tx_errors,
            },
            "battery_v": self.read_battery(),
            "wdt_trips": self.watchdog.trip_count,
        })
        t.add_trace_provider(self.link.diagnostics)
        t.add_trace_provider(self._trace_values)
        t.add_provider(self.container.telemetry_data)
        t.add_provider(self.scheduler.telemetry)

    def read_battery(self):
        """Pack voltage from the INA226's VBUS (it taps the pack directly)."""
        ina = self.container.ina226
        if ina is None or not ina.healthy or ina.bus_v is None:
            return None
        return round(ina.bus_v, 2)

    def setup(self):
        # The RSL goes solid ("on and disabled") before anything else, so
        # the light is truthful from the first moment the firmware runs.
        self.signal_light = SignalLight()
        # Common anode: every leg is built already OFF, before anything
        # that could raise leaves them at full brightness.
        self.status_lights = StatusLights(telemetry=self.telemetry)
        self.telemetry.add_provider(self.status_lights.telemetry)
        gc.collect()
        self.telemetry.log("INFO", "boot: %s proto=%d" % (
            constants.DEVICE_ID, constants.PROTOCOL_VERSION))

        # The pin map was transcribed by hand from pinout.csv, and the
        # tuning values are edited by hand too. These catch the mistakes
        # that would not otherwise announce themselves.
        for warning in (constants.check_pin_claims()
                        + constants.check_pwm_conflicts()
                        + constants.check_fractions()
                        + check_routines(routines.POSES, routines.HANDOFF,
                                         routines.SCORE)):
            self.telemetry.log("WARN", warning)

        # Builds the I2C bus and the MCP23017 direction expander, then the
        # drivetrain (four TB6612 channels + the magnetometer), registers
        # it with the scheduler, sets its default command, and binds the
        # logical actions. Every motor is constructed stopped.
        self.container.setup()
        Motor.stop_all()
        self.telemetry.log("INFO", "%d motors, %d subsystems"
                           % (len(Motor.all()), len(self.scheduler.subsystems)))

        if constants.HW_WDT_ENABLED:
            self.wdt = machine.WDT(timeout=constants.HW_WDT_TIMEOUT_MS)
            self.telemetry.log("INFO", "hw wdt armed %dms" % constants.HW_WDT_TIMEOUT_MS)
        else:
            # Convenient on the bench, but it removes the last line of
            # defence against an outright firmware hang. Say so out loud
            # rather than letting it be forgotten in constants.py.
            self.telemetry.log("WARN", "hardware watchdog DISABLED - bench mode. "
                                       "Re-enable before driving unattended.")

    # ------------------------------------------------------- safety path
    def enforce_safe_state(self):
        """Actively make everything inert. Called every tick while
        disabled or failsafed - not once on the transition."""
        Motor.stop_all()
        self.scheduler.stop_all_subsystems()

    def control_tick(self):
        t = now_ms()

        stale, changed = self.watchdog.update(self.state, t)
        if changed:
            if stale:
                self.telemetry.log("WARN", "link stale (%dms) - failsafe, motors zeroed"
                                   % self.watchdog.timeout_ms)
                self.state.zero_inputs()
            else:
                self.telemetry.log("INFO", "link acquired seq=%d" % self.state.seq)
        self.failsafe = stale

        # A stale link overrides whatever enabled value was last received.
        want_enabled = self.state.enabled and not stale
        resumed = False
        if want_enabled != self.enabled:
            self.enabled = want_enabled
            self.telemetry.log("INFO", "state -> %s" %
                               ("ENABLED" if want_enabled else "DISABLED"))
            if want_enabled:
                resumed = self.disabled_by_link
            else:
                self.state.zero_inputs()
            self.disabled_by_link = not want_enabled and stale
        elif not stale and not self.state.enabled:
            # A frame says disabled - the operator, or the driver station's
            # own link-lost disable (pc/ui/enable_toggle.py, after 1 s). The
            # next enable is theirs, and homes as usual.
            self.disabled_by_link = False
        self.scheduler.set_enabled(self.enabled)
        # Driven from the same effective state the failsafe just decided,
        # never from what the PC asked for. Before anything below can raise.
        self.signal_light.update(self.enabled, t)

        self.container.poll(self.enabled, resumed)

        # Order is load-bearing: zero first, then run commands. When
        # disabled, commands do not run at all and the zeroing above is
        # the last word on every output.
        if not self.enabled:
            self.enforce_safe_state()

        self.scheduler.run()
        # What the status LEDs show, from the same effective state as the
        # RSL; task_status_lights draws it.
        self.status_lights.select(choose_for(self.enabled, self.container))

        self._loop_count += 1
        window = t - self._loop_window_start
        if window >= 1000:
            self.loop_hz = self._loop_count * 1000.0 / window
            self._loop_count = 0
            self._loop_window_start = t

    # ---------------------------------------------------- diagnostics
    TICK_COLS = ("t_ms", "late_ms", "dur_us", "seq", "pc_t_ms", "age_ms",
                 "enabled", "vx", "vy", "omega", "duty_fl", "duty_fr",
                 "duty_bl", "duty_br", "elevator_pos", "elevator_speed",
                 "arm_angle")

    def _trace_tick(self, start_ms, late_ms, dur_us):
        """One row per control tick: when it ran, how late, how long, which
        control frame it acted on (seq, and the PC's send time of it) and
        what it commanded. Never raises into the loop."""
        if not constants.TRACE_ENABLED:
            return
        try:
            c = self.container
            duty = [0.0] * 4
            dt = c.drivetrain
            if dt is not None and dt.motors:
                duty = [round(dt.motors[w].duty(), 3) for w in
                        ("front_left", "front_right", "back_left", "back_right")]
            el, arm = c.elevator, c.arm
            row = [start_ms, late_ms, dur_us, self.state.seq,
                   None if self.state.pc_t_ms is None else int(self.state.pc_t_ms),
                   self.state.age_ms(start_ms), 1 if self.enabled else 0,
                   round(self.state.vx, 3), round(self.state.vy, 3),
                   round(self.state.omega, 3)] + duty + [
                   el.position() if el is not None else None,
                   round(el.speed, 2) if el is not None else None,
                   None if arm is None or arm.angle is None else round(arm.angle, 1)]
        except Exception:
            return
        if len(self.tick_trace) >= constants.TRACE_TICK_ROWS:
            self.tick_trace.pop(0)
            self.tick_trace_dropped += 1
        self.tick_trace.append(row)

    def _trace_values(self):
        data = {"tick_dropped": self.tick_trace_dropped,
                "tick": {"cols": self.TICK_COLS, "rows": self.tick_trace}}
        self.tick_trace = []
        return data

    async def task_control(self):
        period = constants.CONTROL_LOOP_PERIOD_MS
        next_tick = now_ms()
        while True:
            start_ms = now_ms()
            late_ms = start_ms - next_tick     # how long other tasks held the loop
            start_us = ticks_us()
            try:
                self.control_tick()
            except Exception as e:
                # A crashing tick must not stop the loop, because stopping
                # the loop stops the WDT feed and stops the zeroing.
                self.enforce_safe_state()
                self.telemetry.log("ERROR", "control tick: %r" % e)
                sys.print_exception(e)

            if self.wdt:
                self.wdt.feed()
            self._trace_tick(start_ms, late_ms, us_since(start_us))

            next_tick += period
            sleep = next_tick - now_ms()
            if sleep < 0:
                self._loop_overruns += 1
                next_tick = now_ms()   # resync rather than spiral
                sleep = 0
            await asyncio.sleep_ms(sleep)

    async def task_status_lights(self):
        """Redraw the status LEDs every STATUS_LED_PERIOD_MS - the control
        tick is too coarse to draw a 20 Hz blink evenly. Cosmetic: an error
        here is logged once and never touches the control loop."""
        failed = False
        while True:
            try:
                self.status_lights.update(now_ms())
            except Exception as e:
                if not failed:
                    self.telemetry.log("ERROR", "status LEDs: %r" % e)
                failed = True
            await asyncio.sleep_ms(constants.STATUS_LED_PERIOD_MS)

    async def run(self):
        self.setup()
        await asyncio.gather(
            self.task_control(),
            self.task_status_lights(),
            self.link.task_wifi(),
            self.link.task_receive(),
            self.link.task_beacon(),
            self.telemetry.task_telemetry(),
            self.telemetry.task_logs(),
        )


def main():
    robot = Robot()
    try:
        asyncio.run(robot.run())
    except KeyboardInterrupt:
        Motor.stop_all()
        print("stopped by user; motors zeroed")
    except Exception as e:
        Motor.stop_all()
        sys.print_exception(e)
        raise


if __name__ == "__main__":
    main()
