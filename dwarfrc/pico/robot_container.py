"""
RobotContainer - where subsystems are built and logical actions meet
commands.

The PC sends logical action names ("reset_field_forward"), never physical
button indices. Remapping which physical button does what is a PC-side
JSON edit; this file only ever deals in names that mean something.

Hardware construction lives in setup(), not __init__, so nothing touches
a pin until the boot sequence explicitly says so.
"""

from machine import I2C, Pin

import constants
from commands.coral_commands import (
    IntakeCoralCommand,
    ResetStateCommand,
    UnjamCommand,
)
from commands.drive_command import (
    CalibrateHeadingCommand,
    DriveCommand,
    ResetFieldForwardCommand,
    ToggleFieldOrientedCommand,
)
from hal.mcp23017 import MCP23017
from state_machine import RobotStateMachine
from subsystems.cradle import Cradle
from subsystems.drivetrain import Drivetrain
from subsystems.intake import Intake

HELD = "held"
PRESSED = "pressed"
TOGGLE = "toggle"


class RobotContainer:
    def __init__(self, scheduler, state, telemetry=None):
        self.scheduler = scheduler
        self.state = state
        self.telemetry = telemetry
        self.i2c = None
        self.expander = None
        self.drivetrain = None
        self.intake = None
        self.cradle = None
        self.state_machine = None
        self._bindings = {}          # action -> (mode, command)
        self._held_active = {}       # action -> command currently running
        self._toggled = set()
        self.unbound_actions = {}    # action -> count, surfaced in telemetry

    # ------------------------------------------------------------ construction
    def setup(self):
        """Build shared hardware, then subsystems, then bind actions."""
        self.setup_shared_hardware()

        self.drivetrain = Drivetrain(self.telemetry, self.i2c, self.expander)
        self.drivetrain.setup()
        self.scheduler.register_subsystem(self.drivetrain)
        self.scheduler.set_default_command(
            self.drivetrain, DriveCommand(self.drivetrain, self.state))

        # The coral path: intake + straightinator, the cradle sensor, and the
        # state machine that ties them together.
        self.intake = Intake(self.expander)
        self.intake.setup()
        self.scheduler.register_subsystem(self.intake)

        self.cradle = Cradle()
        self.cradle.setup()
        self.scheduler.register_subsystem(self.cradle)

        self.state_machine = RobotStateMachine(
            self.scheduler, self.intake, self.telemetry)

        if self.telemetry:
            self.telemetry.add_provider(self.drivetrain.telemetry)
            self.telemetry.add_provider(self.intake.telemetry)
            self.telemetry.add_provider(self.cradle.telemetry)
            self.telemetry.add_provider(self.state_machine.telemetry)

        self.configure_bindings()

    def setup_shared_hardware(self):
        """The I2C bus and the direction expander serve every subsystem
        (magnetometer, INA226, and the direction pins of all seven
        motors), so they are built once, here, before any subsystem."""
        self.i2c = I2C(constants.I2C0_ID,
                       sda=Pin(constants.I2C0_SDA),
                       scl=Pin(constants.I2C0_SCL),
                       freq=constants.I2C0_FREQ)

        self.expander = MCP23017(self.i2c)
        if self.expander.init():
            self._log("INFO", "MCP23017 online at 0x%02X - every direction "
                              "pin latched low" % self.expander.address)
        else:
            self._log("ERROR", "MCP23017 init failed (%s) - motors will "
                               "refuse to drive until it answers"
                      % self.expander.error)
        if self.telemetry:
            self.telemetry.add_provider(self.expander.telemetry)

    def _log(self, level, msg):
        if self.telemetry:
            self.telemetry.log(level, msg)

    def configure_bindings(self):
        """Bind logical actions to commands.

        Physical button -> logical action lives in pc/input/bindings.json.
        Changing which button re-zeroes the heading does not touch this
        file, and adding an action here does not touch the PC.
        """
        drivetrain = self.drivetrain

        self.bind_pressed("reset_field_forward",
                          ResetFieldForwardCommand(drivetrain))
        self.bind_pressed("toggle_field_oriented",
                          ToggleFieldOrientedCommand(drivetrain))
        self.bind_held("calibrate_heading",
                       CalibrateHeadingCommand(drivetrain, self.telemetry))

        # Coral path. Who wins when these collide is documented, and
        # enforced, in commands/coral_commands.py.
        self.bind_held("intake_coral",
                       IntakeCoralCommand(self.intake, self.state_machine))
        self.bind_held("unjam_coral", UnjamCommand(self.intake))
        self.bind_pressed("reset_state",
                          ResetStateCommand(self.state_machine))

    # ------------------------------------------------------------ binding api
    def bind_held(self, action, command):
        """Run while the action is held, cancel on release (whileTrue).

        Load-bearing detail: once scheduled, the binding counts as used
        until the button is RELEASED. If the command is interrupted while
        the button is still held - R2's intake cut off by the pickup
        reverse - it is not restarted; the button must be pressed again.
        If the schedule is refused (the subsystem is busy with a command
        that cannot be interrupted), it is retried every tick while held.
        """
        self._bindings[action] = (HELD, command)

    def bind_pressed(self, action, command):
        """Schedule once on the press edge (onTrue)."""
        self._bindings[action] = (PRESSED, command)

    def bind_toggle(self, action, command):
        """Press to start, press again to cancel (toggleOnTrue)."""
        self._bindings[action] = (TOGGLE, command)

    # --------------------------------------------------------------- tick
    def poll(self, enabled):
        """Translate the current action state into scheduler activity.

        Edges are drained every tick regardless of enabled state, so a
        press that happened while disabled cannot fire late on enable.
        Commands that opt into runsWhenDisabled() still get their edges,
        which is what lets heading calibration run on the bench.
        """
        pressed, released = self.state.take_edges()
        held = set(self.state.actions_held)

        for action in pressed:
            binding = self._bindings.get(action)
            if binding is None:
                self._note_unbound(action)
                continue
            mode, command = binding
            if not enabled and not command.runsWhenDisabled():
                continue
            if mode == PRESSED:
                self.scheduler.schedule(command)
            elif mode == TOGGLE:
                if action in self._toggled:
                    self.scheduler.cancel(command)
                    self._toggled.discard(action)
                elif self.scheduler.schedule(command):
                    self._toggled.add(action)

        for action, (mode, command) in self._bindings.items():
            if mode != HELD:
                continue
            allowed = enabled or command.runsWhenDisabled()
            wanted = action in held and allowed
            if wanted and action not in self._held_active:
                if self.scheduler.schedule(command):
                    self._held_active[action] = command
            elif not wanted and action in self._held_active:
                self.scheduler.cancel(command)
                del self._held_active[action]

        for action in released:
            if action not in self._bindings:
                self._note_unbound(action)

        # A toggled command that ended on its own should re-arm.
        for action in list(self._toggled):
            if not self.scheduler.is_scheduled(self._bindings[action][1]):
                self._toggled.discard(action)

        self._poll_cradle(enabled)

    def _poll_cradle(self, enabled):
        """Coral flags are drained every tick, so one raised while disabled
        can never fire late on enable, and acted on only while enabled -
        coral only moves when the robot does, and people handling a
        disabled robot cast shadows on the cradle."""
        if self.cradle is None or not self.cradle.take_arrival():
            return
        if enabled:
            self.state_machine.coral_detected()
        elif self.telemetry:
            self.telemetry.log("INFO", "cradle flagged a coral while "
                                       "disabled - ignored")

    def _note_unbound(self, action):
        self.unbound_actions[action] = self.unbound_actions.get(action, 0) + 1

    def telemetry_data(self):
        return {
            "actions_held": list(self.state.actions_held),
            "actions_bound": len(self._bindings),
            "actions_unbound": self.unbound_actions,
        }
