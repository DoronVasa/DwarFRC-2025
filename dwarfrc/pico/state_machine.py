"""
The robot's state machine: where the coral is, and where the scoring end
(elevator + arm + gripper) should be.

    EMPTY --cradle flags a coral--> HANDOFF --handoff routine--> CORAL_IN_GRIPPER
    CORAL_IN_GRIPPER --X / O / Square / Triangle--> L1 / L2 / L3 / L4
    L1-L4 --another level's button--> that level
    L1-L4 --its own button again--> CORAL_IN_GRIPPER
    L1-L4 --score (R2), once at the pose--> scoring routine --> EMPTY --> home
    any state --D-pad left--> EMPTY                 (force)
    any state --D-pad up--> CORAL_IN_GRIPPER        (force)
    any state --D-pad right--> HANDOFF              (force)
    any state --D-pad down--> home, then (see "Homing")

Buttons are as bound in pc/input/bindings.json (2026-10); the actions are
reset_state, force_coral_in_gripper, force_handoff and home_elevator. The cradle is
ignored while a coral is in the gripper (CORAL_IN_GRIPPER, L1-L4): the arm
and gripper moving over it shade it.

Seven states, decided with the human (2026-10): their six plus HANDOFF,
which means "a coral is in the cradle and the handoff is pending or
running". The cradle flags a coral once and the gripper has no sensor, so
if a handoff is interrupted - disabled mid-routine, a missed grab - this
state is the only record that a coral is waiting.

## Poses and routines

Every resting state (all but HANDOFF) has a pose in pico/routines.py. A
transition that needs nothing in between is just a move to the new pose;
the handoff and the scoring transitions run routines. The state changes
when the robot COMMITS to a transition - pressing L4 makes the state L4
while the elevator is still climbing - and score waits until the pose is
actually reached.

## Homing

The elevator re-homes on every enable, after every scoring routine, and on
the home button (in any state). A routine can also home it as one of its
steps (Step(elevator=HOME), commands/routine.py). Afterwards: a robot holding a coral (CORAL_IN_
GRIPPER, L1-L4) goes to CORAL_IN_GRIPPER; HANDOFF restarts the handoff;
EMPTY stays EMPTY. Each lands in its pose.

The one enable that does NOT home: the link coming back. If the watchdog
disabled the robot (a WiFi blip) and the driver station is still asking
for enabled when frames arrive again, nobody chose to enable - an
unexpected homing could catch the elevator or arm on something (the
human's call, 2026-10). The encoder counted all along, so home is still
good; the robot just carries on: HANDOFF restarts the handoff, every other
state goes back to its pose (L4 stays L4). Only a homing the blip cut
short, which left the elevator un-homed, carries on homing. Any frame that
says disabled in between - the operator, or the driver station's own
1-second link-lost disable - makes the next enable a normal one.

## The elevator fault

A current spike, a lost current sensor, a homing that never finds the
bottom or a move that times out stops the elevator and latches a fault
(subsystems/elevator.py). While it is latched nothing on the scoring end
moves and re-enabling does NOT re-home - only the home button clears it.
"""

import constants
import routines
from clock import now_ms
from commands.coral_commands import PickupReverseCommand
from commands.elevator_commands import HomeCommand
from commands.routine import Routine, RoutineCommand, Step

EMPTY = "EMPTY"
HANDOFF = "HANDOFF"
CORAL_IN_GRIPPER = "CORAL_IN_GRIPPER"
L1 = "L1"
L2 = "L2"
L3 = "L3"
L4 = "L4"
STATES = (EMPTY, HANDOFF, CORAL_IN_GRIPPER, L1, L2, L3, L4)
LEVELS = (L1, L2, L3, L4)
HOLDING = (CORAL_IN_GRIPPER,) + LEVELS      # a coral is in the gripper


class RobotStateMachine:
    def __init__(self, scheduler, intake, elevator=None, arm=None,
                 gripper=None, telemetry=None):
        self.scheduler = scheduler
        self.intake = intake
        self.elevator = elevator
        self.arm = arm
        self.gripper = gripper
        self._telemetry = telemetry
        self.state = EMPTY
        self.since_ms = now_ms()
        self.transitions = 0
        self.corals_accepted = 0      # EMPTY -> HANDOFF: the DS rumbles on it
        self.enabled = False

        self.pickup_reverse = PickupReverseCommand(intake)
        # The scoring-end command this machine started (routine, homing or
        # pose move), or None. One at a time: starting one cancels the last.
        self.active = None
        self.handoff_at = None        # when a delayed handoff is due

    def _log(self, level, msg):
        if self._telemetry:
            self._telemetry.log(level, msg)

    # ------------------------------------------------------------ queries
    def can_intake(self):
        """The intake button does nothing unless the robot is EMPTY."""
        return self.state == EMPTY

    def at_pose(self, now=None):
        """Nothing in progress, and the elevator and arm are on target."""
        return (self.active is None and self.elevator is not None
                and self.elevator.at_target() and self.arm.at_target(now))

    def _busy(self):
        """A routine or homing is running (a plain pose move is not busy:
        it can be retargeted)."""
        return self.active is not None and self.activity() != "pose"

    def activity(self):
        """What the command this machine started is doing: "homing",
        "handoff", "scoring", "pose", or None. The status LEDs show it."""
        return None if self.active is None else self.active.kind

    # ------------------------------------------------------------- per tick
    def on_tick(self, enabled, now=None, resumed=False):
        """Called every tick by RobotContainer.poll(). `resumed`: this
        tick's enable is the link coming back, not the operator (main.py)."""
        now = now_ms() if now is None else now
        if enabled and not self.enabled:
            self.enabled = True
            self._on_enable(resumed)
        elif not enabled:
            self.enabled = False
        if enabled and self.handoff_at is not None and now >= self.handoff_at:
            self.handoff_at = None
            self._start_handoff()

    def _on_enable(self, resumed=False):
        # Homing comes first; it restarts a pending handoff when it is done.
        self.handoff_at = None
        if self.elevator is None:
            return
        if self.elevator.fault is not None:
            self._log("WARN", "enabled with the elevator faulted (%s) - "
                              "press home to re-home" % self.elevator.fault)
            return
        if not resumed:
            self._home("enabled")
        elif not self.elevator.homed:
            self._home("link back - the drop cut a homing short")
        else:
            # The link came back: carry on where the robot was, no homing.
            self._log("INFO", "link back - resuming %s without homing"
                      % self.state)
            if self.state == HANDOFF:
                self._start_handoff()
            else:
                self._move_to_pose()

    # -------------------------------------------------------------- events
    def coral_detected(self, now=None):
        """The cradle flagged a coral. Only called while enabled."""
        if self.state in HOLDING:
            # The coral is in the gripper, and the arm and gripper moving
            # over the cradle shade it: a dip now is not a coral.
            self._log("INFO", "cradle flag ignored in %s" % self.state)
            return
        # In EMPTY and HANDOFF: if two coral came in together, the first
        # stays in the cradle and the second goes back out.
        self.scheduler.schedule(self.pickup_reverse)
        if self.state != EMPTY:
            self._log("WARN", "cradle flagged a coral while %s - a second "
                              "coral? reversing" % self.state)
            return
        self._go(HANDOFF, "cradle flagged a coral")
        self.corals_accepted += 1
        if self.elevator is None:
            return
        if constants.HANDOFF_DELAY_MS <= 0:
            self._start_handoff()
        else:
            self.handoff_at = ((now_ms() if now is None else now)
                               + constants.HANDOFF_DELAY_MS)

    def request_level(self, level):
        """X / O / Square / Triangle. Pressing the current level's button
        again goes back to CORAL_IN_GRIPPER."""
        if self.state not in HOLDING:
            self._log("INFO", "%s ignored: no coral in the gripper (%s)"
                      % (level, self.state))
            return
        if self.elevator is None or not self.elevator.can_move():
            self._log("INFO", "%s ignored: the elevator is not ready" % level)
            return
        if self._busy():
            self._log("INFO", "%s ignored: %s is running"
                      % (level, self.active.name))
            return
        target = CORAL_IN_GRIPPER if self.state == level else level
        self._go(target, "%s button" % level)
        self._move_to_pose()

    def request_score(self):
        """R2. Only from a level, and only once the robot is at its pose."""
        if self.state not in LEVELS:
            self._log("INFO", "score ignored: not at a level (%s)" % self.state)
            return
        if self.elevator is None or not self.elevator.can_move():
            self._log("INFO", "score ignored: the elevator is not ready")
            return
        if not self.at_pose():
            self._log("INFO", "score ignored: still moving to %s" % self.state)
            return
        self._run(RoutineCommand(routines.SCORE[self.state], self.elevator,
                                 self.arm, self.gripper, self.intake,
                                 on_done=self._score_done), "scoring")

    def request_home(self):
        """The home button, in any state: clear an elevator fault and re-home.
        Pressed while disabled it clears the fault, and homing runs on
        enable (it always does)."""
        if self.elevator is None:
            return
        self.handoff_at = None
        self.elevator.clear_fault()
        if self.enabled:
            self._home("home button")
        else:
            self._log("INFO", "home pressed while disabled: the elevator "
                              "re-homes on enable")

    def reset(self):
        """Force EMPTY (D-pad left): from any state, at any time, enabled or
        not - for a coral that fell out, a false detection, or any state the
        software got wrong."""
        self._force(EMPTY)

    def force_coral_in_gripper(self):
        """Force CORAL_IN_GRIPPER (D-pad up): a coral IS in the gripper,
        whatever the state machine thought - a missed handoff that grabbed
        it anyway, or a coral loaded by hand (press it while disabled and
        the enable's homing uses the with-coral arm angle)."""
        self._force(CORAL_IN_GRIPPER)

    def force_handoff(self):
        """Force HANDOFF (D-pad right): a coral IS in the cradle, whatever the
        state machine thought - one the cradle did not see. The handoff
        starts at once, not HANDOFF_DELAY_MS later: the coral has been
        sitting there. Pressed during a handoff it starts it again from
        step 1; while homing, the handoff follows the homing; while
        disabled, it follows the enable's homing. No pickup reverse and no
        rumble: nothing was seen arriving."""
        self._force(HANDOFF)

    def preload_state(self):
        """Where the Game option's preloaded coral is: GAME_PRELOAD_STATE,
        or HANDOFF (the tested one) if that is not a valid choice."""
        state = constants.GAME_PRELOAD_STATE
        return state if state in (CORAL_IN_GRIPPER, HANDOFF) else HANDOFF

    def preload_coral(self):
        """The driver station's Game option, at the start of a match: a coral
        is preloaded, and the robot starts the match in preload_state() -
        CORAL_IN_GRIPPER (in the gripper: the enable's homing ends in its
        pose) or HANDOFF (in the cradle: the handoff runs after the enable's
        homing). Sent while disabled, during the countdown; repeated until
        telemetry shows that state, so it is idempotent. No pickup reverse
        and no rumble: nothing arrived."""
        self._force(self.preload_state())

    def _force(self, state):
        """Cancel what this machine started - except homing, which is the
        elevator finding itself and lands in the new state's pose anyway -
        and go to `state` and its pose. If that left the elevator un-homed
        (a routine's HOME step cut short), it homes first instead."""
        self.scheduler.cancel(self.pickup_reverse)
        self.handoff_at = None
        homing = self.activity() == "homing"
        if self.active is not None and not homing:
            command, self.active = self.active, None
            self.scheduler.cancel(command)
        self._go(state, "set by the operator")
        if homing:
            return
        if (self.enabled and self.elevator is not None
                and not self.elevator.homed and self.elevator.fault is None):
            self._home("not homed")
        elif state == HANDOFF:
            self._start_handoff()     # HANDOFF has no pose: it has a routine
        else:
            self._move_to_pose()

    # ------------------------------------------------------------ internals
    def _home(self, reason):
        self._log("INFO", "homing (%s)" % reason)
        self._run(HomeCommand(self.elevator, self.arm, self.gripper,
                              with_coral=self.state != EMPTY,
                              on_done=self._home_done), "homing")

    def _start_handoff(self):
        if self.state != HANDOFF or self.elevator is None:
            return
        if self.activity() == "homing":
            return                    # homing restarts it when it finishes
        if not self.elevator.can_move():
            self._log("WARN", "handoff waiting: the elevator is %s - "
                              "press home to re-home" % (
                                  "faulted" if self.elevator.fault else "not homed"))
            return
        self._run(RoutineCommand(routines.HANDOFF, self.elevator, self.arm,
                                 self.gripper, self.intake,
                                 on_done=self._handoff_done), "handoff")

    def _move_to_pose(self):
        pose = routines.POSES.get(self.state)
        if pose is None or self.elevator is None or not self.elevator.can_move():
            return
        hold = constants.GRIPPER_HOLD_SPEED if self.state in HOLDING else 0.0
        routine = Routine("pose " + self.state, [Step(
            elevator=pose.elevator, elevator_speed=routines.POSE_ELEVATOR_SPEED,
            arm=pose.arm, arm_speed=routines.POSE_ARM_SPEED, gripper=hold)])
        self._run(RoutineCommand(routine, self.elevator, self.arm,
                                 self.gripper, self.intake,
                                 on_done=self._pose_done), "pose")

    def _run(self, command, kind):
        command.kind = kind
        previous, self.active = self.active, command
        if previous is not None and previous is not command:
            self.scheduler.cancel(previous)
        if not self.scheduler.schedule(command) and self.active is command:
            self.active = None

    def _finished(self, command):
        """True if `command` is the one being tracked (then forgets it).
        A command that was replaced reports "interrupted" and is ignored."""
        if command is not self.active:
            return False
        self.active = None
        return True

    def _home_done(self, command, result):
        if not self._finished(command):
            return
        if result != "done":
            self._log("WARN", "homing ended: %s" % result)
            return
        if self.state in HOLDING:
            if self.state != CORAL_IN_GRIPPER:
                self._go(CORAL_IN_GRIPPER, "re-homed holding a coral")
            self._move_to_pose()
        elif self.state == HANDOFF:
            # A coral flagged mid-homing still waits out HANDOFF_DELAY_MS
            # (on_tick starts it); otherwise the handoff restarts now.
            if self.handoff_at is None:
                self._start_handoff()
        else:
            self._move_to_pose()

    def _handoff_done(self, command, result):
        if not self._finished(command):
            return
        if result == "done":
            self._go(CORAL_IN_GRIPPER, "handoff complete")
            self._move_to_pose()
        else:
            self._log("WARN", "handoff ended: %s - still HANDOFF; it "
                              "restarts on the next enable or homing" % result)

    def _score_done(self, command, result):
        if not self._finished(command):
            return
        if result == "done":
            self._go(EMPTY, "scored")
            self._home("after scoring")
        else:
            self._log("WARN", "scoring ended: %s - still %s"
                      % (result, self.state))

    def _pose_done(self, command, result):
        self._finished(command)       # nothing to do: Hold takes over

    def _go(self, new_state, reason):
        old = self.state
        self.state = new_state
        self.since_ms = now_ms()
        self.transitions += 1
        self._log("INFO", "state %s -> %s (%s)" % (old, new_state, reason))

    # ------------------------------------------------------------ telemetry
    def telemetry(self):
        active = self.active
        routine = None
        if active is not None:
            routine = active.progress() if hasattr(active, "progress") else active.name
        return {
            "robot_state": self.state,
            "robot_state_ms": now_ms() - self.since_ms,
            "routine": routine,
            "at_pose": self.at_pose() if self.elevator is not None else None,
            "activity": self.activity(),
            "corals_accepted": self.corals_accepted,
            # The driver station's Game option waits for this state.
            "game_preload_state": self.preload_state(),
        }
