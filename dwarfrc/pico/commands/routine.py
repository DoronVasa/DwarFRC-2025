"""
Routines: how the scoring end moves between poses.

A routine is a list of steps. A step is one moment of synchronized motion:
everything it names starts together, and the step is over when everything
it named has arrived (and at least `time_ms` has passed). Then the next
step starts. The routines themselves - the numbers - live in
pico/routines.py; this file is the machinery that plays them.

    Step(elevator=10, elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.0)

Fields (all optional - leave one out and that part keeps doing what it
was doing):

    elevator        target, encoder counts from home - or HOME: run the
                    homing sequence as this step's elevator move (down to
                    the current spike, re-zero the encoder). It arrives when
                    homing is done; elevator_speed is ignored (HOMING_SPEED)
    elevator_speed  0..1, cap on the elevator's speed for this move
    arm             target angle, degrees
    arm_speed       0..1, fraction of ARM_MAX_DEG_PER_S
    gripper         -1..1, + pulls a coral in, - pushes it out
    intake          -1..1, the intake roller, + pulls in
    straightinator  -1..1, + pulls in
    time_ms         the step lasts at least this long (a pause, or "spin the
                    gripper for 600 ms")
    timeout_ms      give up after this long; default ELEVATOR_MOVE_TIMEOUT_MS
                    (HOMING_TIMEOUT_MS for a HOME step) plus time_ms. A step
                    that times out faults the elevator.

## Why a table of steps, not a tree of commands

Considered: WPILib-style composition - Sequence(Parallel(Elev(10, 1),
Arm(0, 1)), Parallel(...)). It is more general, but for the routines this
robot needs it is worse to live with:

- A table reads the way the routines are thought about: one line per
  moment, every field named. Tuning a speed is changing one number, not
  finding the right argument three brackets deep.
- "What happens to the gripper in the next step?" has one answer here -
  unchanged unless the step says otherwise - instead of depending on
  whether a member command ends or keeps running.
- One executor means one definition of "arrived", one timeout rule, one
  fault path and one progress readout (telemetry `routine`) for every
  routine, rather than each composed routine getting them slightly
  differently.

Nothing is lost: the scheduler's Sequential/ParallelCommandGroup are still
there for anything a table cannot say, and RoutineCommand is an ordinary
Command that composes with them.
"""

import constants
from clock import now_ms
from command_based.command import Command

# Step(elevator=HOME): home the elevator as part of a routine.
HOME = "home"


class Pose:
    """Where the scoring end rests in a state: elevator counts, arm angle."""

    def __init__(self, elevator, arm):
        self.elevator = elevator
        self.arm = arm

    def __repr__(self):
        return "Pose(elevator=%r, arm=%r)" % (self.elevator, self.arm)


class Step:
    def __init__(self, elevator=None, elevator_speed=1.0, arm=None,
                 arm_speed=1.0, gripper=None, intake=None,
                 straightinator=None, time_ms=0, timeout_ms=None):
        self.elevator = elevator
        self.elevator_speed = elevator_speed
        self.arm = arm
        self.arm_speed = arm_speed
        self.gripper = gripper
        self.intake = intake
        self.straightinator = straightinator
        self.time_ms = time_ms
        self.timeout_ms = timeout_ms

    def uses_intake(self):
        return self.intake is not None or self.straightinator is not None


class Routine:
    def __init__(self, name, steps):
        self.name = name
        self.steps = tuple(steps)

    def uses_intake(self):
        for step in self.steps:
            if step.uses_intake():
                return True
        return False


class RoutineCommand(Command):
    """Plays a Routine. `on_done(command, result)` is called once at the
    end with result "done", "fault" or "interrupted"."""

    def __init__(self, routine, elevator, arm, gripper, intake=None,
                 on_done=None):
        requirements = [elevator, arm, gripper]
        if routine.uses_intake():
            requirements.append(intake)
        Command.__init__(self, requirements, name=routine.name)
        self.routine = routine
        self.elevator = elevator
        self.arm = arm
        self.gripper = gripper
        self.intake = intake
        self.on_done = on_done
        self.index = 0
        self.result = None
        self._step_start = 0
        self._homing = False          # this step's HOME is still running

    # ----------------------------------------------------------- lifecycle
    def initialize(self):
        self.result = None
        self.index = -1
        self._next_step(now_ms())

    def _next_step(self, now):
        self.index += 1
        if self.index >= len(self.routine.steps):
            self.result = "done"
            return
        step = self.routine.steps[self.index]
        self._step_start = now
        self._homing = False
        if step.elevator == HOME:
            if not self.elevator.start_homing():
                self.result = "fault"     # no current sensor: tripped
                return
            self._homing = True
        elif step.elevator is not None:
            if not self.elevator.go_to(step.elevator, step.elevator_speed):
                self.result = "fault"     # not homed, or faulted
                return
        if step.arm is not None:
            self.arm.set_target(step.arm, step.arm_speed)
        if step.gripper is not None:
            self.gripper.set(step.gripper)
        if step.uses_intake():
            self.intake.run(
                self.intake.motors["intake"].get() if step.intake is None else step.intake,
                (self.intake.motors["straightinator"].get()
                 if step.straightinator is None else step.straightinator),
                "routine")

    def execute(self):
        if self.result is not None:
            return
        if self.elevator.fault is not None:
            self.result = "fault"
            return
        now = now_ms()
        if self._homing:
            if self.elevator.contact:
                self.elevator.finish_homing()     # count 0 here; now holding
                self._homing = False
            else:
                self.elevator.drive_homing()
        else:
            self.elevator.control()
        self.arm.control(now)

        step = self.routine.steps[self.index]
        arrived = ((step.elevator is None
                    or (not self._homing and self.elevator.at_target()))
                   and (step.arm is None or self.arm.at_target(now))
                   and now - self._step_start >= step.time_ms)
        if arrived:
            self._next_step(now)
            return
        timeout = step.timeout_ms
        if timeout is None:
            timeout = step.time_ms + (constants.HOMING_TIMEOUT_MS
                                      if step.elevator == HOME
                                      else constants.ELEVATOR_MOVE_TIMEOUT_MS)
        if now - self._step_start > timeout:
            self.elevator.trip("%s step %d of %d timed out" % (
                self.routine.name, self.index + 1, len(self.routine.steps)))
            self.result = "fault"

    def isFinished(self):
        return self.result is not None

    def end(self, interrupted):
        if self.elevator.mode == "homing":
            self.elevator.stop()          # a HOME step cut short: not homed
        if self.result != "done":
            # Faulted or cut short: nothing it started keeps spinning.
            self.gripper.stop()
            if self.routine.uses_intake():
                self.intake.stop()
        if self.on_done is not None:
            self.on_done(self, "interrupted" if self.result is None
                         else self.result)

    def progress(self):
        """For telemetry: "handoff 2/3"."""
        return "%s %d/%d" % (self.routine.name,
                             min(self.index + 1, len(self.routine.steps)),
                             len(self.routine.steps))


# ---------------------------------------------------------------- checks
RESTING_STATES = ("EMPTY", "CORAL_IN_GRIPPER", "L1", "L2", "L3", "L4")
LEVELS = ("L1", "L2", "L3", "L4")


def _in(value, lo, hi):
    try:
        return lo <= value <= hi
    except TypeError:                 # not a number at all
        return False


def check_routines(poses, handoff, score):
    """Return warnings for poses and routines the robot cannot do: a
    missing pose or scoring routine, a target past the end of travel, a
    speed outside its range. Logged at boot; the host tests require none."""
    problems = []
    top = constants.ELEVATOR_MAX_COUNTS
    lo, hi = constants.ARM_MIN_ANGLE, constants.ARM_MAX_ANGLE
    for state in RESTING_STATES:
        pose = poses.get(state)
        if pose is None:
            problems.append("no pose for %s" % state)
            continue
        if not _in(pose.elevator, 0, top):
            problems.append("pose %s: elevator %r outside 0..%d"
                            % (state, pose.elevator, top))
        if not _in(pose.arm, lo, hi):
            problems.append("pose %s: arm %r outside %r..%r"
                            % (state, pose.arm, lo, hi))
    for level in LEVELS:
        if level not in score:
            problems.append("no scoring routine for %s" % level)

    routines = [handoff] + [score[k] for k in sorted(score)]
    for routine in routines:
        if not routine.steps:
            problems.append("%s has no steps" % routine.name)
        for i, step in enumerate(routine.steps):
            where = "%s step %d" % (routine.name, i + 1)
            if (step.elevator is not None and step.elevator != HOME
                    and not _in(step.elevator, 0, top)):
                problems.append("%s: elevator %r outside 0..%d"
                                % (where, step.elevator, top))
            if step.arm is not None and not _in(step.arm, lo, hi):
                problems.append("%s: arm %r outside %r..%r"
                                % (where, step.arm, lo, hi))
            for name in ("elevator_speed", "arm_speed"):
                if not _in(getattr(step, name), 0.0, 1.0):
                    problems.append("%s: %s %r outside 0..1"
                                    % (where, name, getattr(step, name)))
            for name in ("gripper", "intake", "straightinator"):
                value = getattr(step, name)
                if value is not None and not _in(value, -1.0, 1.0):
                    problems.append("%s: %s %r outside -1..1"
                                    % (where, name, value))
            if step.time_ms < 0:
                problems.append("%s: negative time_ms" % where)
    return problems
