"""
Command base class, deliberately matching WPILib's lifecycle names
(initialize / execute / isFinished / end) so FRC muscle memory transfers
directly. camelCase here is intentional and is the one place this project
deviates from PEP 8.

A Command declares which Subsystems it requires. The Scheduler guarantees
that at most one command runs against a given subsystem at a time.
"""


class Command:
    def __init__(self, requirements=(), name=None):
        self._requirements = tuple(requirements)
        self.name = name or self.__class__.__name__

    # ---------------------------------------------------------- lifecycle
    def initialize(self):
        """Called once when the command is scheduled."""

    def execute(self):
        """Called every scheduler tick while the command is running."""

    def isFinished(self):
        """Return True to end normally. Default: run until cancelled."""
        return False

    def end(self, interrupted):
        """Called once when the command stops, for any reason.

        interrupted is True if it was cancelled, disabled, or displaced by
        a command requiring the same subsystem.
        """

    # ------------------------------------------------------------- meta
    def getRequirements(self):
        return self._requirements

    def runsWhenDisabled(self):
        """Almost always False. Only telemetry/LED-style commands that
        cannot move anything may override this to True."""
        return False

    def isInterruptible(self):
        return True

    def __repr__(self):
        return "<%s>" % self.name


class InstantCommand(Command):
    """Runs a callable once, then finishes."""

    def __init__(self, fn, requirements=(), name=None):
        Command.__init__(self, requirements, name)
        self._fn = fn

    def initialize(self):
        self._fn()

    def isFinished(self):
        return True


class RunCommand(Command):
    """Runs a callable every tick until cancelled."""

    def __init__(self, fn, requirements=(), name=None):
        Command.__init__(self, requirements, name)
        self._fn = fn

    def execute(self):
        self._fn()


class WaitCommand(Command):
    """Finishes after a duration. Uses Pico-boot-relative ms like everything else."""

    def __init__(self, duration_ms, name=None):
        Command.__init__(self, (), name)
        self.duration_ms = duration_ms
        self._start = 0

    def initialize(self):
        from clock import now_ms
        self._start = now_ms()

    def isFinished(self):
        from clock import now_ms
        return now_ms() - self._start >= self.duration_ms


class SequentialCommandGroup(Command):
    """Runs its members in order."""

    def __init__(self, *commands, **kwargs):
        reqs = []
        for c in commands:
            for r in c.getRequirements():
                if r not in reqs:
                    reqs.append(r)
        Command.__init__(self, reqs, kwargs.get("name"))
        self._commands = commands
        self._index = 0

    def initialize(self):
        self._index = 0
        if self._commands:
            self._commands[0].initialize()

    def execute(self):
        if self._index >= len(self._commands):
            return
        cur = self._commands[self._index]
        cur.execute()
        if cur.isFinished():
            cur.end(False)
            self._index += 1
            if self._index < len(self._commands):
                self._commands[self._index].initialize()

    def isFinished(self):
        return self._index >= len(self._commands)

    def end(self, interrupted):
        if interrupted and self._index < len(self._commands):
            self._commands[self._index].end(True)


class ParallelCommandGroup(Command):
    """Runs its members simultaneously - the mechanism for synchronized
    multi-mechanism motion (elevator + arm moving together).

    Requirements are unioned, so the scheduler still enforces that no
    other command can grab one of the member subsystems mid-motion.
    """

    def __init__(self, *commands, **kwargs):
        reqs = []
        for c in commands:
            for r in c.getRequirements():
                if r in reqs:
                    raise ValueError(
                        "parallel group members cannot share a requirement: %r" % r
                    )
                reqs.append(r)
        Command.__init__(self, reqs, kwargs.get("name"))
        self._commands = commands
        self._running = []

    def initialize(self):
        self._running = list(self._commands)
        for c in self._running:
            c.initialize()

    def execute(self):
        still = []
        for c in self._running:
            c.execute()
            if c.isFinished():
                c.end(False)
            else:
                still.append(c)
        self._running = still

    def isFinished(self):
        return not self._running

    def end(self, interrupted):
        if interrupted:
            for c in self._running:
                c.end(True)
            self._running = []
