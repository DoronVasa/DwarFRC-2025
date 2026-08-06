"""
Cooperative command scheduler, ticked by the main control loop at 50Hz.

Not a task, not a thread: run() is called once per tick from main.py so
command execution has a deterministic position in the loop, immediately
after the failsafe evaluation. That ordering matters - the safety check
always precedes any command execution within a tick.
"""


class Scheduler:
    def __init__(self):
        self.subsystems = []
        self._default = {}       # subsystem -> Command
        self._running = []       # list of Command
        self._requirement_owner = {}  # subsystem -> Command
        self._disabled = True
        self.ticks = 0

    # ------------------------------------------------------- registration
    def register_subsystem(self, subsystem):
        if subsystem not in self.subsystems:
            self.subsystems.append(subsystem)
        return subsystem

    def set_default_command(self, subsystem, command):
        if subsystem not in command.getRequirements():
            raise ValueError("default command must require its subsystem")
        self.register_subsystem(subsystem)
        self._default[subsystem] = command

    # ---------------------------------------------------------- scheduling
    def is_scheduled(self, command):
        return command in self._running

    def schedule(self, command):
        """Schedule a command, displacing any conflicting one.

        Returns False if refused (disabled, or a conflicting command is
        not interruptible).
        """
        if self._disabled and not command.runsWhenDisabled():
            return False
        if command in self._running:
            return True

        conflicts = []
        for req in command.getRequirements():
            owner = self._requirement_owner.get(req)
            if owner is not None and owner is not command:
                if not owner.isInterruptible():
                    return False
                if owner not in conflicts:
                    conflicts.append(owner)

        for owner in conflicts:
            self._stop(owner, interrupted=True)

        command.initialize()
        self._running.append(command)
        for req in command.getRequirements():
            self._requirement_owner[req] = command
        return True

    def cancel(self, command):
        if command in self._running:
            self._stop(command, interrupted=True)

    def cancel_all(self):
        for command in list(self._running):
            self._stop(command, interrupted=True)

    def _stop(self, command, interrupted):
        if command not in self._running:
            return
        self._running.remove(command)
        for req, owner in list(self._requirement_owner.items()):
            if owner is command:
                del self._requirement_owner[req]
        command.end(interrupted)

    # ---------------------------------------------------------------- tick
    def set_enabled(self, enabled):
        """Handle the enable/disable edge. Disabling cancels everything
        that is not explicitly allowed to run while disabled."""
        was_disabled = self._disabled
        self._disabled = not enabled
        if self._disabled and not was_disabled:
            for command in list(self._running):
                if not command.runsWhenDisabled():
                    self._stop(command, interrupted=True)

    def run(self):
        """One tick. Caller is responsible for having already enforced the
        safe state if disabled or failsafed."""
        self.ticks += 1

        for subsystem in self.subsystems:
            subsystem.periodic()

        for command in list(self._running):
            command.execute()
            if command.isFinished():
                self._stop(command, interrupted=False)

        if not self._disabled:
            for subsystem in self.subsystems:
                if subsystem not in self._requirement_owner:
                    default = self._default.get(subsystem)
                    if default is not None:
                        self.schedule(default)

    def stop_all_subsystems(self):
        """Uniform failsafe hook: make every registered subsystem inert.

        Called every tick while disabled or failsafed - not once on the
        transition. Outputs are actively zeroed, never merely left alone.
        """
        for subsystem in self.subsystems:
            subsystem.stop()

    def telemetry(self):
        return {
            "commands_running": [c.name for c in self._running],
            "subsystems": len(self.subsystems),
            "sched_ticks": self.ticks,
        }


# Single instance, mirroring CommandScheduler.getInstance().
_INSTANCE = None


def get_instance():
    global _INSTANCE
    if _INSTANCE is None:
        _INSTANCE = Scheduler()
    return _INSTANCE
