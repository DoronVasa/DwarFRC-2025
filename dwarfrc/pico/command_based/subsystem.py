"""
Subsystem base class.

A Subsystem owns a piece of hardware and is the unit of exclusive access
enforced by the Scheduler. Two commands can never drive one subsystem at
the same time.

Every subsystem must implement stop() so the failsafe path has a single,
uniform way to make it safe without knowing anything about it. That is
what makes "DISABLED actively zeroes outputs" enforceable generically
rather than per-mechanism.
"""


class Subsystem:
    def __init__(self, name=None):
        self.name = name or self.__class__.__name__

    def periodic(self):
        """Called every scheduler tick, enabled or not.

        Sensor reads and telemetry updates belong here. Anything that
        moves hardware does not - that belongs in a Command.
        """

    def stop(self):
        """Force this subsystem's outputs to a safe, inert state.

        Called every tick while disabled or failsafed, not just on the
        transition. Subclasses MUST implement this. It must be idempotent
        and must never depend on having been initialized.
        """
        raise NotImplementedError("%s must implement stop()" % self.name)

    def telemetry(self):
        """Optional dict merged into the telemetry snapshot."""
        return {}

    def __repr__(self):
        return "<Subsystem %s>" % self.name
