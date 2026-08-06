"""
Motor interface. No concrete hardware driver here - that is Phase 2.

The registry exists so the failsafe path can zero every output without
knowing what motors exist or which driver they hang off. Any future
concrete motor (TB6612Motor, a smart ESC, anything) inherits from Motor
and is therefore automatically covered by stop_all().
"""


class Motor:
    """Abstract motor output.

    Contract for subclasses:
      - set(value) takes -1.0..1.0 and clamps.
      - stop() must be safe to call at any time, including before any
        set(), and must actively drive the output to neutral rather than
        just ceasing to update it.
      - construction must leave the motor stopped.
    """

    _registry = []

    def __init__(self, name, inverted=False):
        self.name = name
        self.inverted = inverted
        self._demand = 0.0
        Motor._registry.append(self)

    # -------------------------------------------------------- interface
    def set(self, value):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError

    def get(self):
        """Last commanded value, post-inversion-free, for telemetry."""
        return self._demand

    # --------------------------------------------------------- helpers
    @staticmethod
    def clamp(value):
        try:
            value = float(value)
        except Exception:
            return 0.0
        if value != value:      # NaN
            return 0.0
        if value > 1.0:
            return 1.0
        if value < -1.0:
            return -1.0
        return value

    # -------------------------------------------------------- registry
    @classmethod
    def all(cls):
        return tuple(cls._registry)

    @classmethod
    def stop_all(cls):
        """Force every motor to neutral. Called every tick while disabled
        or failsafed."""
        for motor in cls._registry:
            motor.stop()

    @classmethod
    def outputs(cls):
        return dict((m.name, round(m.get(), 3)) for m in cls._registry)

    def __repr__(self):
        return "<Motor %s=%.2f>" % (self.name, self._demand)


class NullMotor(Motor):
    """A motor that records demand and drives nothing.

    Not a hardware driver - it exists so the failsafe and telemetry paths
    are observable end-to-end during Phase 1, when no real driver exists.
    Delete or ignore once TB6612Motor lands.
    """

    def set(self, value):
        self._demand = self.clamp(value)

    def stop(self):
        self._demand = 0.0
