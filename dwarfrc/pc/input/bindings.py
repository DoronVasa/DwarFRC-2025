"""
Physical -> logical translation. This is the boundary described in
docs/ARCHITECTURE.md section 5.

Everything above this line is a physical button name. Everything below it
is a logical action name. The Pico only ever sees the latter, so
remapping a button is a JSON edit and never a firmware change.

Also owns drive-axis shaping (deadband, curve, inversion, scale), because
that is operator preference, not robot behaviour, and belongs on the
configurable side of the split.
"""

import json
import os

DEFAULT_PATH = os.path.join(os.path.dirname(__file__), "bindings.json")

DEFAULTS = {
    "version": 1,
    "deadband": 0.08,
    "response_curve": "square",
    "drive": {
        "vx": {"source": "left_y", "invert": True, "scale": 1.0},
        "vy": {"source": "left_x", "invert": False, "scale": 1.0},
        "omega": {"source": "right_x", "invert": False, "scale": 0.8},
    },
    "actions": {},
    # Controller outputs (input/feedback.py).
    "feedback": {"mirror_status_leds": True, "rumble_on_coral_ms": 1000,
                 "rumble_strength": 1.0},
    "fallback_axis_map": {
        "left_x": 0, "left_y": 1, "right_x": 2, "l2": 3, "r2": 4, "right_y": 5
    },
    "fallback_button_map": {
        "cross": 0, "circle": 1, "square": 2, "triangle": 3,
        "create": 4, "ps": 5, "options": 6, "l3": 7, "r3": 8,
        "l1": 9, "r1": 10, "touchpad": 20,
    },
}


def _deadband(value, band):
    if abs(value) < band:
        return 0.0
    # Rescale so the output is continuous at the deadband edge instead of
    # jumping from 0 to +/-band.
    sign = 1.0 if value > 0 else -1.0
    return sign * (abs(value) - band) / (1.0 - band)


def _curve(value, kind):
    if kind == "square":
        return value * abs(value)
    if kind == "cube":
        return value ** 3
    return value


class Bindings:
    def __init__(self, path=DEFAULT_PATH):
        self.path = path
        self.data = dict(DEFAULTS)
        self.error = None
        self._prev_actions = set()
        self.load()

    # -------------------------------------------------------------- io
    def load(self):
        try:
            with open(self.path, "r", encoding="utf-8") as fh:
                loaded = json.load(fh)
            merged = dict(DEFAULTS)
            merged.update(loaded)
            self.data = merged
            self.error = None
        except FileNotFoundError:
            self.error = "bindings.json not found; using defaults"
        except (ValueError, OSError) as exc:
            # A broken config must not take the driver station down.
            self.error = "bindings.json invalid (%s); using defaults" % exc
        return self.error

    def save(self):
        with open(self.path, "w", encoding="utf-8") as fh:
            json.dump(self.data, fh, indent=2)

    # ---------------------------------------------------------- accessors
    def fallback_axis_map(self):
        return self.data.get("fallback_axis_map", {})

    def fallback_button_map(self):
        return self.data.get("fallback_button_map", {})

    def action_map(self):
        return self.data.get("actions", {})

    # -------------------------------------------------------- translation
    def drive_from(self, snapshot):
        """Physical axes -> (vx, vy, omega), shaped and clamped."""
        band = float(self.data.get("deadband", 0.08))
        curve = self.data.get("response_curve", "square")
        out = {}
        for name in ("vx", "vy", "omega"):
            cfg = self.data.get("drive", {}).get(name, {})
            raw = snapshot.axes.get(cfg.get("source", ""), 0.0)
            value = _curve(_deadband(raw, band), curve)
            if cfg.get("invert"):
                value = -value
            value *= float(cfg.get("scale", 1.0))
            out[name] = max(-1.0, min(1.0, value))
        return out["vx"], out["vy"], out["omega"]

    def actions_from(self, snapshot):
        """Physical buttons -> (held, pressed, released) logical names.

        Edges are computed here rather than on the Pico so that a dropped
        packet loses at most one frame of edges, and so the Pico never has
        to reason about button state at all.
        """
        held = set()
        for physical, logical in self.action_map().items():
            if snapshot.buttons.get(physical):
                held.add(logical)

        pressed = held - self._prev_actions
        released = self._prev_actions - held
        self._prev_actions = held
        return sorted(held), sorted(pressed), sorted(released)

    def clear_edges(self):
        """Forget button state, e.g. on controller disconnect, so
        reconnecting does not synthesize a burst of release edges."""
        self._prev_actions = set()
