"""
DualSense reading via pygame.

Two paths, because raw joystick axis ordering for a DualSense differs
between drivers and platforms (on some, axis 3 is R2; on others it is
right-stick Y - swapping "turn" and "trigger" is not a fun way to find
out you guessed wrong):

  1. Preferred: SDL's GameController API (pygame._sdl2.controller), which
     applies SDL's controller database and gives named, normalized axes.
  2. Fallback: raw joystick with an index->name map that lives in
     bindings.json, so a wrong guess is a config edit, not a code change.

This module emits *physical* names only ("cross", "left_x"). Translation
to logical action names happens in bindings.py. Nothing downstream of
bindings ever sees a button index.
"""

import pygame

# Physical button names. The DualSense has no button labelled "Share" -
# that was the DS4's name for it. On a DualSense it is "Create", the small
# button to the LEFT of the touchpad; "Options" is the small button to the
# RIGHT. SDL still reports Create as its BACK button, so "share" stays as
# an accepted alias and old bindings keep working.
BUTTONS = (
    "cross", "circle", "square", "triangle",
    "l1", "r1", "l2_button", "r2_button",
    "create", "share", "options", "ps", "touchpad", "misc1",
    "l3", "r3",
    "dpad_up", "dpad_down", "dpad_left", "dpad_right",
)

AXES = ("left_x", "left_y", "right_x", "right_y", "l2", "r2")

# SDL GameController button constants -> our names.
# SDL_GameControllerButton order. Note 15 is MISC1, not the touchpad -
# SDL_CONTROLLER_BUTTON_TOUCHPAD is 20, with the four paddles at 16-19.
_SDL_BUTTON_NAMES = {
    0: "cross", 1: "circle", 2: "square", 3: "triangle",
    4: "create", 5: "ps", 6: "options", 7: "l3", 8: "r3",
    9: "l1", 10: "r1",
    11: "dpad_up", 12: "dpad_down", 13: "dpad_left", 14: "dpad_right",
    15: "misc1", 20: "touchpad",
}

# SDL GameController axis constants -> our names.
_SDL_AXIS_NAMES = {0: "left_x", 1: "left_y", 2: "right_x", 3: "right_y",
                   4: "l2", 5: "r2"}


class Snapshot:
    """One frame of physical controller state."""

    __slots__ = ("connected", "name", "axes", "buttons", "backend")

    def __init__(self, connected=False, name="", axes=None, buttons=None,
                 backend=""):
        self.connected = connected
        self.name = name
        self.axes = axes or {a: 0.0 for a in AXES}
        self.buttons = buttons or {b: False for b in BUTTONS}
        self.backend = backend


class ControllerReader:
    """Polls one gamepad. Reconnect-tolerant: unplugging mid-session
    reports disconnected rather than raising, and the app disables."""

    def __init__(self, bindings=None):
        self.bindings = bindings
        self._controller = None
        self._joystick = None
        self._backend = ""
        self._name = ""
        self._sdl_available = False

        pygame.init()
        pygame.joystick.init()
        try:
            from pygame._sdl2 import controller as sdl_controller
            sdl_controller.init()
            self._sdl_controller = sdl_controller
            self._sdl_available = True
        except Exception:
            self._sdl_controller = None

    # ------------------------------------------------------------ device
    def _open(self):
        pygame.event.pump()
        count = pygame.joystick.get_count()
        if count == 0:
            return False

        if self._sdl_available:
            try:
                if self._sdl_controller.is_controller(0):
                    self._controller = self._sdl_controller.Controller(0)
                    self._name = self._controller.name
                    self._backend = "sdl2-gamecontroller"
                    return True
            except Exception:
                self._controller = None

        try:
            self._joystick = pygame.joystick.Joystick(0)
            self._joystick.init()
            self._name = self._joystick.get_name()
            self._backend = "pygame-joystick"
            return True
        except Exception:
            self._joystick = None
            return False

    def _connected(self):
        if self._controller is not None:
            try:
                return self._controller.get_init()
            except Exception:
                return False
        if self._joystick is not None:
            try:
                return self._joystick.get_init()
            except Exception:
                return False
        return False

    # -------------------------------------------------------------- poll
    def poll(self) -> Snapshot:
        pygame.event.pump()

        if not self._connected():
            self._controller = None
            self._joystick = None
            if not self._open():
                return Snapshot(connected=False)

        try:
            if self._controller is not None:
                axes, buttons = self._read_sdl()
            else:
                axes, buttons = self._read_joystick()
        except Exception:
            self._controller = None
            self._joystick = None
            return Snapshot(connected=False)

        return Snapshot(True, self._name, axes, buttons, self._backend)

    def _read_sdl(self):
        axes = {}
        for idx, name in _SDL_AXIS_NAMES.items():
            raw = self._controller.get_axis(idx)
            if name in ("l2", "r2"):
                axes[name] = max(0.0, raw / 32767.0)
            else:
                axes[name] = max(-1.0, min(1.0, raw / 32767.0))
        buttons = {b: False for b in BUTTONS}
        for idx, name in _SDL_BUTTON_NAMES.items():
            try:
                buttons[name] = bool(self._controller.get_button(idx))
            except Exception:
                pass
        buttons["l2_button"] = axes["l2"] > 0.5
        buttons["r2_button"] = axes["r2"] > 0.5
        buttons["share"] = buttons["create"]      # DS4-era alias
        return axes, buttons

    def _read_joystick(self):
        axis_map = {}
        button_map = {}
        if self.bindings is not None:
            axis_map = self.bindings.fallback_axis_map()
            button_map = self.bindings.fallback_button_map()

        axes = {a: 0.0 for a in AXES}
        n_axes = self._joystick.get_numaxes()
        for name, idx in axis_map.items():
            if 0 <= idx < n_axes:
                raw = self._joystick.get_axis(idx)
                if name in ("l2", "r2"):
                    axes[name] = max(0.0, (raw + 1.0) / 2.0)
                else:
                    axes[name] = raw

        buttons = {b: False for b in BUTTONS}
        n_buttons = self._joystick.get_numbuttons()
        for name, idx in button_map.items():
            if 0 <= idx < n_buttons:
                buttons[name] = bool(self._joystick.get_button(idx))

        if self._joystick.get_numhats() > 0:
            hx, hy = self._joystick.get_hat(0)
            buttons["dpad_left"] = hx < 0
            buttons["dpad_right"] = hx > 0
            buttons["dpad_down"] = hy < 0
            buttons["dpad_up"] = hy > 0

        buttons["l2_button"] = axes["l2"] > 0.5
        buttons["r2_button"] = axes["r2"] > 0.5
        buttons["share"] = buttons["create"]      # DS4-era alias
        return axes, buttons

    def close(self):
        try:
            pygame.joystick.quit()
            pygame.quit()
        except Exception:
            pass
