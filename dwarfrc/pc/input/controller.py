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

It also drives the controller's outputs - the lightbar and the rumble
motors - for input/feedback.py. Rumble is pygame's own. pygame 2.6 has no
call for the lightbar, so set_led() calls SDL_JoystickSetLED directly, in
the copy of SDL that pygame itself loaded (it has to be the same copy: the
joystick handle belongs to it). Both are best effort: a controller or a
platform that cannot do either just does not, and nothing else notices.
"""

import ctypes
import glob
import os

# DualSense over Bluetooth only takes lightbar / rumble commands in SDL's
# "enhanced" report mode; ask for it before SDL starts. setdefault, so an
# environment that says otherwise wins.
os.environ.setdefault("SDL_JOYSTICK_HIDAPI_PS5_RUMBLE", "1")

import pygame  # noqa: E402  (must come after the hint above)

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


_SDL = None          # the loaded SDL library, False once known unavailable


def _sdl():
    """pygame's own SDL2 library through ctypes, or None."""
    global _SDL
    if _SDL is None:
        _SDL = False
        base = os.path.dirname(pygame.__file__)
        candidates = []
        for pattern in ("SDL2.dll", "libSDL2-2*", "libSDL2.*", "../pygame.libs/libSDL2-2*",
                        ".dylibs/libSDL2-2*", ".dylibs/libSDL2.*"):
            candidates += glob.glob(os.path.join(base, pattern))
        for path in candidates:
            if any(x in os.path.basename(path) for x in ("_image", "_mixer", "_ttf")):
                continue
            try:
                lib = ctypes.CDLL(path)
                lib.SDL_JoystickFromInstanceID.argtypes = [ctypes.c_int32]
                lib.SDL_JoystickFromInstanceID.restype = ctypes.c_void_p
                lib.SDL_JoystickSetLED.argtypes = [ctypes.c_void_p, ctypes.c_uint8,
                                                   ctypes.c_uint8, ctypes.c_uint8]
                lib.SDL_JoystickSetLED.restype = ctypes.c_int
                _SDL = lib
                break
            except (OSError, AttributeError):
                continue
    return _SDL or None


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
        self._instance_id = None      # SDL's id for the open device
        self._led = None              # last colour sent to the lightbar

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
                    self._opened(self._controller.as_joystick())
                    return True
            except Exception:
                self._controller = None

        try:
            self._joystick = pygame.joystick.Joystick(0)
            self._joystick.init()
            self._name = self._joystick.get_name()
            self._backend = "pygame-joystick"
            self._opened(self._joystick)
            return True
        except Exception:
            self._joystick = None
            return False

    def _opened(self, joystick):
        self._led = None              # a new device has not seen any colour
        try:
            self._instance_id = joystick.get_instance_id()
        except Exception:
            self._instance_id = None

    # ------------------------------------------------------------ outputs
    def set_led(self, rgb):
        """Lightbar colour (r, g, b) 0..255. Sends only on change. False
        if there is no controller or it cannot do it."""
        rgb = tuple(int(c) for c in rgb)
        if rgb == self._led:
            return True
        lib = _sdl()
        if lib is None or self._instance_id is None or not self._connected():
            return False
        handle = lib.SDL_JoystickFromInstanceID(self._instance_id)
        if not handle:
            return False
        ok = lib.SDL_JoystickSetLED(handle, rgb[0], rgb[1], rgb[2]) == 0
        self._led = rgb               # don't resend a colour it refused
        return ok

    def rumble(self, strength, duration_ms):
        """Both rumble motors at `strength` 0..1 for `duration_ms`."""
        device = self._controller if self._controller is not None else self._joystick
        if device is None:
            return False
        strength = max(0.0, min(1.0, float(strength)))
        try:
            return bool(device.rumble(strength, strength, int(duration_ms)))
        except Exception:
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
