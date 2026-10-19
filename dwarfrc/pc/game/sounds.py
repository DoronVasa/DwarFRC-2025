"""
The driver station's sounds - the match's, and the battery alarm - from
pc/Game Sounds, played with pygame's mixer (pygame is already the
controller library). Best effort: no audio device, or a missing file,
means silence and one log line - never a match that stops.
"""

import os

from game.match import SOUNDS


class Sounds:
    def __init__(self, folder, log=None, names=None):
        """names: {key: file}; the match's SOUNDS by default."""
        self.folder = folder
        self.names = SOUNDS if names is None else names
        self._log = log
        self._sounds = {}
        self._loaded = False
        self.missing = []

    def load(self):
        """Load every sound once, before the match needs them."""
        if self._loaded:
            return
        self._loaded = True
        try:
            import pygame
            if not pygame.mixer.get_init():
                pygame.mixer.init()
        except Exception as exc:
            self._warn("no audio (%s) - sounds are off" % exc)
            return
        for key, name in self.names.items():
            try:
                self._sounds[key] = pygame.mixer.Sound(os.path.join(self.folder, name))
            except Exception:
                self.missing.append(name)
        if self.missing:
            self._warn("sounds missing: %s" % ", ".join(sorted(set(self.missing))))

    def play(self, key, loops=0):
        """loops=-1 repeats until stop()."""
        sound = self._sounds.get(key)
        if sound is not None:
            try:
                sound.play(loops=loops)
            except Exception:
                pass

    def stop(self, key):
        sound = self._sounds.get(key)
        if sound is not None:
            try:
                sound.stop()
            except Exception:
                pass

    def _warn(self, text):
        if self._log:
            self._log("WARN", text)
