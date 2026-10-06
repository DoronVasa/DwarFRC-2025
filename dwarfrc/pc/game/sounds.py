"""
The Game option's sounds: the .wav files in pc/Game Sounds, played with
pygame's mixer (pygame is already the controller library). Best effort:
no audio device, or a missing file, means silence and one log line -
never a match that stops.
"""

import os

from game.match import SOUNDS


class Sounds:
    def __init__(self, folder, log=None):
        self.folder = folder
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
            self._warn("no audio (%s) - the match runs silent" % exc)
            return
        for key, name in SOUNDS.items():
            try:
                self._sounds[key] = pygame.mixer.Sound(os.path.join(self.folder, name))
            except Exception:
                self.missing.append(name)
        if self.missing:
            self._warn("game sounds missing: %s" % ", ".join(sorted(set(self.missing))))

    def play(self, key):
        sound = self._sounds.get(key)
        if sound is not None:
            try:
                sound.play()
            except Exception:
                pass

    def _warn(self, text):
        if self._log:
            self._log("WARN", text)
