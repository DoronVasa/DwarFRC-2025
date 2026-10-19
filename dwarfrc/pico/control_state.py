"""
The shared state object that enforces the comms/mechanism separation.

comms/link.py writes here and nowhere else. The scheduler loop reads here
each tick. No networking code ever calls into a Subsystem or Command, and
no mechanism code ever touches a socket.

This module is the seam. If a future change makes comms import anything
from command_based/ or hal/, that change is wrong.
"""

import constants


class ControlState:
    def __init__(self):
        self.enabled = False          # last enabled flag received
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        self.actions_held = ()
        self._pressed = []            # edge queues, drained by the scheduler
        self._released = []
        self.seq = -1
        self.pc_t_ms = None           # the PC's clock when it sent that frame
        self.last_rx_ms = None        # None = never heard from the PC
        self.pc_addr = None           # (ip, port) - where telemetry goes
        self.frames_rx = 0
        self.frames_stale_dropped = 0
        self.frames_invalid = 0

    # -------------------------------------------------- written by comms
    def apply(self, ctl, now_ms, addr):
        """Apply a validated control frame. Returns True if accepted."""
        # UDP reorders. An older frame arriving after a newer one must not
        # resurrect stale stick values.
        #
        # A restarted PC app also sends a low sequence number, which looks
        # identical to a reordered packet if judged on sequence alone. So
        # the tiebreak is time, not magnitude: if the link has already been
        # silent longer than the watchdog timeout, this is a new session
        # and the sequence resyncs. Within that window, low means stale.
        if self.seq >= 0 and ctl["seq"] <= self.seq:
            gap = None if self.last_rx_ms is None else now_ms - self.last_rx_ms
            if gap is None or gap <= constants.WATCHDOG_TIMEOUT_MS:
                self.frames_stale_dropped += 1
                return False

        self.seq = ctl["seq"]
        self.pc_t_ms = ctl["pc_t_ms"]
        self.enabled = ctl["enabled"]
        self.vx = ctl["vx"]
        self.vy = ctl["vy"]
        self.omega = ctl["omega"]
        self.actions_held = tuple(ctl["actions_held"])
        for a in ctl["actions_pressed"]:
            self._pressed.append(a)
        for a in ctl["actions_released"]:
            self._released.append(a)
        self.last_rx_ms = now_ms
        self.pc_addr = addr
        self.frames_rx += 1
        return True

    # -------------------------------------------------- read by scheduler
    def take_edges(self):
        """Drain and return (pressed, released). Edges are consumed once."""
        pressed, released = self._pressed, self._released
        self._pressed, self._released = [], []
        return pressed, released

    def zero_inputs(self):
        """Forget operator intent. Called on failsafe and on disable, so a
        re-enable never replays whatever the sticks were doing when the
        link died."""
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        self.actions_held = ()
        self._pressed = []
        self._released = []

    def age_ms(self, now_ms):
        if self.last_rx_ms is None:
            return None
        return now_ms - self.last_rx_ms
