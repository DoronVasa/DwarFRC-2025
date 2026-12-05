"""
The shared state object that enforces the comms/mechanism separation.

comms/link.py writes here and nowhere else. The scheduler loop reads here
each tick. No networking code ever calls into a Subsystem or Command, and
no mechanism code ever touches a socket.

This module is the seam. If a future change makes comms import anything
from command_based/ or hal/, that change is wrong.
"""

import constants


class FrameLateness:
    """How much later than the best case a control frame arrived, from the
    PC's send time it carries (ARCHITECTURE.md section 25).

    Pico read time minus PC send time is the clock offset plus that
    frame's delay. The least of those seen is the offset plus the best-
    case delay, so a frame's value above it is time it spent stuck - in a
    stalled radio, for instance, which once handed over frames 2 s old.
    The least may rise FRAME_DRIFT_MS_PER_S, to follow the two crystals'
    drift. No clock sync, nothing sent back: this is all on the Pico.
    """

    def __init__(self):
        self.relearns = 0
        self.reset()

    def reset(self):
        self.best = None              # least (read - sent) seen, ms
        self.best_at = None           # when it was seen

    def update(self, pc_t_ms, now_ms):
        """Lateness in ms (0 = as fast as the best case), or None if the
        frame carries no send time."""
        if not pc_t_ms:
            return None
        sample = now_ms - pc_t_ms
        if self.best is not None:
            allowed = self.best + (now_ms - self.best_at) * constants.FRAME_DRIFT_MS_PER_S / 1000.0
            late = sample - allowed
            if late < constants.FRAME_RELEARN_LATE_MS:
                if late <= 0:
                    self.best, self.best_at = sample, now_ms
                    return 0
                return late
            # Seconds late is not a network: the PC's clock moved. Start again.
            self.relearns += 1
        self.best, self.best_at = sample, now_ms
        return 0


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
        self.fresh = False            # a frame arrived since the last tick took one
        self.pc_t_ms = None           # the PC's clock when it sent that frame
        self.last_rx_ms = None        # None = never heard from the PC
        self.pc_addr = None           # (ip, port) - where telemetry goes
        self.frames_rx = 0
        self.frames_stale_dropped = 0
        self.frames_late_dropped = 0
        self.frames_invalid = 0
        self.lateness = FrameLateness()
        self.last_late_ms = None      # the last frame's lateness, for the trace
        self.last_eid = -1            # newest button event applied (pc/protocol.EdgeEvents)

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
        self.last_late_ms = None
        if self.seq >= 0 and ctl["seq"] <= self.seq:
            gap = None if self.last_rx_ms is None else now_ms - self.last_rx_ms
            if gap is None or gap <= constants.WATCHDOG_TIMEOUT_MS:
                self.frames_stale_dropped += 1
                return False
            # A new session: its clock and its button events start afresh.
            self.lateness.reset()
            self.last_eid = -1

        # A frame that spent too long getting here is a stale command, and
        # acting on it is worse than not: it is dropped, and if nothing
        # fresher comes the watchdog stops the robot as for silence.
        late = self.lateness.update(ctl["pc_t_ms"], now_ms)
        self.last_late_ms = late
        if late is not None and late > constants.FRAME_MAX_LATE_MS:
            self.frames_late_dropped += 1
            return False

        self.seq = ctl["seq"]
        self.pc_t_ms = ctl["pc_t_ms"]
        self.enabled = ctl["enabled"]
        self.vx = ctl["vx"]
        self.vy = ctl["vy"]
        self.omega = ctl["omega"]
        self.actions_held = tuple(ctl["actions_held"])
        events = ctl.get("events")
        if events is None:
            # A driver station from before button events (protocol 1).
            for a in ctl["actions_pressed"]:
                self._pressed.append(a)
            for a in ctl["actions_released"]:
                self._released.append(a)
        else:
            # Each press and release is sent in several frames, so one lost
            # frame cannot lose it; the event number makes sure it acts once.
            for eid, action, down in events:
                if eid > self.last_eid:
                    (self._pressed if down else self._released).append(action)
                    self.last_eid = eid
        self.last_rx_ms = now_ms
        self.pc_addr = addr
        self.frames_rx += 1
        self.fresh = True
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
