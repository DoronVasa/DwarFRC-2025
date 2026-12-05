"""
Mirror of pico/comms/protocol.py. Newline-delimited JSON over UDP.

Keep the two in sync. If you add a field or a message kind, update this
file, pico/comms/protocol.py, and docs/ARCHITECTURE.md section 8 in the
same change.
"""

from __future__ import annotations

import json
import time

PROTOCOL_VERSION = 2      # 2: button events (ARCHITECTURE.md section 25)
DEVICE_ID = "dwarfrc-pico"

MSG_CONTROL = "control"
MSG_TELEMETRY = "telemetry"
MSG_LOG = "log"
MSG_BEACON = "beacon"
MSG_TRACE = "trace"         # latency diagnostics, ARCHITECTURE.md section 24

# Must match pico/constants.py.
CONTROL_PORT = 5800      # Pico listens
TELEMETRY_PORT = 5801    # PC listens
DISCOVERY_PORT = 5802    # PC listens for beacons

CONTROL_PERIOD_MS = 20   # 50Hz
LINK_LOST_MS = 1000      # UI-only concept; the Pico has its own watchdog
BEACON_LOST_MS = 5000

_T0 = time.monotonic()


def pc_now_ms() -> int:
    """Milliseconds since app start. Never wall clock, matching the Pico."""
    return int((time.monotonic() - _T0) * 1000)


def pc_now_ms_precise() -> float:
    """pc_now_ms() with the fraction kept - for timing the driver station
    itself (the latency trace), never for the wire."""
    return (time.monotonic() - _T0) * 1000.0


def encode(msg: dict) -> bytes:
    return (json.dumps(msg, separators=(",", ":")) + "\n").encode()


def decode(data: bytes) -> list[dict]:
    out = []
    try:
        text = data.decode()
    except UnicodeDecodeError:
        return out
    for line in text.split("\n"):
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except ValueError:
            continue
        if isinstance(msg, dict) and "type" in msg:
            out.append(msg)
    return out


# Every button press and release is sent in this many control frames, so
# a lost frame cannot lose it, and never once older than EDGE_MAX_AGE_MS -
# the robot drops frames that late anyway (pico constants.FRAME_MAX_LATE_MS).
EDGE_REPEAT = 5
EDGE_MAX_AGE_MS = 100


class EdgeEvents:
    """Button presses and releases as numbered events (protocol 2).

    Each is sent in EDGE_REPEAT frames in a row; the robot applies each
    number once (ControlState.last_eid), so the repeats cost nothing and a
    lost frame costs nothing either. Numbers only ever go up for the life
    of the driver station; the robot starts afresh with a new session.
    """

    def __init__(self, repeat=EDGE_REPEAT, max_age_ms=EDGE_MAX_AGE_MS):
        self.repeat = repeat
        self.max_age_ms = max_age_ms
        self.next_id = 1
        self._pending = []            # [id, action, 1|0, sends left, created ms]

    def add(self, pressed, released, now_ms):
        for down, actions in ((1, pressed), (0, released)):
            for action in actions:
                self._pending.append([self.next_id, action, down, self.repeat, now_ms])
                self.next_id += 1

    def take(self, now_ms):
        """The events for the frame being sent now."""
        self._pending = [e for e in self._pending
                         if e[3] > 0 and now_ms - e[4] <= self.max_age_ms]
        out = []
        for e in self._pending:
            out.append([e[0], e[1], e[2]])
            e[3] -= 1
        return out

    def clear(self):
        self._pending = []


def make_control(seq, enabled, vx, vy, omega, held, events) -> dict:
    return {
        "type": MSG_CONTROL,
        "seq": seq,
        "pc_t_ms": pc_now_ms(),
        "enabled": bool(enabled),
        "drive": {
            "vx": round(float(vx), 4),
            "vy": round(float(vy), 4),
            "omega": round(float(omega), 4),
        },
        "actions_held": list(held),
        "events": [list(e) for e in events],
    }


def beacon_proto(msg: dict):
    """The protocol version a beacon says the robot speaks, or None."""
    v = msg.get("proto")
    return v if isinstance(v, int) and not isinstance(v, bool) else None


def is_our_beacon(msg: dict) -> bool:
    return (
        msg.get("type") == MSG_BEACON
        and msg.get("device") == DEVICE_ID
        and isinstance(msg.get("ip"), str)
    )
