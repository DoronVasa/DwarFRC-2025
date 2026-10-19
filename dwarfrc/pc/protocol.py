"""
Mirror of pico/comms/protocol.py. Newline-delimited JSON over UDP.

Keep the two in sync. If you add a field or a message kind, update this
file, pico/comms/protocol.py, and docs/ARCHITECTURE.md section 8 in the
same change.
"""

from __future__ import annotations

import json
import time

PROTOCOL_VERSION = 1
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
    return (json.dumps(msg) + "\n").encode()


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


def make_control(seq, enabled, vx, vy, omega, held, pressed, released) -> dict:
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
        "actions_pressed": list(pressed),
        "actions_released": list(released),
    }


def is_our_beacon(msg: dict) -> bool:
    return (
        msg.get("type") == MSG_BEACON
        and msg.get("device") == DEVICE_ID
        and isinstance(msg.get("ip"), str)
    )
