"""
Wire format: newline-delimited JSON, one message per datagram (a datagram
may carry several if a sender coalesces).

This file is mirrored by pc/protocol.py. Any change here must be made
there too, and in docs/ARCHITECTURE.md section 8.

Message kinds:
  control    PC   -> Pico       50Hz
  telemetry  Pico -> PC         10Hz
  log        Pico -> PC         event-driven, rate-limited
  beacon     Pico -> broadcast  1Hz
"""

import json

import constants

MSG_CONTROL = "control"
MSG_TELEMETRY = "telemetry"
MSG_LOG = "log"
MSG_BEACON = "beacon"
MSG_TRACE = "trace"


def encode(msg):
    """dict -> bytes, newline-terminated."""
    return (json.dumps(msg) + "\n").encode()


def decode(data):
    """bytes -> list of dicts. Malformed lines are skipped, not raised.

    A control link over a flaky hotspot must never die because one
    datagram arrived truncated.
    """
    out = []
    try:
        text = data.decode()
    except Exception:
        return out
    for line in text.split("\n"):
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except Exception:
            continue
        if isinstance(msg, dict) and "type" in msg:
            out.append(msg)
    return out


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _num(msg, key, default=0.0):
    v = msg.get(key, default)
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return default
    return float(v)


def _str_list(msg, key):
    v = msg.get(key)
    if not isinstance(v, (list, tuple)):
        return []
    return [x for x in v if isinstance(x, str)]


def validate_control(msg):
    """Normalize an inbound control message, or return None if unusable.

    Anything questionable is coerced to the safe value rather than
    rejected outright, except a missing/!=control type or a non-integer
    seq, which mean the sender is not speaking this protocol.
    """
    if msg.get("type") != MSG_CONTROL:
        return None
    seq = msg.get("seq")
    if not isinstance(seq, int) or isinstance(seq, bool):
        return None

    drive = msg.get("drive")
    if not isinstance(drive, dict):
        drive = {}

    lim = constants.DRIVE_AXIS_LIMIT
    return {
        "seq": seq,
        "pc_t_ms": _num(msg, "pc_t_ms", 0.0),
        # Absent or non-bool enabled is treated as DISABLED, never enabled.
        "enabled": msg.get("enabled") is True,
        "vx": _clamp(_num(drive, "vx"), -lim, lim),
        "vy": _clamp(_num(drive, "vy"), -lim, lim),
        "omega": _clamp(_num(drive, "omega"), -lim, lim),
        "actions_held": _str_list(msg, "actions_held"),
        "actions_pressed": _str_list(msg, "actions_pressed"),
        "actions_released": _str_list(msg, "actions_released"),
    }


def make_beacon(ip, t_ms, seq):
    return {
        "type": MSG_BEACON,
        "device": constants.DEVICE_ID,
        "proto": constants.PROTOCOL_VERSION,
        "ip": ip,
        "control_port": constants.CONTROL_PORT,
        "telemetry_port": constants.TELEMETRY_PORT,
        "seq": seq,
        "ts_ms": t_ms,
    }


def make_telemetry(seq, t_ms, state, values):
    msg = {
        "type": MSG_TELEMETRY,
        "seq": seq,
        "t_ms": t_ms,
        "state": state,
    }
    msg.update(values)
    return msg


def make_trace(seq, t_ms, values):
    """Latency diagnostics, sent right after each telemetry message as its
    own datagram: telemetry is already over one packet (fragmented), and
    the traces would make it three. See ARCHITECTURE.md section 24."""
    msg = {"type": MSG_TRACE, "seq": seq, "t_ms": t_ms}
    msg.update(values)
    return msg


def make_log(t_ms, level, text):
    return {"type": MSG_LOG, "t_ms": t_ms, "level": level, "msg": text}
