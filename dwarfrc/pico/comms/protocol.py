"""
Wire format: newline-delimited JSON, one message per datagram (a datagram
may carry several if a sender coalesces).

This file is mirrored by pc/protocol.py. Any change here must be made
there too, and in docs/ARCHITECTURE.md section 8.

Message kinds:
  control    PC   -> Pico       50Hz
  telemetry  Pico -> PC         10Hz
  trace      Pico -> PC         10Hz, latency diagnostics
  log        Pico -> PC         event-driven, rate-limited
  beacon     Pico -> broadcast  1Hz

Protocol 2: control frames carry button presses and releases as numbered
"events", each repeated in several frames (ARCHITECTURE.md section 25).
"""

import json

import constants

MSG_CONTROL = "control"
MSG_TELEMETRY = "telemetry"
MSG_LOG = "log"
MSG_BEACON = "beacon"
MSG_TRACE = "trace"


def dumps(obj):
    """Compact JSON - no space after "," and ":", a tenth fewer bytes to
    format and send. Older MicroPython has no separators argument."""
    try:
        return json.dumps(obj, separators=(",", ":"))
    except TypeError:
        return json.dumps(obj)


def encode(msg):
    """dict -> bytes, newline-terminated."""
    return (dumps(msg) + "\n").encode()


def fields(values):
    """A dict's members as JSON text without the braces ('"a":1,"b":2'),
    "" for an empty dict. Telemetry is encoded a provider at a time and
    the pieces joined with join_fields() (ARCHITECTURE.md section 25)."""
    return dumps(values)[1:-1]


def join_fields(parts):
    """The pieces from fields() as one encoded message. A key in two
    pieces appears twice and the later one wins when decoded - the same
    rule as dict.update()."""
    return ("{" + ",".join(p for p in parts if p) + "}\n").encode()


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


EVENTS_MAX = 32          # button events per frame; more is not this protocol


def _events(msg):
    """[(event number, action, pressed)] in number order, or None when the
    frame has none (a protocol-1 driver station sends lists instead)."""
    v = msg.get("events")
    if not isinstance(v, (list, tuple)):
        return None
    out = []
    for e in v[:EVENTS_MAX]:
        if (isinstance(e, (list, tuple)) and len(e) == 3
                and isinstance(e[0], int) and not isinstance(e[0], bool)
                and isinstance(e[1], str)):
            out.append((e[0], e[1], bool(e[2])))
    out.sort()
    return out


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
        "events": _events(msg),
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
