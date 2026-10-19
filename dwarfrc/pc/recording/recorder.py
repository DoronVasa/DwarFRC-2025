"""
Records everything the driver station sees, for "Export to PlotJuggler".

The live plots keep 60 s. This keeps the whole session, so a problem can
be exported after it happened: every telemetry message, every robot log
line, the driver station's own values every tick, and its own log lines.

Memory: a parsed telemetry message is ~10 KB of Python objects, the same
message as compressed JSON ~0.8 KB. So records are kept compressed, and
the driver station's values are kept only when they change (plus the last
unchanged one before each change, so a step exports as a step, not a
ramp). That is ~30 MB per hour of telemetry. Past MAX_BYTES the oldest
records go, so a forgotten driver station cannot run out of memory -
"whole session" then means "as far back as is kept", and says so.

Nothing here decodes on the hot path; export (plotjuggler.py) decodes on a
worker thread.
"""

import json
import zlib
from collections import deque

from recording import plotjuggler as pj

MAX_BYTES = 256 * 1024 * 1024     # ~8 hours of telemetry


def _pack(payload):
    text = json.dumps(payload, separators=(",", ":"))
    return text, zlib.compress(text.encode(), 1)


class Recorder:
    def __init__(self, max_bytes=MAX_BYTES):
        self.max_bytes = max_bytes
        self._records = deque()       # (ds_ms, kind, blob, t_ms, uplink)
        self._bytes = 0
        self.codes = {}               # path -> {text: code}; see plotjuggler.py
        self.first_ms = None          # oldest record still kept
        self.trimmed = False          # True once anything was dropped
        self._ds_text = None          # last DS sample, for change detection
        self._ds_blob = None
        self._ds_held_ms = None       # last tick whose sample was unchanged

    # ------------------------------------------------------------- record
    def telemetry(self, msg, ds_ms):
        pj.note_codes(self.codes, pj.TELEMETRY, msg)
        self._add(ds_ms, pj.TELEMETRY, _pack(msg)[1], msg.get("t_ms"))

    def robot_trace(self, msg, ds_ms):
        """The robot's latency trace (ARCHITECTURE.md section 24). Its
        receive rows carry the PC's send time of each frame, which is what
        lets the export find both one-way delays: kept uncompressed here as
        the least (Pico read time - PC send time) of the message."""
        pj.note_codes(self.codes, pj.ROBOT_TRACE, msg)
        self._add(ds_ms, pj.ROBOT_TRACE, _pack(msg)[1], msg.get("t_ms"),
                  pj.least_uplink(msg))

    def ds_trace(self, rows, cols, ds_ms):
        """The driver station's own per-tick trace, a batch of rows."""
        self._add(ds_ms, pj.DS_TRACE, _pack({"tick": {"cols": cols, "rows": rows}})[1], None)

    def robot_log(self, msg, ds_ms):
        self._add(ds_ms, pj.ROBOT_LOG, _pack(msg)[1], msg.get("t_ms"))

    def ds_log(self, level, text, ds_ms):
        self._add(ds_ms, pj.DS_LOG, _pack({"level": level, "msg": text})[1], None)

    def ds(self, sample, ds_ms):
        """The driver station's own values, once per control tick."""
        text, blob = _pack(sample)
        if text == self._ds_text:
            self._ds_held_ms = ds_ms
            return
        if self._ds_held_ms is not None:
            # The last tick of the old value, so the change is a step.
            self._add(self._ds_held_ms, pj.DS, self._ds_blob, None)
            self._ds_held_ms = None
        pj.note_codes(self.codes, pj.DS, sample)
        self._ds_text, self._ds_blob = text, blob
        self._add(ds_ms, pj.DS, blob, None)

    def _add(self, ds_ms, kind, blob, t_ms, uplink=None):
        self._records.append((ds_ms, kind, blob, t_ms, uplink))
        self._bytes += len(blob) + 64
        if self.first_ms is None:
            self.first_ms = ds_ms
        while self._bytes > self.max_bytes and len(self._records) > 1:
            old = self._records.popleft()
            self._bytes -= len(old[2]) + 64
            self.trimmed = True
            self.first_ms = self._records[0][0]

    # ----------------------------------------------------------- snapshot
    def snapshot(self):
        """(records, codes): a copy to export from another thread while
        recording carries on. Cheap - the blobs are shared, not copied."""
        records = list(self._records)
        if self._ds_held_ms is not None:
            records.append((self._ds_held_ms, pj.DS, self._ds_blob, None, None))
        codes = {path: dict(table) for path, table in self.codes.items()}
        return records, codes

    def span_ms(self, now_ms):
        return 0 if self.first_ms is None else now_ms - self.first_ms

    def size_bytes(self):
        return self._bytes
