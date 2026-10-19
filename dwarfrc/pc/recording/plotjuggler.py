"""
Export a recording (recording/recorder.py) as a CSV file for PlotJuggler.

Pure Python - no Qt - so the host tests can run it, and so the driver
station can run it on a worker thread without touching a widget.

## Why CSV

PlotJuggler opens CSV with its built-in "DataLoad CSV" plugin, which every
build on every platform ships; MCAP, ULog and rosbag each need a plugin
that not every build carries, and MCAP would add a package to the driver
station. Three properties of that loader make one CSV enough for every
value the driver station has (checked against PlotJuggler's own
csv_parser.cpp):

- an EMPTY cell is skipped, not read as zero - so the robot's telemetry
  (10 Hz), the driver station's own values (50 Hz, on change) and the
  logs (on event) share one time column, each at its own rate;
- a column whose first value is text loads as a string series - so a
  state name is still readable at the time cursor;
- the time column must not run backwards - so rows are sorted here.

The same file opens in Excel, pandas or a text editor.

## The columns

`time` is seconds since the driver station started, on its clock. Every
other column is a value, named by its path in the message:

    robot values      the telemetry keys as sent: elevator_pos,
                      state/enabled, outputs/front_left, status_led/rgb/0
    driver station    ds/...: ds/enabled (what the DS asked for),
                      ds/drive/vx, ds/game/phase, ds/telemetry_delay_ms
    logs              log/robot/... and log/ds/...: log/robot/text (the line) and
                      log/robot/level (0-3: DEBUG INFO WARN ERROR)

Nothing is listed here: a value is exported because it is in a message,
so a key the firmware or the driver station adds later is exported too,
with no change to this file. The rules, by type:

    number            as is
    bool              1 / 0
    None              empty cell (a gap) - except in a text value, below
    text              two columns: <path>/text (the words) and <path>/code
                      (a number per distinct text, plottable as steps);
                      None there is the text "None", code 0
    list of text      one 0/1 column per item: commands_running/<name>
    list of numbers   one column per index: status_led/rgb/0..2
    dict              one column per key, the path joined with "/"

The /code numbers are given in order of first appearance and never change
for the life of a driver station session, so two exports from one session
agree.

## Robot time

A telemetry message is stamped with the Pico's clock (t_ms) when it was
taken, and reaches the driver station tens of ms later - more when the
hotspot is busy. Plotting at the arrival time would bunch and stretch the
samples, which is the shape being debugged. So each robot message is
placed at

    t_ms + offset

where offset comes from the least-delayed messages: the smallest
(arrival - t_ms) in each OFFSET_BLOCK_MS of robot time is an anchor, and
offset runs in a straight line from one anchor to the next. The anchors
follow the slow drift between the two crystals (tens of ppm: a third of a
second an hour), and the straight line keeps the spacing between robot
samples the Pico's own - a step in the offset would put a kink in exactly
the shape being debugged.
A reboot restarts t_ms, and starts a new offset ("epoch").
ds/telemetry_delay_ms is each message's delay over that best case.
"""

import bisect
import json
import os
import zlib
from collections import deque

TIME = "time"
OFFSET_BLOCK_MS = 30000       # one clock anchor per this much robot time
REBOOT_DROP_MS = 1000         # t_ms falling further than this = the Pico rebooted
LOG_LEVELS = ("DEBUG", "INFO", "WARN", "ERROR")

# record kinds - see recorder.py
TELEMETRY = "T"
ROBOT_TRACE = "R"             # the robot's latency trace message
ROBOT_LOG = "L"
DS = "D"
DS_TRACE = "S"                # the driver station's per-tick trace
DS_LOG = "M"
_ROBOT_OTHER = (ROBOT_TRACE, ROBOT_LOG)   # on the robot's clock, not telemetry

# Column groups, in file order.
_GROUP_ORDER = {TELEMETRY: 0, ROBOT_TRACE: 1, ROBOT_LOG: 2, DS: 3, DS_TRACE: 4, DS_LOG: 5}

# A table row's time column: t_ms is the robot's clock, ds_ms the DS's.
# A row with both t_ms and pc_t_ms (the PC's send time of a control frame)
# gets the difference as a column - one-way delay, by table:
_SINCE_SEND = {"trace/rx": "uplink_ms", "trace/tick": "input_age_ms"}
_SINCE_SEND_DEFAULT = "since_pc_send_ms"
_WINDOW_MARGIN_MS = 5000      # a message's rows can be this much older than it

# Choices offered by the driver station: (label, seconds or None = all).
WINDOWS = (
    ("last 30 seconds", 30),
    ("last 60 seconds", 60),
    ("last 120 seconds", 120),
    ("last 240 seconds", 240),
    ("whole session", None),
)


class Note(str):
    """Free text - a log line. One text column, no /code: no two are alike."""


class TextSet:
    """A list of text values, exported as one 0/1 column per item."""
    __slots__ = ("items",)

    def __init__(self, items):
        self.items = items


# --------------------------------------------------------------- flatten
def flatten(obj, prefix=""):
    """[(path, value)] for every leaf of a message. value is None, a bool,
    a number, a str or a TextSet."""
    out = []
    _flatten(obj, prefix, out)
    return out


def is_table(obj):
    """{"cols": [...], "rows": [[...], ...]}: many samples in one message,
    exported one CSV row each (the latency traces)."""
    return (isinstance(obj, dict) and isinstance(obj.get("cols"), (list, tuple))
            and isinstance(obj.get("rows"), list))


def split_tables(obj, path=""):
    """[(path, cols, rows)] for every table in a message body."""
    out = []
    if isinstance(obj, dict):
        for key, value in obj.items():
            sub = path + "/" + _clean(key) if path else _clean(key)
            if is_table(value):
                out.append((sub, list(value["cols"]), value["rows"]))
            elif isinstance(value, dict):
                out += split_tables(value, sub)
    return out


def least_uplink(msg):
    """min(Pico read time - PC send time) over a trace message's receive
    rows, or None: the robot's half of the clock-offset estimate."""
    rx = msg.get("rx")
    if not is_table(rx):
        return None
    cols = list(rx["cols"])
    if "t_ms" not in cols or "pc_t_ms" not in cols:
        return None
    a, b = cols.index("t_ms"), cols.index("pc_t_ms")
    best = None
    for row in rx["rows"]:
        try:
            d = row[a] - row[b]
        except (IndexError, TypeError):
            continue
        if row[b] and (best is None or d < best):
            best = d
    return best


def _flatten(obj, path, out):
    if isinstance(obj, dict):
        for key, value in obj.items():
            if is_table(value):
                continue                    # exported as rows, not columns
            key = _clean(key)
            _flatten(value, path + "/" + key if path else key, out)
    elif isinstance(obj, (list, tuple)):
        if obj and all(isinstance(v, str) for v in obj):
            out.append((path, TextSet([_clean(v) for v in obj])))
        elif not obj:
            out.append((path, TextSet([])))
        else:
            for i, value in enumerate(obj):
                _flatten(value, "%s/%d" % (path, i), out)
    else:
        out.append((path, obj))


def _clean(name):
    """A path component PlotJuggler's CSV header can carry."""
    return (str(name).replace(",", "_").replace('"', "_")
            .replace("\n", "_").replace("\r", "_").strip() or "_")


def message_body(kind, payload):
    """The part of a record that becomes columns, by kind."""
    if kind == TELEMETRY:
        return {k: v for k, v in payload.items() if k != "type"}
    if kind == ROBOT_TRACE:
        return {"trace": {k: v for k, v in payload.items() if k != "type"}}
    if kind in (DS, DS_TRACE):
        return {"ds": payload}
    if kind == ROBOT_LOG:
        return {"log": {"robot": _log_body(payload)}}
    return {"log": {"ds": _log_body(payload)}}


def _log_body(payload):
    level = payload.get("level", "INFO")
    return {
        "text": Note("%s %s" % (level, payload.get("msg", ""))),
        "level": LOG_LEVELS.index(level) if level in LOG_LEVELS else 1,
    }


def note_codes(codes, kind, payload):
    """Give every text value in this message a code, if it has none.
    Called by the recorder on every message, so codes are in order of
    first appearance across the whole session."""
    if kind in (ROBOT_LOG, DS_LOG):
        return            # a log's text is free-form; its level is its code
    for path, value in flatten(message_body(kind, payload)):
        if isinstance(value, str):
            table = codes.setdefault(path, {})
            if value not in table:
                table[value] = len(table) + 1     # 0 is None


# ------------------------------------------------------------- robot time
class RobotClock:
    """Places robot records (and the rows inside them) on the driver
    station's clock. See the module docstring, "Robot time".

    times:    {record index: DS ms} for every robot record
    delays:   {telemetry record index: downlink ms}
    epoch_of: {record index: epoch} - which boot of the Pico it came from
    """

    def __init__(self, records):
        # Telemetry, split into epochs at each reboot.
        epochs = []           # [[(t_ms, ds_ms, index), ...], ...]
        tel_rx = []           # arrival order: (ds_ms, epoch, t_ms)
        last_t = None
        self.epoch_of = {}
        for i, rec in enumerate(records):
            ds_ms, kind, t_ms = rec[0], rec[1], rec[3]
            if kind != TELEMETRY or t_ms is None:
                continue
            # A reordered packet is a small step back, not a reboot.
            if last_t is None or t_ms < last_t - REBOOT_DROP_MS:
                epochs.append([])
                last_t = t_ms
            else:
                last_t = max(last_t, t_ms)
            epochs[-1].append((t_ms, ds_ms, i))
            tel_rx.append((ds_ms, len(epochs) - 1, t_ms))
            self.epoch_of[i] = len(epochs) - 1

        # Traces and logs: the epoch of the telemetry that arrived just
        # before, unless their clock says a reboot telemetry has not shown.
        rx_keys = [r[0] for r in tel_rx]
        uplinks = [[] for _ in epochs]          # per epoch: (t_ms, least uplink)
        for i, rec in enumerate(records):
            ds_ms, kind, t_ms = rec[0], rec[1], rec[3]
            if kind not in _ROBOT_OTHER or t_ms is None or not tel_rx:
                continue
            k = bisect.bisect_right(rx_keys, ds_ms) - 1
            epoch = tel_rx[k][1] if k >= 0 else 0
            if k >= 0 and t_ms < tel_rx[k][2] - REBOOT_DROP_MS:
                epoch += 1
            if epoch < len(epochs):
                self.epoch_of[i] = epoch
                if len(rec) > 4 and rec[4] is not None:
                    uplinks[epoch].append((t_ms, rec[4]))

        self.times, self.delays = {}, {}
        self._anchors = []
        for e, samples in enumerate(epochs):
            samples.sort()
            uplinks[e].sort()
            anchors = _anchors(samples, uplinks[e], OFFSET_BLOCK_MS)
            self._anchors.append(anchors)
            prev = None
            for t_ms, ds_ms, i in samples:
                at = t_ms + _offset(anchors, t_ms)
                if prev is not None and at <= prev:
                    at = prev + 1e-3      # never two robot samples out of order
                self.times[i] = at
                self.delays[i] = ds_ms - at
                prev = at

        for i, rec in enumerate(records):
            if rec[1] in _ROBOT_OTHER:
                at = self.to_ds(self.epoch_of.get(i), rec[3])
                # cannot arrive before it was sent
                self.times[i] = rec[0] if at is None else min(at, rec[0])

    def to_ds(self, epoch, t_ms):
        """A robot time in that epoch, on the DS's clock (ms), or None."""
        if epoch is None or t_ms is None or epoch >= len(self._anchors):
            return None
        return t_ms + _offset(self._anchors[epoch], t_ms)


def robot_times(records):
    """({record index: DS ms}, {telemetry record index: downlink ms})."""
    clock = RobotClock(records)
    return clock.times, clock.delays


def _anchors(samples, uplinks, block):
    """[(t, offset)], one per block of robot time, DS ms = t + offset.

    samples: telemetry (t_ms, ds_ms, i), sorted; each gives a downlink
    sample d2 = arrival - t = offset + downlink. uplinks: (t_ms, least
    uplink) from trace messages, sorted; each gives d1 = Pico read time -
    PC send time = -offset + uplink. With both in a block, offset is
    (min d2 - min d1) / 2 - NTP's midpoint, exact when the fastest uplink
    and downlink are equal. With telemetry alone (firmware without the
    trace), offset is min d2: the fastest downlink counted as zero.
    """
    anchors = []
    up_t = [u[0] for u in uplinks]
    start, n = 0, len(samples)
    while start < n:
        end = start
        while end < n and samples[end][0] < samples[start][0] + block:
            end += 1
        t0, t1 = samples[start][0], samples[end - 1][0]
        d2 = min(samples[k][1] - samples[k][0] for k in range(start, end))
        lo = bisect.bisect_left(up_t, t0)
        hi = bisect.bisect_right(up_t, t0 + block)
        if lo < hi:
            d1 = min(uplinks[k][1] for k in range(lo, hi))
            anchors.append(((t0 + t1) / 2.0, (d2 - d1) / 2.0))
        else:
            best = min(range(start, end), key=lambda k: samples[k][1] - samples[k][0])
            anchors.append((samples[best][0], samples[best][1] - samples[best][0]))
        start = end
    return anchors


def _offset(anchors, t):
    """The clock offset at robot time t: a straight line between the two
    anchors around it, held flat before the first and after the last."""
    times = [a[0] for a in anchors]
    k = bisect.bisect_right(times, t)
    if k == 0:
        return anchors[0][1]
    if k == len(anchors):
        return anchors[-1][1]
    (t0, o0), (t1, o1) = anchors[k - 1], anchors[k]
    return o0 + (o1 - o0) * (t - t0) / float(t1 - t0)


# ----------------------------------------------------------------- export
def export(records, codes, now_ms, window_s, path):
    """Write the records from the last window_s seconds (None = all) to a
    CSV at path. records: (ds_ms, kind, blob, t_ms, uplink), in arrival
    order. codes: {path: {text: code}} from the recorder. Returns a dict
    of stats.

    Two passes over the compressed records - one to find the columns and
    the row order, one to write - so memory stays flat however long the
    session: holding every flattened row of an hour would be ~0.5 GB.
    """
    clock = RobotClock(records)
    start = None if window_s is None else now_ms - window_s * 1000.0

    order = []                # (time_ms, record index, row in record)

    def first_pass():
        for i, rec in enumerate(records):
            if start is not None and clock.times.get(i, rec[0]) < start - _WINDOW_MARGIN_MS:
                continue
            for j, at, leaves in _expand(i, rec, clock, _decode(rec)):
                if start is None or at >= start:
                    order.append((at, i, j))
                    yield at, rec[1], leaves

    columns = _columns(first_pass(), codes)
    order.sort()
    index = {}
    sets = {}                 # list path -> its item columns
    for n, (name, source, how) in enumerate(columns):
        index[name] = n
        if how == "item":
            sets.setdefault(source, []).append((n, name[len(source) + 1:]))

    cache, cached = {}, deque()   # a record's rows sit close together in time
    with open(path, "w", newline="\n", encoding="utf-8") as f:
        f.write(",".join([TIME] + [c[0] for c in columns]) + "\n")
        for at, i, j in order:
            rows = cache.get(i)
            if rows is None:
                rows = cache[i] = dict((r[0], r[2]) for r in
                                       _expand(i, records[i], clock, _decode(records[i])))
                cached.append(i)
                if len(cached) > 256:
                    cache.pop(cached.popleft(), None)
            cells = [""] * len(columns)
            _fill(cells, index, sets, rows[j], codes)
            f.write("%.3f," % (at / 1000.0) + ",".join(cells) + "\n")

    span = (order[-1][0] - order[0][0]) / 1000.0 if order else 0.0
    return {
        "path": path,
        "rows": len(order),
        "columns": len(columns) + 1,
        "seconds": round(span, 1),
        "bytes": os.path.getsize(path),
    }


def _decode(rec):
    return json.loads(zlib.decompress(rec[2]))


def _expand(i, rec, clock, payload):
    """[(row, time ms, leaves)]: the record's own row (-1), then one per
    row of each table in it."""
    ds_ms, kind = rec[0], rec[1]
    body = message_body(kind, payload)
    at = clock.times.get(i, ds_ms)
    leaves = flatten(body)
    if i in clock.delays:
        leaves.append(("ds/telemetry_delay_ms", round(clock.delays[i], 1)))
    out = [(-1, at, leaves)]
    epoch = clock.epoch_of.get(i)
    j = 0
    for path, cols, rows in split_tables(body):
        tcol = cols[0] if cols else None
        for row in rows:
            values = dict(zip(cols, row))
            row_at = None
            if tcol == "t_ms":
                row_at = clock.to_ds(epoch, values.get("t_ms"))
            elif tcol == "ds_ms" and isinstance(values.get("ds_ms"), (int, float)):
                row_at = float(values["ds_ms"])
            if row_at is None:
                row_at = at
            row_leaves = [(path + "/" + _clean(c), v) for c, v in values.items()
                          if c != "ds_ms" and not isinstance(v, (dict, list))]
            pc_t = values.get("pc_t_ms")
            if tcol == "t_ms" and isinstance(pc_t, (int, float)) and pc_t:
                name = _SINCE_SEND.get(path, _SINCE_SEND_DEFAULT)
                row_leaves.append((path + "/" + name, round(row_at - pc_t, 1)))
            out.append((j, row_at, row_leaves))
            j += 1
    return out


def _columns(rows, codes):
    """[(column name, source path, how)] in file order. how is one of
    'value', 'text', 'code', 'item'."""
    seen = {}                 # path -> (group, order, how, items)
    order = 0
    none_only = {}
    for _, kind, leaves in rows:
        group = _GROUP_ORDER[kind]
        for path, value in leaves:
            if value is None:
                none_only.setdefault(path, (group, order))
                order += 1
                continue
            entry = seen.get(path)
            if entry is None:
                entry = seen[path] = [group, order, None, []]
                order += 1
            if isinstance(value, Note):
                entry[2] = "note"
            elif isinstance(value, TextSet):
                entry[2] = "set"
                for item in value.items:
                    if item not in entry[3]:
                        entry[3].append(item)
            elif isinstance(value, str):
                entry[2] = "text"
            elif entry[2] is None:
                entry[2] = "value"

    # A value that was only ever None still gets its column - unless the
    # path is a group in other rows (status_led/rgb is None in a rainbow,
    # status_led/rgb/0-2 otherwise), or a text value elsewhere in the session.
    groups = set()
    for path in seen:
        parts = path.split("/")
        for k in range(1, len(parts)):
            groups.add("/".join(parts[:k]))
    for path, (group, at) in none_only.items():
        if path not in seen and path not in groups:
            seen[path] = [group, at, "text" if path in codes else "value", []]

    columns = []
    for path, (group, at, how, items) in sorted(seen.items(), key=lambda e: (e[1][0], e[1][1])):
        if how == "set":
            columns += [(path + "/" + item, path, "item") for item in items]
        elif how == "text":
            columns += [(path + "/text", path, "text"), (path + "/code", path, "code")]
        elif how == "note":
            columns.append((path, path, "note"))
        else:
            columns.append((path, path, "value"))
    return columns


def _fill(cells, index, sets, leaves, codes):
    for path, value in leaves:
        if isinstance(value, TextSet):
            present = set(value.items)
            for n, item in sets.get(path, ()):
                cells[n] = "1" if item in present else "0"
            continue
        if isinstance(value, Note):
            if path in index:
                cells[index[path]] = _quote(value)
            continue
        text_name = path + "/text"
        if text_name in index:
            if value is None or isinstance(value, str):
                cells[index[text_name]] = _quote("None" if value is None else value)
                code = 0 if value is None else codes.get(path, {}).get(value)
                cells[index[path + "/code"]] = "" if code is None else str(code)
            continue
        n = index.get(path)
        if n is None or isinstance(value, str):
            continue
        cells[n] = _number(value)


def _number(value):
    if value is None:
        return ""
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if value != value or value in (float("inf"), float("-inf")):
            return ""
        return repr(value)
    return ""


def _quote(text):
    # PlotJuggler strips one pair of quotes and has no escape for a quote
    # inside them, so an inner quote becomes an apostrophe.
    text = str(text).replace('"', "'").replace("\r", " ").replace("\n", " ")
    return '"%s"' % text
