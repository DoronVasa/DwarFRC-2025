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

TIME = "time"
OFFSET_BLOCK_MS = 30000       # one clock anchor per this much robot time
REBOOT_DROP_MS = 1000         # t_ms falling further than this = the Pico rebooted
LOG_LEVELS = ("DEBUG", "INFO", "WARN", "ERROR")

# record kinds - see recorder.py
TELEMETRY = "T"
ROBOT_LOG = "L"
DS = "D"
DS_LOG = "M"

# Column groups, in file order.
_GROUP_ORDER = {TELEMETRY: 0, ROBOT_LOG: 1, DS: 2, DS_LOG: 3}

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


def _flatten(obj, path, out):
    if isinstance(obj, dict):
        for key, value in obj.items():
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
    if kind == DS:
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
def robot_times(records):
    """{record index: time in DS ms} for every robot record (telemetry and
    robot log), and {record index: delay ms} for telemetry. records are
    (ds_ms, kind, blob, t_ms) in arrival order."""
    # Telemetry, split into epochs at each reboot.
    epochs = []               # [[(t_ms, ds_ms, index), ...], ...]
    tel_rx = []               # arrival order: (ds_ms, epoch, t_ms)
    last_t = None
    for i, (ds_ms, kind, _, t_ms) in enumerate(records):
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

    times, delays = {}, {}
    offsets = []              # per epoch: (sorted t list, offset list)
    for samples in epochs:
        samples.sort()
        t = [s[0] for s in samples]
        lag = [s[1] - s[0] for s in samples]
        anchors = _anchors(t, lag, OFFSET_BLOCK_MS)
        offsets.append(anchors)
        off = [_offset(anchors, x) for x in t]
        prev = None
        for (t_ms, ds_ms, i), o in zip(samples, off):
            at = t_ms + o
            if prev is not None and at <= prev:
                at = prev + 1e-3      # never two robot samples out of order
            times[i] = at
            delays[i] = ds_ms - at
            prev = at

    # Logs: the epoch of the telemetry that arrived just before, unless the
    # log's clock says it is from a reboot that telemetry has not shown yet.
    rx_keys = [r[0] for r in tel_rx]
    for i, (ds_ms, kind, _, t_ms) in enumerate(records):
        if kind != ROBOT_LOG:
            continue
        at = None
        if t_ms is not None and tel_rx:
            k = bisect.bisect_right(rx_keys, ds_ms) - 1
            epoch = tel_rx[k][1] if k >= 0 else 0
            if k >= 0 and t_ms < tel_rx[k][2] - REBOOT_DROP_MS:
                epoch += 1
            if epoch < len(offsets):
                # cannot arrive before it was sent
                at = min(t_ms + _offset(offsets[epoch], t_ms), ds_ms)
        times[i] = ds_ms if at is None else at
    return times, delays


def _anchors(t, lag, block):
    """[(t, lag)]: the least-delayed sample in each block of robot time.
    t must be sorted."""
    anchors = []
    start, n = 0, len(t)
    while start < n:
        end = start
        while end < n and t[end] < t[start] + block:
            end += 1
        best = min(range(start, end), key=lambda k: lag[k])
        anchors.append((t[best], lag[best]))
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
    CSV at path. records: (ds_ms, kind, blob, t_ms), in arrival order.
    codes: {path: {text: code}} from the recorder. Returns a dict of stats.

    Two passes over the compressed records - one to find the columns, one
    to write - so memory stays flat however long the session: holding
    every flattened row of an hour would be ~0.5 GB.
    """
    times, delays = robot_times(records)
    start = None if window_s is None else now_ms - window_s * 1000.0

    order = []                # (time_ms, record index), sorted
    for i, (ds_ms, _, _, _) in enumerate(records):
        at = times.get(i, ds_ms)
        if start is None or at >= start:
            order.append((at, i))
    order.sort()

    def rows():
        for at, i in order:
            _, kind, blob, _ = records[i]
            leaves = flatten(message_body(kind, json.loads(zlib.decompress(blob))))
            if i in delays:
                leaves.append(("ds/telemetry_delay_ms", round(delays[i], 1)))
            yield at, kind, leaves

    columns = _columns(rows(), codes)
    index = {}
    sets = {}                 # list path -> its item columns
    for n, (name, source, how) in enumerate(columns):
        index[name] = n
        if how == "item":
            sets.setdefault(source, []).append((n, name[len(source) + 1:]))
    with open(path, "w", newline="\n", encoding="utf-8") as f:
        f.write(",".join([TIME] + [c[0] for c in columns]) + "\n")
        for at, _, leaves in rows():
            cells = [""] * len(columns)
            _fill(cells, index, sets, leaves, codes)
            f.write("%.3f," % (at / 1000.0) + ",".join(cells) + "\n")

    span = (order[-1][0] - order[0][0]) / 1000.0 if order else 0.0
    return {
        "path": path,
        "rows": len(order),
        "columns": len(columns) + 1,
        "seconds": round(span, 1),
        "bytes": os.path.getsize(path),
    }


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
