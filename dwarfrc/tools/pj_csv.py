"""PlotJuggler's CSV reader, ported line for line from
plotjuggler_plugins/DataLoadCSV/csv_parser.cpp, for the host tests: an
exported file is read back the way PlotJuggler would read it."""

def pj_split(line, sep=","):
    """csv_parser.cpp SplitLine, line for line."""
    parts = []; inside = False; quoted = False; start = 0; qs = qe = 0
    n = len(line)
    for pos in range(n):
        if line[pos] == '"':
            if inside: quoted = True; qe = pos - 1
            else: qs = pos + 1
            inside = not inside
        done = False; add_empty = False; end = pos
        if not inside and line[pos] == sep: done = True
        if pos + 1 == n:
            done = True; end = pos + 1
            if line[pos] == sep: end = pos; add_empty = True
        if done:
            part = line[qs:qe + 1] if quoted else line[start:end]
            parts.append(part.strip()); start = pos + 1; quoted = False; inside = False
        if add_empty: parts.append("")
    return parts

def pj_is_number(text):
    try: float(text); return True
    except ValueError: return False

def pj_read(path):
    """(header, {column: [(t, value)]}, problems) the way PlotJuggler loads
    it with 'time' as the time column."""
    lines = open(path, encoding="utf-8").read().split("\n")
    if lines and lines[-1] == "": lines.pop()
    header = pj_split(lines[0]); problems = []
    if len(set(header)) != len(header): problems.append("duplicate column names")
    if any(not h for h in header): problems.append("empty column name")
    ti = header.index("time") if "time" in header else -1
    if ti != 0: problems.append("time is not the first column")
    kinds = [None] * len(header); series = {h: [] for h in header}
    prev = None
    for k, line in enumerate(lines[1:], 2):
        parts = pj_split(line)
        if len(parts) != len(header):
            problems.append("line %d: %d cells, header has %d" % (k, len(parts), len(header))); continue
        if not pj_is_number(parts[ti]):
            problems.append("line %d: time %r" % (k, parts[ti])); continue
        t = float(parts[ti])
        if prev is not None and t < prev: problems.append("line %d: time runs backwards" % k)
        prev = t
        for i, cell in enumerate(parts):
            if i == ti or cell == "": continue
            if kinds[i] is None: kinds[i] = "number" if pj_is_number(cell) else "text"
            if kinds[i] == "number":
                if not pj_is_number(cell):
                    problems.append("line %d: text %r in number column %s (PJ drops it)" % (k, cell, header[i]))
                    continue
                series[header[i]].append((t, float(cell)))
            else:
                series[header[i]].append((t, cell))
    # PlotJuggler's curve tree splits names on '/': no name may be both a
    # curve and a folder.
    names = set(header)
    for h in header:
        p = h.split("/")
        for j in range(1, len(p)):
            if "/".join(p[:j]) in names:
                problems.append("%s is both a curve and a folder (%s)" % ("/".join(p[:j]), h))
    return header, series, problems

