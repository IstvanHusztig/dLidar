#!/usr/bin/env python3
"""Compare dLidar's blind-passage output with dMapper's reference.

    tools/compare_passage.py passageNNNN.tsv eventsNNNN.tsv windows_recN.csv events_recN.csv

dLidar's files come from bin/blind_passage_replay (or a recording); dMapper's
from tools/blind_passage.py (openspec/changes/blind-passage-warning/reference/,
dMapper commit af54017c). Per window: points, voxels and pieces exactly;
l_min, l_mid, l_max and ratio within --tol relative; the weak axis within
--tol after making its largest component positive. Events: kind, t,
t_decision and note exactly; the mean reading and axis within --event-tol.
Windows without points: dMapper writes them, dLidar does not; they must be
unread in dMapper's table. Exit 0 when everything matches, 1 otherwise.
"""
import argparse
import csv
import math
import sys


def read_table(path, delimiter):
    with open(path, newline="") as f:
        lines = [line for line in f if not line.startswith("#")]
    return list(csv.DictReader(lines, delimiter=delimiter))


def num(s):
    return None if s is None or s == "" else float(s)


def close(a, b, tol):
    if a is None or b is None:
        return a is None and b is None
    return abs(a - b) <= tol * max(1.0, abs(a), abs(b))


def positive_axis(v):
    """The axis with its largest component (by magnitude) positive."""
    if any(c is None for c in v):
        return v
    k = max(range(3), key=lambda i: abs(v[i]))
    return v if v[k] >= 0 else [-c for c in v]


def compare_windows(ours, ref, tol, report):
    mine = {int(r["window"]): r for r in ours}
    bad = 0
    for r in ref:
        w = int(r["window"])
        read_ref = r["no_reading"] == ""
        m = mine.get(w)
        if m is None:
            if int(r["points"]) != 0 or read_ref:
                report(f"window {w}: missing in dLidar's table (dMapper: {r['points']} points)")
                bad += 1
            continue
        for a, b in (("points", "points"), ("voxels", "voxels"), ("pieces", "pieces")):
            if m[a] == "" or int(m[a]) != int(r[b]):
                report(f"window {w}: {a} {m[a]} != {r[b]}")
                bad += 1
        if (m["status"] == "read") != read_ref:
            report(f"window {w}: status {m['status']} vs no_reading '{r['no_reading']}'")
            bad += 1
            continue
        if not read_ref:
            continue
        for a in ("l_min", "l_mid", "l_max", "ratio"):
            if not close(num(m[a]), num(r[a]), tol):
                report(f"window {w}: {a} {m[a]} != {r[a]}")
                bad += 1
        ax = positive_axis([num(m[c]) for c in ("axis_x", "axis_y", "axis_z")])
        rx = positive_axis([num(r[c]) for c in ("weak_x", "weak_y", "weak_z")])
        if not all(close(a, b, tol) for a, b in zip(ax, rx)):
            report(f"window {w}: axis {ax} != {rx}")
            bad += 1
    extra = sorted(set(mine) - {int(r["window"]) for r in ref})
    if extra:
        report(f"windows only in dLidar's table: {extra[:10]}")
        bad += len(extra)
    return bad


# dLidar's note names -> dMapper's.
NOTES = {"": "", "limit": "limit", "recording_end": "recording end", "recording end": "recording end"}


def compare_events(ours, ref, tol, report):
    mine = [r for r in ours if r["kind"] in ("start", "end", "blind_start", "blind_end")]
    bad = 0
    if len(mine) != len(ref):
        report(f"events: {len(mine)} in dLidar's file, {len(ref)} in dMapper's")
        bad += 1
    for i, (m, r) in enumerate(zip(mine, ref)):
        kind = "blind_" + m["kind"] if not m["kind"].startswith("blind_") else m["kind"]
        where = f"event {i + 1} ({r['event']} at {r['t']})"
        if kind != r["event"]:
            report(f"{where}: kind {m['kind']}")
            bad += 1
        if not close(num(m["t"]), num(r["t"]), 1e-9) or not close(num(m["decided_t"]), num(r["t_decision"]), 1e-9):
            report(f"{where}: t {m['t']} / decided {m['decided_t']} != {r['t']} / {r['t_decision']}")
            bad += 1
        if NOTES.get(m["note"], m["note"]) != r["note"]:
            report(f"{where}: note '{m['note']}' != '{r['note']}'")
            bad += 1
        if r["event"] == "blind_end" and not close(num(m["duration"]), num(r["duration"]), 1e-9):
            report(f"{where}: duration {m['duration']} != {r['duration']}")
            bad += 1
        if not close(num(m["value"]), num(r["ratio"]), tol):
            report(f"{where}: mean reading {m['value']} != {r['ratio']}")
            bad += 1
        ax = positive_axis([num(m[c]) for c in ("axis_x", "axis_y", "axis_z")])
        rx = positive_axis([num(r[c]) for c in ("weak_x", "weak_y", "weak_z")])
        if not all(close(a, b, tol) for a, b in zip(ax, rx)):
            report(f"{where}: axis {ax} != {rx}")
            bad += 1
    return bad


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("passage_tsv")
    p.add_argument("events_tsv")
    p.add_argument("windows_csv")
    p.add_argument("events_csv")
    p.add_argument("--tol", type=float, default=1e-6, help="relative tolerance of the window readings")
    p.add_argument("--event-tol", type=float, default=1e-6, help="relative tolerance of the events' means")
    p.add_argument("--max-lines", type=int, default=40, help="differences printed at most")
    a = p.parse_args()

    printed = [0]

    def report(line):
        if printed[0] < a.max_lines:
            print(line)
        printed[0] += 1

    ours_w = read_table(a.passage_tsv, "\t")
    ref_w = read_table(a.windows_csv, ",")
    ours_e = read_table(a.events_tsv, "\t")
    ref_e = read_table(a.events_csv, ",")
    bw = compare_windows(ours_w, ref_w, a.tol, report)
    be = compare_events(ours_e, ref_e, a.event_tol, report)
    read = sum(1 for r in ref_w if r["no_reading"] == "")
    print(f"windows: {len(ref_w)} in dMapper's table ({read} read), {len(ours_w)} in dLidar's; {bw} differences")
    print(f"events: {len(ref_e)} in dMapper's file; {be} differences")
    print("MATCH" if bw == 0 and be == 0 else "DIFFERENT")
    return 0 if bw == 0 and be == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
