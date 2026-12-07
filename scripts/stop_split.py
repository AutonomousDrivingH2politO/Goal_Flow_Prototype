#!/usr/bin/env python
"""Failures before vs after the stop-line stop, per run, level and outcome (read-only; Can 2026-12-07).

    python scripts/stop_split.py DIR [DIR ...] [--md OUT.md]

Feasible scenes only. "after stop" = stop_reached True (the car completed a stop-line stop before failing); "before stop" = not. Note: the
stop line lies at 0.4-0.6 of the 25 m obstacle sector (Phase 1 scene definition), so "after stop" is still inside the
sector (its second half). Also counts failures where the car crossed the line without a stop-line stop (stop_pos set,
stop_reached False).
"""
import argparse
import csv
import math
from collections import Counter
from pathlib import Path

LV = ("L0", "L1", "L2", "L3", "L4")
FAIL = ("collision", "exit", "stalled", "timeout")


def tf(x):
    return str(x).lower() in ("true", "1")


def split(d):
    rows = list(csv.DictReader(open(Path(d) / "results.csv")))
    C = Counter()
    for r in rows:
        if r["outcome"] == "success" or not tf(r["feasible"]):
            continue                                       # infeasible scenes: a stall there is the correct brake
        sp = float(r["stop_pos"]) if r.get("stop_pos") not in (None, "", "nan") else math.nan
        where = "after" if tf(r["stop_reached"]) else ("crossed" if not math.isnan(sp) else "before")
        C[(r["noise"], r["outcome"], where)] += 1
    return C, sum(tf(r["feasible"]) for r in rows)


def table(d):
    C, n = split(d)
    L = [f"**{Path(d).name}** ({n} feasible episodes; failures on feasible scenes only): before stop / after stop / crossed the line without a stop",
         "", "| level | " + " | ".join(FAIL) + " | all |", "|---|" + "---|" * (len(FAIL) + 1)]
    tot = Counter()
    for lv in LV + ("all",):
        cells, s = [], Counter()
        for o in FAIL:
            v = [sum(C[(l, o, w)] for l in (LV if lv == "all" else (lv,))) for w in ("before", "after", "crossed")]
            s.update(dict(zip(("b", "a", "c"), v)))
            cells.append(f"{v[0]} / {v[1]} / {v[2]}")
        L.append(f"| {lv} | " + " | ".join(cells) + f" | {s['b']} / {s['a']} / {s['c']} |")
    return L


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--md")
    a = ap.parse_args()
    out = []
    for d in a.dirs:
        out += table(d) + [""]
    txt = "\n".join(out)
    print(txt)
    if a.md:
        with open(a.md, "a") as f:
            f.write("\n" + txt + "\n")
