#!/usr/bin/env python
"""Simulator v1 vs v2 comparison of one config (and optionally two configs on v2), per level.

    python scripts/compare_v1_v2.py --v1 DIR --v2 DIR [--label NAME] [--pair-v2 DIR --pair-label NAME] [--md OUT.md]

Per level: feasible episodes, success % (feasible), collisions, stalls, exits (all episodes), and an exact McNemar test on
success over the feasible seeds present in both (discordant pairs b = v1 only, c = v2 only; two-sided binomial p). With
--pair-v2: the same table and McNemar for config A (--v2) vs config B (--pair-v2), both on simulator v2.
"""
import argparse
import csv
from collections import Counter
from pathlib import Path

LV = ("L0", "L1", "L2", "L3", "L4")


def load(d):
    rows = list(csv.DictReader(open(Path(d) / "results.csv")))
    return {(r["noise"], int(r["seed"])): r for r in rows}


def tf(x):
    return str(x).lower() in ("true", "1")


def stats(R, lv):
    rs = [r for (l, _), r in R.items() if l == lv]
    fe = [r for r in rs if tf(r["feasible"])]
    oc = Counter(r["outcome"] for r in rs)
    return dict(n=len(rs), feas=len(fe), succ=sum(tf(r["success"]) for r in fe), coll=oc.get("collision", 0),
                stall=oc.get("stalled", 0), exit=oc.get("exit", 0))


def mcnemar(A, B, lv):
    from scipy.stats import binomtest
    keys = [k for k in A if k[0] == lv and k in B and tf(A[k]["feasible"]) and tf(B[k]["feasible"])]
    b = sum(tf(A[k]["success"]) and not tf(B[k]["success"]) for k in keys)
    c = sum(tf(B[k]["success"]) and not tf(A[k]["success"]) for k in keys)
    p = binomtest(b, b + c, 0.5).pvalue if b + c else 1.0
    return b, c, p


def table(A, B, la, lb):
    out = [f"| level | {la}: success % (feasible) | {lb}: success % | {la} coll / stall / exit | {lb} coll / stall / exit "
           f"| McNemar b ({la} only) / c ({lb} only), p |", "|---|---|---|---|---|---|"]
    tot = {k: Counter() for k in ("a", "b")}
    for lv in LV:
        sa, sb = stats(A, lv), stats(B, lv)
        b, c, p = mcnemar(A, B, lv)
        for s, t in ((sa, tot["a"]), (sb, tot["b"])):
            t.update({k: s[k] for k in ("feas", "succ", "coll", "stall", "exit")})
        out.append(f"| {lv} | {100 * sa['succ'] / max(sa['feas'], 1):.1f} ({sa['succ']}/{sa['feas']}) | "
                   f"{100 * sb['succ'] / max(sb['feas'], 1):.1f} ({sb['succ']}/{sb['feas']}) | {sa['coll']} / {sa['stall']} / {sa['exit']} | "
                   f"{sb['coll']} / {sb['stall']} / {sb['exit']} | {b} / {c}, p = {p:.3g} |")
    ta, tb = tot["a"], tot["b"]
    out.append(f"| all | {100 * ta['succ'] / max(ta['feas'], 1):.1f} | {100 * tb['succ'] / max(tb['feas'], 1):.1f} | "
               f"{ta['coll']} / {ta['stall']} / {ta['exit']} | {tb['coll']} / {tb['stall']} / {tb['exit']} | |")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--v1", required=True)
    ap.add_argument("--v2", required=True)
    ap.add_argument("--label", default="")
    ap.add_argument("--pair-v2")
    ap.add_argument("--pair-label", default="")
    ap.add_argument("--md")
    a = ap.parse_args()
    V1, V2 = load(a.v1), load(a.v2)
    odo = Counter(r.get("odometry", "") for r in V2.values())
    assert set(odo) == {"rigid"}, f"v2 folder must hold rigid-odometry rows only: {odo}"
    L = [f"### {a.label}: simulator v1 vs v2", "", f"v1 `{a.v1}`, v2 `{a.v2}` ({len(V2)} rows, odometry {dict(odo)}).", ""]
    L += table(V1, V2, "v1", "v2")
    if a.pair_v2:
        P = load(a.pair_v2)
        L += ["", f"### {a.label} vs {a.pair_label}, both simulator v2", ""] + table(V2, P, a.label, a.pair_label)
    txt = "\n".join(L) + "\n"
    print(txt)
    if a.md:
        with open(a.md, "a") as f:
            f.write("\n" + txt)


if __name__ == "__main__":
    main()
