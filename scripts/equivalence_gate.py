#!/usr/bin/env python
"""Equivalence gate (DEVIATIONS "Equivalence gate", fixed 2026-12-06; on simulator v3 per Can 2026-12-07).

    python scripts/equivalence_gate.py --a DIR_goalflow_juno --b DIR_goalflow_juno_fast --md OUT.md

50 episodes (dev seeds 800000-800009 x L0-L4, w12, B_best, setting E) in both folders. PASS iff all 50 outcomes are
identical AND every per-episode metric (min clearance, time to goal (episode time), stalls (stalled flag), door flips)
differs by at most 1e-3; else FAIL. Also: per-scan plan-time distribution of both (all plan calls, ms).
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

TOL = 1e-3
METRICS = ("min_clearance", "time", "stalled", "flips")


def rows(d):
    R = [json.loads(x) for x in open(Path(d) / "rows.jsonl")]
    return {(r["noise"], int(r["seed"])): r for r in R}


def num(v):
    return float(v) if not isinstance(v, bool) else float(int(v))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True)
    ap.add_argument("--b", required=True)
    ap.add_argument("--md")
    a = ap.parse_args()
    A, B = rows(a.a), rows(a.b)
    keys = sorted(A)
    assert len(keys) == 50 and set(keys) == set(B), (len(keys), len(B))
    for k in keys:
        for R, want in ((A, "goalflow_juno"), (B, "goalflow_juno_fast")):
            r = R[k]
            assert r["planner"] == want and r.get("odometry") == "rigid" and r.get("maploc") == "bounded", (k, r["planner"])
    bad_out, bad_met, worst = [], [], {m: 0.0 for m in METRICS}
    for k in keys:
        ra, rb = A[k], B[k]
        if ra["outcome"] != rb["outcome"]:
            bad_out.append((k, ra["outcome"], rb["outcome"]))
        for m in METRICS:
            x, y = num(ra[m]), num(rb[m])
            d = 0.0 if (math.isinf(x) and x == y) or (math.isnan(x) and math.isnan(y)) else abs(x - y)
            worst[m] = max(worst[m], d)
            if not d <= TOL:
                bad_met.append((k, m, ra[m], rb[m]))
    ok = not bad_out and not bad_met

    def pt(R):
        v = np.array([ms for r in R.values() for trig, ms in r["plan_times"] if trig == "plan"])
        return dict(n=len(v), p50=float(np.median(v)), p90=float(np.percentile(v, 90)), p99=float(np.percentile(v, 99)),
                    max=float(v.max()), mean=float(v.mean()))
    ta, tb = pt(A), pt(B)
    L = ["# Equivalence gate on simulator v3: goalflow_juno vs goalflow_juno_fast", "",
         f"Folders: `{a.a}` (goalflow_juno: torch rollout, shadow samples) and `{a.b}` (goalflow_juno_fast: C++ rollout, no shadow).",
         "50 episodes = dev seeds 800000-800009 x L0-L4, w12, B_best, setting E, `--odometry rigid --maploc bounded`.", "",
         f"**{'PASS' if ok else 'FAIL'}**: outcomes identical {50 - len(bad_out)}/50; metric differences > {TOL}: {len(bad_met)}.", "",
         "| metric | max abs difference over the 50 episodes |", "|---|---|"]
    L += [f"| {m} | {worst[m]:.3g} |" for m in METRICS]
    if bad_out:
        L += ["", "Outcome differences: " + "; ".join(f"{k[0]} {k[1]}: {x} vs {y}" for k, x, y in bad_out)]
    if bad_met:
        L += ["", "Metric differences > 1e-3: " + "; ".join(f"{k[0]} {k[1]} {m}: {x} vs {y}" for k, m, x, y in bad_met[:20])]
    L += ["", "Per-scan plan time (ms, all plan calls of the 50 episodes; 6 workers in parallel, setting E):", "",
          "| planner | scans | p50 | p90 | p99 | max | mean |", "|---|---|---|---|---|---|---|"]
    for nm, t in (("goalflow_juno", ta), ("goalflow_juno_fast", tb)):
        L.append(f"| {nm} | {t['n']} | {t['p50']:.1f} | {t['p90']:.1f} | {t['p99']:.1f} | {t['max']:.1f} | {t['mean']:.1f} |")
    txt = "\n".join(L) + "\n"
    print(txt)
    if a.md:
        Path(a.md).write_text(txt)
        Path(a.md).with_suffix(".json").write_text(json.dumps(dict(pass_=ok, outcomes_identical=50 - len(bad_out),
                                                                   bad_outcomes=bad_out, bad_metrics=bad_met, worst=worst,
                                                                   plan_ms=dict(goalflow_juno=ta, goalflow_juno_fast=tb)),
                                                              indent=1, default=str))


if __name__ == "__main__":
    main()
