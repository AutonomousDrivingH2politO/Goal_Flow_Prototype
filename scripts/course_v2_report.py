#!/usr/bin/env python
"""Per-config course v2 report (Can 2026-12-07): per level on feasible scenes: success, collision, exit, stalled /
timeout, stop_miss, composite score, handover and speed statistics; the course v1 (simulator v3) result of the same
planner and width alongside (descriptive only: course v2 layouts are a new draw, not paired by seed).

    python scripts/course_v2_report.py --run reports/lidar_demo/sem_course/baselines_course_v2/sem_course_v2_w12_a \
        [--v1 reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a]
"""
import argparse
import json
from pathlib import Path

import numpy as np


def load(d):
    return [json.loads(x) for x in open(Path(d) / "rows.jsonl")]


def num(r, k):
    v = r.get(k)
    return float(v) if isinstance(v, (int, float)) and np.isfinite(v) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--v1")
    a = ap.parse_args()
    rows = load(a.run)
    v1 = load(a.v1) if a.v1 else []
    name = Path(a.run).name
    L = [f"### {name} ({len(rows)} episodes)\n",
         "| level | feasible | success % | collision % | exit % | stalled+timeout % | stop_miss % | score mean | course v1 success % (v3) "
         "| speed at handover median [km/h] | > 8 km/h at handover % | speed at first pin median [km/h] | > 8 km/h at first pin % "
         "| exit handover % | hand-backs / run |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    pct = lambda x: f"{100 * np.mean(x):.1f}" if len(x) else "-"
    for lvl in ("L0", "L1", "L2", "L3", "L4"):
        f = [r for r in rows if r["noise"] == lvl and r["feasible"]]
        if not f:
            continue
        o = [r["outcome"] for r in f]
        f1 = [r for r in v1 if r["noise"] == lvl and r["feasible"]]
        ve = [x for x in (num(r, "v_entry_kmh") for r in f) if x is not None]
        vp = [x for x in (num(r, "v_first_pin_kmh") for r in f) if x is not None]
        L.append(f"| {lvl} | {len(f)} | {pct([x == 'success' for x in o])} | {pct([x == 'collision' for x in o])} "
                 f"| {pct([x == 'exit' for x in o])} | {pct([x in ('stalled', 'timeout') for x in o])} "
                 f"| {pct([x == 'stop_miss' for x in o])} | {np.mean([r['score'] for r in f]):.2f} "
                 f"| {pct([r['outcome'] == 'success' for r in f1]) if f1 else '-'} "
                 f"| {np.median(ve):.1f} | {pct([x > 8 for x in ve])} | {np.median(vp):.1f} | {pct([x > 8 for x in vp])} "
                 f"| {pct([r['exit_handover'] for r in f])} | {np.mean([r['hand_backs'] for r in f]):.2f} |")
    fa = [r for r in rows if r["feasible"]]
    oc = {k: sum(r["outcome"] == k for r in fa) for k in ("success", "collision", "exit", "stalled", "timeout", "stop_miss")}
    L.append(f"\nAll levels (feasible, {len(fa)}): " + ", ".join(f"{k} {v}" for k, v in oc.items())
             + f"; score mean {np.mean([r['score'] for r in fa]):.2f}. No-route scenes: "
             + f"{sum(r['outcome'] in ('stalled', 'timeout') for r in rows if not r['feasible'])} of "
             + f"{sum(not r['feasible'] for r in rows)} stopped without contact, "
             + f"{sum(r['outcome'] == 'collision' for r in rows if not r['feasible'])} collisions.")
    ce = [(r["noise"], r["seed"], r.get("collision_mode", ""), r.get("ctrl_at_end", "")) for r in fa if r["outcome"] in ("collision", "exit")]
    if ce:
        L.append("Collisions / exits (level, seed, speed mode, controller at the end): "
                 + "; ".join(f"{a_} {b} {c} {d}" for a_, b, c, d in sorted(ce)) + ".")
    sm = [r for r in fa if r["outcome"] == "stop_miss"]
    if sm:
        why = {"no exit handover": sum(not r["exit_handover"] for r in sm),
               "stop outside 3.5 m": sum(r["exit_handover"] and r["stop_reached"] and not r["stop_ok"] for r in sm),
               "crossed without stop": sum(r["exit_handover"] and not r["stop_reached"] for r in sm)}
        L.append("stop_miss causes: " + ", ".join(f"{k} {v}" for k, v in why.items()) + ".")
    print("\n".join(L) + "\n")


if __name__ == "__main__":
    main()
