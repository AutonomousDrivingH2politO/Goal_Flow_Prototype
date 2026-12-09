"""Identity checks for the Kaggle CPU evaluation (DEVIATIONS "GoalFlow dev evaluation on Kaggle CPU").

    python scripts/compare_identity.py SESSION1/identity_a/results.csv SESSION2/identity_a/results.csv \
        [--mac reports/lidar_demo/sem_course/baselines/sem_course_w12_a/results.csv]

(1) session 1 vs session 2: every column except plan_ms (wall time) must be equal;
(2) each session vs the Mac rows (same seeds, L4): every Mac column except plan_ms and correct_brake (derived from
feasible + outcome, both compared; its definition was fixed after the baseline run).
Rule: (1) fails -> stop, no shards; (1) passes, (2) fails -> rerun (a) on Kaggle; both pass -> reuse the Mac rows.
Prints the verdicts and the first mismatches; exit code 0 only if both checks pass.
"""
from __future__ import annotations

import argparse
import csv
import sys


def load(p, level=None):
    rows = {r["seed"]: r for r in csv.DictReader(open(p)) if level is None or r["noise"] == level}
    return rows


def compare(a: dict, b: dict, skip: set, cols=None):
    seeds = sorted(set(a) & set(b))
    cols = cols or [k for k in next(iter(a.values())) if k not in skip]
    mism = [(s, k, a[s].get(k), b[s].get(k)) for s in seeds for k in cols if a[s].get(k) != b[s].get(k)]
    return seeds, cols, mism


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("s1")
    ap.add_argument("s2")
    ap.add_argument("--mac", default="reports/lidar_demo/sem_course/baselines/sem_course_w12_a/results.csv")
    a = ap.parse_args()
    k1, k2 = load(a.s1), load(a.s2)
    ok = True
    seeds, cols, m = compare(k1, k2, {"plan_ms"})
    same = len(m) == 0 and len(seeds) == len(k1) == len(k2) == 20
    kk = same
    ok &= same
    print(f"(1) session 1 vs session 2: {len(seeds)} episodes, {len(cols)} columns, {len(m)} mismatches -> "
          f"{'EXACT' if same else 'NOT EXACT'}")
    for x in m[:10]:
        print("   ", x)
    mac = load(a.mac, "L4")
    for name, k in (("session 1", k1), ("session 2", k2)):
        mk = {s: mac[s] for s in k if s in mac}
        seeds, cols, m = compare(mk, k, {"plan_ms", "correct_brake"})
        same = len(m) == 0 and len(seeds) == 20
        ok &= same
        print(f"(2) {name} vs Mac: {len(seeds)} episodes, {len(cols)} columns, {len(m)} mismatches -> "
              f"{'EXACT' if same else 'NOT EXACT'}")
        for x in m[:10]:
            print("   ", x)
    if not kk:
        print("RESULT: Kaggle vs Kaggle NOT exact -> STOP and report; no shards run")
    elif ok:
        print("RESULT: both checks pass -> reuse the Mac baseline rows")
    else:
        print("RESULT: Kaggle sessions agree, Kaggle vs Mac differs -> rerun (a) on Kaggle (both presets, same shard plan)")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
