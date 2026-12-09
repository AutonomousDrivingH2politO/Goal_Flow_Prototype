#!/usr/bin/env python
"""Per-level comparison of two eval_corridor result folders (paired by level and seed; exact McNemar on success).

    python scripts/compare_runs.py --a DIR --la NAME --b DIR --lb NAME [--title T] [--md OUT.md]

Same table as compare_v1_v2.py (success % of feasible, collisions / stalls / exits, McNemar b = A only, c = B only); no
assumption about simulator versions (each folder's odometry / maploc values are printed in the header).
"""
import argparse
from collections import Counter

from compare_v1_v2 import load, table


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True)
    ap.add_argument("--la", required=True)
    ap.add_argument("--b", required=True)
    ap.add_argument("--lb", required=True)
    ap.add_argument("--title", default="")
    ap.add_argument("--md")
    a = ap.parse_args()
    A, B = load(a.a), load(a.b)
    sim = lambda R: dict(Counter(f"{r.get('odometry') or 'additive'}+{r.get('maploc') or 'odom'}" for r in R.values()))
    L = [f"### {a.title or f'{a.la} vs {a.lb}'}", "", f"{a.la}: `{a.a}` {sim(A)}; {a.lb}: `{a.b}` {sim(B)}.", ""]
    L += table(A, B, a.la, a.lb)
    txt = "\n".join(L) + "\n"
    print(txt)
    if a.md:
        with open(a.md, "a") as f:
            f.write("\n" + txt)


if __name__ == "__main__":
    main()
