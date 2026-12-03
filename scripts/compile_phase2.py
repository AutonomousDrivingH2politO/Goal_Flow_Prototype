"""Phase 2 baseline comparison per preset (DEVIATIONS "Phase 2 baselines"), from the runs' results.csv only.

    python scripts/compile_phase2.py [--dir reports/lidar_demo/sem_course/baselines] [--doors door_widths_dev.json]

Writes COMPARISON.md in --dir: layouts (infeasible share, door widths), outcomes on feasible scenes, failure causes,
slow_not_stop metrics, the coasting sensitivity run, and the opponent proposal by the existing rule (best classical
observed config per level by feasible-scene success, among (a), (b), (c); (a)+filter reported alongside).
"""
from __future__ import annotations

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

PRESETS = ("sem_course_w12", "sem_course_w14")
CONFIGS = [("a_filter", "(a)+filter"), ("a", "(a)"), ("b", "(b)"), ("c", "(c)")]
CLASSICAL = ("a", "b", "c")
LEVELS = ("L0", "L1", "L2", "L3", "L4")
STALL = ("stopped", "timeout", "stalled")


def load(d: Path) -> list[dict]:
    p = d / "results.csv"
    return list(csv.DictReader(open(p))) if p.exists() else []


def f(x) -> float:
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def pct(n, d) -> str:
    return f"{100 * n / d:.1f}" if d else "-"


def mcnemar(a: dict, b: dict) -> tuple[int, int, float]:
    """Paired exact McNemar on success per seed: (a only, b only, two-sided p)."""
    from math import comb
    seeds = sorted(set(a) & set(b))
    n10 = sum(a[s] and not b[s] for s in seeds)
    n01 = sum(b[s] and not a[s] for s in seeds)
    n = n10 + n01
    if n == 0:
        return n10, n01, 1.0
    k = min(n10, n01)
    p = min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)
    return n10, n01, p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", type=Path, default=Path("reports/lidar_demo/sem_course/baselines"))
    ap.add_argument("--doors", type=Path, default=None, help="door_widths.py output for the dev seeds")
    a = ap.parse_args()
    D = a.dir
    runs = {(p, c): load(D / f"{p}_{c}") for p in PRESETS for c, _ in CONFIGS + [("a_filter_coast", ""), ("teacher", "")]}
    L = ["# Phase 2 baselines: sem_course presets (dev seeds 800000-800499)\n",
         "Roof mount, juno_bangbang, slow_not_stop (light braking unless noted), EMX beams (0.08 deg) on L0-L4; built "
         "from each run's `results.csv` by `scripts/compile_phase2.py`. Percentages of feasible scenes unless noted; "
         "\"stalled\" = stationary > 30 s (rule 407f).\n"]

    # layouts
    L.append("## Layouts\n")
    doors = json.loads(a.doors.read_text()) if a.doors and a.doors.exists() else {}
    L.append("| preset | scenes | oracle-infeasible | teacher success (feasible) | doors / scene | door width p10 / p50 / p90 [m] |")
    L.append("|---|---|---|---|---|---|")
    for p in PRESETS:
        t = runs[(p, "teacher")]
        feas = [r for r in t if r["feasible"] == "True"]
        dw = doors.get(p, {})
        q = dw.get("door_width_p10_p50_p90")
        L.append(f"| {p} | {len(t)} | {len(t) - len(feas)} ({pct(len(t) - len(feas), len(t))}%) "
                 f"| {sum(r['outcome'] == 'success' for r in feas)}/{len(feas)} "
                 f"| {dw.get('doors_per_scene', '-')} | {' / '.join(f'{v:.2f}' for v in q) if q else '-'} |")
    L.append("")

    # outcomes
    for p in PRESETS:
        L.append(f"## Outcomes, {p}\n")
        L.append("| config | level | success | collision | track exit | stalled | feasible failures (n) | "
                 "correct stop, no-route | min clearance p5 [m] | time to goal [s] |")
        L.append("|---|---|---|---|---|---|---|---|---|---|")
        for lv in LEVELS:
            for c, lab in CONFIGS:
                rs = [r for r in runs[(p, c)] if r["noise"] == lv]
                if not rs:
                    continue
                fe = [r for r in rs if r["feasible"] == "True"]
                nf = [r for r in rs if r["feasible"] != "True"]
                n = len(fe)
                cnt = Counter(r["outcome"] for r in fe)
                st = sum(cnt[o] for o in STALL)
                clr = [f(r["min_clearance"]) for r in rs if np.isfinite(f(r["min_clearance"]))]
                tg = [f(r["time"]) for r in fe if r["outcome"] == "success"]
                L.append(f"| {lab} | {lv} | {pct(cnt['success'], n)} | {pct(cnt['collision'], n)} | {pct(cnt['exit'], n)} "
                         f"| {pct(st, n)} | {n - cnt['success']} | {pct(sum(r['outcome'] in STALL for r in nf), len(nf))} "
                         f"({len(nf)}) | {np.percentile(clr, 5):.2f} | {np.mean(tg):.1f} |")
        L.append("")

    # failure causes
    L.append("## Failure causes (feasible scenes, all levels pooled; per level in brackets L0/L1/L2/L3/L4)\n")
    L.append("**Caveat:** `fail_cause` lists every cause the planner logged at any replan of the episode, not what ended "
             "it; the most common one (\"lattice found no curvature-feasible path in any route corridor\") is also logged in "
             "~60% of *successful* episodes (column \"in successes\"). The two tables after this one attribute failures "
             "better: the end state of each stall, and the paired comparison of (a)+filter with (a).\n")
    for p in PRESETS:
        L.append(f"### {p}\n")
        L.append("| config | outcome | n | causes |")
        L.append("|---|---|---|---|")
        for c, lab in CONFIGS:
            fails = [r for r in runs[(p, c)] if r["feasible"] == "True" and r["outcome"] != "success"]
            for o in sorted({r["outcome"] for r in fails}):
                fo = [r for r in fails if r["outcome"] == o]
                per = "/".join(str(sum(r["noise"] == lv for r in fo)) for lv in LEVELS)
                cc = Counter()
                for r in fo:
                    for k in {x.strip() for x in (r["fail_cause"] or "(none logged)").split(";") if x.strip()}:
                        cc[k] += 1
                succ = [r for r in runs[(p, c)] if r["outcome"] == "success"]
                causes = "; ".join(f"{k} ({v}; in successes {pct(sum(k in (r['fail_cause'] or '') for r in succ), len(succ))}%)"
                                   for k, v in cc.most_common())
                L.append(f"| {lab} | {o} | {len(fo)} ({per}) | {causes} |")
        L.append("")

    # stall end state
    L.append("## Stalls: what held the car at the end (feasible scenes, all levels pooled)\n")
    L.append("\"refusing\": the last command before the end was a brake (planner refusal, or for (a)+filter the planner or "
             "its filter; the CSV does not separate the two); \"plan, held by the emergency check\": the planner had a plan "
             "and slow_not_stop's emergency check (stopping-distance circle test) kept the car stationary.\n")
    L.append("| preset | config | stalls | refusing | plan, held by the emergency check | with >= 1 emergency brake |")
    L.append("|---|---|---|---|---|---|")
    for p in PRESETS:
        for c, lab in CONFIGS:
            st = [r for r in runs[(p, c)] if r["feasible"] == "True" and r["outcome"] in STALL]
            ref = sum(r["brake_at_end"] == "True" for r in st)
            L.append(f"| {p} | {lab} | {len(st)} | {ref} | {len(st) - ref} | {sum(f(r['emergency_brakes']) > 0 for r in st)} |")
    L.append("")
    # paired (a)+filter vs (a)
    L.append("## (a)+filter vs (a), paired by seed (feasible scenes)\n")
    L.append("Failures of (a)+filter where (a) succeeds on the same seed and level come from the filter and its "
             "near-field memory (the only difference). McNemar exact, two-sided.\n")
    L.append("| preset | level | (a)+filter | (a) | filter-only failures (by outcome) | (a)-only failures | p |")
    L.append("|---|---|---|---|---|---|---|")
    for p in PRESETS:
        for lv in LEVELS:
            fa = {r["seed"]: r for r in runs[(p, "a_filter")] if r["noise"] == lv and r["feasible"] == "True"}
            aa = {r["seed"]: r for r in runs[(p, "a")] if r["noise"] == lv and r["feasible"] == "True"}
            sf = {k: v["outcome"] == "success" for k, v in fa.items()}
            sa = {k: v["outcome"] == "success" for k, v in aa.items()}
            n10, n01, pv = mcnemar(sa, sf)
            only = Counter(fa[k]["outcome"] for k in fa if k in aa and sa[k] and not sf[k])
            L.append(f"| {p} | {lv} | {pct(sum(sf.values()), len(sf))} | {pct(sum(sa.values()), len(sa))} "
                     f"| {n10} ({', '.join(f'{o} {n}' for o, n in only.most_common())}) | {n01} | {pv:.3f} |")
    L.append("")

    # slow_not_stop metrics
    L.append("## slow_not_stop metrics (all scenes, mean per episode)\n")
    L.append("| preset | config | level | time at 4 km/h [s] | distance at 4 km/h [m] | emergency brakes | "
             "stop-line brakes | light-brake events | braking events | speed changes | stop within 3.5 m "
             "(of reached) | collisions nominal / slow / braking |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for p in PRESETS:
        for c, lab in CONFIGS + [("a_filter_coast", "(a)+filter, coasting")]:
            for lv in LEVELS:
                rs = [r for r in runs[(p, c)] if r["noise"] == lv]
                if not rs:
                    continue
                m = lambda k: np.nanmean([f(r[k]) for r in rs])        # noqa: E731
                reached = [r for r in rs if r["stop_reached"] == "True"]
                cm = Counter(r["collision_mode"] for r in rs if r["outcome"] == "collision")
                L.append(f"| {p} | {lab} | {lv} | {m('time_slow'):.1f} | {m('dist_slow'):.1f} | {m('emergency_brakes'):.2f} "
                         f"| {m('stopline_brakes'):.2f} | {m('light_brake_events'):.2f} | {m('braking_events'):.2f} "
                         f"| {m('speed_changes'):.1f} | {pct(sum(r['stop_ok'] == 'True' for r in reached), len(reached))}% "
                         f"({len(reached)}) | {cm.get('nominal', 0)} / {cm.get('slow', 0)} / {cm.get('brake', 0)} |")
    L.append("")

    # coasting sensitivity
    L.append("## Coasting sensitivity: (a)+filter, light braking vs coasting (feasible success, McNemar)\n")
    L.append("| preset | level | light braking | coasting | brake-only / coast-only | p |")
    L.append("|---|---|---|---|---|---|")
    for p in PRESETS:
        for lv in LEVELS:
            sb = {r["seed"]: r["outcome"] == "success" for r in runs[(p, "a_filter")] if r["noise"] == lv and r["feasible"] == "True"}
            sc = {r["seed"]: r["outcome"] == "success" for r in runs[(p, "a_filter_coast")] if r["noise"] == lv and r["feasible"] == "True"}
            if not sb or not sc:
                continue
            n10, n01, pv = mcnemar(sb, sc)
            L.append(f"| {p} | {lv} | {pct(sum(sb.values()), len(sb))} | {pct(sum(sc.values()), len(sc))} | {n10} / {n01} | {pv:.3f} |")
    L.append("")

    # opponent
    L.append("## Opponent proposal (existing rule: best classical observed config per level by feasible-scene success, "
             "among (a), (b), (c), chosen from these runs alone)\n")
    L.append("| preset | level | (a) | (b) | (c) | best | runner-up margin (scenes) | (a)+filter |")
    L.append("|---|---|---|---|---|---|---|---|")
    picks = {}
    for p in PRESETS:
        for lv in LEVELS:
            s = {}
            for c in CLASSICAL + ("a_filter",):
                fe = [r for r in runs[(p, c)] if r["noise"] == lv and r["feasible"] == "True"]
                s[c] = (sum(r["outcome"] == "success" for r in fe), len(fe),
                        sum(r["outcome"] == "collision" for r in fe))
            order = sorted(CLASSICAL, key=lambda c: (-s[c][0], s[c][2]))
            best, second = order[0], order[1]
            tied = [c for c in CLASSICAL if s[c][0] == s[best][0]]
            if len(tied) > 1 and len({s[c][2] for c in tied}) > 1:
                note = " (tie on success; fewest collisions)"
            elif len(tied) > 1:
                note = f" (tie {' = '.join(f'({c})' for c in tied)}: the rule does not decide)"
            else:
                note = ""
            picks[(p, lv)] = best if len(tied) == 1 or len({s[c][2] for c in tied}) > 1 else "tie:" + ",".join(tied)
            L.append(f"| {p} | {lv} | {pct(*s['a'][:2])} | {pct(*s['b'][:2])} | {pct(*s['c'][:2])} "
                     f"| ({best}){note} | {s[best][0] - s[second][0]} "
                     f"| {pct(*s['a_filter'][:2])} |")
    (D / "COMPARISON.md").write_text("\n".join(L) + "\n")
    (D / "opponent_proposal.json").write_text(json.dumps({f"{p}/{lv}": c for (p, lv), c in picks.items()}, indent=1))
    print("\n".join(L))


if __name__ == "__main__":
    main()
