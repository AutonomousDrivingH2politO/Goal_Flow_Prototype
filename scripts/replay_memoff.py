"""Diagnostic replay (DEVIATIONS "Phase 2 baselines"): (a)+filter stalled episodes with the near-field circle memory
off. No config change: the frozen (a)+filter is replayed as is (must reproduce its logged row) and with
memory_range = 0 (only this scan's circles reach the filter and the emergency check; the memory is still updated but
never used). Dev seeds only.

    python scripts/replay_memoff.py --preset sem_course_w12 --level L4 --n 3

Seeds: the first --n feasible seeds (ascending) whose logged outcome is "stalled" in
reports/lidar_demo/sem_course/baselines/<preset>_a_filter/results.csv at --level.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import eval_corridor as ec  # noqa: E402

KEYS = ("outcome", "time", "min_clearance", "fail_cause", "emergency_brakes", "time_slow", "stop_ok")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preset", default="sem_course_w12")
    ap.add_argument("--level", default="L4")
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/sem_course/replay_memoff"))
    a = ap.parse_args()
    src = Path(f"reports/lidar_demo/sem_course/baselines/{a.preset}_a_filter/results.csv")
    logged = {int(r["seed"]): r for r in csv.DictReader(open(src))
              if r["noise"] == a.level and r["feasible"] == "True" and r["outcome"] == "stalled"}
    seeds = sorted(logged)[:a.n]
    orig = ec.make_planner
    mem_off = [False]

    def make(name):
        P = orig(name)
        if mem_off[0]:
            P.mem.memory_range = 0.0
        return P
    ec.make_planner = make
    ec._PRESET[0] = a.preset
    out = []
    for s in seeds:
        job = ("observed_stubfix_filter", s, a.level, "roof", "juno_bangbang", None, a.preset, "brake", "emx")
        res = {}
        for tag, off in (("memory_on", False), ("memory_off", True)):
            mem_off[0] = off
            r = ec.run_one(job)
            res[tag] = {k: r.get(k) for k in KEYS + ("stall_best_true_clearance", "stall_blocker_offset")}
        same = all(str(res["memory_on"][k]) == str(logged[s][k]) for k in ("outcome", "time", "min_clearance"))
        out.append(dict(seed=s, logged={k: logged[s][k] for k in KEYS}, reproduces_logged=same, **res))
        print(f"seed {s}: logged {logged[s]['outcome']} | memory on {res['memory_on']['outcome']} "
              f"(reproduces: {same}) | memory off {res['memory_off']['outcome']} at {res['memory_off']['time']:.1f} s, "
              f"min clearance {res['memory_off']['min_clearance']:.3f} m, causes: {res['memory_off']['fail_cause']}",
              flush=True)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / f"{a.preset}_{a.level}.json").write_text(json.dumps(out, indent=1, default=str))


if __name__ == "__main__":
    main()
