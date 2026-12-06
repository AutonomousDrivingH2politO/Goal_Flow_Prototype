#!/usr/bin/env python
"""Simulator v2 test 3 (DEVIATIONS 2026-12-06): with ``odometry="additive"`` the modified simulator reproduces R1's rows
exactly. 20 R1 rows (default_rng(20261208): 4 per level, outcomes mixed: stalls, exits, successes) re-run through
eval_corridor.run_one with R1's job settings + "additive", setting E, 6 workers; every field of the R1 row is compared
except wall-clock timing (plan_ms, plan_times). Also one row with an old-style job tuple (no odometry field).

    OMP_NUM_THREADS=1 GFSEM_GF_DEVICE=split .venv/bin/python scripts/check_odometry_v1.py
"""
import json
import math
import multiprocessing as mp
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402

R1 = Path("reports/lidar_demo/sem_course/goalflow_eval/R1_seed0_B_best_w12")
SKIP = {"plan_ms", "plan_times"}


def same(a, b):
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
        return True
    return a == b


def main():
    os.environ["GFSEM_GF_CKPT"] = str(Path("runs/l2_juno_seed0/goalflow_B_best.pt").resolve())
    os.environ["GFSEM_GF_CKPT_LABEL"] = "seed0/B_best"
    os.environ.setdefault("GFSEM_GF_DEVICE", "split")
    import eval_corridor as E
    rows = [json.loads(x) for x in open(R1 / "rows.jsonl")]
    rng = np.random.default_rng(20261208)
    pick = []
    for lv in ("L0", "L1", "L2", "L3", "L4"):
        rs = sorted([r for r in rows if r["noise"] == lv], key=lambda r: r["seed"])
        by = {}
        for r in rs:
            by.setdefault(r["outcome"], []).append(r)
        outs = sorted(by)
        for i in range(4):                               # cycle through the outcomes present at this level
            lst = by[outs[i % len(outs)]]
            pick.append(lst[int(rng.integers(len(lst)))])
    def job(r, new=True):
        t = ("goalflow_juno", int(r["seed"]), r["noise"], r["mount"], r["speed_mode"], None, r["scene_preset"],
             r["slow_mode"], r["beams"])
        return t + ("additive",) if new else t
    jobs = [job(r) for r in pick] + [job(pick[-1], new=False)]
    with mp.get_context("spawn").Pool(6) as pool:
        got = pool.map(E.run_one, jobs, chunksize=1)
    out = []
    for r, g, j in zip(pick + [pick[-1]], got, jobs):
        g: dict = E._jsonable(g)  # type: ignore[assignment]
        diff = {k: (r[k], g.get(k)) for k in r if k not in SKIP and not same(r[k], g.get(k))}
        out.append(dict(level=r["noise"], seed=r["seed"], outcome=r["outcome"], tuple_has_odometry=len(j) > 9,
                        odometry=g.get("odometry"), identical=not diff, diff={k: str(v) for k, v in diff.items()}))
    res = dict(n=len(out), identical=sum(o["identical"] for o in out), rows=out)
    p = R1 / "diagnostic" / "odometry_v1_check.json"
    p.write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}),
          [(o["level"], o["seed"], o["outcome"], o["identical"]) for o in out])


if __name__ == "__main__":
    main()
