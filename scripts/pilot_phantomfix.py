#!/usr/bin/env python
"""Slot 1 pilot, part 1 (DEVIATIONS "Slot 1 PILOT", 2026-12-06): goalflow_juno_phantomfix on the 30 listed R1 episodes
(20 false-alarm stalls, 10 successes), R1's settings (seed 0 B_best, w12, roof, juno_bangbang, brake, EMX), setting E,
torch threads 1, 6 workers (eval_corridor.run_one). Compares each episode with its R1 row.

    OMP_NUM_THREADS=1 GFSEM_GF_DEVICE=split .venv/bin/python scripts/pilot_phantomfix.py
"""
import csv
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

FA = [("L1", 800295), ("L2", 800115), ("L2", 800119), ("L2", 800217), ("L2", 800254), ("L2", 800289), ("L2", 800295),
      ("L2", 800358), ("L2", 800363), ("L2", 800369), ("L2", 800413), ("L2", 800499), ("L3", 800358), ("L3", 800453),
      ("L4", 800009), ("L4", 800115), ("L4", 800123), ("L4", 800217), ("L4", 800265), ("L4", 800408)]
SU = [("L0", 800066), ("L1", 800114), ("L1", 800438), ("L2", 800031), ("L2", 800046), ("L3", 800301), ("L3", 800329),
      ("L4", 800153), ("L4", 800169), ("L4", 800324)]
R1 = Path("reports/lidar_demo/sem_course/goalflow_eval/R1_seed0_B_best_w12")
OUT = Path("reports/lidar_demo/sem_course/goalflow_eval/slot1_pilot/part1_replay")


def main():
    os.environ["GFSEM_GF_CKPT"] = str(Path("runs/l2_juno_seed0/goalflow_B_best.pt").resolve())
    os.environ["GFSEM_GF_CKPT_LABEL"] = "seed0/B_best"
    os.environ.setdefault("GFSEM_GF_DEVICE", "split")
    import eval_corridor as E
    OUT.mkdir(parents=True, exist_ok=True)
    jobs = [("goalflow_juno_phantomfix", s, lv, "roof", "juno_bangbang", None, "sem_course_w12", "brake", "emx")
            for lv, s in FA + SU]
    t0 = time.time()
    with mp.get_context("spawn").Pool(6) as pool:
        rows = [E._jsonable(r) for r in pool.imap_unordered(E.run_one, jobs, chunksize=1)]
    (OUT / "rows.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    r1 = {(r["noise"], int(r["seed"])): r for r in csv.DictReader(open(R1 / "results.csv"))}
    got = {(r["noise"], int(r["seed"])): r for r in rows}
    out, ms = [], []
    for grp, lst in (("false-alarm stall", FA), ("success", SU)):
        for k in lst:
            r = got[k]
            ms += [m for _, m in r["plan_times"]]
            out.append(dict(group=grp, level=k[0], seed=k[1], r1_outcome=r1[k]["outcome"], pilot_outcome=r["outcome"],
                            r1_time=r1[k]["time"], pilot_time=r["time"], final_cause=r.get("final_cause", "")))
    with open(OUT / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(out[0]))
        w.writeheader()
        w.writerows(out)
    resolved = sum(o["pilot_outcome"] == "success" for o in out if o["group"] == "false-alarm stall")
    broken = [o for o in out if o["group"] == "success" and o["pilot_outcome"] != "success"]
    coll = [o for o in out if o["pilot_outcome"] == "collision"]
    import numpy as np
    res = dict(stalls_resolved=resolved, of=len(FA), successes_broken=len(broken), collisions=len(coll),
               pass_part1=resolved >= 10 and not broken and not coll, wall_s=round(time.time() - t0),
               plan_ms_mean=round(float(np.mean(ms)), 1), plan_ms_p95=round(float(np.percentile(ms, 95)), 1),
               outcomes={o["group"]: None for o in out})
    res["outcomes"] = {g: dict(__import__("collections").Counter(o["pilot_outcome"] for o in out if o["group"] == g))
                       for g in ("false-alarm stall", "success")}
    (OUT / "summary.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
