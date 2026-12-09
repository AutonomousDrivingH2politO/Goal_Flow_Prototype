#!/usr/bin/env python
"""Why does the drift-free memory (m) let chosen candidates pass within 0.12 m of a true pin? (read-only)

    OMP_NUM_THREADS=1 .venv/bin/python scripts/drift_free_redflags.py

Replays the episodes with (m) chosen red flags in fit_diag_memory2_open.json (R1 settings; must reproduce), with the
same shadow memories as fit_diag_memory2.py. At up to 3 red-flag scans per episode (first, middle, last) it re-runs the
network with the (m) circles (same RNG; restored) and records, in the true ego frame: the true pin(s) the chosen path
passes within 0.12 m (clearance, sensor distance, visibility), this scan's circles near that pin, the R1 (odom) and (m)
(true-frame) memory circles near it (centre offset, radius, sightings), and the frame checks: shadow 'base' == R1 filter
circles; the m-memory circle of a pin seen this scan vs this scan's fit (a frame error would show as an offset ~ drift).
Output: R1_seed0_B_best_w12/diagnostic/drift_free_redflags.json
"""
from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402

import fit_diag_memory2 as M  # noqa: E402

R1 = M.R1


def job(args):
    row, targets, ckpt, env = args
    from typing import Any
    import torch
    import diagnose_goalflow_run as D
    import eval_corridor as E
    import gfsem.models.goalflow as G
    from gfsem.planners import corridor as CO
    from gfsem.sim.geometry import to_frame
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    sh: dict = {}
    last: dict = {}
    dumps: list = []
    orig = E.make_planner

    def rng_state():
        st = dict(cpu=torch.get_rng_state())
        if torch.backends.mps.is_available():
            st["mps"] = torch.mps.get_rng_state()
        return st

    def set_rng(st):
        torch.set_rng_state(st["cpu"])
        if "mps" in st:
            torch.mps.set_rng_state(st["mps"])

    def wrap(name):
        P: Any = orig(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            st = rng_state()
            r = mplan(*a, **k)
            last["call"] = (a, k, st, rng_state())
            last["r"] = r
            return r

        def planner_plan(obs, scene, true_pose, state):
            if not sh:
                tr = scene.track
                for v in ("base", "m"):
                    fr, rad, mr = M.VARIANTS[v]
                    sh[v] = M.Shadow(fr, rad, mr, P.rear_x, tr, tr.width / 2)
            last.pop("r", None)
            k_scan = P.k
            res = pplan(obs, scene, true_pose, state)
            C, R, K = CO.cluster_obstacles(obs, P._ccfg, P._scfg)
            C = np.asarray(C, float).reshape(-1, 2)
            R, K = np.asarray(R, float), np.asarray(K)
            mem = {v: sh[v].update(obs, true_pose, C, R, K) for v in sh}
            if k_scan in targets and "r" in last:
                cur = np.c_[C, R] if len(C) else np.zeros((0, 3))
                F = np.asarray(P.filter_points, float)
                Mb, Mm = mem["base"][0], mem["m"][0]
                FF = np.concatenate([cur, Mm]) if len(Mm) else cur
                a, kw, st_pre, st_post = last["call"]
                set_rng(st_pre)
                k2 = dict(kw)
                k2["safety_points"] = [FF]
                with torch.no_grad():
                    r = mplan(*a, **k2)
                set_rng(st_post)
                tp = np.asarray(true_pose, float)
                pins = to_frame(scene.centres, tp)
                T = np.c_[pins, scene.radii]
                sx, sy = obs.sensor_xy
                d = dict(k=k_scan, base_equals_R1=bool(np.concatenate([cur, Mb]).shape == F.shape and
                                                       np.allclose(np.concatenate([cur, Mb]) if len(Mb) else cur, F)),
                         m_no_safe=bool(r["no_safe"][0]), r1_brake=bool(last["r"]["no_safe"][0]),
                         drift=(np.asarray(obs.pose_odom, float) - tp).round(4).tolist())
                if not d["m_no_safe"]:
                    tm = r["traj_main"].detach().cpu().float()[:, None]
                    viol = []
                    for j in range(len(T)):
                        if bool(G.observed_collision_exact(tm, [T[j:j + 1]], margin=0.12)[0, 0]):
                            p = pins[j]
                            # clearance by bisection on the margin
                            lo, hi = -0.5, 0.12
                            for _ in range(20):
                                mid = (lo + hi) / 2
                                if bool(G.observed_collision_exact(tm, [T[j:j + 1]], margin=mid)[0, 0]):
                                    hi = mid
                                else:
                                    lo = mid
                            near = lambda A: [dict(off=round(float(math.hypot(c[0] - p[0], c[1] - p[1])), 3),
                                                   dx=round(float(c[0] - p[0]), 3), dy=round(float(c[1] - p[1]), 3),
                                                   r=round(float(c[2]), 3)) for c in A
                                              if math.hypot(c[0] - p[0], c[1] - p[1]) <= 1.0]
                            viol.append(dict(pin=j, ego=p.round(3).tolist(), clearance=round(lo, 3),
                                             sensor_dist=round(math.hypot(p[0] - sx, p[1] - sy), 3),
                                             visible=bool(P._visible(obs, p, M.PIN_R)),
                                             cur=near(cur), base_mem=near(Mb), m_mem=near(Mm)))
                    d["violations"] = viol
                    d["chosen_end"] = r["traj_main"][0, -1].detach().cpu().numpy().round(2).tolist()
                dumps.append(d)
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        return P

    E.make_planner = wrap
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig
    rep = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and rr.n_replans == int(row["n_replans"])
    return dict(level=row["noise"], seed=int(row["seed"]), reproduces=rep, dumps=dumps)


def main():
    import multiprocessing as mp
    E_ = json.load(open(R1 / "diagnostic" / "fit_diag_memory2_open.json"))["episodes"]
    rows = {(r["noise"], int(r["seed"])): r for r in map(json.loads, open(R1 / "rows.jsonl"))}
    env = [json.loads(x) for x in open(R1 / "run_env.jsonl")][-1]["env_worker"]
    ck = Path("runs/l2_juno_seed0/goalflow_B_best.pt")
    jobs = []
    for e in E_:
        ks = [s["k"] for s in e["safety"] if s["res"]["m"]["chosen_red"]]
        if ks:
            jobs.append((rows[(e["level"], e["seed"])], {ks[0], ks[len(ks) // 2], ks[-1]}, ck, env))
    with mp.get_context("spawn").Pool(min(6, len(jobs))) as pool:
        res = pool.map(job, jobs, chunksize=1)
    (R1 / "diagnostic" / "drift_free_redflags.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
