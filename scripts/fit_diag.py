#!/usr/bin/env python
"""Circle-fit diagnostic on R1 (read-only; logging only, the planner decides exactly as in R1).

    OMP_NUM_THREADS=1 .venv/bin/python scripts/fit_diag.py

Episodes: R1's 90 false-alarm stalls (R1 diagnostic stalls.csv, held path >= 0.12 m clear of the true pins) and 30 R1
feasible successes drawn with default_rng(20261207); each replayed with R1's settings (must reproduce its row).
1. Every plan() scan: this scan's circles (cluster_obstacles) within 4 m of the sensor matched to a true pin within 0.5 m:
   centre offset radial (+ = toward the car / sensor) and lateral (+ = left of the sensor ray), radius error vs 0.225.
2. Final scan of the 65 stalls whose blocking circle (stalls.csv circle_offset) is <= 1 m from a true pin: the filter's
   circles and the candidates (rolled out) of that scan; blocking circles = filter circles that alone reject >= 1
   candidate (exact check, 0.12 m). Counterfactuals: (a) blocking circles within 1 m of a true pin replaced by that pin
   (true position, r 0.225); (b) such circles replaced by a refit of this scan's nearest cluster (within 0.6 m) with r
   fixed at 0.225 m, centre = cluster mean + r along the sensor ray (no iterations). Safe = passes the exact 0.12 m check;
   red flag = a counterfactually safe candidate within 0.12 m of a TRUE pin (true radii).
3. Final scan of the 25 stalls with circle_offset >= 1 m: the blocking circle(s) and what lies there: edge-marker cone,
   stop-sign post / board (scene.side), simulated edge clutter band (|d| - W/2 in -0.3..1.2 m), else unexplained.
Output: R1_seed0_B_best_w12/diagnostic/fit_diag.json (FIT_DIAG.md written from it).
"""
from __future__ import annotations

import csv
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402

import diagnose_goalflow_run as D  # noqa: E402

R1 = Path("reports/lidar_demo/sem_course/goalflow_eval/R1_seed0_B_best_w12")
PIN_R = 0.225


def job(args):
    row, group, ckpt, env = args
    from typing import Any
    import copy
    import torch
    import eval_corridor as E
    import gfsem.models.goalflow as G
    from gfsem.planners.corridor import CorridorConfig
    from gfsem.sim.config import SceneConfig
    from gfsem.sim.geometry import to_frame
    from gfsem.planners import corridor as CO
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    fit_rows: list = []
    last: dict = {}
    holder: dict = {}
    orig = E.make_planner
    ccfg, scfg = CorridorConfig(), SceneConfig.from_yaml()

    def make_logged(name):
        P: Any = orig(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            r = mplan(*a, **k)
            last["S"] = r["samples"][0].detach().cpu().numpy().astype(float)
            return r

        def planner_plan(obs, scene, true_pose, state):
            res = pplan(obs, scene, true_pose, state)
            pins = to_frame(scene.centres, np.asarray(true_pose, float)) if scene.n else np.zeros((0, 2))
            C, R, K = CO.cluster_obstacles(obs, ccfg, scfg)
            sx, sy = obs.sensor_xy
            for c, r, kk in zip(np.asarray(C).reshape(-1, 2), R, K):
                if math.hypot(c[0] - sx, c[1] - sy) > 4.0 or not len(pins):
                    continue
                d = np.hypot(pins[:, 0] - c[0], pins[:, 1] - c[1])
                j = int(d.argmin())
                if d[j] > 0.5:
                    continue
                p = pins[j]
                u = (p - np.array([sx, sy])) / max(math.hypot(p[0] - sx, p[1] - sy), 1e-9)   # away from the sensor
                off = c - p
                fit_rows.append([math.hypot(p[0] - sx, p[1] - sy), float(-(off @ u)), float(off @ np.array([-u[1], u[0]])),
                                 float(r) - PIN_R, int(kk)])
            last.update(trigger=res.info.get("trigger"), true_pose=np.asarray(true_pose, float).copy(),
                        filt=np.asarray(getattr(P, "filter_points", np.zeros((0, 3))), float).copy(), obs=copy.deepcopy(obs))
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        return P

    E.make_planner = make_logged
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig
    out: dict = dict(group=group, level=row["noise"], seed=int(row["seed"]), fit_rows=fit_rows)
    out["reproduces"] = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and \
        rr.n_replans == int(row["n_replans"])
    if group == "success" or not out["reproduces"] or "S" not in last:
        return out
    S, F, pose, obs = last["S"], last["filt"], last["true_pose"], last["obs"]
    pins = to_frame(scene.centres, pose) if scene.n else np.zeros((0, 2))
    T = np.c_[pins, scene.radii] if scene.n else np.zeros((0, 3))
    St = torch.as_tensor(S[None], dtype=torch.float32)

    def safe_with(pts):
        return ~G.observed_collision_exact(St, [np.asarray(pts, float).reshape(-1, 3)], margin=0.12)[0].numpy()

    true_hit = ~safe_with(T) if len(T) else np.zeros(len(S), bool)
    blk = [j for j in range(len(F)) if (~safe_with(F[j:j + 1])).any()]
    out.update(n_cand=len(S), n_filter=len(F), n_blocking=len(blk), safe_actual=int(safe_with(F).sum()),
               safe_truth_only=int((~true_hit).sum()))
    near = []
    for j in blk:
        d = np.hypot(pins[:, 0] - F[j, 0], pins[:, 1] - F[j, 1]) if len(pins) else np.array([np.inf])
        near.append((j, float(d.min()), int(d.argmin()) if len(pins) else -1))
    out["blocking"] = [dict(j=j, offset_to_pin=round(dm, 3), x=round(float(F[j, 0]), 2), y=round(float(F[j, 1]), 2),
                            r=round(float(F[j, 2]), 3)) for j, dm, _ in near]
    if group == "stall_real_pin":
        # (a) true pins
        Fa = F.copy()
        for j, dm, pi in near:
            if dm <= 1.0:
                Fa[j] = [pins[pi, 0], pins[pi, 1], PIN_R]
        # (b) fixed-radius refit of this scan's nearest cluster, no iterations
        P_ = obs.points.astype(np.float64)
        refit = np.zeros((0, 2))
        if len(P_):
            from scipy.sparse import coo_matrix
            from scipy.sparse.csgraph import connected_components
            from scipy.spatial import cKDTree
            pr = cKDTree(P_).query_pairs(ccfg.cluster_tol, output_type="ndarray")
            n = len(P_)
            A = coo_matrix((np.ones(len(pr)), (pr[:, 0], pr[:, 1])), shape=(n, n)) if len(pr) else coo_matrix((n, n))
            k, lab = connected_components(A, directed=False)
            sens = np.asarray(obs.sensor_xy, float)
            cs = []
            for i in range(k):
                c0 = P_[lab == i].mean(0)
                dv = c0 - sens
                cs.append(c0 + PIN_R * dv / max(np.linalg.norm(dv), 1e-6))
            refit = np.array(cs).reshape(-1, 2)
        Fb = F.copy()
        nb = 0
        for j, dm, pi in near:
            if dm <= 1.0 and len(refit):
                d = np.hypot(refit[:, 0] - F[j, 0], refit[:, 1] - F[j, 1])
                if d.min() <= 0.6:
                    Fb[j] = [refit[d.argmin(), 0], refit[d.argmin(), 1], PIN_R]
                    nb += 1
        for tag, FF in (("a", Fa), ("b", Fb)):
            s = safe_with(FF)
            out[f"{tag}_safe"] = int(s.sum())
            out[f"{tag}_red_flag"] = int((s & true_hit).sum())
        out["b_replaced"] = nb
    else:
        side = scene.side or {}
        sc = side.get("centres", np.zeros((0, 2)))
        kl = side.get("classes", np.zeros(0))
        scl = to_frame(sc, pose) if len(sc) else np.zeros((0, 2))
        tr, hw = scene.track, scene.track.width / 2
        from gfsem.sim.geometry import from_frame
        desc = []
        for b in out["blocking"]:
            what = "unexplained"
            if len(scl):
                d = np.hypot(scl[:, 0] - b["x"], scl[:, 1] - b["y"])
                i = int(d.argmin())
                if d[i] <= 0.6:
                    what = "stop-sign post / board" if int(kl[i]) == 3 else "edge-marker cone"
            if what == "unexplained":
                w = from_frame(np.array([[b["x"], b["y"]]]), pose)
                _, dd = tr.frenet(w)
                e = abs(float(dd[0])) - hw
                if -0.3 <= e <= 1.2:
                    what = f"edge clutter band (|d| - W/2 = {e:.2f} m)"
                else:
                    what = f"unexplained (|d| - W/2 = {e:.2f} m)"
            b["what"] = what
            desc.append(what)
        out["what"] = desc
    return out


def main():
    import multiprocessing as mp
    S = list(csv.DictReader(open(R1 / "diagnostic" / "stalls.csv")))
    fa = [r for r in S if r["held_path_true_clearance"] not in ("", "None") and float(r["held_path_true_clearance"]) >= 0.12]
    rows = {(r["noise"], str(r["seed"])): r for r in map(json.loads, open(R1 / "rows.jsonl"))}
    jobs_k = [((r["level"], str(r["seed"])), "stall_real_pin" if float(r["circle_offset"]) <= 1.0 else "stall_phantom")
              for r in fa]
    su = sorted((r["noise"], str(r["seed"])) for r in rows.values() if r["feasible"] and r["outcome"] == "success")
    rng = np.random.default_rng(20261207)
    jobs_k += [(su[i], "success") for i in sorted(rng.choice(len(su), 30, replace=False))]
    env = [json.loads(x) for x in open(R1 / "run_env.jsonl")][-1]["env_worker"]
    ck = Path("runs/l2_juno_seed0/goalflow_B_best.pt")
    with mp.get_context("spawn").Pool(6) as pool:
        res = pool.map(job, [(rows[k], g, ck, env) for k, g in jobs_k], chunksize=1)
    (R1 / "diagnostic" / "fit_diag.json").write_text(json.dumps(res))
    print("episodes", len(res), "reproduced", sum(r["reproduces"] for r in res))


if __name__ == "__main__":
    main()
