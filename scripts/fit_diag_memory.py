#!/usr/bin/env python
"""Memory attribution on R1's 65 real-pin false-alarm stalls (read-only; the planner decides exactly as in R1).

    OMP_NUM_THREADS=1 .venv/bin/python scripts/fit_diag_memory.py

Each stall is replayed with R1's settings (must reproduce its row). Alongside the planner, shadow near-field memories are
fed the same scans (open loop: the car drives R1's path). At the final scan (the stall decision, as counterfactual (a) in
fit_diag.py) the filter circles = this scan's circles (unchanged) + the variant's memory circles, and the final scan's
network call is re-run with the same RNG state (samples checked identical) and those circles, so the chosen candidate is
the one the planner would pick. Variants:
  base  plain running-mean memory, radius = max seen (goalflow_juno; must equal R1's filter circles)
  (a)   blocking circles <= 1 m from a pin replaced by the true pin (as in fit_diag.py)
  (c)   base memory, radius 0.225 for every memory circle inside the track (|d| <= W/2, true pose), centres unchanged
  (d)   memory centre = the latest single-scan fit associated with it (gate 0.6 m; a circle not seen keeps its centre),
        radius = max seen
  (e)   (c) + (d)
  (g)   memory centre = inverse-variance weighted mean of the associated single-scan fits; per-fit covariance along /
        across the sensor ray from the measured single-scan spread (std of the radial / lateral offset) of fit_diag.json
        per band (< 2.5 m, 2.5-4 m); radius by the in-track rule (0.225)
  (f)   mem_fix (a2) as in the code (GoalFlowPlanner._mem_fix via safety_wrap._CircleMemory(mem_fix=True))
  informational: cur_only (this scan's circles alone), e_cur_pinr ((e) + in-track pin radius on this scan's circles)
Per variant: stalls with >= 1 safe candidate; red flags: the chosen candidate (traj_main) within 0.12 m of a TRUE pin,
and stalls where any safe candidate is.
Output: R1_seed0_B_best_w12/diagnostic/fit_diag_memory.json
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


def band_sigmas():
    R = json.load(open(R1 / "diagnostic" / "fit_diag.json"))
    F = np.array([x for r in R for x in r["fit_rows"]])
    out = {}
    for name, m in (("near", F[:, 0] < 2.5), ("far", F[:, 0] >= 2.5)):
        out[name] = (float(F[m, 1].std()), float(F[m, 2].std()))
    return out


def job(args):
    row, ckpt, env, sig = args
    from typing import Any
    import torch
    import eval_corridor as E
    import gfsem.models.goalflow as G
    from gfsem.planners import corridor as CO
    from gfsem.planners.safety_wrap import _CircleMemory
    from gfsem.sim.geometry import from_frame, to_frame
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    last: dict = {}
    sh: dict = {}
    orig = E.make_planner

    class Shadow:
        """Near-field memory, same association as GoalFlowPlanner._circles; mode mean / latest / ivw."""

        def __init__(self, mode, lidar, rear_x):
            self.mode, self.lidar, self.rear_x, self.circ = mode, lidar, rear_x, []

        def update(self, obs, C, R):
            pose = np.asarray(obs.pose_odom, float)
            sx, sy = obs.sensor_xy
            if len(C):
                near = np.hypot(C[:, 0] - sx, C[:, 1] - sy) <= 4.0
                W = from_frame(C, pose)
                for (x, y), c, r, nr in zip(W, C, R, near):
                    if not nr:
                        continue
                    best, bd = None, 0.6
                    for m in self.circ:
                        d = math.hypot(m[0] - x, m[1] - y)
                        if d < bd:
                            best, bd = m, d
                    # per-fit information matrix (odom frame) for ivw
                    rng_ = math.hypot(c[0] - sx, c[1] - sy)
                    sr, sl = sig["near"] if rng_ < 2.5 else sig["far"]
                    u_e = np.array([c[0] - sx, c[1] - sy]) / max(rng_, 1e-9)
                    th = pose[2]
                    u = np.array([math.cos(th) * u_e[0] - math.sin(th) * u_e[1],
                                  math.sin(th) * u_e[0] + math.cos(th) * u_e[1]])
                    v = np.array([-u[1], u[0]])
                    Inf = np.outer(u, u) / sr ** 2 + np.outer(v, v) / sl ** 2
                    if best is None:
                        self.circ.append([x, y, float(r), 1, Inf, Inf @ np.array([x, y])])
                    else:
                        n = best[3]
                        if self.mode == "mean":
                            best[0], best[1] = (best[0] * n + x) / (n + 1), (best[1] * n + y) / (n + 1)
                        elif self.mode == "latest":
                            best[0], best[1] = float(x), float(y)
                        else:
                            best[4] = best[4] + Inf
                            best[5] = best[5] + Inf @ np.array([x, y])
                            best[0], best[1] = np.linalg.solve(best[4], best[5])
                        best[2] = max(best[2], float(r))
                        best[3] = n + 1
            rem = np.zeros((0, 3))
            if self.circ:
                A = np.array([c[:3] for c in self.circ], float)
                loc = to_frame(A[:, :2], pose)
                keep = loc[:, 0] >= self.rear_x
                self.circ = [c for c, k_ in zip(self.circ, keep) if k_]
                use = keep & (np.hypot(loc[:, 0], loc[:, 1]) <= 4.0)
                rem = np.c_[loc[use], A[use, 2]]
            return rem

    def make_logged(name):
        P: Any = orig(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            st = dict(cpu=torch.get_rng_state())
            if torch.backends.mps.is_available():
                st["mps"] = torch.mps.get_rng_state()
            last["call"] = (a, k, st, mplan)
            r = mplan(*a, **k)
            last["S"] = r["samples"][0].detach().cpu().numpy().astype(float)
            return r

        def planner_plan(obs, scene, true_pose, state):
            if not sh:
                sh["base"] = Shadow("mean", P.lidar, P.rear_x)
                sh["d"] = Shadow("latest", P.lidar, P.rear_x)
                sh["g"] = Shadow("ivw", P.lidar, P.rear_x)
                sh["f"] = _CircleMemory(lidar=P.lidar, mem_fix=True)
            C, R, _ = CO.cluster_obstacles(obs, CO.CorridorConfig(), P._scfg if hasattr(P, "_scfg") else
                                           __import__("gfsem.sim.config", fromlist=["SceneConfig"]).SceneConfig.from_yaml())
            C = np.asarray(C, float).reshape(-1, 2)
            R = np.asarray(R, float)
            mem = {k: sh[k].update(obs, C, R) for k in ("base", "d", "g")}
            sh["f"].k = getattr(P, "k", 0)
            fc = sh["f"]._circles(obs)
            res = pplan(obs, scene, true_pose, state)
            cur = np.c_[C, R] if len(C) else np.zeros((0, 3))
            last.update(true_pose=np.asarray(true_pose, float).copy(), cur=cur, mem=mem, f=np.asarray(fc, float).copy(),
                        filt=np.asarray(getattr(P, "filter_points", np.zeros((0, 3))), float).copy(), P=P)
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        return P

    E.make_planner = make_logged
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig
    out: dict = dict(level=row["noise"], seed=int(row["seed"]))
    out["reproduces"] = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and \
        rr.n_replans == int(row["n_replans"])
    if not out["reproduces"]:
        return out
    pose, cur, F = last["true_pose"], last["cur"], last["filt"]
    base = np.concatenate([cur, last["mem"]["base"]]) if len(last["mem"]["base"]) else cur
    out["base_equals_R1_filter"] = bool(base.shape == F.shape and np.allclose(base, F, atol=1e-9))
    out["f_cur_equals_cur"] = bool(np.allclose(last["f"][:len(cur)], cur)) if len(cur) else True
    pins = to_frame(scene.centres, pose)
    T = np.c_[pins, scene.radii]
    tr, hw = scene.track, scene.track.width / 2

    def in_track(xy):
        if not len(xy):
            return np.zeros(0, bool)
        _, d = tr.frenet(from_frame(np.asarray(xy, float).reshape(-1, 2), pose))
        return np.abs(d) <= hw

    def pin_r(M):
        M = M.copy()
        if len(M):
            M[in_track(M[:, :2]), 2] = PIN_R
        return M

    def cat(M):
        return np.concatenate([cur, M]) if len(M) else cur

    S = last["S"]
    St = torch.as_tensor(S[None], dtype=torch.float32)

    def safe_with(pts):
        return ~G.observed_collision_exact(St, [np.asarray(pts, float).reshape(-1, 3)], margin=0.12)[0].numpy()

    true_hit = ~safe_with(T)
    # (a) as in fit_diag.py
    Fa = F.copy()
    for j in range(len(F)):
        if (~safe_with(F[j:j + 1])).any():
            d = np.hypot(pins[:, 0] - F[j, 0], pins[:, 1] - F[j, 1])
            if d.min() <= 1.0:
                Fa[j] = [pins[d.argmin(), 0], pins[d.argmin(), 1], PIN_R]
    V = {"base": F, "a": Fa, "c": cat(pin_r(last["mem"]["base"])), "d": cat(last["mem"]["d"]),
         "e": cat(pin_r(last["mem"]["d"])), "g": cat(pin_r(last["mem"]["g"])), "f": last["f"],
         # informational: this scan's circles alone; (e) with the in-track pin radius also on this scan's circles
         "cur_only": cur, "e_cur_pinr": np.concatenate([pin_r(cur), pin_r(last["mem"]["d"])])}
    a, k, st, mplan = last["call"]
    res = {}
    for name, FF in V.items():
        s = safe_with(FF)
        torch.set_rng_state(st["cpu"])
        if "mps" in st:
            torch.mps.set_rng_state(st["mps"])
        k2 = dict(k)
        k2["safety_points"] = [np.asarray(FF, float)]
        with torch.no_grad():
            r = mplan(*a, **k2)
        same = bool(np.array_equal(r["samples"][0].detach().cpu().numpy().astype(float), S))
        no_safe = bool(r["no_safe"][0])
        chosen_red = None
        if not no_safe:
            tm = r["traj_main"].detach().cpu().float()[:, None]
            chosen_red = bool(G.observed_collision_exact(tm, [T], margin=0.12)[0, 0])
        res[name] = dict(n_safe=int(s.sum()), any_safe_red=int((s & true_hit).sum()), samples_same=same,
                         plan_no_safe=no_safe, chosen_red=chosen_red)
    out["n_cur"], out["n_filter"] = len(cur), len(F)
    out["res"] = res
    return out


def main():
    import multiprocessing as mp
    S = list(csv.DictReader(open(R1 / "diagnostic" / "stalls.csv")))
    fa = [r for r in S if r["held_path_true_clearance"] not in ("", "None") and float(r["held_path_true_clearance"]) >= 0.12
          and float(r["circle_offset"]) <= 1.0]
    rows = {(r["noise"], str(r["seed"])): r for r in map(json.loads, open(R1 / "rows.jsonl"))}
    env = [json.loads(x) for x in open(R1 / "run_env.jsonl")][-1]["env_worker"]
    sig = band_sigmas()
    print("sigmas (radial, lateral) per band:", sig, flush=True)
    ck = Path("runs/l2_juno_seed0/goalflow_B_best.pt")
    with mp.get_context("spawn").Pool(6) as pool:
        res = pool.map(job, [(rows[(r["level"], str(r["seed"]))], ck, env, sig) for r in fa], chunksize=1)
    (R1 / "diagnostic" / "fit_diag_memory.json").write_text(json.dumps(dict(sigmas=sig, episodes=res)))
    print("episodes", len(res), "reproduced", sum(r["reproduces"] for r in res))


if __name__ == "__main__":
    main()
