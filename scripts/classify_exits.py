#!/usr/bin/env python
"""Classify a run's track exits into the pre-registered classes (i)-(iv) (DEVIATIONS "PRE-REGISTERED ... choice of the
track-exit fix", Can 2026-12-05). Logging only: every exit is replayed with the run's exact settings
(`diagnose_goalflow_run.replay`); the planner and model calls are wrapped to record their inputs and outputs, nothing
they compute or decide is changed, and the replay must reproduce the row (outcome, time, replans) before it is used.

    OMP_NUM_THREADS=1 .venv/bin/python scripts/classify_exits.py --run R1

Decision scan = the last `plan` call before the exit (unclassifiable: no plan call, the last call before the exit was a
brake, or the executed path was not the chosen candidate). For the chosen candidate (rolled-out, ego frame of that scan,
placed at the true pose of that scan):
- d_true: signed minimum distance of its footprint to the TRUE track edge (negative = crosses), corners every <= 0.1 m;
- d_true_actual: the same for the car's actual footprint at the exit pose; d_true_plan_at_exit: the planned footprint at
  the planned pose with the arc station (Frenet s) nearest the exit pose; gap = d_true_plan_at_exit - d_true_actual;
- d_obs: unclamped signed minimum distance of the planned footprint to the observed edge points as densified by the
  planner (`_densify_edges`, spacing s = 0.1 m; negative = a point inside the box);
- n_obs_2m: raw observed edge points (crossing side) within 2 m of the planned footprint corner that crosses the true
  edge deepest; undensified_gap: that corner's position along the edge lies between consecutive observed points of that
  side more than 2 m apart, or outside the observed extent of that side;
- d_obs_start: the same for the car's own box at the scan (every candidate starts there, so if it is < 0.12 m no
  candidate can clear the observed edge by 0.12 m);
- score_gap: chosen candidate's score minus the best-scored candidate that clears the observed edge by >= 0.12 m and
  passes the circle filter (`none` if no candidate does).
Diagnostic A (not part of the classification): candidates passing the circle filter; of those, d_obs > 0, >= 0.05 m,
>= 0.12 m; per NMS goal its lateral offset from the observed right edge (+ = inside; edge y interpolated at the goal's x)
and how many of its candidates cross the observed edge (d_obs <= 0).
Output: <run>/diagnostic/exits_classified.csv and EXIT_CLASSES.md.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

import diagnose_goalflow_run as D  # noqa: E402

S_DENSIFY = 0.1          # _densify_edges default spacing, as called by the planner
CLEAR = 0.12


def densify_poses(path_xy, step=0.1):
    """Ego-frame path (T, 2) from the origin -> poses (N, 3) every <= step m, heading = segment direction."""
    P = np.concatenate([np.zeros((1, 2)), np.asarray(path_xy, float)])
    out = []
    for a, b in zip(P[:-1], P[1:]):
        g = float(np.hypot(*(b - a)))
        if g < 1e-9:
            continue
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        n = max(1, math.ceil(g / step))
        for t in np.arange(n) / n:
            q = a + t * (b - a)
            out.append((q[0], q[1], yaw))
    if len(P) > 1 and out:
        out.append((P[-1, 0], P[-1, 1], out[-1][2]))
    return np.array(out) if out else np.zeros((1, 3))


def box_point_signed(poses, pts, x_rng, h):
    """Min over poses of the signed distance from the box to the points (negative = deepest penetration)."""
    if len(pts) == 0:
        return float("inf")
    best = float("inf")
    x0, x1 = x_rng
    for x, y, th in poses:
        c, s = math.cos(th), math.sin(th)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ox = np.maximum(np.maximum(x0 - lx, lx - x1), 0.0)
        oy = np.maximum(np.abs(ly) - h, 0.0)
        out = np.hypot(ox, oy)
        inside = (ox == 0) & (oy == 0)
        if inside.any():
            pen = np.minimum(np.minimum(lx - x0, x1 - lx), h - np.abs(ly))
            out = np.where(inside, -pen, out)
        best = min(best, float(out.min()))
    return best


def classify(row, ckpt, env):
    from gfsem.sim.config import VehicleConfig
    from gfsem.sim.geometry import footprint_corners, poses_from_frame, to_frame
    from gfsem.planners import goalflow_planner as GP
    import eval_corridor as E
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    import torch
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    veh = VehicleConfig.from_yaml()
    x_rng, h = veh.body_x, veh.width / 2
    calls: deque = deque(maxlen=40)
    lastplan: list = [None]                                     # the last plan call, kept beyond the deque
    orig_make = E.make_planner

    def make_logged(name):
        P = orig_make(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            r = mplan(*a, **k)
            calls.append(dict(model=dict(
                S=r["samples"][0].detach().cpu().numpy().astype(float),
                f=r["scores"][0].detach().cpu().numpy().astype(float),
                safe=r["safe"][0].detach().cpu().numpy() if "safe" in r else None,
                best=int(r["best"][0]), used_shadow=bool(r["used_shadow"][0]),
                goals=r["goals"][0].detach().cpu().numpy().astype(float),
                goal_of=r["goal_of"][0].detach().cpu().numpy(),
                traj_main=r["traj_main"][0].detach().cpu().numpy().astype(float))))
            return r

        def planner_plan(obs, scene, true_pose, state):
            res = pplan(obs, scene, true_pose, state)
            c = calls[-1] if calls and "trigger" not in calls[-1] else {}
            if not c:
                calls.append(c)
            if res.info.get("trigger") == "plan":
                lastplan[0] = c
            c.update(trigger=res.info.get("trigger"), true_pose=np.asarray(true_pose, float).copy(),
                     edge_pts=np.asarray(obs.edge_points, float).reshape(-1, 2).copy(),
                     edge_side=np.asarray(obs.edge_side).reshape(-1).copy(), dens=GP._densify_edges(obs),
                     path=np.asarray(res.path, float).copy())
            return res

        P.model.plan, P.plan = model_plan, planner_plan
        return P

    E.make_planner = make_logged
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig_make
    same = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and rr.n_replans == int(row["n_replans"])
    out = dict(level=row["noise"], seed=row["seed"], replay_reproduces_row=same)
    if not same:
        out.update(cls="unclassifiable", why="replay does not reproduce the row")
        return out
    tr = scene.track
    hw = tr.width / 2
    if lastplan[0] is None or "model" not in lastplan[0]:
        out.update(cls="unclassifiable", why="no plan call recorded")
        return out
    last = calls[-1]
    if last.get("trigger") != "plan":
        out.update(cls="unclassifiable", why=f"last call before the exit was '{last.get('trigger')}'")
        return out
    c = lastplan[0]
    m = c["model"]
    chosen = m["S"][m["best"]]
    if not np.allclose(chosen, m["traj_main"]) or not np.allclose(c["path"][1:, :2], m["traj_main"], atol=1e-6):
        out.update(cls="unclassifiable", why="executed path is not the chosen candidate")
        return out
    pose = c["true_pose"]
    Pl = densify_poses(chosen)                                  # ego frame of the scan
    Pw = poses_from_frame(Pl, pose)
    C = footprint_corners(Pw, x_rng, veh.width)                 # (N, 4, 2) world
    s_c, d_c = tr.frenet(C.reshape(-1, 2))
    marg = hw - np.abs(d_c)
    k = int(marg.argmin())
    d_true = float(marg[k])
    corner_w = C.reshape(-1, 2)[k]
    corner_e = to_frame(corner_w[None], pose)[0]
    # actual footprint at the exit pose, and the planned footprint at the nearest arc station
    end = rr.trajectory[-1, :3]
    ca = footprint_corners(end[None], x_rng, veh.width)[0]
    _, da = tr.frenet(ca)
    d_act = float(hw - np.abs(da).max())
    s_end, _ = tr.frenet(end[None, :2])
    s_path, _ = tr.frenet(Pw[:, :2])
    j = int(np.abs(s_path - s_end[0]).argmin())
    _, dpj = tr.frenet(footprint_corners(Pw[j][None], x_rng, veh.width)[0])
    d_plan_exit = float(hw - np.abs(dpj).max())
    # observed edge: densified (as the planner) and raw on the crossing side
    d_obs = box_point_signed(Pl, c["dens"], x_rng, h)
    d_obs_start = box_point_signed(np.zeros((1, 3)), c["dens"], x_rng, h)   # the car's own box at the scan
    side_sign = 1 if corner_e[1] > 0 else -1                    # ego frame: +y left
    raw = c["edge_pts"][c["edge_side"] == side_sign]
    n2 = int((np.hypot(*(raw - corner_e).T) <= 2.0).sum()) if len(raw) else 0
    gap_at = True
    if len(raw) >= 2:
        q = raw[np.argsort(raw[:, 0])]
        i = int(np.searchsorted(q[:, 0], corner_e[0]))
        if 0 < i < len(q):
            gap_at = float(np.hypot(*(q[i] - q[i - 1]))) > 2.0
    # score gap to the best candidate clearing the observed edge by >= 0.12 m (and passing the circle filter)
    d_all = np.array([box_point_signed(densify_poses(Sx), c["dens"], x_rng, h) for Sx in m["S"]])
    safe = np.ones(len(m["S"]), bool) if m["safe"] is None else np.asarray(m["safe"], bool)
    clear = [int(ii) for ii in np.flatnonzero(safe & (d_all >= CLEAR))]
    # diagnostic A (Can, 2026-12-05): circles vs edge, smaller margins, and where the NMS goals sit
    diag = dict(n_candidates=len(m["S"]), n_pass_circles=int(safe.sum()),
                pass_dobs_gt0=int((safe & (d_all > 0)).sum()), pass_dobs_ge005=int((safe & (d_all >= 0.05)).sum()),
                pass_dobs_ge012=int((safe & (d_all >= CLEAR)).sum()))
    rgt = c["edge_pts"][c["edge_side"] == -1]
    rgt = rgt[np.argsort(rgt[:, 0])] if len(rgt) else rgt
    for gk in range(len(m["goals"])):
        gx, gy = m["goals"][gk][:2]
        if len(rgt) >= 2 and rgt[0, 0] <= gx <= rgt[-1, 0]:
            off = float(gy - np.interp(gx, rgt[:, 0], rgt[:, 1]))     # + = inside the observed right edge
        else:
            off = float("nan")                                        # goal outside the observed extent
        mine = np.asarray(m["goal_of"]) == gk
        diag[f"goal{gk}_offset_right_edge_m"] = round(off, 3) if math.isfinite(off) else "outside observed extent"
        diag[f"goal{gk}_n_cand"] = int(mine.sum())
        diag[f"goal{gk}_n_cross"] = int((mine & (d_all <= 0)).sum())
    sg = "none" if not clear else round(float(m["f"][m["best"]] - max(m["f"][ii] for ii in clear)), 4)
    if d_true >= 0:
        cls = "iii"
    elif n2 == 0 or gap_at:
        cls = "i"
    elif d_obs <= S_DENSIFY / 2:
        cls = "ii"
    else:
        cls = "iv"
    out.update(cls=cls, why="", side="left" if side_sign > 0 else "right", d_true=round(d_true, 4), d_true_plan_at_exit=round(d_plan_exit, 4), d_true_actual=round(d_act, 4),
               plan_to_car_gap=round(d_plan_exit - d_act, 4), d_obs=round(d_obs, 4), d_obs_start=round(d_obs_start, 4), n_obs_2m=n2,
               undensified_gap=gap_at, n_clear_candidates=len(clear), score_gap=sg,
               used_shadow_flag=m["used_shadow"], stop_reached=row["stop_reached"], **diag)
    return out


def job(a):
    r = classify(*a)
    print("classified", r["level"], r["seed"], r.get("cls"), r.get("why", ""), flush=True)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    run = next(D.ROOT.glob(f"{a.run}_*"))
    rows = [json.loads(x) for x in open(run / "rows.jsonl")]
    ex = sorted((r for r in rows if r["outcome"] == "exit" and r["feasible"]), key=lambda r: (r["noise"], int(r["seed"])))
    env = [json.loads(x) for x in open(run / "run_env.jsonl")][-1]["env_worker"]
    seed = run.name.split("_")[1].replace("seed", "")
    ck = "goalflow_B_best.pt" if "_B_best_" in run.name else "goalflow_B.pt"
    ckpt = Path(f"runs/l2_juno_seed{seed}") / ck
    import multiprocessing as mp
    with mp.get_context("spawn").Pool(min(a.workers, len(ex))) as pool:
        res = pool.map(job, [(r, ckpt, env) for r in ex], chunksize=1)
    out = run / "diagnostic"
    out.mkdir(exist_ok=True)
    keys = list(dict.fromkeys(k for r in res for k in r))
    with open(out / "exits_classified.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(res)
    cnt = Counter(r["cls"] for r in res)
    n = sum(v for k, v in cnt.items() if k != "unclassifiable")
    L = [f"# {a.run}: track exits classified (preview; the exit-fix decision uses all R1-R12 exits)", "",
         f"s (`_densify_edges` spacing) = {S_DENSIFY} m, s/2 = {S_DENSIFY / 2} m. Classes as pre-registered in DEVIATIONS.",
         f"Exits {len(res)}; classified {n}; unclassifiable {cnt.get('unclassifiable', 0)}.", "",
         "| class | count | share of classified |", "|---|---|---|"]
    for k in ("i", "ii", "iii", "iv"):
        L.append(f"| ({k}) | {cnt.get(k, 0)} | {100 * cnt.get(k, 0) / n:.0f}% |" if n else f"| ({k}) | 0 | - |")
    L += ["", "Per exit: `exits_classified.csv`."]
    (out / "EXIT_CLASSES.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
