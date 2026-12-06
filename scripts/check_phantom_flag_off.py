#!/usr/bin/env python
"""Slot 1 test 6: with phantom_fix off, goalflow_juno's outputs are identical to the code before the change, on the 216
recorded scans (profile_latency.py --capture; seed 0 B_best, 800001 w12 L4), setting E, torch threads 1.

    python scripts/check_phantom_flag_off.py --src <tree>/src --calls CALLS.pkl --out OUT.npz [--phantom]
    python scripts/check_phantom_flag_off.py --compare A.npz B.npz

Per scan: the planner's returned path (x, y, yaw), brake flag and the filter circles. Run once with the pre-change tree's
src (a git worktree at the commit before the change) and once with the current src; --compare demands exact equality.
"""
import argparse
import pickle
import sys
from pathlib import Path


def run(a):
    sys.path.insert(0, str(Path(a.src).resolve()))
    import numpy as np
    import torch
    from dataclasses import replace
    import gfsem.planners.goalflow_planner as GP
    from gfsem.sim.config import LidarConfig
    from gfsem.sim.sem import sem_scene_config
    assert Path(GP.__file__).resolve().is_relative_to(Path(a.src).resolve()), GP.__file__
    torch.set_num_threads(1)
    rec = pickle.load(open(a.calls, "rb"))
    from typing import Any
    kw: dict[str, Any] = dict(circle_filter=True, safety_margin=0.12, edge_w=1.0, waypoints="distance")
    if a.phantom:
        kw["phantom_fix"] = True
    P = GP.GoalFlowPlanner(ckpt=Path(a.ckpt), device="auto", post_device="cpu", **kw)
    P.rc = replace(P.rc, track_width=sem_scene_config(rec["job"][6]).track_width)
    P.lidar = LidarConfig.with_mount(rec["job"][3])
    P.reset()
    paths, brakes, circles = [], [], []
    for args, k in rec["calls"]:
        r = P.plan(*args, **k)
        paths.append(np.asarray(r.path, float))
        brakes.append(bool(r.brake) if hasattr(r, "brake") else bool(r[1]))
        circles.append(np.asarray(P.filter_points, float))
    np.savez(a.out, n=len(paths), brakes=np.array(brakes), src=str(GP.__file__),
             **{f"path{i}": p for i, p in enumerate(paths)}, **{f"circ{i}": c for i, c in enumerate(circles)})
    print(f"{len(paths)} scans, brakes {sum(brakes)}, src {GP.__file__} -> {a.out}")


def compare(fa, fb):
    import numpy as np
    A, B = np.load(fa), np.load(fb)
    n = int(A["n"])
    assert n == int(B["n"]), (n, int(B["n"]))
    dp = [i for i in range(n) if not (A[f"path{i}"].shape == B[f"path{i}"].shape and np.array_equal(A[f"path{i}"], B[f"path{i}"]))]
    dc = [i for i in range(n) if not (A[f"circ{i}"].shape == B[f"circ{i}"].shape and np.array_equal(A[f"circ{i}"], B[f"circ{i}"]))]
    db = int((A["brakes"] != B["brakes"]).sum())
    print(f"scans {n}; paths differ {len(dp)} {dp[:10]}; filter circles differ {len(dc)} {dc[:10]}; brakes differ {db}")
    print("IDENTICAL" if not dp and not dc and not db else "DIFFERENT")
    return not dp and not dc and not db


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--src")
    ap.add_argument("--calls")
    ap.add_argument("--ckpt", default="runs/l2_juno_seed0/goalflow_B_best.pt")
    ap.add_argument("--out")
    ap.add_argument("--phantom", action="store_true")
    ap.add_argument("--compare", nargs=2)
    a = ap.parse_args()
    if a.compare:
        sys.exit(0 if compare(*a.compare) else 1)
    run(a)
