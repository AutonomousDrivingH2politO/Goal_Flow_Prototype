#!/usr/bin/env python
"""Simulator-v2 GoalFlow backend checks on the 216 recorded scans (profile_latency.py --capture; seed 0 B_best,
800001 w12 L4), setting E (network on MPS, post-processing on CPU), torch threads 1 (DEVIATIONS 2026-12-06).

    python scripts/check_fast_backend.py --src <tree>/src --calls CALLS.pkl --variant default|fast --out OUT.npz
    python scripts/check_fast_backend.py --compare A.npz B.npz [--exact]

Per scan: the executed path (traj_main), the chosen candidate's index, no_safe, the filter circles, the planner's
returned path and brake flag. --exact (flag off vs the pre-change tree): every array identical. Without --exact
(fast vs default): chosen index and no_safe identical, max path difference reported.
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
    if a.variant == "fast":
        kw.update(rollout_backend="cpp", no_shadow=True)
    P = GP.GoalFlowPlanner(ckpt=Path(a.ckpt), device="auto", post_device="cpu", **kw)
    P.rc = replace(P.rc, track_width=sem_scene_config(rec["job"][6]).track_width)
    P.lidar = LidarConfig.with_mount(rec["job"][3])
    P.reset()
    out = {"traj": [], "best": [], "no_safe": [], "circ": [], "path": [], "brake": []}
    mplan = P.model.plan

    def logged(*args, **k):
        r = mplan(*args, **k)
        out["traj"].append(r["traj_main"][0].detach().cpu().numpy().astype(np.float64))
        out["best"].append(int(r["best"][0]))
        out["no_safe"].append(bool(r["no_safe"][0]))
        return r
    P.model.plan = logged
    for args, k in rec["calls"]:
        res = P.plan(*args, **k)
        out["circ"].append(np.asarray(P.filter_points, float))
        out["path"].append(np.asarray(res.path, float))
        out["brake"].append(bool(res.brake))
    n = len(out["path"])
    np.savez(a.out, n=n, best=np.array(out["best"]), no_safe=np.array(out["no_safe"]), brake=np.array(out["brake"]),
             src=str(GP.__file__), **{f"traj{i}": t for i, t in enumerate(out["traj"])},
             **{f"circ{i}": c for i, c in enumerate(out["circ"])}, **{f"path{i}": p for i, p in enumerate(out["path"])})
    print(f"{n} scans, brakes {sum(out['brake'])}, variant {a.variant}, src {GP.__file__} -> {a.out}")


def compare(fa, fb, exact):
    import numpy as np
    A, B = np.load(fa), np.load(fb)
    n = int(A["n"])
    assert n == int(B["n"])
    eq = lambda k: [i for i in range(n) if not (A[f"{k}{i}"].shape == B[f"{k}{i}"].shape and np.array_equal(A[f"{k}{i}"], B[f"{k}{i}"]))]
    d_best = int((A["best"] != B["best"]).sum())
    d_ns = int((A["no_safe"] != B["no_safe"]).sum())
    d_br = int((A["brake"] != B["brake"]).sum())
    dt, dc, dp = eq("traj"), eq("circ"), eq("path")
    mx = max((float(np.abs(A[f"traj{i}"] - B[f"traj{i}"]).max()) for i in range(n) if A[f"traj{i}"].shape == B[f"traj{i}"].shape),
             default=0.0)
    print(f"scans {n}; chosen index differs {d_best}; no_safe differs {d_ns}; brake differs {d_br}; "
          f"traj differ {len(dt)}; circles differ {len(dc)}; returned paths differ {len(dp)}; max traj diff {mx:.3e} m")
    ok = (not dt and not dc and not dp and not d_best and not d_ns and not d_br) if exact else (not d_best and not d_ns and not d_br)
    print(("IDENTICAL" if ok else "DIFFERENT") if exact else ("SAME DECISIONS" if ok else "DECISIONS DIFFER"))
    return ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--src")
    ap.add_argument("--calls")
    ap.add_argument("--ckpt", default="runs/l2_juno_seed0/goalflow_B_best.pt")
    ap.add_argument("--variant", default="default", choices=("default", "fast"))
    ap.add_argument("--out")
    ap.add_argument("--compare", nargs=2)
    ap.add_argument("--exact", action="store_true")
    a = ap.parse_args()
    if a.compare:
        sys.exit(0 if compare(*a.compare, a.exact) else 1)
    run(a)
