#!/usr/bin/env python
"""Rollout port test (profiling only; no planner change follows; goalflow_juno and src/ are untouched).

    scripts/rollout_port/build.sh
    OMP_NUM_THREADS=1 .rollout_port/bin/python scripts/rollout_port/test_rollout_port.py --calls CALLS.pkl

Ports of rollout_distance (`rollout_numba.py`, `rollout_cpp.cpp`), float32 (+ float64 variants), compared with the
PyTorch rollout (gfsem.models.rollout, distance mode as goalflow_juno uses it):
1. Unit level: 10,000 random candidates (batches of 100, per-candidate v0 / steer0, seed 0) and the 216 candidate sets
   of the recorded scans (variant B of latency_test.py, inputs of each rollout call with their v0 / steer0): max |diff|
   of the executed positions vs torch. float64 ports are compared with torch on float64 inputs too.
2. Planner level: variant B (no shadow) with the rollout swapped for each float32 port, 216 scans: max |diff| of the
   chosen executed path vs B, scans where the chosen index differs, brake decisions identical.
   Equivalent = positions within 1e-4 m and 0 chosen-index changes (no other tolerance).
3. Timing (torch threads 1): ms per rollout call on the 216 recorded 126-candidate sets, interleaved x 3: torch /
   Numba / C++ 1 thread / C++ 4 threads (OpenMP over candidates). Plan() ms per scan: warm-up, then B, B+Numba, B+C++
   (1 thread) x 3 interleaved.
"""
from __future__ import annotations

import argparse
import copy
import functools
import json
import math
import pickle
import sys
import time
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / ".rollout_port" / "work"))
import numpy as np  # noqa: E402
import torch  # noqa: E402

import latency_test as LT  # noqa: E402
import gfsem.planners.goalflow_planner as GP  # noqa: E402
from gfsem.models.rollout import RolloutConfig, rollout as torch_rollout  # noqa: E402
from rollout_numba import rollout_kernel  # noqa: E402
import rollout_cpp  # noqa: E402  # pyright: ignore[reportMissingImports]

TOL = 1e-4


def prep(cands, v0, steer0, cfg, dtype):
    """Inputs exactly as rollout_distance forms them (v clamped in torch, n_steps from the batch minimum)."""
    assert cfg.mode == "distance"
    td = torch.float32 if dtype == np.float32 else torch.float64
    c = cands.to(td)
    T = c.shape[1]
    v = v0.to(td).clamp(cfg.v_drive_min, cfg.v_max)
    n_steps = int(math.ceil((cfg.arc_len + 0.5) / (float(v.min()) * cfg.dt)))
    stk = (cfg.arc_len * torch.arange(1, T + 1, dtype=td) / T).numpy()
    cf = np.array([cfg.wheelbase * 2, cfg.wheelbase, math.radians(cfg.max_steer_rate_deg) * cfg.dt,
                   math.radians(cfg.max_steer_deg), cfg.lookahead, cfg.dt, cfg.arc_len, 0.5, 1e-6, 1e9, 0.0, 1.0], dtype)
    return (np.ascontiguousarray(c.numpy()), np.ascontiguousarray(v.numpy()),
            np.ascontiguousarray(steer0.to(td).numpy()), stk, cf, n_steps)


def port(kind: str, dtype: type = np.float32, threads: int = 1):
    def f(cands, v0, steer0, cfg=RolloutConfig()):
        C, V, S0, STK, cf, n = prep(cands.detach().cpu(), v0.detach().cpu(), steer0.detach().cpu(), cfg, dtype)
        if kind == "numba":
            out = rollout_kernel(C, V, S0, STK, cf, n)
        else:
            out = (rollout_cpp.rollout_f32 if dtype == np.float32 else rollout_cpp.rollout_f64)(C, V, S0, STK, cf, n, threads)
        return torch.from_numpy(out).to(cands.dtype)
    return f


def random_sets(n_total=10_000, batch=100, seed=0):
    rng = np.random.default_rng(seed)
    sets = []
    for _ in range(n_total // batch):
        T = 16
        h0 = rng.uniform(-0.5, 0.5, batch)
        k = rng.normal(0, 0.12, (batch, T)) * rng.choice([0.3, 1.0, 3.0], (batch, 1))
        ds = 0.75 * rng.uniform(0.6, 1.25, (batch, 1)) * rng.uniform(0.8, 1.2, (batch, T))
        th = h0[:, None] + np.cumsum(k * ds, 1)
        xy = np.cumsum(np.stack([ds * np.cos(th), ds * np.sin(th)], -1), 1) + rng.normal(0, 0.04, (batch, T, 2))
        v0 = rng.uniform(0.0, 5.0, batch)
        st0 = rng.uniform(-0.2, 0.2, batch)
        sets.append((torch.tensor(xy, dtype=torch.float32), torch.tensor(v0, dtype=torch.float32),
                     torch.tensor(st0, dtype=torch.float32)))
    return sets


def unit_compare(sets, cfg):
    res = {}
    ref32 = [torch_rollout(c, v, s, cfg) for c, v, s in sets]
    ref64 = [torch_rollout(c.double(), v.double(), s.double(), cfg) for c, v, s in sets]
    for name, fn, dt in (("numba_f32", port("numba"), np.float32), ("cpp_f32", port("cpp"), np.float32),
                         ("cpp_f32_4threads", port("cpp", threads=4), np.float32),
                         ("numba_f64", port("numba", np.float64), np.float64), ("cpp_f64", port("cpp", np.float64), np.float64)):
        d32, d64, bad = 0.0, 0.0, []
        for b, (c, v, s) in enumerate(sets):
            if dt == np.float32:
                o = fn(c, v, s, cfg)
                e = (o - ref32[b]).abs().amax(dim=(1, 2))
            else:
                o = fn(c.double(), v.double(), s.double(), cfg)
                e = (o - ref32[b].double()).abs().amax(dim=(1, 2))
                d64 = max(d64, float((o - ref64[b]).abs().max()))
            d32 = max(d32, float(e.max()))
            bad += [(b, int(i), float(e[i])) for i in torch.nonzero(e > TOL).flatten().tolist()]
        r = dict(max_abs_diff_vs_torch_f32_m=d32, n_candidates_over_tol=len(bad), worst=sorted(bad, key=lambda t: -t[2])[:10])
        if dt == np.float64:
            r["max_abs_diff_vs_torch_f64_m"] = d64
        res[name] = r
    res["torch_f64_vs_torch_f32_max_abs_diff_m"] = max(float((a.float() - b).abs().max()) for a, b in zip(ref64, ref32))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calls", type=Path, required=True)
    ap.add_argument("--ckpt", type=Path, default=ROOT / "runs/l2_juno_seed0/goalflow_B_best.pt")
    ap.add_argument("--out", type=Path, default=ROOT / "reports/lidar_demo/sem_course/goalflow_eval/_profile")
    ap.add_argument("--repeats", type=int, default=3)
    a = ap.parse_args()
    torch.set_num_threads(1)
    from gfsem.sim.config import LidarConfig
    from gfsem.sim.sem import sem_scene_config
    rec = pickle.load(open(a.calls, "rb"))
    calls = rec["calls"]
    P = GP.GoalFlowPlanner(ckpt=a.ckpt, device="auto", post_device="cpu", circle_filter=True, safety_margin=0.12,
                           edge_w=1.0, waypoints="distance")
    P.rc = replace(P.rc, track_width=sem_scene_config(rec["job"][6]).track_width)
    P.lidar = LidarConfig.with_mount(rec["job"][3])
    assert P.dev.type == "mps"
    m = P.model
    cfg = P.roll
    G = LT.G
    m.plan = LT.recorder(functools.partial(LT.plan_bc, m, chunks=1))   # variant B
    rolls = {"torch": torch_rollout, "numba": port("numba"), "cpp": port("cpp")}
    seen = []

    def capture_inputs(c, v, s, cfg_=cfg):
        seen.append((c.clone(), v.clone(), s.clone()))
        return torch_rollout(c, v, s, cfg_)

    def run_pass(rk):
        G.rollout = rolls[rk]
        cs = copy.deepcopy(calls)
        LT.REC.clear()
        P.reset()
        for args, kw in cs:
            P.plan(*args, **kw)
        torch.mps.synchronize()
        return [ms for _, ms in P.stats], list(LT.REC)

    # recorded candidate sets (B, torch rollout)
    G.rollout = capture_inputs
    cs = copy.deepcopy(calls)
    P.reset()
    for args, kw in cs:
        P.plan(*args, **kw)
    rec_sets = list(seen)
    assert all(c.shape[0] == 126 for c, _, _ in rec_sets), [c.shape for c, _, _ in rec_sets[:3]]
    print(f"recorded {len(rec_sets)} rollout calls", flush=True)
    # warm-up (JIT, kernels)
    for rk in rolls:
        run_pass(rk)
    c0, v0_, s0 = rec_sets[0]
    port("cpp", threads=4)(c0, v0_, s0, cfg)
    port("cpp", np.float64)(c0.double(), v0_.double(), s0.double(), cfg)
    port("numba", np.float64)(c0.double(), v0_.double(), s0.double(), cfg)
    unit = dict(random_10000=unit_compare(random_sets(), cfg), recorded_216_scans=unit_compare(rec_sets, cfg))
    print("unit done", flush=True)
    # per-call timing, interleaved
    fns = {"torch": lambda c, v, s: torch_rollout(c, v, s, cfg), "numba": lambda c, v, s: port("numba")(c, v, s, cfg),
           "cpp_1thread": lambda c, v, s: port("cpp")(c, v, s, cfg),
           "cpp_4threads": lambda c, v, s: port("cpp", threads=4)(c, v, s, cfg)}
    tcall = {k: [] for k in fns}
    for _ in range(a.repeats):
        for c, v, s in rec_sets:
            for k, fn in fns.items():
                t0 = time.perf_counter()
                fn(c, v, s)
                tcall[k].append(1000 * (time.perf_counter() - t0))
    # planner level: equivalence + plan() time, interleaved
    times, outs = {k: [] for k in rolls}, {k: [] for k in rolls}
    for r in range(a.repeats):
        for rk in rolls:
            t, o = run_pass(rk)
            times[rk].append(t)
            outs[rk].append(o)
            print(f"repeat {r} B+{rk}: mean {np.mean(t):.1f} ms", flush=True)
    G.rollout = torch_rollout
    planner = {}
    for rk in ("numba", "cpp"):
        reps = []
        for r in range(a.repeats):
            ref, cur = outs["torch"][r], outs[rk][r]
            diffs = [float(np.abs(x[0] - y[0]).max()) for x, y in zip(ref, cur)]
            idx = [k for k, (x, y) in enumerate(zip(ref, cur)) if x[1] != y[1]]
            brk = [k for k, (x, y) in enumerate(zip(ref, cur)) if x[2] != y[2]]
            reps.append(dict(repeat=r, max_abs_diff_chosen_path_m=max(diffs), chosen_index_differs_scans=idx,
                             brake_identical=not brk, brake_differs_scans=brk))
        eqv = all(x["max_abs_diff_chosen_path_m"] <= TOL and not x["chosen_index_differs_scans"] for x in reps) and \
            unit["random_10000"][f"{rk}_f32"]["max_abs_diff_vs_torch_f32_m"] <= TOL and \
            unit["recorded_216_scans"][f"{rk}_f32"]["max_abs_diff_vs_torch_f32_m"] <= TOL
        planner[rk] = dict(per_repeat=reps, verdict="equivalent" if eqv else "not equivalent")
    pct = lambda x, q: round(float(np.percentile(x, q)), 3)                       # noqa: E731
    res = dict(test="rollout port (profiling only; no planner change follows)", episode=list(rec["job"][:3]),
               scans=len(calls), device="setting E (network MPS, post CPU)", torch_threads=torch.get_num_threads(),
               numba=__import__("numba").__version__, pybind11=__import__("pybind11").__version__,
               cpp_openmp=bool(rollout_cpp.openmp), tolerance_m=TOL, unit=unit, planner_equivalence=planner,
               rollout_ms_per_call={k: dict(n=len(v), median=pct(v, 50), p95=pct(v, 95)) for k, v in tcall.items()},
               plan_ms_per_scan={("B" if k == "torch" else f"B+{k}"): dict(median=pct(np.concatenate(v), 50),
                                                                         p95=pct(np.concatenate(v), 95),
                                                                         mean=round(float(np.concatenate(v).mean()), 2),
                                                                         per_repeat_median=[pct(x, 50) for x in v])
                                 for k, v in times.items()})
    day = time.strftime("%Y-%m-%d")
    (a.out / f"rollout_port_{day}.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
