#!/usr/bin/env python
"""Latency test of goalflow_juno variants on the same recorded scans (profiling only; nothing in src/ changes).

    python scripts/latency_test.py --calls CALLS.pkl [--out reports/lidar_demo/sem_course/goalflow_eval/_profile]

CALLS.pkl: `scripts/profile_latency.py --capture` (goalflow_juno, seed 0 B_best, 800001 w12 L4, 216 plan() inputs).
Open loop: the recorded observations are replayed; the planner's state does not depend on its own output here
(lambda3 = 0), and every scan reseeds torch (seed * 1_000_003 + k), so all variants see identical inputs.
Setting E: network on MPS, everything after sampling on CPU; torch threads 1; one process.

Variants (overrides of GoalFlow.plan inside this script; the code path goalflow_juno uses only):
  A   as is (GoalFlow.plan unchanged).
  B   no shadow: no shadow sampling, the transfer carries only the candidates, no shadow rollout.
  C2  B plus overlap: noise drawn as in A (same generator calls, same order), flow network in 2 chunks on MPS; per
      chunk k: copy k to CPU (waits for k only), then enqueue k+1, then roll out k on CPU while k+1 samples.
  C4  as C2 with 4 chunks.
Scoring, critics, safety filter and selection run once over all candidates in every variant.

Order: one untimed warm-up pass of each variant, then A B C2 C4 x 3 repeats, interleaved (timed, uninstrumented:
per-scan time = the planner's own plan() time). Then one instrumented pass per variant for the component breakdown
(timers as in profile_latency.py; MPS synchronise after the network pieces; in C the sampling time is enqueue + wait
for each chunk's copy, measured without synchronise so the overlap stays). Equivalence: chosen executed path
(traj_main) and chosen index vs A of the same repeat, every scan.
"""
import argparse
import copy
import functools
import json
import pickle
import sys
import time
from collections import defaultdict
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402
import torch  # noqa: E402

import gfsem.models.goalflow as G  # noqa: E402
import gfsem.planners.goalflow_planner as GP  # noqa: E402
from gfsem.models.flow import euler_sample  # noqa: E402
from gfsem.models.goal_scorer import select_goal  # noqa: E402
from gfsem.models.rollout import kappa_feasible  # noqa: E402

T = defaultdict(float)
INSTR = [False]
SYNC = [lambda: None]
REC = []                       # per scan: (traj_main (T,2) np, best int, no_safe bool)


def timed(name, fn, sync=True):
    def w(*a, **k):
        if not INSTR[0]:
            return fn(*a, **k)
        t0 = time.perf_counter()
        r = fn(*a, **k)
        if sync:
            SYNC[0]()
        T[name] += time.perf_counter() - t0
        return r
    return w


def plan_bc(model, bev, ego, M=128, n_steps=1, goal_K=3, roll=None, safety=True, safety_points=None,
            safety_margin=0.12, post_device=None, edge_w=0.0, edge_points=None, lambdas=(1.0, 0.5, 0.0),
            w=(1.0, 1.0), goal_sep=1.5, goal_floor=3.0, l4=1.0, chunks=1, **kw):
    """GoalFlow.plan without the shadow (goalflow_juno's path: K goals, exact filter, edge critic, post on CPU);
    chunks > 1: chunked sampling overlapped with the CPU rollout. Same arithmetic as GoalFlow.plan otherwise."""
    assert not kw and post_device is not None and goal_K > 1 and safety and lambdas[2] == 0, kw
    assert roll is not None and safety_points is not None
    F_bev, F_ego, _ = model.perceive(bev, ego)
    dis, dac = model.scorer(F_bev, F_ego)
    vocab = model.scorer.vocab
    B = bev.shape[0]
    assert B == 1
    v0, st0 = ego[:, 0], ego[:, 1]
    g, score = select_goal(dis, dac, vocab, w[0], w[1])
    Gs, G_score = G.diverse_goals(score, vocab, goal_K, goal_sep, goal_floor)
    Mk = M // goal_K
    goal_of = torch.arange(goal_K, device=bev.device).repeat_interleave(Mk)[None].expand(B, -1)
    Tn = model.cfg.T

    def drive(p, v, s):                                    # (N, T, 2) CPU -> rolled out
        return G.rollout(p, v.repeat(len(p)), s.repeat(len(p)), roll)

    if chunks == 1:
        S_raw = torch.cat([model.sample(F_bev, F_ego, Gs[:, k], Mk, n_steps) for k in range(goal_K)], 1)
        S_raw = S_raw.to(post_device)                      # the one transfer (candidates only)
        Gs, G_score, goal_of, g, score, v0, st0 = (t.to(post_device) for t in (Gs, G_score, goal_of, g, score, v0, st0))
        S = drive(S_raw[0], v0, st0)[None]
    else:
        env = model.gen.env_tokens(F_bev, F_ego)
        x0s, toks = [], []
        for k in range(goal_K):                            # same generator calls in the same order as A
            toks.append(model.gen.goal_token(model.goal_norm(Gs[:, k]), None, B, F_bev.device).repeat_interleave(Mk, 0))
            x0s.append(model.cfg.sigma * torch.randn(B * Mk, Tn, 2, device=F_bev.device))
        x0, tok = torch.cat(x0s), torch.cat(toks)
        envr = env.repeat_interleave(x0.shape[0], 0)
        sl = [s.tolist() for s in torch.arange(x0.shape[0]).tensor_split(chunks)]
        sl = [slice(s[0], s[-1] + 1) for s in sl]

        def samp(c):
            t0 = time.perf_counter()
            e, gt = envr[sl[c]], tok[sl[c]]
            x = euler_sample(lambda x, t: model.velocity(x, t, e, gt), x0[sl[c]], n_steps)
            r = model.norm.inverse(x)
            if INSTR[0]:
                T["sample"] += time.perf_counter() - t0
            return r
        Gs, G_score, goal_of, g, score, v0c, st0c = (t.to(post_device) for t in (Gs, G_score, goal_of, g, score, v0, st0))
        v0, st0 = v0c, st0c
        pend = samp(0)
        raw, rolled = [], []
        for c in range(chunks):
            t0 = time.perf_counter()
            cpu_c = pend.to(post_device)                   # waits for chunk c only
            if INSTR[0]:
                T["sample"] += time.perf_counter() - t0
            if c + 1 < chunks:
                pend = samp(c + 1)                         # async enqueue on MPS
            raw.append(cpu_c)
            rolled.append(drive(cpu_c, v0, st0))           # CPU, overlaps chunk c + 1
        S_raw, S = torch.cat(raw)[None], torch.cat(rolled)[None]
    ar = torch.arange(B, device=post_device)
    out = dict(samples_raw=S_raw, kappa_ok_raw=kappa_feasible(S_raw).float().mean(1), goal=g, goals=Gs,
               goal_of=goal_of)
    l1, l2, _ = lambdas
    g_own = Gs[ar[:, None], goal_of]
    f_dis = (S[:, :, -1] - g_own[..., :2]).norm(dim=-1)
    f_pg = S[:, :, -1, 0]
    f = -l1 * G.minmax(f_dis) + l2 * G.minmax(f_pg)
    f = f + l4 * G.minmax(G_score[ar[:, None], goal_of])
    if edge_w > 0 and edge_points is not None:
        for b, ep in enumerate(edge_points):
            d = G.observed_min_distance(S[b], ep, margin=safety_margin)
            f[b] = f[b] - edge_w * ((safety_margin - d) / safety_margin).clamp(0, 1)
    out["scores_raw"] = f.clone()
    safe = ~G.observed_collision_exact(S, safety_points, margin=safety_margin)
    any_safe = safe.any(1, keepdim=True)
    f = torch.where(safe | ~any_safe, f, torch.full_like(f, -1e9))
    best = f.argmax(1)
    traj = S[ar, best]
    out.update(safe=safe, no_safe=~any_safe[:, 0], samples=S, traj=traj, traj_main=traj, traj_raw=S_raw[ar, best],
               scores=f, best=best, goal_sel=Gs[ar, goal_of[ar, best]])
    return out


def recorder(fn):
    def w(*a, **k):
        r = fn(*a, **k)
        REC.append((r["traj_main"][0].detach().cpu().numpy().copy(), int(r["best"][0]), bool(r["no_safe"][0])))
        return r
    return w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calls", type=Path, required=True)
    ap.add_argument("--ckpt", type=Path, default=Path("runs/l2_juno_seed0/goalflow_B_best.pt"))
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/sem_course/goalflow_eval/_profile"))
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
    assert P.dev.type == "mps", P.dev
    SYNC[0] = torch.mps.synchronize
    m = P.model
    m.perceive, m.sample = timed("perceive", m.perceive), timed("sample", m.sample)
    m.scorer.forward = timed("scorer", m.scorer.forward)
    G.diverse_goals = timed("goal_select", G.diverse_goals)
    G.rollout = timed("rollout", G.rollout, sync=False)          # CPU only (no MPS work to wait for)
    G.observed_collision_exact = timed("safety_filter", G.observed_collision_exact)
    G.observed_min_distance = timed("edge_critic", G.observed_min_distance)
    GP.rasterize = timed("rasterize", GP.rasterize)
    GP._densify_edges = timed("edge_critic", GP._densify_edges)
    P._circles = timed("circles_memory", P._circles)
    orig = type(m).plan.__get__(m)
    plans = {"A": recorder(orig),
             "B": recorder(functools.partial(plan_bc, m, chunks=1)),
             "C2": recorder(functools.partial(plan_bc, m, chunks=2)),
             "C4": recorder(functools.partial(plan_bc, m, chunks=4))}

    def run_pass(v):
        m.plan = plans[v]
        cs = copy.deepcopy(calls)
        REC.clear()
        P.reset()
        for args, kw in cs:
            P.plan(*args, **kw)
        torch.mps.synchronize()
        return [ms for _, ms in P.stats], list(REC)

    V = list(plans)
    for v in V:                                                   # warm-up (untimed)
        run_pass(v)
    times, outs = {v: [] for v in V}, {v: [] for v in V}
    for r in range(a.repeats):
        for v in V:
            t, o = run_pass(v)
            times[v].append(t)
            outs[v].append(o)
            print(f"repeat {r} {v}: mean {np.mean(t):.1f} ms", flush=True)
    comps = {}
    for v in V:                                                   # instrumented pass
        T.clear()
        INSTR[0] = True
        t, _ = run_pass(v)
        INSTR[0] = False
        n = len(t)
        c = {k: 1000 * x / n for k, x in T.items()}
        tot = float(np.mean(t))
        c["other"] = tot - sum(c.values())
        comps[v] = dict(total_ms=round(tot, 1),
                        components_ms={k: round(x, 1) for k, x in sorted(c.items(), key=lambda kv: -kv[1])})
    res = dict(planner="goalflow_juno", ckpt=str(a.ckpt), episode=list(rec["job"][:3]), scans=len(calls),
               device="mps+cpu post (setting E)", torch_threads=torch.get_num_threads(), repeats=a.repeats,
               order="warm-up A B C2 C4 (untimed); then (A B C2 C4) x repeats; then one instrumented pass each",
               )
    variants: dict = {}
    res["variants"] = variants
    for v in V:
        allt = np.concatenate(times[v])
        eq = []
        for r in range(a.repeats):
            ref, cur = outs["A"][r], outs[v][r]
            dmax = max(float(np.abs(x[0] - y[0]).max()) for x, y in zip(ref, cur))
            nidx = sum(x[1] != y[1] for x, y in zip(ref, cur))
            nbrake = sum(x[2] != y[2] for x, y in zip(ref, cur))
            eq.append(dict(repeat=r, max_abs_diff_m=dmax, chosen_index_differs_scans=int(nidx),
                           brake_differs_scans=int(nbrake)))
        variants[v] = dict(median_ms=round(float(np.median(allt)), 1),
                                  p95_ms=round(float(np.percentile(allt, 95)), 1),
                                  mean_ms=round(float(allt.mean()), 1),
                                  per_repeat_median_ms=[round(float(np.median(t)), 1) for t in times[v]],
                                  instrumented=comps[v], equivalence_vs_A=eq)
    # A against itself across repeats (MPS determinism)
    res["A_repeat_vs_repeat0_max_abs_diff_m"] = [max(float(np.abs(x[0] - y[0]).max()) for x, y in
                                                    zip(outs["A"][0], outs["A"][r])) for r in range(a.repeats)]
    a.out.mkdir(parents=True, exist_ok=True)
    day = time.strftime("%Y-%m-%d")
    (a.out / f"latency_test_{day}.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
