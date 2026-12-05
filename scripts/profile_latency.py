#!/usr/bin/env python
"""Single-worker per-component planning time of a GoalFlow closed-loop config (queue item 4).

    python scripts/profile_latency.py [--planner goalflow_l3_combined] [--episodes 12] [--out reports/lidar_demo/l3_goalflow/latency]

One process, nothing else running. Episodes: seeds 0.. alternating L0 / L2 / L4. Each component is wrapped with a
timer and an MPS synchronise (so GPU time lands on the component that queued it; the synchronise adds a little
overhead). Per replan: rasterise, circle filter + memory, perceive (encoder), goal scorer, goal selection (NMS), flow
sampling, rollout, safety filter, edge critic (incl. edge densification), other (scoring, shadow, bookkeeping).

Same-scan mode (DEVIATIONS "Mac thread setting", 2026-12-05): record every plan() input of one competition episode, then
replay the identical inputs through a config, one process per config / device / thread setting:

    python scripts/profile_latency.py --capture CALLS.pkl        # goalflow_juno seed0 B_best, 800001 w12 L4, roof, EMX
    python scripts/profile_latency.py --replay CALLS.pkl --planner goalflow_final --device mps --threads 1
"""
import argparse
import json
import sys
import time
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402
import torch  # noqa: E402

import eval_corridor as E  # noqa: E402
import gfsem.models.goalflow as G  # noqa: E402
import gfsem.planners.goalflow_planner as GP  # noqa: E402
from gfsem.sim.closed_loop import run_episode  # noqa: E402
from gfsem.sim.scene import generate_scene  # noqa: E402

T = defaultdict(float)
SYNC = [lambda: None]


def timed(name, fn):
    def w(*a, **k):
        t0 = time.perf_counter()
        r = fn(*a, **k)
        SYNC[0]()
        T[name] += time.perf_counter() - t0
        return r
    return w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", default="goalflow_l3_combined")
    ap.add_argument("--episodes", type=int, default=12)
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/l3_goalflow/latency"))
    ap.add_argument("--capture", type=Path, default=None, help="record the plan() inputs of one episode to this file")
    ap.add_argument("--replay", type=Path, default=None, help="replay recorded plan() inputs (same scans)")
    ap.add_argument("--device", default="auto", help="replay: network device (auto = mps on this Mac, cpu, split = E)")
    ap.add_argument("--threads", default="1", help="replay: torch threads (number or 'default')")
    ap.add_argument("--ckpt", type=Path, default=Path("runs/l2_juno_seed0/goalflow_B_best.pt"))
    a = ap.parse_args()
    if a.capture:
        return capture(a)
    if a.replay:
        return replay(a)
    P = E.make_planner(a.planner)
    if P.dev.type == "mps":
        SYNC[0] = torch.mps.synchronize
    m = P.model
    m.perceive, m.sample = timed("perceive", m.perceive), timed("sample", m.sample)
    m.scorer.forward = timed("scorer", m.scorer.forward)
    G.diverse_goals = timed("goal_select", G.diverse_goals)
    G.rollout = timed("rollout", G.rollout)
    G.observed_collision_exact = timed("safety_filter", G.observed_collision_exact)
    G.observed_min_distance = timed("edge_critic", G.observed_min_distance)
    GP.rasterize = timed("rasterize", GP.rasterize)
    GP._densify_edges = timed("edge_critic", GP._densify_edges)
    P._circles = timed("circles_memory", P._circles)
    run_episode(generate_scene(999), P, "L2")                    # warm-up (not counted)
    T.clear()
    total, n = 0.0, 0
    lv = ("L0", "L2", "L4")
    for i in range(a.episodes):
        P.stats = []
        run_episode(generate_scene(i), P, lv[i % 3])
        total += sum(ms for _, ms in P.stats) / 1000
        n += len(P.stats)
    comp = {k: 1000 * v / n for k, v in T.items()}
    comp["other"] = 1000 * total / n - sum(comp.values())
    res = dict(planner=a.planner, replans=n, episodes=a.episodes, device=str(P.dev), total_ms=1000 * total / n,
               components_ms=dict(sorted(comp.items(), key=lambda kv: -kv[1])))
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / f"{a.planner}.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


CAPTURE_JOB = ("goalflow_juno", 800001, "L4", "roof", "juno_bangbang", None, "sem_course_w12", "brake", "emx")
# replay configs as in eval_corridor.make_planner (goalflow_final: the frozen config with its own checkpoint)
REPLAY_CFG = {"goalflow_final": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0),
              "goalflow_juno": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0, waypoints="distance")}


def capture(a):
    import copy
    import os
    import pickle
    os.environ["GFSEM_GF_CKPT"] = str(a.ckpt.resolve())
    E._PRESET[0] = CAPTURE_JOB[6]
    P = E.make_planner("goalflow_juno")
    calls, plan = [], P.plan

    def rec(*args, **kw):
        calls.append(copy.deepcopy((args, kw)))
        return plan(*args, **kw)
    P.plan = rec
    row = E.run_one(CAPTURE_JOB)
    with open(a.capture, "wb") as f:
        pickle.dump(dict(job=CAPTURE_JOB, ckpt=str(a.ckpt), outcome=row["outcome"], calls=calls), f)
    print(f"captured {len(calls)} plan() calls ({row['outcome']}, {row['n_replans']} replans) -> {a.capture}")


def replay(a):
    import pickle
    from dataclasses import replace
    from gfsem.sim.config import LidarConfig
    from gfsem.sim.sem import sem_scene_config
    if a.threads != "default":
        torch.set_num_threads(int(a.threads))
    rec = pickle.load(open(a.replay, "rb"))
    ckpt = Path("runs/l2_full_seed0/goalflow_B_best.pt") if a.planner == "goalflow_final" else a.ckpt
    post = "cpu" if a.device == "split" else None                  # setting E: network on MPS, the rest on CPU
    P = GP.GoalFlowPlanner(ckpt=ckpt, device="auto" if post else a.device, post_device=post, **REPLAY_CFG[a.planner])
    P.rc = replace(P.rc, track_width=sem_scene_config(rec["job"][6]).track_width)
    P.lidar = LidarConfig.with_mount(rec["job"][3])
    if P.dev.type == "mps":
        SYNC[0] = torch.mps.synchronize
    m = P.model
    m.perceive, m.sample = timed("perceive", m.perceive), timed("sample", m.sample)
    m.scorer.forward = timed("scorer", m.scorer.forward)
    G.diverse_goals = timed("goal_select", G.diverse_goals)
    G.rollout = timed("rollout", G.rollout)
    G.observed_collision_exact = timed("safety_filter", G.observed_collision_exact)
    G.observed_min_distance = timed("edge_critic", G.observed_min_distance)
    GP.rasterize = timed("rasterize", GP.rasterize)
    GP._densify_edges = timed("edge_critic", GP._densify_edges)
    P._circles = timed("circles_memory", P._circles)
    calls = rec["calls"]
    P.reset()
    for args, kw in calls[:20]:                                   # warm-up (not counted)
        P.plan(*args, **kw)
    P.reset()
    T.clear()
    t0 = time.perf_counter()
    for args, kw in calls:
        P.plan(*args, **kw)
        SYNC[0]()
    total = time.perf_counter() - t0
    n = len(calls)
    comp = {k: 1000 * v / n for k, v in T.items()}
    comp["other"] = 1000 * total / n - sum(comp.values())
    res = dict(planner=a.planner, ckpt=str(ckpt), device=str(P.dev) + ("+cpu post" if post else ""), torch_threads=torch.get_num_threads(), scans=n,
               episode=list(rec["job"][:3]), total_ms=round(1000 * total / n, 1),
               components_ms={k: round(v, 1) for k, v in sorted(comp.items(), key=lambda kv: -kv[1])})
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / f"replay_{a.planner}_{a.device if post else P.dev.type}_t{a.threads}.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res))


if __name__ == "__main__":
    main()
