#!/usr/bin/env python
"""Likelihood-based path selection, offline (read-only; DEVIATIONS "SELECTION STUDY", Can 2026-12-07).

No planner change, no closed-loop run: recorded R1 / R2 / R7 episodes (simulator v1) are replayed with their exact
settings (`diagnose_goalflow_run.replay`; each replay must reproduce its row) and, at the selected plan scans, the
selection variants are computed as overrides next to the real `GoalFlow.plan` call (as in the latency test). The torch
random state is saved and restored around every override, so the replayed episode is unchanged.

    nice -n 19 .venv/bin/python scripts/selection_study.py list              # scan sets -> selection_study/scan_list.json
    nice -n 19 .venv/bin/python scripts/selection_study.py run --workers 5   # replays + variants -> work/*.pkl
    nice -n 19 .venv/bin/python scripts/selection_study.py report            # SELECTION_STUDY.md + json + sheets

Variants (same 126 samples per scan, same per-scan seed; only selection and goals differ):
  S0 current: -l1 minmax(goal distance) + l2 minmax(progress) + l4 minmax(goal score) + edge critic (reproduces the
     planner's choice; checked on every scan).
  S1 raw goal log-probability of the candidate's own goal (log_softmax(dis) + logsigmoid(dac), not normalised);
     within equal goal score, the smaller endpoint distance to the goal. No edge critic, no progress.
  S2 S1 + log of the candidate's sample density in its goal group: Gaussian kernel over executed paths, distance =
     mean point distance, bandwidth = median pairwise distance in the group, lambda = 1.
  S3 S2 + l2 minmax(progress).
  G2 S2 with distinct goals: diverse_goals without the goal_floor cut (up to 3 goals >= goal_sep apart, best first),
     42 samples per goal, drawn with the same per-scan seed.
Masks: (i) circle filter (0.12 m, the planner's circles); (ii) circle filter + observed-edge hard check (footprint
must not contain an observed edge point: margin 0 m, densified edges as the planner's). Masks before ranking; no
survivor = brake.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pickle
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

GE = Path("reports/lidar_demo/sem_course/goalflow_eval")
OUT = GE / "selection_study"
WORK = OUT / "work"
RUNS = {"R1": GE / "R1_seed0_B_best_w12", "R2": GE / "R2_seed0_B_best_w14", "R7": GE / "R7_seed0_B_w12"}
CKPT = {"R1": "runs/l2_juno_seed0/goalflow_B_best.pt", "R2": "runs/l2_juno_seed0/goalflow_B_best.pt",
        "R7": "runs/l2_juno_seed0/goalflow_B.pt"}
LEVELS = ("L0", "L1", "L2", "L3", "L4")
VARIANTS = ("S0", "S1", "S2", "S3", "G2")
MASKS = ("circle", "circle+edge")
SEED_A = 20261208


def rows_of(run):
    return {(r["noise"], int(r["seed"])): r for r in (json.loads(x) for x in open(RUNS[run] / "rows.jsonl"))}


# ------------------------------------------------------------------ scan sets
def build_list():
    R1 = rows_of("R1")
    rng = np.random.default_rng(SEED_A)
    A = []
    for lv in LEVELS:
        succ = sorted(k for k, r in R1.items() if k[0] == lv and r["outcome"] == "success" and r["feasible"])
        for i in sorted(rng.choice(len(succ), 20, replace=False)):
            k = succ[i]
            plan_idx = [j for j, (t, _) in enumerate(R1[k]["plan_times"]) if t == "plan"]
            sc = sorted(int(x) for x in rng.choice(plan_idx, 5, replace=False))
            A.append(dict(run="R1", level=k[0], seed=k[1], scans=sc))
    B = []
    for run in ("R1", "R2", "R7"):
        import csv
        for r in csv.DictReader(open(RUNS[run] / "diagnostic" / "exits_classified.csv")):
            if r["cls"] == "ii":
                tr = [t for t, _ in rows_of(run)[(r["level"], int(r["seed"]))]["plan_times"]]
                B.append(dict(run=run, level=r["level"], seed=int(r["seed"]), scans=[len(tr) - 1]))   # last plan call
    C = []
    fd = json.load(open(RUNS["R1"] / "diagnostic" / "fit_diag.json"))
    for x in fd:
        if x["group"] != "stall_real_pin":
            continue
        tr = [t for t, _ in R1[(x["level"], int(x["seed"]))]["plan_times"]]
        e = len(tr)
        while e > 0 and tr[e - 1] == "plan":                 # episode ending on plan calls: its last brake run
            e -= 1
        i = e
        while i > 0 and tr[i - 1] != "plan":
            i -= 1                                           # i = first brake of the last brake run
        before = [j for j in range(i) if tr[j] == "plan"][-10:]
        C.append(dict(run="R1", level=x["level"], seed=int(x["seed"]), scans=before, first_brake=i))
    OUT.mkdir(parents=True, exist_ok=True)
    L = dict(seed_A=SEED_A, A=A, B=B, C=C)
    (OUT / "scan_list.json").write_text(json.dumps(L, indent=1))
    print(f"A {len(A)} episodes / {sum(len(x['scans']) for x in A)} scans; B {len(B)}; C {len(C)} episodes / "
          f"{sum(len(x['scans']) for x in C)} scans")
    return L


# ------------------------------------------------------------------ geometry helpers
def veh_box():
    from gfsem.sim.config import VehicleConfig
    v = VehicleConfig.from_yaml()
    return v.body_x, v.width


def densify_poses(xy, step=0.1):
    from classify_exits import densify_poses as dp
    return dp(xy, step)


def true_clearance(path_e, pose, scene):
    from gfsem.sim.geometry import box_circle_clearance, poses_from_frame
    x_rng, w = veh_box()
    Pw = poses_from_frame(densify_poses(path_e), pose)
    if not scene.n:
        return float("inf")
    return float(box_circle_clearance(Pw, scene.centres, scene.radii, x_rng, w).min())


def crosses_true_edge(path_e, pose, scene):
    from gfsem.sim.geometry import footprint_corners, poses_from_frame
    x_rng, w = veh_box()
    Pw = poses_from_frame(densify_poses(path_e), pose)
    C = footprint_corners(Pw, x_rng, w).reshape(-1, 2)
    _, d = scene.track.frenet(C)
    return bool(np.abs(d).max() > scene.track.width / 2)


def teacher_path(scene, pose, v, steer, preset):
    """Privileged lattice teacher (as the training data) planned from the true state; tracked by pure pursuit and
    resampled at the 16 distance stations over 12 m (the training targets' definition); ego frame. None if it brakes."""
    from gfsem.data.sim_dataset import DatasetConfig, track_future
    from gfsem.planners.corridor import input_from_privileged
    from gfsem.planners.corridor_lattice import LatticeCorridorPlanner
    from gfsem.sim.config import SimConfig, ControllerConfig, LidarConfig
    from gfsem.sim.geometry import poses_from_frame, to_frame
    from gfsem.sim.lidar import privileged_view
    from gfsem.sim.sem import sem_scene_config
    from gfsem.sim.vehicle import VehicleState
    cfg = SimConfig(lidar=LidarConfig.with_mount("roof"), control=ControllerConfig(speed_mode="juno_bangbang"),
                    scene=sem_scene_config(preset))
    pl = LatticeCorridorPlanner(cfg.vehicle, cfg.scene, mode="privileged")
    inp = input_from_privileged(privileged_view(scene, pose))
    inp.pose_odom = pose
    res = pl.plan(inp, v, steer)
    if res.brake or len(res.path) < 2:
        return None
    dcfg = DatasetConfig(competition=True, waypoints="distance")
    st = VehicleState(pose[0], pose[1], pose[2], max(v, 1.0), steer)
    fut = track_future(poses_from_frame(res.path, pose)[:, :2], st, cfg, dcfg, max(float(v), 1.0))
    return to_frame(fut[:, :2], pose)


# ------------------------------------------------------------------ the variants
def study(model, bev, ego, kw, seed, ctx):
    """All variants for one scan. Returns a dict of per-variant / per-mask choices and the candidate sets."""
    import torch
    import gfsem.models.goalflow as G
    from gfsem.models.goal_scorer import select_goal
    from gfsem.models.rollout import kappa_feasible, rollout
    M, K = kw.get("M", 128), kw.get("goal_K", 3)
    sep, floor, margin = kw.get("goal_sep", 1.5), kw.get("goal_floor", 3.0), kw.get("safety_margin", 0.12)
    l1, l2 = 1.0, 0.5
    l4 = kw.get("l4", 1.0)
    roll = kw["roll"]
    circ = kw["safety_points"][0]
    dens = kw["edge_points"][0]
    edge_w = kw.get("edge_w", 0.0)
    vocab = model.scorer.vocab

    def gen(goal_floor):
        torch.manual_seed(seed)
        F_bev, F_ego, _ = model.perceive(bev, ego)
        dis, dac = model.scorer(F_bev, F_ego)
        _, score = select_goal(dis, dac, vocab, 1.0, 1.0)
        Gs, Gsc = G.diverse_goals(score, vocab, K, sep, goal_floor)
        Mk = M // K
        S_raw = torch.cat([model.sample(F_bev, F_ego, Gs[:, k], Mk, 1) for k in range(K)], 1).to("cpu")
        Gs, Gsc = Gs.to("cpu"), Gsc.to("cpu")
        v0, st0 = ego[:, 0].to("cpu"), ego[:, 1].to("cpu")
        N = S_raw.shape[1]
        S = rollout(S_raw[0], v0.repeat(N), st0.repeat(N), roll)
        goal_of = torch.arange(K).repeat_interleave(Mk)
        return dict(S_raw=S_raw[0], S=S, Gs=Gs[0], Gsc=Gsc[0], goal_of=goal_of)

    base = gen(floor)
    g2 = gen(float("inf"))

    def masks(S):
        safe = ~G.observed_collision_exact(S[None], [circ], margin=margin)[0]
        if dens is not None and len(dens):
            # "footprint contains an observed edge point" = box-to-point distance exactly 0 (a point inside the box);
            # observed_collision_exact flags dist < margin, which never fires at margin 0, so use the min distance
            edge_ok = G.observed_min_distance(S, np.asarray(dens, float), margin=0.12) > 1e-9
        else:
            edge_ok = torch.ones_like(safe)
        return dict(circle=safe.numpy(), edge_ok=edge_ok.numpy())

    def terms(d):
        S, Gs, Gsc, go = d["S"], d["Gs"], d["Gsc"], d["goal_of"]
        f_dis = (S[:, -1] - Gs[go, :2]).norm(dim=-1)
        f_pg = S[:, -1, 0]
        s0 = -l1 * G.minmax(f_dis) + l2 * G.minmax(f_pg) + l4 * G.minmax(Gsc[go])
        if edge_w > 0 and dens is not None:
            dd = G.observed_min_distance(S, dens, margin=margin)
            s0 = s0 - edge_w * ((margin - dd) / margin).clamp(0, 1)
        lp = Gsc[go].double().numpy()
        # density per goal group (sample slot k): Gaussian kernel, mean point distance, bandwidth = median pairwise
        Sn = S.double().numpy()
        logd = np.zeros(len(Sn))
        for k in range(int(go.max()) + 1):
            idx = np.flatnonzero(go.numpy() == k)
            P = Sn[idx]
            D = np.linalg.norm(P[:, None] - P[None], axis=-1).mean(-1)               # (m, m)
            iu = np.triu_indices(len(idx), 1)
            h = float(np.median(D[iu])) if len(iu[0]) else 1.0
            h = max(h, 1e-6)
            logd[idx] = np.log(np.exp(-D ** 2 / (2 * h * h)).mean(1))
        return dict(s0=s0.double().numpy(), f_dis=f_dis.double().numpy(), pg_mm=G.minmax(f_pg).double().numpy(),
                    lp=lp, logd=logd)

    tb, tg = terms(base), terms(g2)
    mb, mg = masks(base["S"]), masks(g2["S"])

    def choose(score, tiebreak, ok):
        idx = np.flatnonzero(ok)
        if not len(idx):
            return None
        if tiebreak is None:
            return int(idx[np.argmax(score[idx])])
        order = np.lexsort((tiebreak[idx], -score[idx]))       # max score, then min tie-break
        return int(idx[order[0]])

    res = {}
    for mname in MASKS:
        for v in VARIANTS:
            t, mm = (tg, mg) if v == "G2" else (tb, mb)
            ok = mm["circle"] if mname == "circle" else (mm["circle"] & mm["edge_ok"])
            if v == "S0":
                c = choose(t["s0"], None, ok)
            elif v == "S1":
                c = choose(t["lp"], t["f_dis"], ok)
            elif v in ("S2", "G2"):
                c = choose(t["lp"] + t["logd"], None, ok)
            else:
                c = choose(t["lp"] + t["logd"] + l2 * t["pg_mm"], None, ok)
            res[(v, mname)] = c
    kap_b = kappa_feasible(base["S_raw"]).numpy()
    kap_g = kappa_feasible(g2["S_raw"]).numpy()
    nd = lambda Gs: len({tuple(np.round(g[:2].numpy(), 4)) for g in Gs})
    return dict(choice=res, S=base["S"].numpy(), S_raw=base["S_raw"].numpy(), S_g2=g2["S"].numpy(),
                kappa=kap_b, kappa_g2=kap_g, mask=mb, mask_g2=mg, goals=base["Gs"].numpy(), goals_g2=g2["Gs"].numpy(),
                goal_of=base["goal_of"].numpy(), n_goals=nd(base["Gs"]), n_goals_g2=nd(g2["Gs"]))


# ------------------------------------------------------------------ one episode (worker)
def job(args):
    item, setname = args
    import torch
    import diagnose_goalflow_run as D
    import eval_corridor as E
    from gfsem.planners import goalflow_planner as GP
    run = item["run"]
    row = rows_of(run)[(item["level"], item["seed"])]
    env = [json.loads(x) for x in open(RUNS[run] / "run_env.jsonl")][-1]["env_worker"]
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    want = set(item["scans"])
    ctx: dict = {}
    recs = []
    orig = E.make_planner

    def make_logged(name):
        from typing import Any
        P: Any = orig(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            seed = P.seed * 1_000_003 + P.k
            r = mplan(*a, **k)
            if ctx["i"] in want:
                cpu = torch.get_rng_state()
                mps = torch.mps.get_rng_state() if torch.backends.mps.is_available() else None
                try:
                    st = study(P.model, a[0], a[1], dict(k, M=k.get("M", 128)), seed, ctx)
                finally:
                    torch.set_rng_state(cpu)
                    if mps is not None:
                        torch.mps.set_rng_state(mps)
                st.update(actual_best=int(r["best"][0]), actual_no_safe=bool(r["no_safe"][0]),
                          actual_S=r["samples"][0].detach().cpu().numpy())
                ctx["st"] = st
            return r

        def planner_plan(obs, scene, true_pose, state):
            ctx["st"] = None
            res = pplan(obs, scene, true_pose, state)
            i = ctx["i"]
            if i in want and ctx["st"] is not None:
                st = ctx["st"]
                st.update(scan=i, trigger=res.info.get("trigger"), true_pose=np.asarray(true_pose, float).copy(),
                          v=float(state.v), steer=float(state.steer), dens=GP._densify_edges(obs),
                          edge_pts=np.asarray(obs.edge_points, float).reshape(-1, 2).copy(),
                          points=np.asarray(obs.points, np.float32).copy(), circles=np.asarray(P.filter_points, float).copy(),
                          teacher=teacher_path(scene, np.asarray(true_pose, float), float(state.v), float(state.steer),
                                               row["scene_preset"]))
                recs.append(st)
            ctx["i"] = i + 1
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        return P

    ctx["i"] = 0
    E.make_planner = make_logged
    try:
        scene, rr, _ = D.replay(row, CKPT[run])
    finally:
        E.make_planner = orig
    same = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and rr.n_replans == int(row["n_replans"])
    out = dict(set=setname, run=run, level=item["level"], seed=item["seed"], reproduces=same, preset=row["scene_preset"],
               wanted=sorted(want), got=[r_["scan"] for r_ in recs], recs=recs, centres=scene.centres, radii=scene.radii,
               width=scene.track.width)
    WORK.mkdir(parents=True, exist_ok=True)
    pickle.dump(out, open(WORK / f"{setname}_{run}_{item['level']}_{item['seed']}.pkl", "wb"))
    print("done", setname, run, item["level"], item["seed"], "reproduces", same, f"{len(recs)}/{len(want)} scans", flush=True)
    return dict(set=setname, run=run, level=item["level"], seed=item["seed"], reproduces=same, n=len(recs))


def run_all(workers):
    import multiprocessing as mp
    L = json.load(open(OUT / "scan_list.json"))
    jobs = [(x, s) for s in ("B", "C", "A") for x in L[s]
            if not (WORK / f"{s}_{x['run']}_{x['level']}_{x['seed']}.pkl").exists()]
    print(len(jobs), "episodes to replay", flush=True)
    with mp.get_context("spawn").Pool(workers) as pool:
        res = pool.map(job, jobs, chunksize=1)
    print(Counter((r["set"], r["reproduces"]) for r in res))


# ------------------------------------------------------------------ report
ORDER = [(v, m) for m in MASKS for v in VARIANTS]
SIMPLER = {"S1": 1, "S2": 2, "S3": 3, "G2": 4, "S0": 0}


def load_work():
    out = []
    for f in sorted(WORK.glob("*.pkl")):
        out.append(pickle.load(open(f, "rb")))
    return out


def metrics_for(eps):
    import eval_corridor as E
    from gfsem.sim.sem import sem_scene_config
    M = {k: dict(diff=[], ade=[], clr=[], true_cross=0, obs_cross=0, kappa=[], brake=0, n=0, teacher_none=0)
         for k in ORDER}
    ng = []
    checks = dict(scans=0, s0_matches_planner=0, samples_max_diff=0.0)
    for ep in eps:
        E._SCFG[0] = sem_scene_config(ep["preset"])
        scene = E._scene(ep["seed"], ep["preset"])
        for st in ep["recs"]:
            checks["scans"] += 1
            checks["samples_max_diff"] = max(checks["samples_max_diff"], float(np.abs(st["S"] - st["actual_S"]).max()))
            c0 = st["choice"][("S0", "circle")]
            checks["s0_matches_planner"] += int((c0 is None and st["actual_no_safe"]) or
                                                (c0 is not None and not st["actual_no_safe"] and c0 == st["actual_best"]))
            ng.append((st["n_goals"], st["n_goals_g2"]))
            for (v, m) in ORDER:
                R = M[(v, m)]
                R["n"] += 1
                c = st["choice"][(v, m)]
                S = st["S_g2"] if v == "G2" else st["S"]
                c0m = st["choice"][("S0", m)]
                p0 = None if c0m is None else st["S"][c0m]
                if c is None:
                    R["brake"] += 1
                    R["diff"].append(p0 is not None)
                    continue
                path = S[c]
                R["diff"].append(p0 is None or float(np.abs(path - p0).max()) > 1e-6)
                if st["teacher"] is None:
                    R["teacher_none"] += 1
                else:
                    R["ade"].append(float(np.linalg.norm(path - st["teacher"], axis=-1).mean()))
                R["clr"].append(true_clearance(path, st["true_pose"], scene))
                R["true_cross"] += int(crosses_true_edge(path, st["true_pose"], scene))
                mk = st["mask_g2"] if v == "G2" else st["mask"]
                R["obs_cross"] += int(not mk["edge_ok"][c])
                R["kappa"].append(bool((st["kappa_g2"] if v == "G2" else st["kappa"])[c]))
    summ = {}
    for k, R in M.items():
        q = lambda x, p: float(np.percentile(x, p)) if len(x) else float("nan")
        summ[f"{k[0]}|{k[1]}"] = dict(n=R["n"], differs_from_S0=float(np.mean(R["diff"])) if R["diff"] else float("nan"),
                                      ade_median=q(R["ade"], 50), ade_p90=q(R["ade"], 90), n_ade=len(R["ade"]),
                                      teacher_brakes=R["teacher_none"],
                                      clr_p5=q(R["clr"], 5), clr_median=q(R["clr"], 50),
                                      true_edge_cross=R["true_cross"], obs_edge_cross=R["obs_cross"],
                                      kappa_feasible=float(np.mean(R["kappa"])) if R["kappa"] else float("nan"),
                                      brake_rate=R["brake"] / max(R["n"], 1))
    g = np.array(ng) if ng else np.zeros((0, 2))
    goals = dict(before_mean=float(g[:, 0].mean()) if len(g) else float("nan"),
                 after_mean=float(g[:, 1].mean()) if len(g) else float("nan"),
                 before_hist=dict(Counter(int(x) for x in g[:, 0])) if len(g) else {},
                 after_hist=dict(Counter(int(x) for x in g[:, 1])) if len(g) else {})
    return summ, goals, checks


def apply_rule(res):
    """DEVIATIONS "SELECTION STUDY" rule, per (variant, mask) against S0 with the same mask."""
    A, B = res["A"]["metrics"], res["B"]["metrics"]
    q = {}
    for v in VARIANTS[1:]:
        for m in MASKS:
            a, a0 = A[f"{v}|{m}"], A[f"S0|{m}"]
            b, b0 = B[f"{v}|{m}"], B[f"S0|{m}"]
            c = dict(ade=a["ade_median"] <= a0["ade_median"], clr=a["clr_p5"] >= a0["clr_p5"] - 0.02,
                     brake=a["brake_rate"] <= a0["brake_rate"] + 0.01, exits=b["true_edge_cross"] < b0["true_edge_cross"])
            q[f"{v}|{m}"] = dict(c, qualifies=all(c.values()), ade_median=a["ade_median"])
    ok = [k for k, x in q.items() if x["qualifies"]]
    sel = min(ok, key=lambda k: (round(q[k]["ade_median"], 9), SIMPLER[k.split("|")[0]], MASKS.index(k.split("|")[1]))) if ok else None
    return q, sel


def sheet(ep, st, v, m, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Circle, Polygon
    import eval_corridor as E
    from gfsem.sim.geometry import footprint_corners, from_frame
    from gfsem.sim.sem import sem_scene_config
    E._SCFG[0] = sem_scene_config(ep["preset"])
    scene = E._scene(ep["seed"], ep["preset"])
    tr = scene.track
    tp = st["true_pose"]
    s_ = np.linspace(0, float(scene.s_goal) + 10.0, 1500)
    edges = [tr.point(s_, np.full_like(s_, tr.width / 2)), tr.point(s_, np.full_like(s_, -tr.width / 2))]
    fig, axs = plt.subplots(1, 2, figsize=(13, 6.5))
    x_rng, w = veh_box()
    for ax, (vv, mm, title) in zip(axs, (("S0", m, "S0 (current)"), (v, m, f"{v} (selected)"))):
        S = st["S_g2"] if vv == "G2" else st["S"]
        mk = st["mask_g2"] if vv == "G2" else st["mask"]
        ok = mk["circle"] & (mk["edge_ok"] if mm == "circle+edge" else True)
        c = st["choice"][(vv, mm)]
        cen = from_frame(np.array([[6.0, 0.0]]), tp)[0]
        ax.set_xlim(cen[0] - 8, cen[0] + 8)
        ax.set_ylim(cen[1] - 8, cen[1] + 8)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=6)
        for e in edges:
            ax.plot(e[:, 0], e[:, 1], color="0.6", lw=0.8)
        if len(st["edge_pts"]):
            Ew = from_frame(st["edge_pts"], tp)
            ax.plot(Ew[:, 0], Ew[:, 1], ".", color="0.45", ms=1.5)
        for cc, r in zip(ep["centres"], ep["radii"]):
            ax.add_patch(Circle(cc, r, fill=False, ec="k", lw=1.0))
        if len(st["points"]):
            Pw = from_frame(st["points"], tp)
            ax.plot(Pw[:, 0], Pw[:, 1], ".", color="tab:red", ms=1.4)
        for cx, cy, r in st["circles"]:
            cw = from_frame(np.array([[cx, cy]]), tp)[0]
            ax.add_patch(Circle(cw, r, fill=False, ec="tab:purple", lw=0.9, ls="--"))
        Sw = [from_frame(p, tp) for p in S]
        ax.add_collection(LineCollection([q for q, o in zip(Sw, ok) if not o], colors="0.75", lw=0.4, alpha=0.6))
        ax.add_collection(LineCollection([q for q, o in zip(Sw, ok) if o], colors="tab:green", lw=0.5, alpha=0.7))
        if st["teacher"] is not None:
            T = from_frame(st["teacher"], tp)
            ax.plot(T[:, 0], T[:, 1], "--", color="tab:orange", lw=1.6, label="teacher")
        if c is not None:
            ch = from_frame(S[c], tp)
            ax.plot(ch[:, 0], ch[:, 1], color="tab:blue", lw=2.4, label="chosen")
        fc = footprint_corners(tp[None], x_rng, w)[0]
        ax.add_patch(Polygon(fc, closed=True, fill=False, ec="tab:blue", lw=1.0))
        cross = "brake" if c is None else ("crosses true edge" if crosses_true_edge(S[c], tp, scene) else "inside true edges")
        ax.set_title(f"{ep['run']} {ep['level']} {ep['seed']} scan {st['scan']}  {title}, mask {mm}: {cross}", fontsize=7.5)
        ax.legend(fontsize=6, loc="lower left")
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def report():
    eps = load_work()
    res = {}
    for sname in ("A", "B", "C"):
        E_ = [e for e in eps if e["set"] == sname]
        summ, goals, checks = metrics_for([e for e in E_ if e["reproduces"]])
        res[sname] = dict(episodes=len(E_), reproduce=sum(e["reproduces"] for e in E_),
                          scans=sum(len(e["recs"]) for e in E_ if e["reproduces"]),
                          scans_wanted=sum(len(e["wanted"]) for e in E_), metrics=summ, goals_G2=goals, checks=checks)
    q, sel = apply_rule(res)
    res["rule"] = dict(per_variant=q, selected=sel)
    (GE / "SELECTION_STUDY.json").write_text(json.dumps(res, indent=1, default=float))
    # contact sheets: 3 set-B scans where S0 and the selected (or, if none qualifies, the lowest set-A ADE) variant differ
    pick = sel or min((k for k in q), key=lambda k: q[k]["ade_median"])
    v, m = pick.split("|")
    shown = []
    for ep in sorted((e for e in eps if e["set"] == "B" and e["reproduces"]), key=lambda e: (e["run"], e["level"], e["seed"])):
        for st in ep["recs"]:
            a, b = st["choice"][("S0", m)], st["choice"][(v, m)]
            Sv = st["S_g2"] if v == "G2" else st["S"]
            differ = (a is None) != (b is None) or (a is not None and float(np.abs(Sv[b] - st["S"][a]).max()) > 1e-6)
            if differ and len(shown) < 3:
                fn = OUT / f"sheet_{ep['run']}_{ep['level']}_{ep['seed']}.png"
                sheet(ep, st, v, m, fn)
                shown.append(fn.name)
    L = ["# Selection study: likelihood-based path selection (offline, read-only; 2026-12-07)", "",
         "DEVIATIONS \"SELECTION STUDY\" (rule and set-A list fixed before running). Script: `scripts/selection_study.py`; "
         "numbers: `SELECTION_STUDY.json`. **All scans are recorded simulator-v1 scans** (R1 / R2 / R7: additive odometry, map "
         "through odometry), replayed with each run's exact settings; every override restores the random state, and each "
         "replay must reproduce its row. Nothing in the planner or in goalflow_juno changed.", ""]
    for sname, title in (("A", "Set A: normal driving (R1 successes, 500 plan scans)"),
                         ("B", "Set B: exit decision scans (the 32 class (ii) exits of R1 + R2 + R7)"),
                         ("C", "Set C: pre-stall scans (65 real-pin stalls, last 10 plan scans before the stall's first brake)")):
        r = res[sname]
        ch = r["checks"]
        L += [f"## {title}", "", f"Episodes {r['episodes']} (replays reproducing their row: {r['reproduce']}); scans "
              f"{r['scans']} of {r['scans_wanted']}. Check: S0 (circle mask) = the planner's choice on "
              f"{ch['s0_matches_planner']} of {ch['scans']} scans; samples equal to the planner's (max abs diff "
              f"{ch['samples_max_diff']:.2g} m).", "",
              "| variant | mask | differs from S0 | ADE to teacher p50 / p90 (m) | true-pin clearance p5 / p50 (m) | "
              "crosses true edge | crosses observed edge | raw kappa-feasible | brake rate |",
              "|---|---|---|---|---|---|---|---|---|"]
        for (v_, m_) in ORDER:
            x = r["metrics"][f"{v_}|{m_}"]
            L.append(f"| {v_} | {m_} | {100 * x['differs_from_S0']:.1f}% | {x['ade_median']:.3f} / {x['ade_p90']:.3f} | "
                     f"{x['clr_p5']:.3f} / {x['clr_median']:.3f} | {x['true_edge_cross']} | {x['obs_edge_cross']} | "
                     f"{100 * x['kappa_feasible']:.1f}% | {100 * x['brake_rate']:.1f}% |")
        gg = r["goals_G2"]
        L += ["", f"G2 distinct goals per scan: before (S0's goals) mean {gg['before_mean']:.2f} {gg['before_hist']}, "
              f"after mean {gg['after_mean']:.2f} {gg['after_hist']}. Teacher braked (no ADE) on "
              f"{r['metrics']['S0|circle']['teacher_brakes']} scans.", ""]
    L += ["## Pre-registered rule", "", "| variant | mask | A: ADE p50 <= S0 | A: clearance p5 >= S0 - 0.02 | "
          "A: brake +<= 1 pt | B: fewer true-edge crossings | qualifies |", "|---|---|---|---|---|---|---|"]
    for k, x in q.items():
        v_, m_ = k.split("|")
        yn = lambda b: "yes" if b else "no"
        L.append(f"| {v_} | {m_} | {yn(x['ade'])} | {yn(x['clr'])} | {yn(x['brake'])} | {yn(x['exits'])} | **{yn(x['qualifies'])}** |")
    L += ["", f"**Selected for a closed-loop pilot: {sel.replace('|', ', mask ') if sel else 'none'}**"
          + ("" if sel else f" (contact sheets show the lowest set-A ADE variant instead: {pick.replace('|', ', mask ')})."), ""]
    L += ["Contact sheets (set B, S0 left, the variant right; grey = rejected by the mask, green = passing, blue = chosen, "
          "orange dashed = teacher, black = true pins, purple dashed = filter circles, red = LiDAR hits, grey dots = "
          "observed edge): " + ", ".join(f"`selection_study/{x}`" for x in shown), ""]
    (GE / "SELECTION_STUDY.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("list", "run", "report"))
    ap.add_argument("--workers", type=int, default=5)
    a = ap.parse_args()
    if a.cmd == "list":
        build_list()
    elif a.cmd == "run":
        run_all(a.workers)
    else:
        report()
