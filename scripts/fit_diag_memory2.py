#!/usr/bin/env python
"""Slot 1 memory-design counterfactuals (read-only; DEVIATIONS "Slot 1 memory design: selection rule", 2026-12-06).

    OMP_NUM_THREADS=1 .venv/bin/python scripts/fit_diag_memory2.py open     # 65 stalls + 30 successes, open loop
    OMP_NUM_THREADS=1 .venv/bin/python scripts/fit_diag_memory2.py closed   # (m) and (m2) closed-loop replays

Open loop (same harness as fit_diag_memory.py): each episode replayed with R1's settings (must reproduce its row); shadow
memories are fed the same scans. Shadow = running-mean memory (gate 0.6 m, near field <= 4 m from the sensor, dropped behind
the rear bumper, used within 4 m), parameterised by
  frame    odom (believed pose, as R1) or true (drift-free: true pose for the memory transform)
  radius   max (R1: largest radius seen) / intrack (0.225 m inside the track, true track geometry; else max) /
           label (class = majority of the sightings' camera labels, ties -> pin; radius 0.225 pin, 0.25 cone)
  min_rng  sightings whose fitted centre is closer than this to the sensor do not update memory (no association, no new
           circle)
Variants: base (odom, max, 0) must equal R1's filter circles; k (odom, intrack, 0); l (odom, intrack, 1.7);
o (odom, label, 1.7); m (true, max, 0); n (true, intrack, 1.7); n2 (true, label, 1.7).
Final scan of each stall: filter = this scan's circles + the variant's memory; the network call re-run with the same RNG
state (samples checked identical) -> chosen candidate. Columns: safe candidate exists; chosen within 0.12 m of a TRUE pin;
any safe candidate within 0.12 m of a TRUE pin.
Safety set: plan() scans (stall and success episodes) where a memory circle that is not visible ((a2) rule, pin height:
GoalFlowPlanner._visible) is binding: some candidate is rejected only by non-visible memory circles and its pre-filter
score is above the best safe candidate's (or R1 braked); plus the 6 final scans where the no-memory row's chosen candidate
came within 0.12 m of a true pin. On each such scan every variant: any safe candidate within 0.12 m of a true pin, and
(re-run with the same RNG, then the RNG state restored so the episode still reproduces) chosen within 0.12 m.
Closed loop: (m) the 65 stall episodes with the planner's memory transform on the true pose (obs.pose_odom replaced by the
true pose for the planner only; the controller still follows the belief); (m2) the L3 / L4 stalls with L1 drift
(0.005 m, 0.05 deg per 0.30 m; = the EMX preset's drift), other noise unchanged. Outcome per episode.
Output: R1_seed0_B_best_w12/diagnostic/fit_diag_memory2_{open,closed}.json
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

R1 = Path("reports/lidar_demo/sem_course/goalflow_eval/R1_seed0_B_best_w12")
PIN_R, CONE_R = 0.225, 0.25
BOLLARD, CONE = 1, 2
VARIANTS = {"base": ("odom", "max", 0.0), "k": ("odom", "intrack", 0.0), "l": ("odom", "intrack", 1.7),
            "o": ("odom", "label", 1.7), "m": ("true", "max", 0.0), "n": ("true", "intrack", 1.7),
            "n2": ("true", "label", 1.7)}


class Shadow:
    def __init__(self, frame, radius, min_rng, rear_x, track, hw):
        self.frame, self.radius, self.min_rng, self.rear_x, self.track, self.hw = frame, radius, min_rng, rear_x, track, hw
        self.circ = []                                   # [x, y, rmax, n, n_pin, n_cone]

    def update(self, obs, true_pose, C, R, K):
        from gfsem.sim.geometry import from_frame, to_frame
        pose = np.asarray(obs.pose_odom if self.frame == "odom" else true_pose, float)
        sx, sy = obs.sensor_xy
        if len(C):
            W = from_frame(C, pose)
            for (x, y), c, r, kk in zip(W, C, R, K):
                dsen = math.hypot(c[0] - sx, c[1] - sy)
                if dsen > 4.0 or dsen < self.min_rng:
                    continue
                best, bd = None, 0.6
                for m in self.circ:
                    d = math.hypot(m[0] - x, m[1] - y)
                    if d < bd:
                        best, bd = m, d
                if best is None:
                    self.circ.append([x, y, float(r), 1, int(kk == BOLLARD), int(kk == CONE)])
                else:
                    n = best[3]
                    best[0], best[1] = (best[0] * n + x) / (n + 1), (best[1] * n + y) / (n + 1)
                    best[2] = max(best[2], float(r))
                    best[3] = n + 1
                    best[4] += int(kk == BOLLARD)
                    best[5] += int(kk == CONE)
        if not self.circ:
            return np.zeros((0, 3)), []
        A = np.array([c[:3] for c in self.circ], float)
        loc = to_frame(A[:, :2], pose)
        keep = loc[:, 0] >= self.rear_x
        self.circ = [c for c, k_ in zip(self.circ, keep) if k_]
        use = keep & (np.hypot(loc[:, 0], loc[:, 1]) <= 4.0)
        M = np.c_[loc[use], A[use, 2]]
        sel = [e for e, u in zip(self.circ, use[keep]) if u]        # self.circ is already filtered by keep
        if self.radius == "intrack" and len(M):
            _, d = self.track.frenet(from_frame(M[:, :2], np.asarray(true_pose, float)))
            M[np.abs(d) <= self.hw, 2] = PIN_R
        elif self.radius == "label" and len(M):
            M[:, 2] = [PIN_R if e[4] >= e[5] else CONE_R for e in sel]
        return M, [(e[3], e[4], e[5]) for e in sel]


def job(args):
    row, group, ckpt, env, six = args
    from typing import Any
    import torch
    import diagnose_goalflow_run as D
    import eval_corridor as E
    import gfsem.models.goalflow as G
    from gfsem.planners import corridor as CO
    from gfsem.sim.geometry import to_frame
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    last: dict = {}
    sh: dict = {}
    safety: list = []
    orig = E.make_planner
    scene_box: dict = {}

    def rng_state():
        st = dict(cpu=torch.get_rng_state())
        if torch.backends.mps.is_available():
            st["mps"] = torch.mps.get_rng_state()
        return st

    def set_rng(st):
        torch.set_rng_state(st["cpu"])
        if "mps" in st:
            torch.mps.set_rng_state(st["mps"])

    def red_checks(S, St, T, FF, a, k, st_pre, st_post, mplan_fn, cache=None):
        s = ~G.observed_collision_exact(St, [np.asarray(FF, float).reshape(-1, 3)], margin=0.12)[0].numpy()
        th = G.observed_collision_exact(St, [T], margin=0.12)[0].numpy()
        out = dict(n_safe=int(s.sum()), any_safe_red=int((s & th).sum()), chosen_red=None, samples_same=None)
        key = s.tobytes()
        if s.any() and cache is not None and key in cache:       # same safe set -> same network output (same RNG)
            out["samples_same"], out["chosen_red"] = cache[key]
        elif s.any():
            set_rng(st_pre)
            k2 = dict(k)
            k2["safety_points"] = [np.asarray(FF, float)]
            with torch.no_grad():
                r = mplan_fn(*a, **k2)
            set_rng(st_post)
            out["samples_same"] = bool(np.array_equal(r["samples"][0].detach().cpu().numpy(), S))
            if not bool(r["no_safe"][0]):
                tm = r["traj_main"].detach().cpu().float()[:, None]
                out["chosen_red"] = bool(G.observed_collision_exact(tm, [T], margin=0.12)[0, 0])
            if cache is not None:
                cache[key] = (out["samples_same"], out["chosen_red"])
        return out

    def safety_scan(P, obs, true_pose, cur, mem, F):
        r = last["r"]
        S = r["samples"][0].detach().cpu().numpy()
        St = r["samples"][:1].detach().cpu().float()
        scene = scene_box["scene"]
        T = np.c_[to_frame(scene.centres, np.asarray(true_pose, float)), scene.radii]
        Mb = mem["base"][0]
        vis = np.array([P._visible(obs, m[:2], PIN_R) for m in Mb], bool) if len(Mb) else np.zeros(0, bool)
        def safe(FF):
            return ~G.observed_collision_exact(St, [np.asarray(FF, float).reshape(-1, 3)], margin=0.12)[0].numpy()
        sa = safe(F)
        wo = safe(np.concatenate([cur, Mb[vis]]) if len(Mb) else cur)
        cand = wo & ~sa
        if not cand.any():
            return
        sc = r["scores_raw"][0].detach().cpu().numpy()
        if sa.any() and sc[cand].max() <= sc[sa].max():
            return
        a, k, st_pre, st_post = last["call"]
        res, cache = {}, {}
        for v in VARIANTS:
            Mv = mem[v][0]
            FF = np.concatenate([cur, Mv]) if len(Mv) else cur
            res[v] = red_checks(S, St, T, FF, a, k, st_pre, st_post, mplans["f"], cache)
        res["no_memory"] = red_checks(S, St, T, cur, a, k, st_pre, st_post, mplans["f"], cache)
        safety.append(dict(k=P.k - 1, r1_brake=bool(r["no_safe"][0]), n_blind_mem=int((~vis).sum()), res=res))

    mplans: dict = {}

    def wrap(name):
        P0: Any = orig(name)
        mplans["f"] = P0.model.plan                    # the unwrapped network call (re-runs)
        return make_logged_from(P0)

    def make_logged_from(P):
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
                for v, (fr, rad, mr) in VARIANTS.items():
                    sh[v] = Shadow(fr, rad, mr, P.rear_x, tr, tr.width / 2)
                scene_box["scene"] = scene
            last.pop("r", None)
            res = pplan(obs, scene, true_pose, state)
            C, R, K = CO.cluster_obstacles(obs, P._ccfg, P._scfg)
            C = np.asarray(C, float).reshape(-1, 2)
            R, K = np.asarray(R, float), np.asarray(K)
            mem = {v: sh[v].update(obs, true_pose, C, R, K) for v in VARIANTS}
            cur = np.c_[C, R] if len(C) else np.zeros((0, 3))
            F = np.asarray(P.filter_points, float).copy()
            last.update(true_pose=np.asarray(true_pose, float).copy(), cur=cur, mem=mem, filt=F, obs=obs)
            if "r" in last:
                safety_scan(P, obs, true_pose, cur, mem, F)
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        return P

    E.make_planner = wrap
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig
    out: dict = dict(group=group, level=row["noise"], seed=int(row["seed"]))
    out["reproduces"] = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and \
        rr.n_replans == int(row["n_replans"])
    out["safety"] = safety
    if group != "stall" or not out["reproduces"]:
        return out
    cur, F, mem, pose = last["cur"], last["filt"], last["mem"], last["true_pose"]
    Mb = mem["base"][0]
    base = np.concatenate([cur, Mb]) if len(Mb) else cur
    out["base_equals_R1_filter"] = bool(base.shape == F.shape and np.allclose(base, F, atol=1e-9))
    r = last["r"]
    S = r["samples"][0].detach().cpu().numpy()
    St = r["samples"][:1].detach().cpu().float()
    T = np.c_[to_frame(scene.centres, pose), scene.radii]
    a, k, st_pre, st_post = last["call"]
    out["final"] = {v: red_checks(S, St, T, np.concatenate([cur, mem[v][0]]) if len(mem[v][0]) else cur,
                                  a, k, st_pre, st_post, mplans["f"]) for v in VARIANTS}
    # blocking memory circles (base) at the final scan: sightings and cone labels
    pins = T[:, :2]
    blk = []
    for m, (n, npin, ncone) in zip(Mb, mem["base"][1]):
        s1 = ~G.observed_collision_exact(St, [m[None]], margin=0.12)[0].numpy()
        if (~s1).any() and np.hypot(pins[:, 0] - m[0], pins[:, 1] - m[1]).min() <= 1.0:
            blk.append(dict(n=int(n), pin=int(npin), cone=int(ncone), r=float(m[2])))
    out["blocking"] = blk
    out["six"] = (row["noise"], int(row["seed"])) in six
    return out


def open_main():
    import multiprocessing as mp
    S = list(csv.DictReader(open(R1 / "diagnostic" / "stalls.csv")))
    fa = [r for r in S if r["held_path_true_clearance"] not in ("", "None") and float(r["held_path_true_clearance"]) >= 0.12
          and float(r["circle_offset"]) <= 1.0]
    rows = {(r["noise"], str(r["seed"])): r for r in map(json.loads, open(R1 / "rows.jsonl"))}
    J = json.load(open(R1 / "diagnostic" / "fit_diag_memory.json"))
    six = {(e["level"], e["seed"]) for e in J["episodes"] if e["res"]["cur_only"]["chosen_red"]}
    su = sorted((r["noise"], str(r["seed"])) for r in rows.values() if r["feasible"] and r["outcome"] == "success")
    rng = np.random.default_rng(20261207)
    jobs = [(rows[(r["level"], str(r["seed"]))], "stall") for r in fa]
    jobs += [(rows[su[i]], "success") for i in sorted(rng.choice(len(su), 30, replace=False))]
    env = [json.loads(x) for x in open(R1 / "run_env.jsonl")][-1]["env_worker"]
    ck = Path("runs/l2_juno_seed0/goalflow_B_best.pt")
    print("six:", sorted(six), flush=True)
    with mp.get_context("spawn").Pool(6) as pool:
        res = pool.map(job, [(r, g, ck, env, six) for r, g in jobs], chunksize=1)
    (R1 / "diagnostic" / "fit_diag_memory2_open.json").write_text(json.dumps(dict(six=sorted(six), episodes=res)))
    print("episodes", len(res), "reproduced", sum(e["reproduces"] for e in res),
          "base==R1", sum(e.get("base_equals_R1_filter", False) for e in res if e["group"] == "stall"))


# ---------------------------------------------------------------- closed loop

def cl_job(args):
    row, mode, ckpt, env = args
    from dataclasses import replace
    from typing import Any
    import torch
    import eval_corridor as E
    from gfsem.sim.config import ControllerConfig, LidarConfig, NOISE_LEVELS, SceneConfig, SimConfig
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    os.environ["GFSEM_GF_CKPT"] = str(Path(ckpt).resolve())
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    preset, lvl, seed = row["scene_preset"], row["noise"], int(row["seed"])
    E._PRESET[0] = preset
    noise = replace(NOISE_LEVELS[lvl], h_step_deg=0.08)
    if mode == "m2":
        noise = replace(noise, drift_xy=NOISE_LEVELS["L1"].drift_xy, drift_yaw_deg=NOISE_LEVELS["L1"].drift_yaw_deg)
    scene = E._scene(seed, preset)
    E._SCFG[0] = sem_scene_config(preset)
    E._GF = None
    P: Any = E.make_planner("goalflow_juno")
    P.rc = replace(P.rc, track_width=E._SCFG[0].track_width)
    P.lidar = LidarConfig.with_mount(row["mount"])
    if mode in ("m", "r1"):
        pplan = P.plan

        def plan(obs, scene_, true_pose, state):
            if mode == "m":
                obs = replace(obs, pose_odom=np.asarray(true_pose, obs.pose_odom.dtype))
            return pplan(obs, scene_, true_pose, state)
        P.plan = plan
    simcfg = SimConfig(lidar=LidarConfig.with_mount(row["mount"]), control=ControllerConfig(speed_mode="juno_bangbang"),
                       scene=SceneConfig.from_yaml())
    r, _ = run_episode_sem(scene, P, noise, simcfg, SemConfig(slow_mode=row["slow_mode"]))
    return dict(level=lvl, seed=seed, mode=mode, outcome=r.outcome, time=r.time,
                r1_outcome=row["outcome"])


def closed_main():
    import multiprocessing as mp
    S = list(csv.DictReader(open(R1 / "diagnostic" / "stalls.csv")))
    fa = [r for r in S if r["held_path_true_clearance"] not in ("", "None") and float(r["held_path_true_clearance"]) >= 0.12
          and float(r["circle_offset"]) <= 1.0]
    rows = {(r["noise"], str(r["seed"])): r for r in map(json.loads, open(R1 / "rows.jsonl"))}
    env = [json.loads(x) for x in open(R1 / "run_env.jsonl")][-1]["env_worker"]
    ck = Path("runs/l2_juno_seed0/goalflow_B_best.pt")
    jobs = [(rows[(r["level"], str(r["seed"]))], "m", ck, env) for r in fa]
    jobs += [(rows[(r["level"], str(r["seed"]))], "m2", ck, env) for r in fa if r["level"] in ("L3", "L4")]
    jobs += [(rows[(r["level"], str(r["seed"]))], "r1", ck, env) for r in fa[:3]]      # harness check: reproduces R1
    with mp.get_context("spawn").Pool(6) as pool:
        res = pool.map(cl_job, jobs, chunksize=1)
    (R1 / "diagnostic" / "fit_diag_memory2_closed.json").write_text(json.dumps(res))
    chk = [r for r in res if r["mode"] == "r1"]
    print("harness check (r1 mode reproduces outcome):", [(r["outcome"], r["r1_outcome"]) for r in chk])


if __name__ == "__main__":
    {"open": open_main, "closed": closed_main}[sys.argv[1]]()
