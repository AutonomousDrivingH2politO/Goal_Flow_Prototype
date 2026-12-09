#!/usr/bin/env python
"""Goal-vs-teacher diagnostic for class-(ii) track exits (read-only; logging only, nothing decides differently).

    OMP_NUM_THREADS=1 .venv/bin/python scripts/goal_vs_teacher.py [--runs R1,R2,R7] [--min-teacher-clear 0.5]

For every class-(ii) exit of the given runs (`<run>/diagnostic/exits_classified.csv`): the GoalFlow episode is replayed
with the run's settings (must reproduce the row), the decision scan (last `plan` call) is recorded, and the privileged
teacher (eval_corridor `teacher`) drives the same scene with the same settings. Kept: exits where the teacher's minimum
footprint clearance to the TRUE right edge over the exit's stretch (stop line to +20 m if the exit lies there, else
s_exit +- 5 m; as check_vocab_teacher.py) is >= --min-teacher-clear.

At the decision scan:
- teacher endpoint: the teacher's driven trajectory from its pose at the GoalFlow car's Frenet s, resampled to 12 m of
  arc (`resample_arc`, as the distance targets), endpoint (x, y, theta) in GoalFlow's ego frame of that scan; also the
  teacher's lateral offset from the car at that s;
- distances (goal metric x, y, 2 theta, and xy) from the teacher endpoint to the chosen goal (the goal of the chosen
  candidate) and to the top-3 vocabulary goals by the scorer's score; the vocabulary goal nearest the teacher endpoint,
  its score and rank;
- the arc length along the RAW chosen path (and along the rolled-out one) where Juno's footprint first touches the
  observed (densified) edge (signed box-to-point distance <= 0), poses every 0.1 m.
Output: reports/lidar_demo/sem_course/goalflow_eval/diagnostic_pre_r7/goal_vs_teacher.{csv,md}.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402

import classify_exits as CE  # noqa: E402
import diagnose_goalflow_run as D  # noqa: E402

OUT = Path("reports/lidar_demo/sem_course/goalflow_eval/diagnostic_pre_r7")


def teacher_run(row):
    from dataclasses import replace
    from typing import Any
    import eval_corridor
    from gfsem.sim.config import ControllerConfig, LidarConfig, NOISE_LEVELS, SceneConfig, SimConfig
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    E: Any = eval_corridor
    preset, lvl, seed = row["scene_preset"], row["noise"], int(row["seed"])
    E._PRESET[0] = preset
    E._SCFG[0] = sem_scene_config(preset)
    noise = replace(NOISE_LEVELS[lvl], h_step_deg=0.08) if row["beams"] == "emx" else lvl
    scene = E._scene(seed, preset)
    simcfg = SimConfig(lidar=LidarConfig.with_mount(row["mount"]), control=ControllerConfig(speed_mode="juno_bangbang"),
                       scene=SceneConfig.from_yaml())
    r, _ = run_episode_sem(scene, E.make_planner("teacher"), noise, simcfg, SemConfig(slow_mode=row["slow_mode"]), record=True)
    return scene, r


def first_touch(path_xy, dens, x_rng, h, step=0.1):
    """Arc length (m from the car) of the first pose along the path whose box touches an observed edge point."""
    P = CE.densify_poses(path_xy, step)
    if len(dens) == 0:
        return None
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P[:, :2], axis=0).T))])
    for k in range(len(P)):
        if CE.box_point_signed(P[k:k + 1], dens, x_rng, h) <= 0:
            return round(float(arc[k]), 2)
    return None


def job(args):
    row, ckpt, env, run = args
    from gfsem.data.sim_dataset import resample_arc
    from gfsem.models.goal_scorer import goal_metric
    from gfsem.sim.config import VehicleConfig
    from gfsem.sim.geometry import footprint_corners, to_frame, wrap
    import eval_corridor as E
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    import torch
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    veh = VehicleConfig.from_yaml()
    x_rng, h = veh.body_x, veh.width / 2
    calls: deque = deque(maxlen=4)
    vocab = [None]
    orig = E.make_planner

    def make_logged(name):
        from typing import Any
        P: Any = orig(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            r = mplan(*a, **k)
            calls.append(dict(model=dict(
                best=int(r["best"][0]), goals=r["goals"][0].detach().cpu().numpy().astype(float),
                goal_of=r["goal_of"][0].detach().cpu().numpy(),
                goal_score=r["goal_score"][0].detach().cpu().numpy().astype(float),
                S=r["samples"][0].detach().cpu().numpy().astype(float),
                S_raw=r["samples_raw"][0].detach().cpu().numpy().astype(float))))
            return r

        def planner_plan(obs, scene, true_pose, state):
            res = pplan(obs, scene, true_pose, state)
            c = calls[-1] if calls and "trigger" not in calls[-1] else {}
            if not c:
                calls.append(c)
            c.update(trigger=res.info.get("trigger"), true_pose=np.asarray(true_pose, float).copy(),
                     dens=__import__("gfsem.planners.goalflow_planner", fromlist=["x"])._densify_edges(obs))
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        vocab[0] = P.model.scorer.vocab.detach().cpu().numpy().astype(float)
        return P

    E.make_planner = make_logged
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig
    out = dict(run=run, level=row["noise"], seed=int(row["seed"]))
    same = rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and rr.n_replans == int(row["n_replans"])
    out["replay_reproduces_row"] = same
    last = calls[-1] if calls else {}
    if not same or last.get("trigger") != "plan" or "model" not in last:
        out["note"] = "not reproduced or no plan decision scan"
        return out
    m, pose = last["model"], last["true_pose"]
    geo, _ = D.exit_geometry(scene, rr)
    tr, hw = scene.track, scene.track.width / 2
    s_stop, s_exit = float(scene.s_stop), float(geo["s_exit"])
    sc, tr_r = teacher_run(row)
    X = np.asarray(tr_r.trajectory[:, :3], float)
    s_t, d_t = tr.frenet(X[:, :2])
    lo, hi = (s_stop, s_stop + 20) if 0 <= s_exit - s_stop <= 20 else (s_exit - 5, s_exit + 5)
    sel = (s_t >= lo) & (s_t <= hi)
    if not sel.any():
        out["note"] = "teacher not in stretch"
        return out
    _, dc = tr.frenet(footprint_corners(X[sel], x_rng, veh.width).reshape(-1, 2))
    out["teacher_min_right_clearance_m"] = round(float((hw + dc).min()), 3)
    # teacher endpoint at the decision scan
    s_car, d_car = tr.frenet(pose[None, :2])
    k0 = int(np.abs(s_t - s_car[0]).argmin())
    tp = resample_arc(X[k0:], X[k0, :2], 16, 12.0)
    te = np.concatenate([to_frame(tp[-1:, :2], pose)[0], [wrap(tp[-1, 2] - pose[2])]])
    out["teacher_lateral_offset_at_s_m"] = round(float(d_t[k0] - d_car[0]), 3)      # + = teacher left of the car
    out["teacher_end_ego"] = [round(float(v), 2) for v in te]
    V = vocab[0]
    gs = m["goal_score"]
    order = np.argsort(-gs)
    chosen = m["goals"][int(m["goal_of"][m["best"]])]
    dm = lambda a, b: float(np.sqrt(((goal_metric(a) - goal_metric(b)) ** 2).sum(-1)))   # noqa: E731
    dxy = lambda a, b: float(np.hypot(*(np.asarray(a)[:2] - np.asarray(b)[:2])))         # noqa: E731
    out["chosen_goal_ego"] = [round(float(v), 2) for v in chosen]
    out["teacher_to_chosen_goal_metric_m"] = round(dm(te, chosen), 2)
    out["teacher_to_chosen_goal_xy_m"] = round(dxy(te, chosen), 2)
    for r_, i in enumerate(order[:3]):
        out[f"top{r_ + 1}_score"] = round(float(gs[i]), 3)
        out[f"top{r_ + 1}_goal_ego"] = [round(float(v), 2) for v in V[i]]
        out[f"teacher_to_top{r_ + 1}_xy_m"] = round(dxy(te, V[i]), 2)
        out[f"teacher_to_top{r_ + 1}_metric_m"] = round(dm(te, V[i]), 2)
    dn = np.sqrt(((goal_metric(V) - goal_metric(te)) ** 2).sum(-1))
    nn = int(dn.argmin())
    out["teacher_nearest_vocab_metric_m"] = round(float(dn[nn]), 3)
    out["teacher_nearest_vocab_score"] = round(float(gs[nn]), 3)
    out["teacher_nearest_vocab_rank"] = int(np.where(order == nn)[0][0]) + 1
    out["score_gap_top1_minus_teacher_goal"] = round(float(gs[order[0]] - gs[nn]), 3)
    out["near_any_top3_within_1m_xy"] = any(out[f"teacher_to_top{r_ + 1}_xy_m"] <= 1.0 for r_ in range(3))
    out["raw_first_touch_arc_m"] = first_touch(m["S_raw"][m["best"]], last["dens"], x_rng, h)
    out["rolled_first_touch_arc_m"] = first_touch(m["S"][m["best"]], last["dens"], x_rng, h)
    print("done", run, row["noise"], row["seed"], flush=True)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default="R1,R2,R7")
    ap.add_argument("--min-teacher-clear", type=float, default=0.5)
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    jobs = []
    for run in a.runs.split(","):
        rd = next(D.ROOT.glob(f"{run}_*"))
        rows = {(r["noise"], str(r["seed"])): r for r in map(json.loads, open(rd / "rows.jsonl")) if r["outcome"] == "exit"}
        env = [json.loads(x) for x in open(rd / "run_env.jsonl")][-1]["env_worker"]
        seed = rd.name.split("_")[1].replace("seed", "")
        ck = Path(f"runs/l2_juno_seed{seed}") / ("goalflow_B_best.pt" if "_B_best_" in rd.name else "goalflow_B.pt")
        for c in csv.DictReader(open(rd / "diagnostic" / "exits_classified.csv")):
            if c["cls"] == "ii":
                jobs.append((rows[(c["level"], str(c["seed"]))], ck, env, run))
    import multiprocessing as mp
    with mp.get_context("spawn").Pool(min(a.workers, len(jobs))) as pool:
        res = pool.map(job, jobs, chunksize=1)
    OUT.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in res for k in r))
    with open(OUT / "goal_vs_teacher.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(res)
    keep = [r for r in res if isinstance(r.get("teacher_min_right_clearance_m"), float)
            and r["teacher_min_right_clearance_m"] >= a.min_teacher_clear and "teacher_to_chosen_goal_xy_m" in r]
    L = [f"# Goal vs teacher at the decision scan, class-(ii) exits with teacher clearance >= {a.min_teacher_clear} m",
         "", f"`scripts/goal_vs_teacher.py` (read-only); runs {a.runs}; {len(res)} class-(ii) exits replayed, {len(keep)} kept "
         "(teacher kept >= 0.5 m from the true right edge over the exit's stretch). Ego frame of the decision scan (x "
         "forward, y left, m). Distances teacher endpoint -> goal in xy (goal metric in the csv). First touch = arc length "
         "along the chosen path where Juno's box first touches an observed (densified) edge point.", "",
         "| run | level | seed | teacher clr | teacher lat. offset | teacher end (x, y) | chosen goal (x, y) | -> chosen | -> top1 / top2 / top3 | teacher goal rank (score gap) | first touch raw / rolled |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in keep:
        L.append(f"| {r['run']} | {r['level']} | {r['seed']} | {r['teacher_min_right_clearance_m']} | {r['teacher_lateral_offset_at_s_m']} | "
                 f"{r['teacher_end_ego'][0]}, {r['teacher_end_ego'][1]} | {r['chosen_goal_ego'][0]}, {r['chosen_goal_ego'][1]} | "
                 f"{r['teacher_to_chosen_goal_xy_m']} | {r['teacher_to_top1_xy_m']} / {r['teacher_to_top2_xy_m']} / {r['teacher_to_top3_xy_m']} | "
                 f"{r['teacher_nearest_vocab_rank']} ({r['score_gap_top1_minus_teacher_goal']}) | {r['raw_first_touch_arc_m']} / {r['rolled_first_touch_arc_m']} |")
    near = sum(r["near_any_top3_within_1m_xy"] for r in keep)
    L += ["", f"Teacher endpoint within 1 m (xy) of any top-3 goal: {near} of {len(keep)}."]
    (OUT / "goal_vs_teacher.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
