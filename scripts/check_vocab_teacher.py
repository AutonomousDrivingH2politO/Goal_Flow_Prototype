#!/usr/bin/env python
"""Read-only checks before R7 (Can, 2026-12-06): (a) vocabulary coverage of the teacher's endpoints, (b) teacher
clearance to the TRUE track edge. Nothing is trained or changed; no planner is modified.

    OMP_NUM_THREADS=1 .venv/bin/python scripts/check_vocab_teacher.py [--out reports/lidar_demo/sem_course/goalflow_eval/diagnostic_pre_r7]

Data: the Juno val shards `data/sim_juno/juno_val_*.npz` (the source of the earlier data checks), every frame. Scenes are
regenerated from each frame's seed (`scene_for_seed`). Mode 0 = the teacher's driven future (16 poses, distance-based,
ego frame at the frame's true pose).

(a) Per frame: distance from the mode-0 endpoint (x, y, theta) to the nearest goal of runs/l2_juno_seed0/vocab.npy in
    kmeans_vocabulary's goal metric (x, y, 2 * theta), and the plain xy distance to the nearest goal in xy. Splits:
    all; frames whose pose (rear axle) is 0-20 m past the stop line (Frenet s); endpoints within 1.5 m of the true
    right / left edge (half width - |d| of the endpoint point). SHA-256 of vocab.npy for seeds 0-2.
(b) Val: per frame, the minimum signed clearance of Juno's footprint (corners at the current pose and the 16 mode-0
    poses; negative = crosses) to the true edge (either side; right side reported too). p5 / p25 / median, share
    < 0.10 m and < 0.20 m; all frames and frames 0-20 m past the stop line; also without recovery frames.
    The 14 class-(ii) exits of R1: the privileged teacher (eval_corridor "teacher", the R1 row's settings) drives the
    scene; its minimum footprint clearance to the TRUE right edge over the exit's stretch: stop line to 20 m past it if
    the exit lies there, else s_exit +- 5 m (car pose s). GoalFlow alongside: d_true of the chosen path at the decision
    scan and of the car at the exit (exits_classified.csv).
"""
from __future__ import annotations

import argparse
import csv
import glob
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402

from gfsem.data.sim_dataset import scene_for_seed  # noqa: E402
from gfsem.models.goal_scorer import goal_metric  # noqa: E402
from gfsem.sim.config import VehicleConfig  # noqa: E402
from gfsem.sim.geometry import footprint_corners, poses_from_frame  # noqa: E402

R1 = Path("reports/lidar_demo/sem_course/goalflow_eval/R1_seed0_B_best_w12")
VEH = VehicleConfig.from_yaml()


def stats(x):
    x = np.asarray(x, float)
    if not len(x):
        return dict(n=0)
    return dict(n=int(len(x)), median=round(float(np.median(x)), 3), p95=round(float(np.percentile(x, 95)), 3),
                max=round(float(x.max()), 3))


def cstats(x):
    x = np.asarray(x, float)
    if not len(x):
        return dict(n=0)
    return dict(n=int(len(x)), p5=round(float(np.percentile(x, 5)), 3), p25=round(float(np.percentile(x, 25)), 3),
                median=round(float(np.median(x)), 3), share_lt_0_10=round(float((x < 0.10).mean()), 4),
                share_lt_0_20=round(float((x < 0.20).mean()), 4))


def val_frames():
    vocab = np.load("runs/l2_juno_seed0/vocab.npy").astype(np.float64)
    Vm = goal_metric(vocab)
    scenes = {}
    rows = []
    for f in sorted(glob.glob("data/sim_juno/juno_val_*.npz")):
        z = np.load(f)
        tg, to, pose, seed, rec = z["targets"], z["targets_off"], z["pose"], z["seed"], z["recovery"]
        for i in range(len(seed)):
            s = int(seed[i])
            if s not in scenes:
                scenes[s] = scene_for_seed(s)
            sc = scenes[s]
            tr, hw = sc.track, sc.track.width / 2
            m0 = tg[to[i]].astype(np.float64)                         # (16, 3) mode 0, ego frame
            end = m0[-1]
            dm = float(np.sqrt(((goal_metric(end) - Vm) ** 2).sum(1)).min())
            dxy = float(np.hypot(*(end[:2] - vocab[:, :2]).T).min())
            P = np.asarray(pose[i], np.float64)
            W = poses_from_frame(np.concatenate([np.zeros((1, 3)), m0]), P)
            s_car, _ = tr.frenet(P[None, :2])
            _, d_end = tr.frenet(W[-1:, :2])
            C = footprint_corners(W, VEH.body_x, VEH.width).reshape(-1, 2)
            _, dc = tr.frenet(C)
            rows.append(dict(seed=s, recovery=bool(rec[i]), d_metric=dm, d_xy=dxy,
                             after_stop=None if sc.s_stop is None else float(s_car[0] - sc.s_stop),
                             end_right=float(hw + d_end[0]), end_left=float(hw - d_end[0]),
                             clr=float((hw - np.abs(dc)).min()), clr_right=float((hw + dc).min())))
        print(f"{f}: {len(rows)} frames so far, {len(scenes)} scenes", flush=True)
    return rows


def teacher_exits():
    from dataclasses import replace
    from typing import Any
    import eval_corridor
    E: Any = eval_corridor
    from gfsem.sim.config import ControllerConfig, LidarConfig, NOISE_LEVELS, SceneConfig, SimConfig
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    cls = {(r["level"], r["seed"]): r for r in csv.DictReader(open(R1 / "diagnostic" / "exits_classified.csv"))}
    ex = {(r["level"], r["seed"]): r for r in csv.DictReader(open(R1 / "diagnostic" / "exits.csv"))}
    res = {(r["noise"], r["seed"]): r for r in csv.DictReader(open(R1 / "results.csv"))}
    out = []
    for key, c in sorted(cls.items()):
        if c["cls"] != "ii":
            continue
        row, e = res[key], ex[key]
        preset, lvl, seed = row["scene_preset"], row["noise"], int(row["seed"])
        E._PRESET[0] = preset
        E._SCFG[0] = sem_scene_config(preset)
        noise = replace(NOISE_LEVELS[lvl], h_step_deg=0.08) if row["beams"] == "emx" else lvl
        scene = E._scene(seed, preset)
        P = E.make_planner("teacher")
        simcfg = SimConfig(lidar=LidarConfig.with_mount(row["mount"]), control=ControllerConfig(speed_mode="juno_bangbang"),
                           scene=SceneConfig.from_yaml())
        r, _ = run_episode_sem(scene, P, noise, simcfg, SemConfig(slow_mode=row["slow_mode"]), record=True)
        tr, hw = scene.track, scene.track.width / 2
        X = np.asarray(r.trajectory[:, :3], float)
        s_car, _ = tr.frenet(X[:, :2])
        assert scene.s_stop is not None
        s_exit, s_stop = float(e["s_exit"]), float(scene.s_stop)
        if 0 <= s_exit - s_stop <= 20:
            lo, hi, how = s_stop, s_stop + 20, "stop line to +20 m"
        else:
            lo, hi, how = s_exit - 5, s_exit + 5, "s_exit +- 5 m"
        sel = (s_car >= lo) & (s_car <= hi)
        if sel.any():
            _, dc = tr.frenet(footprint_corners(X[sel], VEH.body_x, VEH.width).reshape(-1, 2))
            t_clr = round(float((hw + dc).min()), 3)
        else:
            t_clr = "teacher not in stretch"
        _, dall = tr.frenet(footprint_corners(X, VEH.body_x, VEH.width).reshape(-1, 2))
        out.append(dict(level=lvl, seed=seed, teacher_outcome=r.outcome, stretch=how, s_from=round(lo, 2),
                        s_to=round(hi, 2), teacher_min_right_clearance_m=t_clr,
                        teacher_min_right_clearance_whole_run_m=round(float((hw + dall).min()), 3),
                        goalflow_chosen_path_d_true_m=float(c["d_true"]), goalflow_car_at_exit_d_true_m=float(c["d_true_actual"])))
        print("teacher", out[-1], flush=True)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/sem_course/goalflow_eval/diagnostic_pre_r7"))
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    sha = {f"seed{k}": hashlib.sha256(Path(f"runs/l2_juno_seed{k}/vocab.npy").read_bytes()).hexdigest() for k in range(3)}
    texits = teacher_exits()
    rows = val_frames()
    A = lambda f: [r for r in rows if f(r)]                                          # noqa: E731
    after = lambda r: r["after_stop"] is not None and 0 <= r["after_stop"] <= 20      # noqa: E731
    sets = {"all": A(lambda _r: True), "0-20 m past stop line": A(after),
            "endpoint <= 1.5 m from true right edge": A(lambda r: r["end_right"] <= 1.5),
            "endpoint <= 1.5 m from true left edge": A(lambda r: r["end_left"] <= 1.5),
            "endpoint <= 1.5 m from either edge": A(lambda r: min(r["end_right"], r["end_left"]) <= 1.5)}
    vocab_res = {k: dict(goal_metric=stats([r["d_metric"] for r in v]), xy=stats([r["d_xy"] for r in v]))
                 for k, v in sets.items()}
    csets = {"all": sets["all"], "0-20 m past stop line": sets["0-20 m past stop line"],
             "all, no recovery frames": A(lambda r: not r["recovery"]),
             "0-20 m past stop line, no recovery frames": A(lambda r: after(r) and not r["recovery"])}
    clr_res = {k: dict(either_edge=cstats([r["clr"] for r in v]), right_edge=cstats([r["clr_right"] for r in v]))
               for k, v in csets.items()}
    res = dict(vocab_sha256=sha, vocab_identical_seeds_0_2=len(set(sha.values())) == 1,
               val_frames=len(rows), val_scenes=len({r["seed"] for r in rows}),
               a_vocabulary_distance_m=vocab_res, b_val_teacher_min_clearance_m=clr_res, b_exit_scenes=texits)
    (a.out / "vocab_teacher_check.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
