#!/usr/bin/env python
"""Diagnostic of one finished GoalFlow evaluation run (Can, 2026-12-05; existing rows only, no config change).

    python scripts/diagnose_goalflow_run.py --run R1 [--render 3]

(1) Stalls on feasible scenes by level and final_cause; false alarm = the held path was clear of the true pins
    (stall_followed_true_clearance >= 0.12 m) vs truly blocked (< 0.12 m); next to the opponent (a)'s baseline rows on
    the same seeds (outcomes and fail_cause: the (a) rows predate final_cause and the held-path clearance).
(2) Track exits from the rows (level, seed, time, stop line, (a) on the same seed). Render rule, fixed before any
    replay or picture and written to RULE.txt: the 3 lowest-numbered L0 exit seeds. Each of those is replayed once,
    deterministically, with the run's exact settings (planner, checkpoint, device setting, threads, preset, mount,
    beams); the replay must reproduce the row (outcome, time, replans) before its geometry is used: exit side, where
    along the track (s relative to the stop line and the goal line), and whether the last chosen path's footprint
    left the track (path) or the car left while its chosen path stayed inside (tracking).
Output: <run folder>/diagnostic/ (DIAGNOSTIC.md, stalls.csv, exits.csv, RULE.txt, exit_seed<N>_L0.png).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

ROOT = Path("reports/lidar_demo/sem_course/goalflow_eval")
BASE = Path("reports/lidar_demo/sem_course/baselines")
LEVELS = ("L0", "L1", "L2", "L3", "L4")
CLEAR = 0.12


def fnum(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def replay(row, ckpt):
    """One episode with the run's settings, recorded (mirrors eval_corridor.run_one for goalflow_juno)."""
    from dataclasses import replace
    import eval_corridor as E
    from gfsem.sim.config import ControllerConfig, LidarConfig, NOISE_LEVELS, SceneConfig, SimConfig
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    os.environ["GFSEM_GF_CKPT"] = str(Path(ckpt).resolve())
    preset, lvl, seed = row["scene_preset"], row["noise"], int(row["seed"])
    E._PRESET[0] = preset
    noise = replace(NOISE_LEVELS[lvl], h_step_deg=0.08) if row["beams"] == "emx" else lvl
    scene = E._scene(seed, preset)
    E._SCFG[0] = sem_scene_config(preset)
    E._GF = None
    P = E.make_planner("goalflow_juno")
    P.rc = replace(P.rc, track_width=E._SCFG[0].track_width)
    P.lidar = LidarConfig.with_mount(row["mount"])
    simcfg = SimConfig(lidar=LidarConfig.with_mount(row["mount"]), control=ControllerConfig(speed_mode="juno_bangbang"),
                       scene=SceneConfig.from_yaml())
    r, m = run_episode_sem(scene, P, noise, simcfg, SemConfig(slow_mode=row["slow_mode"]), record=True,
                           odometry=row.get("odometry", "additive"),      # rows before simulator v2: additive
                           maploc=row.get("maploc", "odom"))              # rows before simulator v3: odom
    return scene, r, m


def exit_geometry(scene, r):
    from gfsem.sim.config import VehicleConfig
    from gfsem.sim.geometry import footprint_corners, poses_from_frame
    veh = VehicleConfig.from_yaml()
    tr = scene.track
    end = r.trajectory[-1, :3]
    cs = footprint_corners(end[None], veh.body_x, veh.width)[0]
    s_c, d_c = tr.frenet(cs)
    k = int(np.abs(d_c).argmax())
    side = "left" if d_c[k] > 0 else "right"
    s_exit = float(s_c[k])
    j = len(r.records) - 1
    while j >= 0 and len(r.records[j]["path"]) == 0:
        j -= 1
    out = dict(side=side, s_exit=round(s_exit, 2), over_edge_m=round(float(abs(d_c[k]) - tr.width / 2), 3),
               s_minus_stop=round(s_exit - scene.s_stop, 2) if scene.s_stop is not None else None,
               s_minus_goal=round(s_exit - scene.s_goal, 2), track_width=round(float(tr.width), 2))
    if j < 0:
        out.update(verdict="no chosen path recorded")
        return out, None
    rec = r.records[j]
    Pw = poses_from_frame(np.asarray(rec["path"], float), rec["pose"])      # chosen path placed at the true pose
    C = footprint_corners(Pw, veh.body_x, veh.width)
    _, dP = tr.frenet(C.reshape(-1, 2))
    dP = dP.reshape(len(Pw), -1)
    over = np.abs(dP).max(1) - tr.width / 2
    first_out = int(np.argmax(over > 0)) if (over > 0).any() else None
    # car vs that path at the exit: lateral distance of the final pose from the chosen path's centreline
    dev = float(np.min(np.linalg.norm(Pw[:, :2] - end[None, :2], axis=1)))
    out.update(path_t=round(float(rec["t"]), 2), exit_t=round(float(r.time), 2),
               path_max_over_edge_m=round(float(over.max()), 3),
               path_first_out_m=None if first_out is None else round(float(np.linalg.norm(Pw[first_out, :2] - Pw[0, :2])), 2),
               car_to_path_m=round(dev, 3),
               verdict="chosen path left the track" if first_out is not None else "tracking (chosen path stayed inside)")
    return out, Pw


def render(scene, r, Pw, geo, row, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    tr = r.trajectory
    T = scene.track
    s_all = T.frenet(tr[:, :2])[0]
    ss = np.linspace(max(T.s_min, s_all.min() - 4), min(T.s_max, s_all.max() + 6), 300)
    fig, ax = plt.subplots(figsize=(9, 6))
    for d in (T.width / 2, -T.width / 2):
        E = np.stack([T.pose(q, d)[:2] for q in ss])
        ax.plot(E[:, 0], E[:, 1], "k-", lw=1.0)
    for s_line, col, lab in ((scene.s_stop, "tab:purple", "stop line"), (scene.s_goal, "g", "goal line")):
        if s_line is not None and ss[0] <= s_line <= ss[-1]:
            L = np.stack([T.pose(s_line, d)[:2] for d in (-T.width / 2, T.width / 2)])
            ax.plot(L[:, 0], L[:, 1], "-", color=col, lw=2.0, label=lab)
    for c, rr, cl in zip(scene.centres, scene.radii, scene.classes):
        ax.add_patch(plt.Circle(c, rr, color="tab:blue" if cl == 1 else "tab:orange", zorder=4))
    seg = np.stack([tr[:-1, :2], tr[1:, :2]], 1)
    lc = LineCollection(seg, cmap="viridis", norm=plt.Normalize(0, 3.5), lw=2.2, zorder=6)
    lc.set_array(tr[:-1, 3])
    ax.add_collection(lc)
    if Pw is not None:
        ax.plot(Pw[:, 0], Pw[:, 1], "--", color="tab:red", lw=1.5, zorder=7, label=f"last chosen path (t={geo['path_t']} s)")
    ax.plot(*tr[-1, :2], "x", color="red", ms=10, mew=2, zorder=8, label=f"exit ({geo['side']}) t={geo['exit_t'] if 'exit_t' in geo else r.time:.1f} s")
    lo, hi = tr[:, :2].min(0) - 5, tr[:, :2].max(0) + 5
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    fig.colorbar(lc, ax=ax, fraction=0.03, label="speed [m/s]")
    ax.set_title(f"R1 GoalFlow seed {row['seed']} {row['noise']}: track exit, {geo['verdict']}", fontsize=9)
    ax.legend(loc="best", fontsize=7)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)


def replay_job(job):
    """One exit replay in a worker with the run's device and thread settings; geometry only if the row is reproduced."""
    r, ckpt, out, do_render, env = job
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    import torch
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    scene, rr, _ = replay(r, ckpt)
    same = rr.outcome == r["outcome"] and abs(rr.time - float(r["time"])) < 1e-6 and rr.n_replans == int(r["n_replans"])
    e = dict(replay_reproduces_row=same)
    if same:
        geo, Pw = exit_geometry(scene, rr)
        e.update(geo)
        if do_render:
            render(scene, rr, Pw, geo, r, out / f"exit_seed{r['seed']}_{r['noise']}.png")
    print("replayed", r["noise"], r["seed"], rr.outcome, rr.time, "reproduces row:", same, flush=True)
    return e


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="R1")
    ap.add_argument("--render", type=int, default=3)
    ap.add_argument("--all-exits", action="store_true", help="replay every exit (renders still only the rule's picks)")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--base", default="reports/lidar_demo/sem_course/baselines", help="opponent (a) baseline folder root (v3 runs: baselines_v3)")
    a = ap.parse_args()
    base = Path(a.base)
    run = sorted(ROOT.glob(f"{a.run}_*"))[0]
    out = run / "diagnostic"
    out.mkdir(exist_ok=True)
    R = list(csv.DictReader(open(run / "results.csv")))
    preset = R[0]["scene_preset"]
    A = {(r["seed"], r["noise"]): r for r in csv.DictReader(open(base / f"{preset}_a" / "results.csv"))}
    feas = [r for r in R if r["feasible"] == "True"]
    md = [f"# {run.name}: stalls and track exits (diagnostic, existing rows)\n",
          f"Feasible scenes: {len({r['seed'] for r in feas})} of {len({r['seed'] for r in R})}. Opponent rows: "
          f"`{base.name}/{preset}_a/results.csv` (same seeds; they predate final_cause and the held-path clearance, so "
          "for (a) only outcomes and fail_cause exist). Planning latency is not modelled in the closed loop.\n",
          "## (1) Stalls on feasible scenes\n",
          "False alarm = held path clear of the true pins (stall_followed_true_clearance >= 0.12 m); truly blocked = "
          "< 0.12 m; n/a = no held-path clearance recorded.\n",
          "| level | GoalFlow stalls | by final_cause | false alarm | truly blocked | n/a | a clear candidate existed (best true clearance >= 0.12) | (a) on these seeds | (a) stalls (all feasible) | (a) fail_cause |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    srows = []
    for lvl in LEVELS:
        st = [r for r in feas if r["noise"] == lvl and r["outcome"] == "stalled"]
        fc = Counter(r["final_cause"] or "?" for r in st)
        fa = sum(1 for r in st if (v := fnum(r["stall_followed_true_clearance"])) is not None and v >= CLEAR)
        tb = sum(1 for r in st if (v := fnum(r["stall_followed_true_clearance"])) is not None and v < CLEAR)
        na = len(st) - fa - tb
        bc = sum(1 for r in st if (v := fnum(r["stall_best_true_clearance"])) is not None and v >= CLEAR)
        ao = Counter(A[(r["seed"], lvl)]["outcome"] for r in st)
        a_st = [x for (s, l), x in A.items() if l == lvl and x["feasible"] == "True" and x["outcome"] == "stalled"]
        a_fc = Counter((x["fail_cause"] or "?")[:40] for x in a_st)
        md.append(f"| {lvl} | {len(st)} | {', '.join(f'{k} {v}' for k, v in fc.most_common())} | {fa} | {tb} | {na} | {bc} | "
                  f"{', '.join(f'{k} {v}' for k, v in ao.most_common())} | {len(a_st)} | "
                  f"{'; '.join(f'{k} ({v})' for k, v in a_fc.items()) or '-'} |")
        for r in st:
            srows.append(dict(level=lvl, seed=r["seed"], final_cause=r["final_cause"], final_detail=r["final_detail"],
                              held_path_true_clearance=r["stall_followed_true_clearance"],
                              best_true_clearance=r["stall_best_true_clearance"], circle_offset=r["stall_circle_offset"],
                              circle_radius=r["stall_circle_radius"], a_outcome=A[(r["seed"], lvl)]["outcome"]))
    with open(out / "stalls.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(srows[0]))
        w.writeheader()
        w.writerows(srows)
    tot = len(srows)
    fa_all = sum(1 for x in srows if (v := fnum(x["held_path_true_clearance"])) is not None and v >= CLEAR)
    md.append(f"\nAll levels: {tot} stalls, {fa_all} false alarms ({100 * fa_all / max(tot, 1):.0f}%). "
              "Per-episode list: `stalls.csv`.\n")
    # (2) exits
    ex = sorted((r for r in feas if r["outcome"] == "exit"), key=lambda r: (LEVELS.index(r["noise"]), int(r["seed"])))
    l0 = sorted(int(r["seed"]) for r in ex if r["noise"] == "L0")
    pick = l0[:a.render]
    (out / "RULE.txt").write_text("Render rule (fixed before any replay or picture): the "
                                  f"{a.render} lowest-numbered L0 exit seeds of {run.name}: {pick} (L0 exit seeds: {l0}).\n")
    ckpt = f"runs/l2_juno_seed{R[0]['checkpoint'].split('/')[0][4:]}/" + \
        {"B_best": "goalflow_B_best.pt", "B": "goalflow_B.pt"}[R[0]["checkpoint"].split("/")[1]]
    env = [json.loads(x) for x in open(run / "run_env.jsonl")][-1]["env_worker"]
    todo = [r for r in ex if a.all_exits or (r["noise"] == "L0" and int(r["seed"]) in pick)]
    jobs = [(r, ckpt, out, r["noise"] == "L0" and int(r["seed"]) in pick, env) for r in todo]
    import multiprocessing as mp
    with mp.get_context("spawn").Pool(min(a.workers, max(len(jobs), 1))) as pool:
        done = {(r["seed"], r["noise"]): g for r, g in zip(todo, pool.map(replay_job, jobs, chunksize=1))}
    erows = []
    for r in ex:
        e = dict(level=r["noise"], seed=r["seed"], time=r["time"], stop_reached=r["stop_reached"], stop_pos=r["stop_pos"],
                 n_brake_plans=r["n_brake_plans"], a_outcome=A[(r["seed"], r["noise"])]["outcome"])
        e.update(done.get((r["seed"], r["noise"]), {}))
        erows.append(e)
    keys = list(dict.fromkeys(k for e in erows for k in e))
    with open(out / "exits.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(erows)
    md += ["## (2) Track exits (feasible scenes)\n",
           f"Rule for the renders (RULE.txt, fixed before any replay): the {a.render} lowest-numbered L0 exit seeds: {pick}. "
           "Each was replayed with the run's exact settings; geometry is used only if the replay reproduces the row "
           "(outcome, time, replans). " + ("All exits replayed (--all-exits)." if a.all_exits else
           "Side, place and path-vs-tracking for the other exits would need their replays (not done).") + "\n",
           "| level | seed | time [s] | stopped at stop line | stop_pos [m] | (a) on this seed | side | s - stop line [m] | s - goal line [m] | verdict |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for e in erows:
        md.append(f"| {e['level']} | {e['seed']} | {e['time']} | {e['stop_reached']} | {e['stop_pos']} | {e['a_outcome']} | "
                  f"{e.get('side', '')} | {e.get('s_minus_stop', '')} | {e.get('s_minus_goal', '')} | {e.get('verdict', '')} |")
    md.append(f"\nBy level: {dict(Counter(e['level'] for e in erows))}. Per-exit details (incl. the last chosen path's "
              "largest excursion beyond the edge and the car's distance to it): `exits.csv`.\n")
    (out / "DIAGNOSTIC.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
