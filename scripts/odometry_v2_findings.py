#!/usr/bin/env python
"""Read-only analysis of simulator v2 (rigid odometry) belief error, for ODOMETRY_V2_FINDINGS.md.

    OMP_NUM_THREADS=1 python scripts/odometry_v2_findings.py --part odo     # standalone odometry, v1 vs v2 (seconds)
    OMP_NUM_THREADS=1 python scripts/odometry_v2_findings.py --part replay  # baseline (a) w12 replays (single process)

odo: the Odometry class alone along the sem_course centreline (0.30 m per replan, 40 m, 2000 draws per level):
     believed-vs-true xy, lateral and yaw error vs distance, additive (v1) vs rigid (v2).
replay: baseline (a) w12 v2 episodes, re-run with every scan logged: all L3/L4 exits and as many L3/L4 successes
     (random, rng 20261206). Per episode: belief error at the end (xy, lateral in the track frame, signed so that
     positive = belief more central than truth, yaw), distance to the goal at the end, max error. Plus the counterfactual
     "goal line from the true pose" (the map's goal line is the only map quantity (a) reads through the belief) on
     every exit; the believed pose is otherwise unchanged (stop line, track fallback, kept plan, controller).
Outputs: reports/lidar_demo/sem_course/baselines_v2/diagnostic/odometry_v2_{odo,replay}.json
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "src")]
import numpy as np  # noqa: E402

OUT = Path("reports/lidar_demo/sem_course/baselines_v2/diagnostic")
V2 = Path("reports/lidar_demo/sem_course/baselines_v2/sem_course_w12_a/results.csv")
V1 = Path("reports/lidar_demo/sem_course/baselines/sem_course_w12_a/results.csv")


def part_odo():
    from gfsem.sim.config import NOISE_LEVELS
    from gfsem.sim.odometry import Odometry
    from gfsem.sim.geometry import compose, to_frame
    marks = (10, 20, 30, 40)
    res = {}
    for lv in ("L1", "L2", "L3", "L4"):
        nz = NOISE_LEVELS[lv]
        res[lv] = {}
        for mode in ("additive", "rigid"):
            E = {d: [] for d in marks}
            for k in range(2000):
                O = Odometry(mode, nz, np.random.default_rng(1000 + k))
                p = np.zeros(3)
                O.replan(p)
                for i in range(1, int(40 / 0.30) + 1):
                    p = compose(p, np.array([0.30, 0.0, 0.0]))
                    b = O.replan(p)
                    dist = i * 0.30
                    for d in marks:
                        if abs(dist - d) < 0.15:
                            e = to_frame(b[None, :2], p)[0]      # belief in the true ego frame: x along, y lateral
                            E[d].append((float(np.hypot(*e)), abs(float(e[1])), abs(math.degrees(math.remainder(b[2] - p[2], 2 * math.pi)))))
            res[lv][mode] = {str(d): dict(xy_p50=float(np.median([x[0] for x in E[d]])), xy_p90=float(np.percentile([x[0] for x in E[d]], 90)),
                                          lat_p50=float(np.median([x[1] for x in E[d]])), lat_p90=float(np.percentile([x[1] for x in E[d]], 90)),
                                          yaw_p50=float(np.median([x[2] for x in E[d]])), yaw_p90=float(np.percentile([x[2] for x in E[d]], 90)))
                             for d in marks}
    (OUT / "odometry_v2_odo.json").write_text(json.dumps(res, indent=1))
    for lv in res:
        for mode in res[lv]:
            r = res[lv][mode]
            print(lv, mode, " ".join(f"{d}m: xy {r[d]['xy_p50']:.2f}/{r[d]['xy_p90']:.2f} lat {r[d]['lat_p50']:.2f}/{r[d]['lat_p90']:.2f} yaw {r[d]['yaw_p50']:.1f}/{r[d]['yaw_p90']:.1f}"
                                    for d in r))


def replay(seed, lv, goal_true=False):
    import eval_corridor as E
    import gfsem.sim.sem as S
    from dataclasses import replace
    from gfsem.sim.config import NOISE_LEVELS, ControllerConfig, LidarConfig, SceneConfig, SimConfig
    from gfsem.sim.geometry import to_frame
    E._one_thread()
    E._SCFG[0] = S.sem_scene_config("sem_course_w12")
    sc = E._scene(seed, "sem_course_w12")
    P = E.make_planner("observed_stubfix")
    log = []
    ip = P.plan

    def lg(obs, s, tp, st):
        log.append((np.asarray(tp, float).copy(), np.asarray(obs.pose_odom, float).copy()))
        return ip(obs, s, tp, st)
    P.plan = lg
    orig = S.scan
    if goal_true:
        def scan_gt(scene, true_pose, *a, **k):
            o = orig(scene, true_pose, *a, **k)
            o.goal_line = to_frame(scene.goal_line, true_pose).astype(np.float32)
            return o
        S.scan = scan_gt
    try:
        r, m = S.run_episode_sem(sc, P, replace(NOISE_LEVELS[lv], h_step_deg=0.08),
                                 SimConfig(lidar=LidarConfig.with_mount("roof"), control=ControllerConfig(speed_mode="juno_bangbang"),
                                           scene=SceneConfig.from_yaml()), S.SemConfig(slow_mode="brake"), record=False, odometry="rigid")
    finally:
        S.scan = orig
    tr = sc.track
    tp, b = log[-1]
    st, dt = (float(x[0]) for x in tr.frenet(tp[None, :2]))
    sb, db = (float(x[0]) for x in tr.frenet(b[None, :2]))
    errs = [float(np.hypot(*(B[:2] - T[:2]))) for T, B in log]
    return dict(seed=seed, level=lv, goal_true=goal_true, outcome=r.outcome, time=float(r.time),
                err_xy=errs[-1], err_xy_max=max(errs), d_true=dt, d_belief=db,
                lat_inward=(abs(dt) - abs(db)) if dt * db >= 0 else abs(dt) + abs(db),   # >0: belief more central
                yaw_err_deg=math.degrees(math.remainder(b[2] - tp[2], 2 * math.pi)),
                to_goal=float(sc.s_goal - st), s_end=st, s_goal=float(sc.s_goal))


def part_replay():
    rows2 = list(csv.DictReader(open(V2)))
    rows1 = {(r["noise"], r["seed"]): r for r in csv.DictReader(open(V1))}
    rng = np.random.default_rng(20261206)
    sel = []
    for lv in ("L3", "L4"):
        ex = [r for r in rows2 if r["noise"] == lv and r["outcome"] == "exit"]
        su = [r for r in rows2 if r["noise"] == lv and r["outcome"] == "success"]
        pick = rng.choice(len(su), size=min(len(ex), len(su)), replace=False)
        sel += [(r, "exit") for r in ex] + [(su[i], "success") for i in sorted(pick)]
    out = []
    for i, (r, grp) in enumerate(sel):
        d = replay(int(r["seed"]), r["noise"])
        d.update(group=grp, row_outcome=r["outcome"], reproduces=d["outcome"] == r["outcome"],
                 v1_outcome=rows1[(r["noise"], r["seed"])]["outcome"])
        if grp == "exit":
            cf = replay(int(r["seed"]), r["noise"], goal_true=True)
            d["cf_goal_true"] = {k: cf[k] for k in ("outcome", "time", "err_xy", "lat_inward")}
        out.append(d)
        print(i + 1, len(sel), d["level"], d["seed"], grp, d["outcome"], f"err {d['err_xy']:.2f} inward {d['lat_inward']:.2f} yaw {d['yaw_err_deg']:.1f} to_goal {d['to_goal']:.1f}",
              d.get("cf_goal_true", {}).get("outcome", ""), flush=True)
        (OUT / "odometry_v2_replay.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", choices=("odo", "replay"), required=True)
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    part_odo() if a.part == "odo" else part_replay()
