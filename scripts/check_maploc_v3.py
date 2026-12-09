#!/usr/bin/env python
"""Simulator v3 checks that replay recorded rows (DEVIATIONS "SIMULATOR VERSION CHANGE bounded map localisation").

    OMP_NUM_THREADS=1 .venv/bin/python scripts/check_maploc_v3.py

(1) Zero map-localisation error: (a) w12, rigid odometry, maploc bounded with sigma (0, 0, 0), on ODOMETRY_V2_FINDINGS
    counterfactual rows (the 3 exits the true-pose goal line did not fix + 5 it did, rng 20261207): outcome, time and
    stop position vs the counterfactual re-run here (goal line through the true pose only; v3 also places the stop line
    and the fallback from the true pose, so time may differ where the stop position moves).
(3) --maploc odom reproduces v2 rows: 8 rows per config ((a), (a)+filter, (c)) at w12 and 2 per config at w14, mixed
    outcomes (rng 20261207), every row field except wall-clock timing and the new maploc field.
Writes reports/lidar_demo/sem_course/baselines_v2/diagnostic/maploc_v3_check.json. Needs the v2 rows.jsonl (local).
"""
import json
import math
import multiprocessing as mp
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "src")]
import numpy as np  # noqa: E402

B = Path("reports/lidar_demo/sem_course/baselines_v2")
SKIP = {"plan_times", "plan_ms", "maploc"}


def cf_one(args):
    """kind "v3": bounded, sigma 0. kind "cf": v2 (maploc odom) with only the goal line through the true pose (the
    ODOMETRY_V2_FINDINGS counterfactual, re-run here to also record the stop position)."""
    seed, lv, kind = args
    import eval_corridor as E
    from dataclasses import replace
    from gfsem.sim.config import NOISE_LEVELS, ControllerConfig, LidarConfig, SceneConfig, SimConfig
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    E._one_thread()
    E._SCFG[0] = sem_scene_config("sem_course_w12")
    sc = E._scene(seed, "sem_course_w12")
    P = E.make_planner("observed_stubfix")
    import gfsem.sim.sem as S
    from gfsem.sim.geometry import to_frame
    orig = S.scan
    if kind == "cf":
        def scan_gt(scene, true_pose, *a, **k):
            o = orig(scene, true_pose, *a, **k)
            o.goal_line = to_frame(scene.goal_line, true_pose).astype(np.float32)
            return o
        S.scan = scan_gt
        mkw = dict(maploc="odom")
    else:
        mkw = dict(maploc="bounded", maploc_sigma=(0.0, 0.0, 0.0))
    try:
        r, m = run_episode_sem(sc, P, replace(NOISE_LEVELS[lv], h_step_deg=0.08),
                           SimConfig(lidar=LidarConfig.with_mount("roof"), control=ControllerConfig(speed_mode="juno_bangbang"),
                                     scene=SceneConfig.from_yaml()), SemConfig(slow_mode="brake"), odometry="rigid", **mkw)
    finally:
        S.scan = orig
    return dict(outcome=r.outcome, time=float(r.time), stopline_brakes=m["stopline_brakes"], stop_pos=float(m["stop_pos"]))


def same(a, b):
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
        return True
    return a == b


def main():
    import eval_corridor as E
    rng = np.random.default_rng(20261207)
    # (1)
    rep = json.load(open(B / "diagnostic" / "odometry_v2_replay.json"))
    ex = [x for x in rep if x["group"] == "exit"]
    unfixed = [x for x in ex if x["cf_goal_true"]["outcome"] != "success"]
    fixed = [x for x in ex if x["cf_goal_true"]["outcome"] == "success"]
    sel1 = unfixed + [fixed[i] for i in sorted(rng.choice(len(fixed), 5, replace=False))]
    # (3)
    sel3 = []
    for cfg, name in (("a", "observed_stubfix"), ("a_filter", "observed_stubfix_filter"), ("c", "observed_l3_noedge")):
        for w, n in (("w12", 8), ("w14", 2)):
            rows = [json.loads(l) for l in open(B / f"sem_course_{w}_{cfg}" / "rows.jsonl")]
            by = {}
            for r in rows:
                if r["noise"] in ("L2", "L3", "L4"):
                    by.setdefault(r["outcome"], []).append(r)
            outs = sorted(by)
            for i in range(n):
                lst = by[outs[i % len(outs)]]
                sel3.append(lst[int(rng.integers(len(lst)))])
    jobs3 = [(r["planner"], r["seed"], r["noise"], r["mount"], r["speed_mode"], None, r["scene_preset"], r["slow_mode"],
              r["beams"], r["odometry"], "odom") for r in sel3]
    with mp.get_context("spawn").Pool(6) as pool:
        got1 = pool.map(cf_one, [(x["seed"], x["level"], "v3") for x in sel1], chunksize=1)
        gotc = pool.map(cf_one, [(x["seed"], x["level"], "cf") for x in sel1], chunksize=1)
        got3 = pool.map(E.run_one, jobs3, chunksize=1)
    out1 = [dict(level=x["level"], seed=x["seed"], v2=x["outcome"], cf=c["outcome"], cf_time=c["time"], cf_stop_pos=c["stop_pos"],
                 cf_matches_findings=c["outcome"] == x["cf_goal_true"]["outcome"] and c["time"] == x["cf_goal_true"]["time"],
                 v3_zero=g["outcome"], v3_time=g["time"], v3_stop_pos=g["stop_pos"], same_outcome=g["outcome"] == c["outcome"],
                 same_time=g["time"] == c["time"], same_stop=same(g["stop_pos"], c["stop_pos"]))
            for x, g, c in zip(sel1, got1, gotc)]
    out3 = []
    for r, g in zip(sel3, got3):
        g = E._jsonable(g)
        diff = {k: (str(r[k]), str(g.get(k))) for k in r if k not in SKIP and not same(r[k], g.get(k))}
        out3.append(dict(planner=r["planner"], preset=r["scene_preset"], level=r["noise"], seed=r["seed"], outcome=r["outcome"],
                         maploc=g.get("maploc"), identical=not diff, diff=diff))
    res = dict(zero_error_vs_counterfactual=dict(n=len(out1), same_outcome=sum(o["same_outcome"] for o in out1),
                                                 same_time=sum(o["same_time"] for o in out1),
                                                 same_stop=sum(o["same_stop"] for o in out1),
                                                 time_differs_only_where_stop_differs=all(o["same_time"] or not o["same_stop"] for o in out1),
                                                 rows=out1),
               odom_reproduces_v2=dict(n=len(out3), identical=sum(o["identical"] for o in out3), rows=out3))
    (B / "diagnostic" / "maploc_v3_check.json").write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != "rows"} for k, v in res.items()}))
    for o in out1:
        print(o)
    print([(o["planner"], o["preset"], o["level"], o["seed"], o["outcome"], o["identical"]) for o in out3])


if __name__ == "__main__":
    main()
