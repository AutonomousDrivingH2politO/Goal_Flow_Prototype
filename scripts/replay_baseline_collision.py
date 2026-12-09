#!/usr/bin/env python
"""Replay one classical-baseline episode (simulator v2) and explain a collision (read-only).

    OMP_NUM_THREADS=1 python scripts/replay_baseline_collision.py --planner observed_stubfix_filter --seed 800016 \
        --level L4 --preset sem_course_w12 [--odometry rigid] [--maploc odom|bounded] [--json OUT.json]

Re-runs eval_corridor's job settings (roof, juno_bangbang, brake, emx) with every scan logged: true pose, believed pose,
the planner's path, brake flags and (for (a)+filter) the filter's circles. At the end: outcome (vs the row), believed-vs-
true error at impact, the struck obstacle (true pose, class, radius) and the nearest filter circle to it (ego frame of
the last scan; current-scan or memory), and which component produced the path being followed at impact.
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "src")]
import numpy as np  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", default="observed_stubfix_filter")
    ap.add_argument("--seed", type=int, default=800016)
    ap.add_argument("--level", default="L4")
    ap.add_argument("--preset", default="sem_course_w12")
    ap.add_argument("--odometry", default="rigid")
    ap.add_argument("--maploc", default="odom", choices=("odom", "bounded"))
    ap.add_argument("--json")
    a = ap.parse_args()
    import eval_corridor as E
    from dataclasses import replace
    from gfsem.sim.config import NOISE_LEVELS, ControllerConfig, LidarConfig, SceneConfig, SimConfig, VehicleConfig
    from gfsem.sim.geometry import to_frame
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    from gfsem.sim.geometry import box_circle_clearance
    E._one_thread()
    E._SCFG[0] = sem_scene_config(a.preset)
    scene = E._scene(a.seed, a.preset)
    P = E.make_planner(a.planner)
    log = []
    inner_plan = P.plan

    def logged(obs, sc, true_pose, state):
        fb0 = getattr(P, "filter_brakes", 0)
        res = inner_plan(obs, sc, true_pose, state)
        circ = getattr(P, "last_circles", None)
        from gfsem.planners.corridor import CorridorConfig, cluster_obstacles
        Cs, Rs, _ = cluster_obstacles(obs, CorridorConfig(), SceneConfig.from_yaml())   # this scan's circles alone
        log.append(dict(true=np.asarray(true_pose, float).copy(), belief=np.asarray(obs.pose_odom, float).copy(),
                        path=np.asarray(res.path, float).copy(), brake=bool(res.brake),
                        filter_brake=getattr(P, "filter_brakes", 0) > fb0,
                        circles=None if circ is None else np.asarray(circ, float).copy(),
                        scan_circles=np.asarray(Cs, float).reshape(-1, 2).copy(), scan_radii=np.asarray(Rs, float).reshape(-1).copy(),
                        n_mem=len(getattr(getattr(P, "mem", None), "circ", []) or []),
                        reason=(res.info or {}).get("reason", "") if hasattr(res, "info") else ""))
        return res
    P.plan = logged
    noise = replace(NOISE_LEVELS[a.level], h_step_deg=0.08)
    simcfg = SimConfig(lidar=LidarConfig.with_mount("roof"), control=ControllerConfig(speed_mode="juno_bangbang"),
                       scene=SceneConfig.from_yaml())
    r, m = run_episode_sem(scene, P, noise, simcfg, SemConfig(slow_mode="brake"), record=True, odometry=a.odometry,
                           maploc=a.maploc)
    veh = VehicleConfig.from_yaml()
    end = np.asarray(r.trajectory[-1][:3], float)                       # true pose at the end (impact)
    rec = r.records[-1]
    x_rng = veh.body_x
    clr = box_circle_clearance(end[None], scene.centres, scene.radii, x_rng, veh.width)[0]
    j = int(np.argmin(clr))
    pin_w = scene.centres[j]
    last = log[-1]
    out = dict(planner=a.planner, seed=a.seed, level=a.level, preset=a.preset, odometry=a.odometry, maploc=a.maploc,
               outcome=r.outcome,
               time=round(float(r.time), 3), min_clearance=float(min(clr)), n_scans=len(log))
    # believed vs true at impact: the controller's belief between scans = E o true (rigid); use the last scan's error
    b, t = last["belief"], last["true"]
    out["belief_err_last_scan"] = dict(xy=float(np.hypot(*(b[:2] - t[:2]))), yaw_deg=float(math.degrees(math.remainder(b[2] - t[2], 2 * math.pi))))
    errs = [float(np.hypot(*(L["belief"][:2] - L["true"][:2]))) for L in log]
    out["belief_err_xy_max"] = max(errs)
    pin_ego = to_frame(pin_w[None], last["true"])[0]               # the struck obstacle in the true ego frame (last scan)
    out["struck"] = dict(index=j, world=pin_w.round(3).tolist(), radius=float(scene.radii[j]), ego_last_scan=pin_ego.round(3).tolist(),
                         dist_from_last_scan_pose=float(np.hypot(*(pin_w - last["true"][:2]))))
    if last["circles"] is not None and len(last["circles"]):
        C = last["circles"]
        d = np.hypot(C[:, 0] - pin_ego[0], C[:, 1] - pin_ego[1])
        k = int(np.argmin(d))
        out["nearest_filter_circle"] = dict(ego=C[k, :2].round(3).tolist(), radius=float(C[k, 2]), centre_offset=float(d[k]),
                                            radius_minus_true=float(C[k, 2] - scene.radii[j]))
    # when did the filter last see a circle within 0.6 m of the struck obstacle (true ego frame per scan)
    seen = []
    for i, L in enumerate(log):
        pe = to_frame(pin_w[None], L["true"])[0]
        if L["circles"] is not None and len(L["circles"]):
            C = L["circles"]
            d = np.hypot(C[:, 0] - pe[0], C[:, 1] - pe[1])
            k = int(np.argmin(d))
            if d[k] < 0.6:
                seen.append(dict(scan=i, centre_offset=round(float(d[k]), 3), radius=round(float(C[k, 2]), 3), pin_ego=pe.round(2).tolist()))
    out["filter_saw_struck"] = dict(n_scans=len(seen), first=seen[:1], last=seen[-3:])
    cur = []                                                       # scans whose own clusters contain the struck obstacle
    for i, L in enumerate(log):
        pe = to_frame(pin_w[None], L["true"])[0]
        if len(L["scan_circles"]):
            d = np.hypot(L["scan_circles"][:, 0] - pe[0], L["scan_circles"][:, 1] - pe[1])
            if d.min() < 0.6:
                cur.append(i)
    out["struck_in_scan_clusters"] = dict(n_scans=len(cur), last_scan=cur[-1] if cur else None,
                                          scans_before_end=len(log) - 1 - cur[-1] if cur else None)
    out["last_scans"] = [dict(scan=len(log) - 5 + i, brake=L["brake"], filter_brake=L["filter_brake"], reason=L["reason"],
                              path_len=len(L["path"]), belief_err_xy=round(float(np.hypot(*(L["belief"][:2] - L["true"][:2]))), 3),
                              pin_ego=to_frame(pin_w[None], L["true"])[0].round(2).tolist())
                         for i, L in enumerate(log[-5:])]
    # the path followed at impact: last non-brake plan (believed odom frame); its clearance to the true pin when mapped
    # through the belief at plan time (where the car intended to go) vs through the true pose (where it went in truth)
    nb = [i for i, L in enumerate(log) if not L["brake"] and len(L["path"])]
    if nb:
        L = log[nb[-1]]
        pe_b = to_frame(pin_w[None], L["true"])[0]
        pth = L["path"][:, :2]
        dmin = float(np.min(np.hypot(pth[:, 0] - pe_b[0], pth[:, 1] - pe_b[1])))
        out["followed_plan"] = dict(scan=nb[-1], scans_before_end=len(log) - 1 - nb[-1], passed_filter=not L["filter_brake"],
                                    min_centre_dist_to_struck=dmin, struck_ego_at_plan=pe_b.round(2).tolist())
    print(json.dumps(out, indent=1, default=float))
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
