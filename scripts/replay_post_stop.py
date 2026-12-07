#!/usr/bin/env python
"""Replay a classical-baseline episode that fails after its stop-line stop and describe the post-stop segment
(read-only; Can 2026-12-07).

    OMP_NUM_THREADS=1 python scripts/replay_post_stop.py --planner observed_stubfix --seed 800112 --level L0 \
        --preset sem_course_w14 [--odometry rigid --maploc bounded] [--json OUT.json] [--png OUT.png]

Reports the course layout (sector, stop line, goal line, track end, pins), the pose at the stop (lateral offset,
heading vs the track, distance to each edge), every replan after the stop (trigger, brake reason, path length, mode,
speed, lateral offset, heading error), what the car followed while the planner refused (last accepted plan or the
track-direction fallback), and the end (exit point / stall cause).
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "src")]
import numpy as np  # noqa: E402


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", default="observed_stubfix")
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--level", default="L0")
    ap.add_argument("--preset", default="sem_course_w14")
    ap.add_argument("--odometry", default="rigid")
    ap.add_argument("--maploc", default="bounded", choices=("odom", "bounded"))
    ap.add_argument("--json")
    ap.add_argument("--png")
    a = ap.parse_args()
    import eval_corridor as E
    from dataclasses import replace
    from gfsem.sim.config import NOISE_LEVELS, ControllerConfig, LidarConfig, SceneConfig, SimConfig, VehicleConfig
    from gfsem.sim.geometry import footprint_corners, from_frame, poses_from_frame
    from gfsem.sim.sem import SemConfig, run_episode_sem, sem_scene_config
    E._one_thread()
    E._SCFG[0] = sem_scene_config(a.preset)
    scene = E._scene(a.seed, a.preset)
    tr = scene.track
    P = E.make_planner(a.planner)
    log = []
    inner = P.plan

    def logged(obs, sc, true_pose, state):
        res = inner(obs, sc, true_pose, state)
        info = getattr(res, "info", None) or {}
        log.append(dict(true=np.asarray(true_pose, float).copy(), belief=np.asarray(obs.pose_odom, float).copy(),
                        v=float(state.v), path=np.asarray(res.path, float).copy(), brake=bool(res.brake),
                        trigger=str(info.get("trigger", "")), reason=str(info.get("reason", "")),
                        edges=np.asarray(obs.edge_points, float).reshape(-1, 2).copy()))
        return res
    P.plan = logged
    noise = replace(NOISE_LEVELS[a.level], h_step_deg=0.08)
    simcfg = SimConfig(lidar=LidarConfig.with_mount("roof"), control=ControllerConfig(speed_mode="juno_bangbang"),
                       scene=SceneConfig.from_yaml())
    sem = SemConfig(slow_mode="brake")
    r, m = run_episode_sem(scene, P, noise, simcfg, sem, record=True, odometry=a.odometry, maploc=a.maploc)
    veh = VehicleConfig.from_yaml()
    traj = np.asarray(r.trajectory, float)
    recs = r.records
    assert len(recs) == len(log)
    h = tr.width / 2
    s0, s1 = scene.s_field
    s_pins = tr.frenet(scene.centres)[0] if scene.n else np.zeros(0)
    out = dict(planner=a.planner, seed=a.seed, level=a.level, preset=a.preset, odometry=a.odometry, maploc=a.maploc,
               outcome=r.outcome, time=round(float(r.time), 2), stop_reached=bool(m["stop_reached"]),
               stop_pos=round(float(m["stop_pos"]), 3), final_cause=m["final_cause"], final_detail=m["final_detail"],
               layout=dict(track_width=tr.width, sector=[round(s0, 2), round(s1, 2)], s_stop=round(float(scene.s_stop), 2),
                           stop_frac_of_sector=round((scene.s_stop - s0) / (s1 - s0), 3), s_goal=round(float(scene.s_goal), 2),
                           track_end=round(float(tr.s_max), 2), curvature=float(tr.kappa), n_pins=int(scene.n),
                           pins_after_stop=int((s_pins > scene.s_stop).sum()),
                           last_pin_s=round(float(s_pins.max()), 2) if scene.n else None))
    # the stop: first record in mode brake with speed ~0 after which the car holds; use the stationary stretch near s_stop
    vs = traj[:, 3]
    s_traj = tr.frenet(traj[:, :2])[0]
    stopped = np.flatnonzero((vs < 0.05) & (np.abs(s_traj + veh.body_x[1] - scene.s_stop) < 6.0))
    if len(stopped):
        k = int(stopped[0])
        ps = traj[k, :3]
        s_, d_ = tr.frenet(ps[None, :2])
        s_, d_ = float(s_[0]), float(d_[0])
        dpsi = math.degrees(wrap(ps[2] - float(tr.heading(s_))))
        C = footprint_corners(ps[None], veh.body_x, veh.width)[0]
        _, dc = tr.frenet(C)
        out["stop_pose"] = dict(s=round(s_, 2), d=round(d_, 3), heading_vs_track_deg=round(dpsi, 2),
                                left_edge_gap=round(float(h - dc.max()), 3), right_edge_gap=round(float(h + dc.min()), 3),
                                remaining_to_goal=round(float(scene.s_goal - s_), 2),
                                pins_ahead=[dict(s=round(float(s_pins[j] - s_), 2), d=round(float(tr.frenet(scene.centres[j:j + 1])[1][0]), 2))
                                            for j in np.flatnonzero(s_pins > s_)])
        t_stop = k * simcfg.control.dt
    else:
        t_stop = math.inf
        out["stop_pose"] = None
    # replans after the stop
    after = []
    for L, R in zip(log, recs):
        if R["t"] + 1e-9 < t_stop:
            continue
        p = L["true"]
        s_, d_ = tr.frenet(p[None, :2])
        after.append(dict(t=round(float(R["t"]), 2), s=round(float(s_[0]), 2), d=round(float(d_[0]), 3),
                          heading_vs_track_deg=round(math.degrees(wrap(p[2] - float(tr.heading(float(s_[0]))))), 2),
                          v=round(L["v"], 2), mode=R["mode"], trigger=L["trigger"], brake=L["brake"], reason=L["reason"],
                          path_len=len(L["path"]),
                          path_end_sd=([round(float(v_), 2) for v_ in np.ravel(tr.frenet(poses_from_frame(L["path"][-1:], p)[:, :2]))]
                                       if len(L["path"]) else None)))
    out["replans_after_stop"] = len(after)
    out["plans_after_stop"] = sum(not x["brake"] for x in after)
    out["brakes_after_stop"] = sum(x["brake"] for x in after)
    from collections import Counter
    out["brake_reasons_after_stop"] = dict(Counter(x["reason"] for x in after if x["brake"]))
    out["first_after_stop"] = after[:12]
    out["non_keep_after_stop"] = [x for x in after if x["trigger"] != "keep"]
    out["last_after_stop"] = after[-8:]
    end = traj[-1, :3]
    C = footprint_corners(end[None], veh.body_x, veh.width)[0]
    s_c, d_c = tr.frenet(C)
    se, de = tr.frenet(end[None, :2])
    out["end"] = dict(s=round(float(se[0]), 2), d=round(float(de[0]), 3),
                      heading_vs_track_deg=round(math.degrees(wrap(end[2] - float(tr.heading(float(se[0]))))), 2),
                      max_corner_d=round(float(np.abs(d_c).max()), 3), remaining_to_goal=round(float(scene.s_goal - se[0]), 2))
    print(json.dumps({k: v for k, v in out.items() if k not in ("first_after_stop", "last_after_stop", "non_keep_after_stop", "stop_pose")}, indent=1))
    print("first replans after stop:")
    for x in out["first_after_stop"]:
        print(" ", x)
    print("non-keep replans after stop:")
    for x in out["non_keep_after_stop"]:
        print(" ", x)
    print("last replans:")
    for x in out["last_after_stop"]:
        print(" ", x)
    if a.json:
        Path(a.json).parent.mkdir(parents=True, exist_ok=True)
        Path(a.json).write_text(json.dumps(out, indent=1))
    if a.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle, Polygon
        fig, axs = plt.subplots(1, 2, figsize=(14, 6.5))
        ss = np.linspace(tr.s_min, tr.s_max, 800)
        for ax, zoom in zip(axs, (False, True)):
            for dd in (-h, h):
                e = tr.point(ss, np.full_like(ss, dd))
                ax.plot(e[:, 0], e[:, 1], color="0.4", lw=1)
            c = tr.point(ss, np.zeros_like(ss))
            ax.plot(c[:, 0], c[:, 1], ":", color="0.7", lw=0.8)
            for sl, col, lab in ((s0, "0.6", "sector start"), (s1, "0.6", "sector end"), (scene.s_stop, "tab:red", "stop line"),
                                 (scene.s_goal, "tab:green", "goal line")):
                e = tr.point(np.array([sl, sl]), np.array([-h, h]))
                ax.plot(e[:, 0], e[:, 1], color=col, lw=1.4, label=lab)
            for cc, rr in zip(scene.centres, scene.radii):
                ax.add_patch(Circle(cc, rr, color="k"))
            if scene.side is not None:
                for cc, rr in zip(scene.side["centres"], scene.side["radii"]):
                    ax.add_patch(Circle(cc, rr, color="tab:orange", alpha=0.6))
            ax.plot(traj[:, 0], traj[:, 1], color="tab:blue", lw=1.2, label="true trajectory")
            plans = [(L, R) for L, R in zip(log, recs) if R["t"] + 1e-9 >= t_stop and not L["brake"] and len(L["path"])]
            for L, _ in plans[:: max(1, len(plans) // 8)]:
                pw = poses_from_frame(L["path"], L["true"])
                ax.plot(pw[:, 0], pw[:, 1], color="tab:purple", lw=0.7, alpha=0.7)
            if out["stop_pose"] is not None:
                k = int(stopped[0])
                ax.add_patch(Polygon(footprint_corners(traj[k, None, :3], veh.body_x, veh.width)[0], fill=False, ec="tab:red", lw=1.2))
            ax.add_patch(Polygon(C, fill=False, ec="tab:blue", lw=1.5))
            if after:
                lb = [L for L, R in zip(log, recs) if R["t"] + 1e-9 >= t_stop]
                if len(lb[-1]["edges"]):
                    Ew = from_frame(lb[-1]["edges"], lb[-1]["belief"])
                    ax.plot(Ew[:, 0], Ew[:, 1], ".", color="tab:cyan", ms=1.5, label="observed edge (last scan, belief frame)")
            ax.set_aspect("equal")
            if zoom:
                cen = end[:2]
                ax.set_xlim(cen[0] - 9, cen[0] + 9)
                ax.set_ylim(cen[1] - 9, cen[1] + 9)
            ax.tick_params(labelsize=6)
        axs[0].legend(fontsize=6, loc="best")
        sp = out["stop_pose"] or {}
        fig.suptitle(f"{a.planner} {a.preset} {a.level} {a.seed}: {r.outcome} at {out['time']} s after stop-line stop "
                     f"(stop d {sp.get('d')}, heading {sp.get('heading_vs_track_deg')} deg); plans after stop "
                     f"{out['plans_after_stop']}, brakes {out['brakes_after_stop']}; purple = accepted plans after the stop",
                     fontsize=8)
        fig.tight_layout()
        Path(a.png).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(a.png, dpi=90)
        print("wrote", a.png)


if __name__ == "__main__":
    main()
