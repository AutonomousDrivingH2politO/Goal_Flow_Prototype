#!/usr/bin/env python
"""Pictures of the 16 unexplained real-pin stalls of R1 (read-only; FIT_DIAG.md section 4): stalls that true pins unblock
((a) in fit_diag_memory.json) but variant (e) does not. Same harness as fit_diag_memory.py: each stall replayed with
R1's settings (must reproduce its row), every plan() scan logged.

    OMP_NUM_THREADS=1 .venv/bin/python scripts/fit_viz.py replay     # replays -> .rollout_port/work/fit_viz/*.pkl
    .venv/bin/python scripts/fit_viz.py render                       # timelines, contact sheets, GIFs, features.json
    .venv/bin/python scripts/fit_viz.py index                        # index.html (summaries from summaries.json)

Definitions. Scan index = the planner's plan() count (one per LiDAR scan, 10 Hz). Blocking memory circles = memory circles
of the final scan that alone reject >= 1 candidate (exact 0.12 m check) and lie <= 1 m from a true pin; the primary pin =
the true pin nearest to the blocking circle that rejects the most candidates. Window = from min(first scan the primary pin
is <= 4 m from the sensor, final - 40) to the final scan. Offsets are in the planner's ego frame (memory centre from the
odom frame via the believed pose; pin via the true pose): radial + = toward the sensor, lateral + = left of the sensor
ray. Visibility of the primary pin: blind = near surface inside the blind zone or closer than the range where the lowest
beam passes over a pin (the (a2) rule); out of FOV = angular span not fully inside the field of view; else visible.
Sighting = this scan's fitted circle within 0.5 m of the primary pin; "matched" = a memory circle of the previous scan lay
within the 0.6 m gate (the running-mean association), else it started a new circle; sightings > 4 m from the sensor do
not enter memory ("far"). Clearance = minimum distance of Juno's box (densified to 0.2 m) to the circle surface; "most
clear candidate" = the candidate with the largest clearance to the blocking circle (when it is < 0.12 m this circle alone
rejects every candidate).
"""
from __future__ import annotations

import json
import math
import os
import pickle
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402

R1 = Path("reports/lidar_demo/sem_course/goalflow_eval/R1_seed0_B_best_w12")
OUT = R1 / "fit_viz"
WORK = Path(".rollout_port/work/fit_viz")
PIN_R = 0.225
BOLLARD, CONE = 1, 2


def stalls16():
    J = json.load(open(R1 / "diagnostic" / "fit_diag_memory.json"))
    return [(e["level"], e["seed"]) for e in J["episodes"]
            if e["res"]["a"]["n_safe"] > 0 and e["res"]["e"]["n_safe"] == 0]


# ---------------------------------------------------------------- replay

def job(args):
    row, ckpt, env = args
    from typing import Any
    import torch
    import diagnose_goalflow_run as D
    import eval_corridor as E
    from gfsem.planners import corridor as CO
    os.environ["GFSEM_GF_DEVICE"] = env.get("GFSEM_GF_DEVICE", "auto")
    torch.set_num_threads(int(env.get("torch_threads_in_worker", 1)))
    log: list = []
    keep: list = []                                     # keeps memory entries alive (stable id())
    last: dict = {}
    orig = E.make_planner

    def make_logged(name):
        P: Any = orig(name)
        mplan, pplan = P.model.plan, P.plan

        def model_plan(*a, **k):
            r = mplan(*a, **k)
            last["r"] = dict(S=r["samples"][0].detach().cpu().numpy().astype(np.float32),
                             safe=r["safe"][0].detach().cpu().numpy().astype(bool) if "safe" in r else None,
                             top=int(r["scores_raw"][0].argmax()) if "scores_raw" in r else -1,
                             chosen=None if bool(r["no_safe"][0]) else r["traj_main"][0].detach().cpu().numpy())
            return r

        def planner_plan(obs, scene, true_pose, state):
            last.pop("r", None)
            k = P.k
            res = pplan(obs, scene, true_pose, state)
            C, R, K = CO.cluster_obstacles(obs, P._ccfg, P._scfg)
            keep.extend(P.circ)
            info = getattr(res, "info", None) or {}
            log.append(dict(k=k, true_pose=np.asarray(true_pose, float).copy(), pose_odom=np.asarray(obs.pose_odom, float).copy(),
                            sensor=tuple(map(float, obs.sensor_xy)), v=float(state.v),
                            points=np.asarray(obs.points, np.float32).copy(), labels=np.asarray(obs.labels).copy(),
                            edges=np.asarray(obs.edge_points, np.float32).copy(),
                            ang0=float(obs.ray_angles[0]), ang1=float(obs.ray_angles[-1]), blind=float(obs.blind_zone),
                            C=np.asarray(C, float).reshape(-1, 2), R=np.asarray(R, float), K=np.asarray(K, np.int8),
                            mem=[(id(m), float(m[0]), float(m[1]), float(m[2]), int(m[3])) for m in P.circ],
                            F=np.asarray(P.filter_points, float).copy(), brake=bool(res.brake),
                            reason=str(info.get("reason") or info.get("trigger") or ""), **last.get("r", {})))
            return res
        P.model.plan, P.plan = model_plan, planner_plan
        return P

    E.make_planner = make_logged
    try:
        scene, rr, _ = D.replay(row, ckpt)
    finally:
        E.make_planner = orig
    from gfsem.sim.config import LidarConfig, SceneConfig
    lid = LidarConfig.with_mount(row["mount"])
    meta = dict(level=row["noise"], seed=int(row["seed"]), outcome=rr.outcome,
                reproduces=rr.outcome == row["outcome"] and abs(rr.time - float(row["time"])) < 1e-6 and
                rr.n_replans == int(row["n_replans"]),
                mount_height=lid.mount_height, lowest=-lid.elev_range[0], pin_h=SceneConfig.from_yaml().bollard_height)
    pickle.dump(dict(meta=meta, log=log, centres=scene.centres, radii=scene.radii, width=scene.track.width,
                     scene_seed=int(row["seed"]), preset=row["scene_preset"]),
                open(WORK / f"{row['noise']}_{row['seed']}.pkl", "wb"))
    return meta


def replay():
    import multiprocessing as mp
    WORK.mkdir(parents=True, exist_ok=True)
    rows = {(r["noise"], int(r["seed"])): r for r in map(json.loads, open(R1 / "rows.jsonl"))}
    env = [json.loads(x) for x in open(R1 / "run_env.jsonl")][-1]["env_worker"]
    ck = Path("runs/l2_juno_seed0/goalflow_B_best.pt")
    S = stalls16()
    print(len(S), "stalls:", S, flush=True)
    with mp.get_context("spawn").Pool(6) as pool:
        res = pool.map(job, [(rows[(lv, s)], ck, env) for lv, s in S], chunksize=1)
    print("reproduced", sum(m["reproduces"] for m in res), "of", len(res))
    (WORK / "replay_meta.json").write_text(json.dumps(res, indent=1))


# ---------------------------------------------------------------- geometry

def to_frame(P, pose):
    P = np.asarray(P, float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = P - pose[:2]
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def from_frame(P, pose):
    P = np.asarray(P, float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.c_[c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]] + pose[:2]


_VEH = {}


def veh():
    if not _VEH:
        from gfsem.sim.config import VehicleConfig
        v = VehicleConfig.from_yaml()
        _VEH.update(x0=v.body_x[0], x1=v.body_x[1], h=v.width / 2)
    return _VEH


def clearance(paths, circ, max_step=0.2):
    """(M,) minimum box-to-circle-surface distance along each path (ego frame, from the origin); circ = (x, y, r)."""
    V = veh()
    out = np.empty(len(paths))
    for i, p in enumerate(paths):
        P = np.vstack([[0.0, 0.0], np.asarray(p, float)])
        pts, yaw = [P[0]], []
        for a, b in zip(P[:-1], P[1:]):
            n = max(1, int(math.ceil(np.hypot(*(b - a)) / max_step)))
            for t in range(1, n + 1):
                pts.append(a + (b - a) * t / n)
        pts = np.array(pts)
        d = np.diff(pts, axis=0)
        y = np.arctan2(d[:, 1], d[:, 0])
        ok = np.hypot(d[:, 0], d[:, 1]) > 1e-9
        y = np.where(ok, y, np.nan)
        y = np.r_[0.0, y]
        for j in range(1, len(y)):                       # forward-fill headings
            if np.isnan(y[j]):
                y[j] = y[j - 1]
        dx, dy = circ[0] - pts[:, 0], circ[1] - pts[:, 1]
        c, s = np.cos(y), np.sin(y)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        cx = (V["x0"] + V["x1"]) / 2
        hx = (V["x1"] - V["x0"]) / 2
        ex = np.maximum(np.abs(lx - cx) - hx, 0)
        ey = np.maximum(np.abs(ly) - V["h"], 0)
        out[i] = float(np.min(np.hypot(ex, ey))) - circ[2]
    return out


def visibility(rec, pin_ego, meta):
    sx, sy = rec["sensor"]
    dx, dy = pin_ego[0] - sx, pin_ego[1] - sy
    dist = math.hypot(dx, dy)
    reach = (meta["mount_height"] - meta["pin_h"]) / math.tan(meta["lowest"]) if meta["lowest"] > 0 else 0.0
    if dist - PIN_R <= rec["blind"] or dist - PIN_R < reach:
        return "blind"
    half = math.asin(min(1.0, PIN_R / dist))
    b = math.atan2(dy, dx)
    if b - half < rec["ang0"] or b + half > rec["ang1"]:
        return "out of FOV"
    return "visible"


# ---------------------------------------------------------------- analysis

def analyse(D):
    log, meta = D["log"], D["meta"]
    pinsW = np.asarray(D["centres"], float)
    fin = log[-1]
    S = fin["S"]
    # blocking memory circles at the final scan
    memE = [(mid, *to_frame([[x, y]], fin["pose_odom"])[0], r, n) for mid, x, y, r, n in fin["mem"]]
    pins_f = to_frame(pinsW, fin["true_pose"])
    blk = []
    for mid, ex, ey, r, n in memE:
        if math.hypot(ex, ey) > 4.0:
            continue
        cl = clearance(S, (ex, ey, r))
        nrej = int((cl < 0.12).sum())
        d = np.hypot(pins_f[:, 0] - ex, pins_f[:, 1] - ey)
        if nrej and d.min() <= 1.0:
            blk.append(dict(id=mid, nrej=nrej, pin=int(d.argmin()), off=float(d.min()), r=r, n=n))
    blk.sort(key=lambda b: -b["nrej"])
    pin = blk[0]["pin"] if blk else int(np.argmin(np.hypot(pins_f[:, 0], pins_f[:, 1])))
    ids = [b["id"] for b in blk if b["pin"] == pin]
    pw = pinsW[pin]
    # per-scan series
    ks = [rec["k"] for rec in log]
    dist = []
    for rec in log:
        pe = to_frame(pw[None], rec["true_pose"])[0]
        dist.append(math.hypot(pe[0] - rec["sensor"][0], pe[1] - rec["sensor"][1]))
    dist = np.array(dist)
    i_fin = len(log) - 1
    i_in = next((i for i, d in enumerate(dist) if d <= 4.0), i_fin)
    i0 = max(0, min(i_in, i_fin - 40))
    # final brake run
    i_brk = i_fin
    while i_brk > 0 and log[i_brk - 1]["brake"]:
        i_brk -= 1
    if not log[i_fin]["brake"]:
        i_brk = None
    ser = []
    prev_mem = None
    for i in range(i0, i_fin + 1):
        rec = log[i]
        pe = to_frame(pw[None], rec["true_pose"])[0]
        sx, sy = rec["sensor"]
        u = (pe - np.array([sx, sy])) / max(math.hypot(pe[0] - sx, pe[1] - sy), 1e-9)
        v = np.array([-u[1], u[0]])
        memE = {mid: (*to_frame([[x, y]], rec["pose_odom"])[0], r, n) for mid, x, y, r, n in rec["mem"]}
        near = [mid for mid, (ex, ey, r, n) in memE.items() if math.hypot(ex - pe[0], ey - pe[1]) <= 1.0]
        tracks = {}
        for mid in ids:
            if mid in memE:
                ex, ey, r, n = memE[mid]
                off = np.array([ex, ey]) - pe
                tracks[mid] = dict(rad=float(-(off @ u)), lat=float(off @ v), r=r, n=n, c=(ex, ey))
        sights = []
        Wc = from_frame(rec["C"], rec["pose_odom"]) if len(rec["C"]) else np.zeros((0, 2))
        for j, c in enumerate(rec["C"]):
            if math.hypot(c[0] - pe[0], c[1] - pe[1]) > 0.5:
                continue
            off = c - pe
            far = math.hypot(c[0] - sx, c[1] - sy) > 4.0
            matched = None
            if not far:
                matched = bool(prev_mem) and min(math.hypot(x - Wc[j, 0], y - Wc[j, 1]) for _, x, y, _, _ in prev_mem) < 0.6
            sights.append(dict(rad=float(-(off @ u)), lat=float(off @ v), label=int(rec["K"][j]), far=far, matched=matched,
                               r=float(rec["R"][j])))
        prev_mem = rec["mem"]
        clr = None
        if rec.get("S") is not None and ids and ids[0] in tracks:
            t = tracks[ids[0]]
            cb = clearance(rec["S"], (*t["c"], t["r"]))
            j = int(cb.argmax())
            ct = clearance(rec["S"][j:j + 1], (pe[0], pe[1], PIN_R))[0]
            clr = (float(cb[j]), float(ct))
        ser.append(dict(k=rec["k"], i=i, dist=float(dist[i]), vis=visibility(rec, pe, meta), n_near=len(near),
                        tracks=tracks, sights=sights, clr=clr, brake=rec["brake"]))
    # key scans
    def first(pred):
        return next((s["i"] for s in ser if pred(s)), None)
    i_mem = first(lambda s: s["n_near"] > 0)
    i_cone = first(lambda s: any(x["label"] == CONE for x in s["sights"]))
    i_dup = first(lambda s: s["n_near"] >= 2)
    pk = [(math.hypot(t["rad"], t["lat"]), s["i"]) for s in ser for mid, t in s["tracks"].items() if mid == (ids[0] if ids else None)]
    i_peak = max(pk)[1] if pk else None
    keys = [("first entry into memory", i_mem), ("first cone-labelled sighting", i_cone), ("first duplicate", i_dup),
            ("blocking offset peaks", i_peak), ("first brake scan", i_brk), ("final scan", i_fin)]
    return dict(pin=pin, pin_world=pw.tolist(), ids=ids, blk=blk, i0=i0, i_fin=i_fin, i_brk=i_brk, ser=ser, keys=keys)


# ---------------------------------------------------------------- drawing

def track_edges(D):
    import eval_corridor as E
    E._PRESET[0] = D["preset"]
    sc = E._scene(D["scene_seed"], D["preset"])
    tr = sc.track
    s = np.linspace(0, float(sc.s_goal) + 10.0, 1500)
    h = tr.width / 2
    return tr.point(s, np.full_like(s, h)), tr.point(s, np.full_like(s, -h))


def panel(ax, D, A, i, edges):
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Circle, Polygon
    from gfsem.sim.geometry import footprint_corners
    rec = D["log"][i]
    tp, po = rec["true_pose"], rec["pose_odom"]
    pw = np.array(A["pin_world"])
    ax.set_xlim(pw[0] - 6, pw[0] + 6)
    ax.set_ylim(pw[1] - 6, pw[1] + 6)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=6)
    for e in edges:
        ax.plot(e[:, 0], e[:, 1], color="0.6", lw=0.6)
    if len(rec["edges"]):
        E = from_frame(rec["edges"], tp)
        ax.plot(E[:, 0], E[:, 1], ".", color="0.45", ms=1.5)
    for c, r in zip(D["centres"], D["radii"]):
        ax.add_patch(Circle(c, r, fill=False, ec="k", lw=1.0))
    if rec.get("S") is not None:
        Sw = [from_frame(p, tp) for p in rec["S"]]
        safe = rec["safe"] if rec.get("safe") is not None else np.zeros(len(Sw), bool)
        ax.add_collection(LineCollection([s for s, ok in zip(Sw, safe) if not ok], colors="0.7", lw=0.4, alpha=0.6))
        ax.add_collection(LineCollection([s for s, ok in zip(Sw, safe) if ok], colors="tab:green", lw=0.6))
        if rec.get("chosen") is not None:
            ch = from_frame(rec["chosen"], tp)
            ax.plot(ch[:, 0], ch[:, 1], color="tab:blue", lw=2.2)
    if len(rec["points"]):
        Pw = from_frame(rec["points"], tp)
        ax.plot(Pw[:, 0], Pw[:, 1], ".", color="tab:red", ms=1.6)
    for c, r, k in zip(rec["C"], rec["R"], rec["K"]):
        cw = from_frame(to_frame(from_frame(c[None], po), po), tp)[0]          # ego -> world (true pose)
        col = "tab:orange" if k == CONE else "tab:purple"
        ax.add_patch(Circle(cw, r, fill=False, ec=col, lw=0.9, ls="--"))
        ax.text(cw[0] + r, cw[1] - r, "cone" if k == CONE else "pin", fontsize=5, color=col, clip_on=True)
    for mid, x, y, r, n in rec["mem"]:
        ce = to_frame([[x, y]], po)                       # odom -> ego (believed pose)
        cw = from_frame(ce, tp)[0]                        # ego -> world (true pose): where the planner thinks it is
        col = "tab:orange" if r > PIN_R + 1e-6 else "tab:purple"
        lw = 2.0 if mid in A["ids"] else 1.2
        ax.add_patch(Circle(cw, r, fill=False, ec=col, lw=lw))
        ax.add_patch(Circle(cw, r + 0.12, fill=False, ec=col, lw=0.5, ls=":"))
        ax.text(cw[0] + r + 0.05, cw[1] + r, f"n{n} r{r:.3f}", fontsize=5, color=col, clip_on=True)
    fc = footprint_corners(tp[None], (veh()["x0"], veh()["x1"]), 2 * veh()["h"])[0]
    ax.add_patch(Polygon(fc, closed=True, fill=False, ec="tab:blue", lw=1.0))
    dec = "brake" if rec["brake"] else "plan"
    ax.set_title(f"{D['meta']['level']} {D['meta']['seed']}  scan {rec['k']}  v {rec['v']:.2f} m/s  {dec}"
                 + (f" ({rec['reason']})" if rec["brake"] and rec["reason"] else ""), fontsize=6.5)


def timeline(D, A, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ser = A["ser"]
    k = np.array([s["k"] for s in ser])
    fig, ax = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
    cols = {"visible": None, "blind": "0.80", "out of FOV": "#f3d9b1"}
    for a in ax:
        for s in ser:
            c = cols[s["vis"]]
            if c:
                a.axvspan(s["k"] - 0.5, s["k"] + 0.5, color=c, lw=0, alpha=0.6)
        if A["i_brk"] is not None:
            a.axvline(D["log"][A["i_brk"]]["k"], color="r", lw=1.2)
        a.grid(alpha=0.3)
    sty = ["-", "--", ":", "-."]
    for t_i, mid in enumerate(A["ids"]):
        kk = [s["k"] for s in ser if mid in s["tracks"]]
        ax[0].plot(kk, [s["tracks"][mid]["rad"] for s in ser if mid in s["tracks"]], "b" + sty[t_i % 4], lw=1.4,
                   label=f"memory radial (blocking #{t_i + 1})")
        ax[0].plot(kk, [s["tracks"][mid]["lat"] for s in ser if mid in s["tracks"]], "g" + sty[t_i % 4], lw=1.4,
                   label=f"memory lateral (blocking #{t_i + 1})")
        ax[1].plot(kk, [s["tracks"][mid]["r"] for s in ser if mid in s["tracks"]], "k" + sty[t_i % 4], lw=1.4,
                   label=f"memory radius (blocking #{t_i + 1})")
    for s in ser:
        for x in s["sights"]:
            mk = "^" if x["label"] == CONE else "o"
            fc = "none" if (x["far"] or x["matched"] is False) else ("tab:orange" if x["label"] == CONE else "tab:purple")
            ec = "0.5" if x["far"] else ("tab:orange" if x["label"] == CONE else "tab:purple")
            ax[0].plot(s["k"], x["rad"], mk, mfc=fc, mec=ec, ms=4)
            ax[1].plot(s["k"], x["r"], mk, mfc=fc, mec=ec, ms=4)
    ax[0].plot([], [], "o", mfc="tab:purple", mec="tab:purple", label="sighting radial, pin label, matched")
    ax[0].plot([], [], "^", mfc="tab:orange", mec="tab:orange", label="sighting, cone label, matched")
    ax[0].plot([], [], "o", mfc="none", mec="tab:purple", label="hollow: started a new memory circle")
    ax[0].plot([], [], "o", mfc="none", mec="0.5", label="grey: > 4 m (not in memory)")
    ax[0].set_ylabel("offset to true pin [m]\n(radial + = toward car)", fontsize=8)
    ax[0].legend(fontsize=6, ncol=2, loc="upper left")
    ax[1].axhline(PIN_R, color="0.5", lw=0.8, ls=":")
    ax[1].set_ylabel("radius [m]", fontsize=8)
    ax[1].legend(fontsize=6, loc="upper left")
    ax[2].plot(k, [s["dist"] for s in ser], "k-")
    ax[2].axhline(4.0, color="0.5", ls=":", lw=0.8)
    ax[2].set_ylabel("sensor to pin [m]", fontsize=8)
    d0 = D["log"][A["i0"]]["pose_odom"] - D["log"][A["i0"]]["true_pose"]
    dr = np.array([D["log"][s_["i"]]["pose_odom"] - D["log"][s_["i"]]["true_pose"] - d0 for s_ in ser])
    tw = ax[2].twinx()
    tw.plot(k, np.hypot(dr[:, 0], dr[:, 1]), color="tab:brown", ls="--", lw=1, label="odom drift change xy [m]")
    tw.plot(k, np.degrees(np.abs(dr[:, 2])) / 10, color="tab:brown", ls=":", lw=1, label="odom drift change yaw [deg / 10]")
    tw.set_ylabel("odom drift since window start", fontsize=7, color="tab:brown")
    tw.legend(fontsize=6, loc="upper right")
    ax[3].step(k, [s["n_near"] for s in ser], "m-", where="mid")
    ax[3].set_ylabel("memory circles\nwithin 1 m of pin", fontsize=8)
    c1 = [(s["k"], *s["clr"]) for s in ser if s["clr"] is not None]
    if c1:
        c1 = np.array(c1)
        ax[4].plot(c1[:, 0], c1[:, 1], "b.-", ms=3, label="most clear candidate: clearance to blocking circle #1")
        ax[4].plot(c1[:, 0], c1[:, 2], "k.-", ms=3, label="same candidate: clearance to TRUE pin")
    ax[4].axhline(0.12, color="r", ls="--", lw=0.8, label="0.12 m margin")
    ax[4].set_ylabel("clearance [m]", fontsize=8)
    ax[4].set_xlabel("scan index (red line: braking starts; grey band: blind zone / under the lowest beam; tan: outside FOV)",
                     fontsize=8)
    ax[4].legend(fontsize=6, loc="upper left")
    fig.suptitle(f"R1 {D['meta']['level']} {D['meta']['seed']}: primary pin {A['pin']} at "
                 f"({A['pin_world'][0]:.2f}, {A['pin_world'][1]:.2f}); blocking memory circles {len(A['ids'])}", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def contact(D, A, edges, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 3, figsize=(13, 9))
    for a, (name, i) in zip(ax.ravel(), A["keys"]):
        if i is None:
            a.axis("off")
            a.text(0.5, 0.5, f"{name}: none", ha="center", transform=a.transAxes)
            continue
        panel(a, D, A, i, edges)
        a.set_title(name + "\n" + a.get_title(), fontsize=6.5)
    fig.tight_layout()
    fig.savefig(path, dpi=85)
    plt.close(fig)


def gif(D, A, edges, path, dpi=60):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image
    frames = []
    for i in range(A["i0"], A["i_fin"] + 1):
        fig, ax = plt.subplots(figsize=(6, 6), dpi=dpi)
        panel(ax, D, A, i, edges)
        fig.tight_layout()
        fig.canvas.draw()
        im = Image.frombuffer("RGBA", fig.canvas.get_width_height(), fig.canvas.buffer_rgba())  # type: ignore[attr-defined].convert("RGB")
        frames.append(im.quantize(colors=64))
        plt.close(fig)
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=200, loop=0, optimize=True)
    return path.stat().st_size


def features(D, A):
    ser = A["ser"]
    f = dict(level=D["meta"]["level"], seed=D["meta"]["seed"], window=[D["log"][A["i0"]]["k"], D["log"][A["i_fin"]]["k"]],
             n_blocking=len(A["ids"]), blk=A["blk"], keys={n: (D["log"][i]["k"] if i is not None else None) for n, i in A["keys"]})
    last = ser[-1]
    f["final"] = dict(vis=last["vis"], dist=round(last["dist"], 2), n_near=last["n_near"], clr=last["clr"],
                      tracks={str(m): {k: (round(v, 3) if isinstance(v, float) else v) for k, v in t.items() if k != "c"}
                              for m, t in last["tracks"].items()})
    sg = [x | dict(k=s["k"], dist=round(s["dist"], 2)) for s in ser for x in s["sights"]]
    f["sightings"] = dict(n=len(sg), cone=sum(x["label"] == CONE for x in sg), new=sum(x["matched"] is False for x in sg),
                          far=sum(x["far"] for x in sg),
                          last_near=[{k: (round(v, 3) if isinstance(v, float) else v) for k, v in x.items()}
                                     for x in sg if not x["far"]][-4:])
    f["max_n_near"] = max(s["n_near"] for s in ser)
    f["vis_counts"] = {v: sum(s["vis"] == v for s in ser) for v in ("visible", "blind", "out of FOV")}
    return f


def render():
    OUT.mkdir(parents=True, exist_ok=True)
    feats, sizes = [], {}
    for lv, s in stalls16():
        D = pickle.load(open(WORK / f"{lv}_{s}.pkl", "rb"))
        assert D["meta"]["reproduces"], (lv, s)
        A = analyse(D)
        edges = track_edges(D)
        tag = f"{lv}_{s}"
        timeline(D, A, OUT / f"{tag}_timeline.png")
        contact(D, A, edges, OUT / f"{tag}_contact.png")
        gp = OUT / f"{tag}.gif"
        dpi = 60
        sz = gif(D, A, edges, gp, dpi)
        sizes[tag] = sz
        feats.append(features(D, A))
        print(tag, "window", A["i_fin"] - A["i0"] + 1, "scans, gif", round(sz / 1e6, 2), "MB", flush=True)
    (OUT / "features.json").write_text(json.dumps(feats, indent=1, default=float))
    print("gif total MB", round(sum(sizes.values()) / 1e6, 1))


def index():
    feats = json.load(open(OUT / "features.json"))
    summ = json.load(open(OUT / "summaries.json"))
    meta = json.load(open(WORK / "replay_meta.json"))
    rep = {(m["level"], m["seed"]): m["reproduces"] for m in meta}
    gifs_local = all((OUT / f"{f['level']}_{f['seed']}.gif").exists() for f in feats)
    rows = []
    for f in feats:
        tag = f"{f['level']}_{f['seed']}"
        rows.append(f"<tr><td>{f['seed']}</td><td>{f['level']}</td><td>{'yes' if rep[(f['level'], f['seed'])] else 'NO'}</td>"
                    f"<td>{summ[tag]}</td>"
                    f"<td><a href='{tag}_timeline.png'><img src='{tag}_timeline.png' width='220'></a></td>"
                    f"<td><a href='{tag}_contact.png'><img src='{tag}_contact.png' width='300'></a></td>"
                    f"<td><a href='{tag}.gif'><img src='{tag}.gif' width='200'></a></td></tr>")
    html = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>R1: 16 unexplained real-pin stalls</title>
<style>body{{font-family:-apple-system,Helvetica,sans-serif;font-size:13px;margin:16px}}table{{border-collapse:collapse}}
td,th{{border:1px solid #ccc;padding:4px;vertical-align:top}}td:nth-child(4){{max-width:360px}}</style></head><body>
<h2>R1 (seed 0 B_best, w12): the 16 real-pin stalls that true pins unblock but memory variant (e) does not</h2>
<p>Read-only replays (<code>scripts/fit_viz.py</code>; FIT_DIAG.md section 4). All {sum(rep.values())} of {len(rep)} replays reproduce their R1 rows.
Panels: world frame, +-6 m around the blocking pin; black = true pins; red dots = this scan's LiDAR hits; dashed = this scan's
fitted circles (purple pin / orange cone label); solid = memory circles (thick = the blocking ones; dotted ring = 0.12 m
margin; text = sightings n and radius); grey dots = observed edge points; grey lines = true edges; blue box = car;
candidates grey = rejected, green = safe, thick blue = chosen. Memory circles are drawn where the planner believes they are
(odom drift included). Summaries are what the pictures show; "hypothesis" where not certain.
{'' if gifs_local else '<b>GIFs are local only (git-ignored); the GIF links work on the Mac that rendered them.</b>'}</p>
<table><tr><th>seed</th><th>level</th><th>reproduces</th><th>summary</th><th>timeline</th><th>key scans</th><th>animation</th></tr>
{''.join(rows)}</table></body></html>"""
    (OUT / "index.html").write_text(html)
    print(OUT / "index.html")


if __name__ == "__main__":
    {"replay": replay, "render": render, "index": index}[sys.argv[1]]()
