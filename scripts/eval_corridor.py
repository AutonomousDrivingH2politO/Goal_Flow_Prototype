#!/usr/bin/env python
"""Phase L0 evaluation: corridor planners closed-loop on fixed seeds and noise levels.

    python scripts/eval_corridor.py --seeds 0-499 --levels L0,L1,L2,L3,L4 --workers 8

Planners
  teacher         corridor-lattice, privileged (true scene, plan once)       -- L0 only
  observed        corridor-lattice, observed (noisy LiDAR clusters, event-triggered)
  funnel_priv     corridor-funnel (original design), privileged              -- L0 only
  funnel_obs      corridor-funnel (original design), observed

Writes <out>/results.csv, <out>/plan_times.csv and <out>/summary.md.
"""
from __future__ import annotations

import os

# One BLAS/OpenMP thread per process: workers are parallel already (set before numpy loads;
# spawned workers inherit the environment).
# GFSEM_TORCH_THREADS=default (Mac runner option): leave every thread setting to the libraries' own defaults.
if os.environ.get("GFSEM_TORCH_THREADS") != "default":
    for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        os.environ.setdefault(_v, "1")

import argparse
import csv
import multiprocessing as mp
import sys
import time
from collections import Counter, defaultdict
from functools import lru_cache
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import numpy as np  # noqa: E402

PRIVILEGED = {"teacher", "funnel_priv"}
LABELS = {
    "teacher": "corridor-lattice, privileged (teacher)",
    "observed": "corridor-lattice, observed, pre-L3 (50e9ad9)",
    "observed_stubfix": "corridor-lattice, observed, pre-L3 + goal-line stub fix (a)",
    "observed_stubfix_filter": "(a) + GoalFlow's exact 0.12 m circle filter and near-field memory (memory fix)",
    "observed_stubfix_filter_nofix": "(a) + the same filter with the plain near-field circle memory (no memory fix)",
    "goalflow_final_2ms": "goalflow_final commanding 2.0 m/s (cause test)",
    "observed_l3": "corridor-lattice, observed, stub fix + L3 (b)",
    "observed_l3_noedge": "corridor-lattice, observed, stub fix + L3 without edge memory (c; vs single-scan GoalFlow)",
    "observed_l3_notrack": "corridor-lattice, observed, stub fix + L3 without obstacle tracking (d)",
    "goalflow_l3": "GoalFlow, closed loop (NMS-K3 + safety, shadow off, 1 step, single-scan BEV; near-observation memory)",
    "goalflow_l3_nearobs": "GoalFlow, closed loop (= goalflow_l3; near-observation memory)",
    "goalflow_l3_visgate": "GoalFlow, closed loop (visibility-gate memory; lost the pre-set rule)",
    "goalflow_l3_exact": "GoalFlow, closed loop (goalflow_l3 + exact box-to-point safety filter, 0.12 m)",
    "goalflow_l3_exact_jitter": "GoalFlow, closed loop (exact filter + goal jitter +-0.3 m)",
    "goalflow_l3_exact_refine": "GoalFlow, closed loop (exact filter + 8 gradient steps when no candidate is safe)",
    "goalflow_l3_circles": "GoalFlow, closed loop (exact 0.12 m filter against fitted obstacle circles + circle memory)",
    "goalflow_l3_circles_scanlog": "goalflow_l3_circles with per-scan logging (filter on)",
    "goalflow_l3_circles_filteroff": "goalflow_l3_circles, safety filter off (verdict logged, not applied), memory on",
    "goalflow_l3_circles_entry2": "goalflow_l3_circles + 2-scan entry rule (change a)",
    "goalflow_l3_circles_lambda3": "goalflow_l3_circles + lambda3 consistency (change b)",
    "goalflow_l3_circles_edge": "goalflow_l3_circles + track-edge critic 1.0 (change c)",
    "goalflow_l3_circles_refine": "goalflow_l3_circles + refinement against circles (change d)",
    "goalflow_l3_circles_memfix": "goalflow_l3_circles + memory fix: re-observation replaces, free rays drop (a2)",
    "goalflow_l3_combined": "GoalFlow combined: circles + memory fix (a2) + track-edge critic (c)",
    "goalflow_final": "GoalFlow final (frozen): circles filter + near-field memory + track-edge critic",
    "goalflow_juno": "GoalFlow Juno retrain (goalflow_final settings, distance waypoints; checkpoint in GFSEM_GF_CKPT)",
    "goalflow_juno_phantomfix": "goalflow_juno + Slot 1 phantom fix (DEVIATIONS 2026-12-06)",
    "goalflow_juno_fast": "goalflow_juno + C++ rollout + no shadow samples (simulator-v2 runs, DEVIATIONS 2026-12-06)",
    "observed_l3_nocache": "(b) without the failed-search cache",
    "observed_l3_nohold": "(b) without hold",
    "observed_l3_nocache_nohold": "(b) without cache and hold",
    "observed_l3_nohyst": "(b) without kept-plan hysteresis and fallback",
    "funnel_priv": "corridor-funnel (original design), privileged",
    "funnel_obs": "corridor-funnel (original design), observed",
}


def parse_seeds(s: str) -> list[int]:
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


@lru_cache(maxsize=4)
def _scene(seed: int, preset: str | None = None):
    if preset and preset.startswith("sem_course_v2"):    # course v2 (sim/course_v2.py; cached on disk)
        from gfsem.sim.course_v2 import v2_scene
        return v2_scene(seed, preset)
    if preset:                                           # competition presets (sim/sem.py)
        from gfsem.sim.sem import generate_sem_scene
        return generate_sem_scene(seed, preset)
    from gfsem.sim.scene import generate_scene
    return generate_scene(seed)


_GF = None
_PRESET = [None]                                         # scene preset of this run (for the summary)
_SCFG = [None]                                           # scene config for the planners (preset width; None = default)
LAMBDA3 = 1.29    # from the spread replay (median best-vs-3rd goal-group gap), DEVIATIONS 2026-11-27


def make_planner(name: str):
    global _GF
    gf_variants = {"goalflow_l3": dict(),                     # picked (pre-set rule): near-observation memory
                   "goalflow_l3_nearobs": dict(),             # alias of goalflow_l3 (name used in the smoke test)
                   "goalflow_l3_visgate": dict(visibility_gate=True, memory_obs_range=0.0),   # lost the rule
                   "goalflow_l3_exact": dict(exact_filter=True, safety_margin=0.12),        # exact box-to-point filter
                   "goalflow_l3_exact_jitter": dict(exact_filter=True, safety_margin=0.12, goal_jitter=0.3),
                   "goalflow_l3_exact_refine": dict(exact_filter=True, safety_margin=0.12, refine_steps=8),
                   "goalflow_l3_circles": dict(circle_filter=True, safety_margin=0.12),   # circles, as baseline (a)
                   # model or system? (DEVIATIONS 2026-11-27): same planner with per-scan logging, filter on / off
                   "goalflow_l3_circles_scanlog": dict(circle_filter=True, safety_margin=0.12, log_scans=True),
                   "goalflow_l3_circles_filteroff": dict(circle_filter=True, safety_margin=0.12, log_scans=True,
                                                         filter_off=True),
                   # pre-registered per-change runs (DEVIATIONS 2026-11-27), each alone on top of goalflow_l3_circles
                   "goalflow_l3_circles_entry2": dict(circle_filter=True, safety_margin=0.12, entry_scans=2),
                   "goalflow_l3_circles_lambda3": dict(circle_filter=True, safety_margin=0.12, lambda3=LAMBDA3),
                   "goalflow_l3_circles_edge": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0),
                   "goalflow_l3_circles_refine": dict(circle_filter=True, safety_margin=0.12, refine_steps=8),
                   "goalflow_l3_circles_memfix": dict(circle_filter=True, safety_margin=0.12, mem_fix=True),
                   # combined config (Can, 2026-11-27): (a2) memory fix + (c) edge critic; (a), lambda3 off; (d) out
                   # on its brake-scan latency cost (DEVIATIONS)
                   "goalflow_l3_combined": dict(circle_filter=True, safety_margin=0.12, mem_fix=True, edge_w=1.0),
                   # FROZEN final GoalFlow config (Can, 2026-11-27; DEVIATIONS): circles + track-edge critic, no memory fix
                   "goalflow_final": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0),
                   # Juno-conditions evaluation (DEVIATIONS 2026-12-04): goalflow_final's settings with a retrained
                   # checkpoint (env GFSEM_GF_CKPT, set by --gf-ckpt before the workers start) and distance waypoints
                   "goalflow_juno": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0, waypoints="distance"),
                   "goalflow_juno_fast": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0, waypoints="distance",
                                              rollout_backend="cpp", no_shadow=True),
                   # Slot 1 (DEVIATIONS "SLOT 1 SPEC", 2026-12-06): goalflow_juno + phantom fix
                   "goalflow_juno_phantomfix": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0, waypoints="distance",
                                                    phantom_fix=True),
                   # follow-up cause test (DEVIATIONS 2026-11-28): goalflow_final commanding 2.0 m/s (use --spawn-speed 2.0)
                   "goalflow_final_2ms": dict(circle_filter=True, safety_margin=0.12, edge_w=1.0, speed=2.0)}
    if name == "goalflow_l3_circles_lambda3":
        assert LAMBDA3 is not None, "lambda3 not set yet (spread replay)"
    if name in gf_variants:           # closed-loop GoalFlow, L3 configuration (one model per worker)
        if _GF is None:
            from gfsem.planners.goalflow_planner import GoalFlowPlanner
            kw = dict(gf_variants[name])
            if name in ("goalflow_juno", "goalflow_juno_phantomfix", "goalflow_juno_fast"):
                import os
                kw["ckpt"] = Path(os.environ["GFSEM_GF_CKPT"])
            # network device: auto (MPS on the Mac) unless GFSEM_GF_DEVICE is set (Mac runner, DEVIATIONS "Mac thread setting")
            # split = setting E: network on MPS (auto), rollout / scoring / critics / filter on CPU
            gdev = os.environ.get("GFSEM_GF_DEVICE", "auto")
            if gdev == "split":
                kw["post_device"] = "cpu"
            _GF = GoalFlowPlanner(device="auto" if gdev == "split" else gdev, **kw)
            _GF.name = name
        return _GF
    from gfsem.planners.corridor import CorridorConfig, CorridorPlanner
    from gfsem.planners.corridor_lattice import LatticeCorridorPlanner, l3_config
    from gfsem.sim.closed_loop import CorridorObserved, CorridorPrivileged
    if name == "teacher":
        return CorridorPrivileged(LatticeCorridorPlanner(scfg=_SCFG[0], mode="privileged"), name)
    if name == "observed":            # pre-L3 planner (reproduces 50e9ad9)
        return CorridorObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed"), name)
    if name == "observed_stubfix":    # config (a): pre-L3 + goal-line stub fix (A6)
        return CorridorObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0)), name)
    if name == "observed_stubfix_filter":   # (a) + GoalFlow's safety filter and near-field memory (DEVIATIONS)
        from gfsem.planners.safety_wrap import FilteredObserved
        return FilteredObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0)), name)
    if name == "observed_stubfix_filter_nofix":   # (a)+filter with the plain running-mean memory (follow-up 1)
        from gfsem.planners.safety_wrap import FilteredObserved
        return FilteredObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0)), name,
                                mem_fix=False)
    if name == "observed_l3":         # config (b): stub fix + approved L3 set, no time budget
        return CorridorObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0),
                                                       lcfg=l3_config()), name)
    if name == "observed_l3_noedge":  # config (c): (b) without edge memory (fair vs single-scan GoalFlow BEV)
        return CorridorObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0),
                                                       lcfg=l3_config(edge_memory=False)), name)
    abl = {"observed_l3_nocache": dict(fail_cache_scans=0), "observed_l3_nohold": dict(hold_confirm=1),
           "observed_l3_nocache_nohold": dict(fail_cache_scans=0, hold_confirm=1),
           "observed_l3_nohyst": dict(keep_hysteresis=False, fallback=False)}
    if name in abl:                   # stall ablations of (b)
        return CorridorObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0),
                                                       lcfg=l3_config(**abl[name])), name)
    if name == "observed_l3_notrack": # config (d): (b) without obstacle tracking
        return CorridorObserved(LatticeCorridorPlanner(scfg=_SCFG[0], mode="observed", cfg=CorridorConfig(goal_cut_guard=1.0),
                                                       lcfg=l3_config(tracking=False)), name)
    if name == "funnel_priv":
        return CorridorPrivileged(CorridorPlanner(scfg=_SCFG[0], mode="privileged"), name)
    if name == "funnel_obs":
        return CorridorObserved(CorridorPlanner(scfg=_SCFG[0], mode="observed"), name)
    raise ValueError(name)


def _stall_diag(lb: dict, scene, veh) -> dict:
    """At the last "no safe candidate" scan: best true clearance among the candidates (Juno's box vs the true
    discs); the filter element (circle / point) that flags the truly best candidate: its offset from the nearest true
    obstacle (centre distance for circles) and that candidate's true clearance."""
    import torch
    from gfsem.models.goalflow import observed_collision_exact
    from gfsem.sim.geometry import to_frame
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from eval_selection import path_clearance
    T = to_frame(scene.centres, lb["true_pose"])
    O = torch.zeros(1, scene.n, 3)
    O[0, :, :2] = torch.from_numpy(T)
    O[0, :, 2] = torch.from_numpy(scene.radii)
    S = torch.from_numpy(lb["S"]).float()
    clr = path_clearance(S, O.expand(len(S), -1, -1), torch.full((len(S),), scene.n), veh).numpy()
    i = int(clr.argmax())
    out = {"stall_best_true_clearance": round(float(clr[i]), 3)}
    F = lb["filt"]
    for j in range(len(F)):
        if observed_collision_exact(S[i:i + 1][None], [torch.from_numpy(F[j:j + 1]).float()], 0.12)[0, 0]:
            off = float(np.hypot(*(T - F[j, :2]).T).min()) if scene.n else float("nan")
            out.update(stall_blocker_offset=round(off, 3), stall_blocker_true_clearance=round(float(clr[i]), 3))
            break
    return out


def _scan_rows(planner, scene, veh) -> list:
    """Per scan: was the top-ranked candidate rejected by the filter, its true clearance, and the executed path's true
    clearance (empty if braking); true clearance = Juno's box vs the true obstacle discs at the true pose."""
    import torch
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from eval_selection import path_clearance
    from gfsem.sim.geometry import to_frame
    out = []
    for L in planner.scan_log:
        T = to_frame(scene.centres, L["true_pose"]) if scene.n else np.zeros((0, 2))
        O = torch.zeros(1, max(scene.n, 1), 3)
        O[0, :scene.n, :2] = torch.from_numpy(T)
        O[0, :scene.n, 2] = torch.from_numpy(scene.radii)
        P = [L["top"]] + ([L["exe"]] if L["exe"] is not None else [])
        c = path_clearance(torch.from_numpy(np.stack(P)).float(), O.expand(len(P), -1, -1),
                           torch.full((len(P),), scene.n), veh).numpy()
        out.append((L["k"], int(L["top_rejected"]), round(float(c[0]), 3), int(L["no_safe"]),
                    round(float(c[1]), 3) if len(c) > 1 else "", round(L.get("spread", float("nan")), 4)))
    planner.scan_log = []
    return out


THREAD_VARS = ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS",
               "OPENBLAS_CORETYPE")


def _one_thread():
    """torch threads in every worker: 1 by default (parallelism only through worker processes, DEVIATIONS 2026-12-04;
    the Kaggle notebooks rely on this default). GFSEM_TORCH_THREADS=n sets n threads; GFSEM_TORCH_THREADS=default
    leaves torch's own choice (Mac runner, DEVIATIONS "Mac thread setting")."""
    want = os.environ.get("GFSEM_TORCH_THREADS", "1")
    if want == "default":
        return
    try:
        import torch
        if torch.get_num_threads() != int(want):
            torch.set_num_threads(int(want))
    except ImportError:
        pass


def _worker_env(_=None) -> dict:
    _one_thread()
    import torch
    return {"torch_threads_in_worker": torch.get_num_threads(), "GFSEM_TORCH_THREADS": os.environ.get("GFSEM_TORCH_THREADS"),
            "GFSEM_GF_DEVICE": os.environ.get("GFSEM_GF_DEVICE", "auto"),
            **{v: os.environ.get(v) for v in THREAD_VARS}}


def run_env(workers: int) -> dict:
    """CPU model, library versions and thread settings (main process and one worker), for each run's output."""
    import platform
    import subprocess
    import numpy
    import scipy
    info = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "python": sys.version.split()[0],
            "platform": platform.platform(), "cpu_count": os.cpu_count(), "workers": workers,
            "numpy": numpy.__version__, "scipy": scipy.__version__}
    for mod in ("cv2", "torch"):
        try:
            info[mod] = __import__(mod).__version__
        except ImportError:
            info[mod] = None
    try:
        info["lscpu"] = subprocess.run(["lscpu"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        info["lscpu"] = subprocess.run(["sysctl", "-n", "machdep.cpu.brand_string"], capture_output=True,
                                       text=True).stdout.strip() if sys.platform == "darwin" else None
    info["env_main"] = {v: os.environ.get(v) for v in THREAD_VARS}
    with mp.get_context("spawn").Pool(1) as p:
        info["env_worker"] = p.apply(_worker_env)
    return info


def run_one(job: tuple) -> dict:
    _one_thread()
    from dataclasses import replace as _replace0
    from gfsem.sim.closed_loop import run_episode
    from gfsem.sim.config import LidarConfig, SimConfig
    name, seed, level = job[:3]
    mount = job[3] if len(job) > 3 else "front_axle"
    speed_mode = job[4] if len(job) > 4 else "constant"
    spawn_speed = job[5] if len(job) > 5 else None
    preset = job[6] if len(job) > 6 else None
    slow_mode = job[7] if len(job) > 7 else "brake"
    beams = job[8] if len(job) > 8 else "default"
    odometry = job[9] if len(job) > 9 else "additive"     # old-style job tuples = simulator v1
    maploc = job[10] if len(job) > 10 else "odom"         # job tuples without it = map quantities through odometry (v1 / v2)
    coast_decel = job[11] if len(job) > 11 else None      # course v2 sensitivity: coast deceleration override [m/s^2]
    noise = level
    if beams == "emx":                                   # EMX beam pattern (0.08 deg) on the level's noise
        from dataclasses import replace as _rpn
        from gfsem.sim.config import NOISE_LEVELS
        noise = _rpn(NOISE_LEVELS[level], h_step_deg=0.08)
    scene = _scene(seed, preset)
    v2 = bool(preset) and preset.startswith("sem_course_v2")
    if v2:
        from gfsem.sim.course_v2 import v2_scene_config
        _SCFG[0] = v2_scene_config(preset)
    elif preset:                                         # planners use the layout's width (per-event parameter)
        from gfsem.sim.sem import sem_scene_config
        _SCFG[0] = sem_scene_config(preset)
    else:
        _SCFG[0] = None
    P = make_planner(name)
    if hasattr(P, "rc"):                                 # GoalFlow's raster: edge fill at the layout's width
        from dataclasses import replace as _rp
        P.rc = _rp(P.rc, track_width=_SCFG[0].track_width if _SCFG[0] is not None else 12.0)
    if hasattr(P, "lidar"):
        P.lidar = LidarConfig.with_mount(mount)          # GoalFlow's visibility guard uses the run's mount
        if v2:
            from gfsem.sim.course_v2 import V2Config
            P.lidar = _replace0(P.lidar, max_range=V2Config().lidar_max_range)
    gf = name.startswith("goalflow")
    from dataclasses import replace as _replace
    from gfsem.sim.config import ControllerConfig, JunoSpeedConfig, SceneConfig
    ctl = (ControllerConfig(speed_mode="juno_bangbang", juno=JunoSpeedConfig(brake_delay=0.0))
           if speed_mode == "juno_bangbang_nobrakedelay" else ControllerConfig(speed_mode=speed_mode))
    scfg = SceneConfig.from_yaml()
    if spawn_speed is not None:
        scfg = _replace(scfg, spawn_speed=spawn_speed, target_speed=spawn_speed)
    simcfg = SimConfig(lidar=LidarConfig.with_mount(mount), control=ctl, scene=scfg)
    _last_brake = [False]
    _plan = P.plan

    def _rec_plan(*args, **kw):                      # remember the last command (brake or not) before the episode ends
        res = _plan(*args, **kw)
        _last_brake[0] = bool(res.brake)
        return res
    P.plan = _rec_plan
    sem_m = None
    try:
        if v2:                                           # course v2: handovers, receding goal, camera edges
            from gfsem.sim.course_v2 import run_episode_v2
            from gfsem.sim.sem import SemConfig
            jc = JunoSpeedConfig() if coast_decel is None else JunoSpeedConfig(d_coast=float(coast_decel))
            simcfg = SimConfig(lidar=LidarConfig.with_mount(mount),
                               control=ControllerConfig(speed_mode="juno_bangbang", juno=jc), scene=scfg)
            r, sem_m = run_episode_v2(scene, P, noise, simcfg, SemConfig(slow_mode=slow_mode), record=gf,
                                      odometry=odometry, maploc=maploc)
        elif preset:                                     # slow_not_stop + Juno dynamics + stop line + 30 s stall limit
            from gfsem.sim.sem import SemConfig, run_episode_sem
            simcfg = SimConfig(lidar=LidarConfig.with_mount(mount),
                               control=ControllerConfig(speed_mode="juno_bangbang"), scene=scfg)
            r, sem_m = run_episode_sem(scene, P, noise, simcfg, SemConfig(slow_mode=slow_mode), record=gf,
                                        odometry=odometry, maploc=maploc)
        else:
            r = run_episode(scene, P, noise, simcfg, record=gf, odometry=odometry, maploc=maploc)
    finally:
        del P.plan

    row = r.row()
    row["mount"] = mount
    row["speed_mode"] = speed_mode
    row["brake_at_end"] = _last_brake[0]               # last planner command before the end (contact) was a brake
    row["scene_preset"] = preset or ""
    row["beams"] = beams
    row["odometry"] = odometry                         # simulator v1 = additive, v2 = rigid (DEVIATIONS 2026-12-06)
    row["maploc"] = maploc                             # v1 / v2 = odom, v3 = bounded (DEVIATIONS 2026-12-07)
    if name in ("goalflow_juno", "goalflow_juno_phantomfix", "goalflow_juno_fast"):
        import os
        row["checkpoint"] = os.environ.get("GFSEM_GF_CKPT_LABEL", os.environ.get("GFSEM_GF_CKPT", ""))
    if sem_m is not None:
        row["slow_mode"] = slow_mode
        row.update({k: (round(v, 3) if isinstance(v, float) else v) for k, v in sem_m.items()})
    inner = getattr(P, "p", P)
    stats = getattr(inner, "stats", [])
    if gf:
        from gfsem.planners.goalflow_planner import collision_cause
        from gfsem.sim.config import SimConfig
        cfg = simcfg
        row["collision_cause"] = (collision_cause(inner, scene, r.trajectory[-1, :3], cfg.vehicle, cfg.lidar)
                                  if r.outcome == "collision" else "")
        row["stall_best_true_clearance"] = ""
        row["stall_blocker_offset"] = ""
        row["stall_blocker_true_clearance"] = ""
        if r.outcome in STALL_OUTCOMES and getattr(inner, "last_brake", None):
            row.update(_stall_diag(inner.last_brake, scene, cfg.vehicle))
        row["scan_log"] = _scan_rows(inner, scene, cfg.vehicle) if getattr(inner, "log_scans", False) else []
    row["layout"] = scene.layout
    row["fail_cause"] = ";".join(f"{k}" for k in getattr(inner, "fail_causes", {}) or [])
    row["triggers"] = dict(Counter(t for t, _ in stats))
    row["plan_times"] = stats
    row["plan_expansions"] = list(getattr(inner, "expansions", []))
    ev = getattr(inner, "events", {}) or {}
    row["guard_refusals"] = int(ev.get("guard_refusal", 0))       # goal-cut guard: brake instead of a bad line
    row["no_edges_brakes"] = int(ev.get("no_edges", 0))
    row["cache_skipped_scans"] = int(ev.get("cache_hit", 0))      # replans skipped by the failed-search cache
    row["hold_scans"] = int(ev.get("hold", 0))                    # plans found but held (waiting for confirmation)
    row["held_scans"] = int(ev.get("held_scans", 0))              # scans spent braked / held since a brake
    row["events"] = " ".join(f"{k}:{v}" for k, v in sorted(ev.items()))
    row["kappa_levels"] = " ".join(f"{k:.2f}" for k in getattr(inner, "kappa_log", []))
    return row


# "stalled" column: the generic loop's stopped / timeout and the competition loop's 30 s stall limit (outcome "stalled";
# before 2026-11-29 the column missed the latter and read 0.0 for every scene-preset run)
STALL_OUTCOMES = ("stopped", "timeout", "stalled")


def pct(x) -> str:
    return f"{100 * np.mean(x):.1f}" if len(x) else "-"


def summarise(rows: list[dict], out: Path, seeds: list[int], levels: list[str], elapsed: float):
    by = defaultdict(list)
    for r in rows:
        by[(r["planner"], r["noise"])].append(r)
    L = []
    L.append("# Phase L0: corridor planners in closed loop\n")
    L.append(f"Seeds {seeds[0]}-{seeds[-1]} ({len(seeds)} scenes), generated by `generate_scene(seed)`; "
             f"wall time {elapsed / 60:.1f} min. Produced by `scripts/eval_corridor.py`.\n")
    feas = {}                                            # per seed, from the rows (same as regenerating the scenes)
    for r in rows:
        feas[r["seed"]] = bool(r["feasible"])
    n_feas = sum(feas.get(s, False) for s in seeds)
    L.append(f"Oracle-feasible scenes: {n_feas} of {len(seeds)}; the rest have no route "
             "(correct behaviour: stop without collision).\n")
    L.append("Feasible-scene outcomes (% of feasible scenes) and no-route braking (% of no-route scenes).\n")
    L.append("| planner | noise | success | collision | track exit | stalled | correct brake (no-route) | "
             "door flips / run | min clearance p5 [m] | peak lat. acc. p95 [m/s²] | time to goal [s] |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for name in LABELS:
        for lvl in levels:
            rs = by.get((name, lvl))
            if not rs:
                continue
            f = [r for r in rs if r["feasible"]]
            nf = [r for r in rs if not r["feasible"]]
            succ = [r for r in f if r["success"]]
            L.append(
                f"| {LABELS[name]} | {lvl} | {pct([r['success'] for r in f])} "
                f"| {pct([r['outcome'] == 'collision' for r in f])} | {pct([r['outcome'] == 'exit' for r in f])} "
                f"| {pct([r['outcome'] in STALL_OUTCOMES for r in f])} "
                f"| {pct([r['outcome'] in STALL_OUTCOMES for r in nf])} ({len(nf)}) "
                f"| {np.mean([r['flips'] for r in rs]):.2f} "
                f"| {np.percentile([r['min_clearance'] for r in rs if np.isfinite(r['min_clearance'])], 5):.2f} "
                f"| {np.percentile([r['peak_lat_acc'] for r in rs], 95):.2f} "
                f"| {np.mean([r['time'] for r in succ]) if succ else float('nan'):.1f} |")
    if (_PRESET[0] or "").startswith("sem_course_v2"):
        L.append("\n## Course v2 (DEVIATIONS \"COURSE V2 FINAL SPEC\" and \"COURSE V2 DECISIONS\")\n")
        L.append("Success = no collision / exit, both handovers, stop within 3.5 m before the stop line. Composite score: "
                 "collision -100, exit -50, stalled / timeout / stop_miss -20, success +1. Road mode 12 km/h; coasting from the "
                 "first pin within 40 m of the front bumper; planning handover at 11 m from the front bumper. Feasible "
                 "scenes.\n")
        L.append("| planner | noise | stop_miss | entry handover | exit handover | hand-backs / run | stop ok | "
                 "front bumper to first pin at coast start / at handover, median [m] | speed at handover, median (p10-p90) "
                 "[km/h] | above 8 km/h at handover | speed at first pin, median [km/h] | above 8 km/h at first pin | "
                 "camera age mean / max [s] | score mean |")
        L.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")

        def fin(rs, k):
            return [r[k] for r in rs if isinstance(r.get(k), (int, float)) and np.isfinite(r[k])]

        def med(x):
            return f"{np.median(x):.1f}" if x else "-"
        for name in LABELS:
            for lvl in levels:
                f = [r for r in by.get((name, lvl), []) if r["feasible"]]
                if not f or "entry_handover" not in f[0]:
                    continue
                ve, vp = fin(f, "v_entry_kmh"), fin(f, "v_first_pin_kmh")
                am, ax = fin(f, "cam_age_mean"), fin(f, "cam_age_max")
                fe = [r for r in f if r["entry_handover"]]
                fp = [r for r in f if isinstance(r.get("v_first_pin_kmh"), float) and np.isfinite(r["v_first_pin_kmh"])]
                L.append(f"| {LABELS[name]} | {lvl} | {pct([r['outcome'] == 'stop_miss' for r in f])} "
                         f"| {pct([r['entry_handover'] for r in f])} | {pct([r['exit_handover'] for r in f])} "
                         f"| {np.mean([r['hand_backs'] for r in f]):.2f} | {pct([r['stop_ok'] for r in f])} "
                         f"| {med(fin(f, 'coast_pin_dist'))} / {med(fin(f, 'entry_pin_dist'))} "
                         f"| {med(ve)} ({np.percentile(ve, 10) if ve else float('nan'):.1f}-"
                         f"{np.percentile(ve, 90) if ve else float('nan'):.1f}) "
                         f"| {pct([r['entry_above_8'] for r in fe])} | {med(vp)} | {pct([r['first_pin_above_8'] for r in fp])} "
                         f"| {np.mean(am) if am else float('nan'):.3f} / {np.max(ax) if ax else float('nan'):.3f} "
                         f"| {np.mean([r['score'] for r in f]):.2f} |")
    # planning time
    L.append("\n## Planning time per call (this machine, single core, Python; not Orin numbers)\n")
    L.append("| planner | noise | calls / run | mean [ms] | p95 [ms] | max [ms] | non-keep calls / run | "
             "non-keep mean [ms] | non-keep p95 [ms] | triggers |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for name in LABELS:
        for lvl in levels:
            rs = by.get((name, lvl))
            if not rs:
                continue
            allt = [m for r in rs for _, m in r["plan_times"]]
            if not allt:   # funnel: no per-call stats, use the episode mean
                allt = [r["plan_ms"] for r in rs]
                L.append(f"| {LABELS[name]} | {lvl} | {np.mean([r['n_replans'] for r in rs]):.0f} "
                         f"| {np.mean(allt):.1f} (episode means) | - | - | - | - | - | every call plans |")
                continue
            nk = [m for r in rs for t, m in r["plan_times"] if t != "keep"]
            trig = Counter()
            for r in rs:
                trig.update(r["triggers"])
            tr = ", ".join(f"{k} {v / len(rs):.1f}" for k, v in sorted(trig.items()))
            L.append(f"| {LABELS[name]} | {lvl} | {len(allt) / len(rs):.0f} | {np.mean(allt):.1f} "
                     f"| {np.percentile(allt, 95):.1f} | {np.max(allt):.0f} | {len(nk) / len(rs):.1f} "
                     f"| {np.mean(nk) if nk else 0:.1f} | {np.percentile(nk, 95) if nk else 0:.1f} | {tr} /run |")
    # goal-cut guard refusals (observed configs): brakes because no observed edge reaches past the car's front
    L.append("\n## Goal-cut guard refusals and no-edge brakes (observed configs)\n")
    L.append("| planner | noise | episodes with a refusal | refusal brakes / run | no-edge brakes / run |")
    L.append("|---|---|---|---|---|")
    for name in LABELS:
        for lvl in levels:
            rs = by.get((name, lvl))
            if not rs or "guard_refusals" not in rs[0]:
                continue
            L.append(f"| {LABELS[name]} | {lvl} | {sum(r['guard_refusals'] > 0 for r in rs)} / {len(rs)} "
                     f"| {np.mean([r['guard_refusals'] for r in rs]):.2f} | {np.mean([r['no_edges_brakes'] for r in rs]):.2f} |")
    # teacher failures
    for name in ("teacher", "funnel_priv"):
        rs = by.get((name, "L0"), [])
        fails = [r for r in rs if r["feasible"] and not r["success"]]
        if rs:
            f = [r for r in rs if r["feasible"]]
            L.append(f"\n## {LABELS[name]}: {len(f) - len(fails)}/{len(f)} feasible scenes succeed "
                     f"({pct([r['success'] for r in f])}%)\n")
            lv = Counter(r["kappa_levels"].split()[0] for r in rs if r.get("kappa_levels"))
            if lv:
                L.append("Curvature level the first plan needed (fraction of kappa_max): "
                         + ", ".join(f"{k}: {v}" for k, v in sorted(lv.items())) + "\n")
            for r in fails:
                L.append(f"- seed {r['seed']} ({r['layout']}): {r['outcome']} at {r['time']:.1f} s"
                         + (f"; {r['fail_cause']}" if r["fail_cause"] else ""))
    (out / "summary.md").write_text("\n".join(L) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="0-499")
    ap.add_argument("--levels", default="L0,L1,L2,L3,L4")
    ap.add_argument("--planners", default="teacher,observed,funnel_priv,funnel_obs")
    ap.add_argument("--workers", type=int, default=max(1, mp.cpu_count() - 1))
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/l0"))
    ap.add_argument("--l3", action="store_true", help="run 'observed' as config (b): stub fix + approved L3 set")
    ap.add_argument("--mount", default="front_axle", help="LiDAR mount preset (gfsem.sim.config.LIDAR_MOUNTS)")
    ap.add_argument("--spawn-speed", type=float, default=None, help="spawn and initial target speed (default: scene)")
    ap.add_argument("--coast-decel", type=float, default=None,
                    help="course v2 only: coast deceleration override [m/s^2] (sensitivity; default JunoSpeedConfig 0.1)")
    ap.add_argument("--scene-preset", default=None, choices=(None, "sem_course_w12", "sem_course_w14", "sem_course_v2_w12",
                                                             "sem_course_v2_w14"),
                    help="competition scenes + slow_not_stop + stop line + 30 s stall limit (sim/sem.py)")
    ap.add_argument("--gf-ckpt", default=None, help="goalflow_juno: checkpoint file (goalflow_B_best.pt / goalflow_B.pt)")
    ap.add_argument("--gf-ckpt-label", default=None, help="goalflow_juno: label written to each row (e.g. seed0/B_best)")
    ap.add_argument("--beams", default="default", choices=("default", "emx"),
                    help="horizontal beam step: the level's (0.2 deg) or the EMX's 0.08 deg on the level's noise")
    ap.add_argument("--odometry", default="rigid", choices=("rigid", "additive"),
                    help="believed-pose model: rigid = simulator v2 (default), additive = simulator v1 (R1 / R2 / R7 and earlier)")
    ap.add_argument("--maploc", default="bounded", choices=("bounded", "odom"),
                    help="map-placed quantities (goal / stop line, ego_state, track fallback): bounded = simulator v3 "
                         "(default; with --odometry rigid), odom = through the odometry belief (v1 / v2)")
    ap.add_argument("--slow-mode", default="brake", choices=("brake", "coast"), help="slowing to 4 km/h (slow_not_stop)")
    ap.add_argument("--speed-mode", default="constant", choices=("constant", "juno_bangbang", "juno_bangbang_nobrakedelay"),
                    help="constant 3 m/s (all results so far) or Juno's bang-bang valve control (placeholders)")
    a = ap.parse_args()
    if a.l3:
        a.planners = ",".join("observed_l3" if p == "observed" else p for p in a.planners.split(","))
    seeds = parse_seeds(a.seeds)
    _PRESET[0] = a.scene_preset
    if a.gf_ckpt:                                        # read by make_planner in every (spawned) worker
        import os
        os.environ["GFSEM_GF_CKPT"] = str(Path(a.gf_ckpt).resolve())
        os.environ["GFSEM_GF_CKPT_LABEL"] = a.gf_ckpt_label or str(a.gf_ckpt)
    levels = a.levels.split(",")
    jobs = []
    for name in a.planners.split(","):
        for lvl in (["L0"] if name in PRIVILEGED else levels):
            jobs += [(name, s, lvl, a.mount, a.speed_mode, a.spawn_speed, a.scene_preset, a.slow_mode, a.beams,
                      a.odometry, a.maploc) + ((a.coast_decel,) if a.coast_decel is not None else ()) for s in seeds]
    a.out.mkdir(parents=True, exist_ok=True)
    # one run per output folder (house rule): refuse if a live process holds the lock; replace a stale one
    import os
    lock = a.out / "RUNNING.lock"
    if lock.exists():
        try:
            pid = int(lock.read_text().split()[0])
            os.kill(pid, 0)
            raise SystemExit(f"{a.out} is in use by pid {pid} (RUNNING.lock); not starting a second run")
        except (ValueError, ProcessLookupError, PermissionError, IndexError):
            pass                                   # stale lock
    lock.write_text(f"{os.getpid()} {time.ctime()} {' '.join(sys.argv)}\n")
    try:
        _main_body(a, jobs, seeds, levels)
    finally:
        lock.unlink(missing_ok=True)


def _jsonable(v):
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    if isinstance(v, (np.bool_,)):
        return bool(v)
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.floating):
        return float(v)
    return v


def _main_body(a, jobs, seeds, levels):
    """Each finished episode is appended to rows.jsonl at once (flushed); a rerun into the same folder skips the
    episodes already there (resumable shards). results.csv / summary.md are written when all jobs are done."""
    import json
    t0 = time.time()
    rows = []
    jl = a.out / "rows.jsonl"
    if jl.exists():
        for line in jl.read_text().splitlines():
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:                 # a line cut by a kill: dropped, the episode reruns
                pass
        done = {(r["planner"], r["seed"], r["noise"]) for r in rows}
        jobs = [j for j in jobs if (j[0], j[1], j[2]) not in done]
        print(f"resume: {len(rows)} episodes already in rows.jsonl, {len(jobs)} to run", flush=True)
    if rows:                                              # rewrite cleanly (drops a cut last line)
        jl.write_text("".join(json.dumps(r) + "\n" for r in rows))
    with open(a.out / "run_env.jsonl", "a") as fe:          # one line per (re)start of this output folder
        fe.write(json.dumps(run_env(a.workers)) + "\n")
    ctx = mp.get_context("spawn")
    with ctx.Pool(a.workers) as pool, open(jl, "a") as fj:
        for i, r in enumerate(pool.imap_unordered(run_one, jobs, chunksize=1)):
            r = _jsonable(r)
            fj.write(json.dumps(r) + "\n")
            fj.flush()
            rows.append(r)
            if (i + 1) % 50 == 0:
                print(f"{i + 1}/{len(jobs)} episodes, {time.time() - t0:.0f}s", flush=True)
    elapsed = time.time() - t0
    rows.sort(key=lambda r: (r["planner"], r["noise"], r["seed"]))
    keys = [k for k in rows[0] if k not in ("plan_times", "plan_expansions", "triggers", "scan_log")] + ["triggers"]
    with open(a.out / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({**r, "triggers": " ".join(f"{k}:{v}" for k, v in r["triggers"].items())})
    with open(a.out / "plan_times.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["planner", "noise", "seed", "trigger", "ms", "expansions"])
        for r in rows:
            ex = r.get("plan_expansions") or [""] * len(r["plan_times"])
            for (t, m), e in zip(r["plan_times"], ex):
                w.writerow([r["planner"], r["noise"], r["seed"], t, f"{m:.2f}", e])
    if any(r.get("scan_log") for r in rows):          # per-scan log (model-or-system study)
        with open(a.out / "scans.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["planner", "noise", "seed", "k", "top_rejected", "top_true_clearance", "brake",
                        "executed_true_clearance", "top3_goal_score_spread"])
            for r in rows:
                for s in r.get("scan_log") or []:
                    w.writerow([r["planner"], r["noise"], r["seed"], *s])
    summarise(rows, a.out, seeds, levels, elapsed)
    print((a.out / "summary.md").read_text())


if __name__ == "__main__":
    main()
