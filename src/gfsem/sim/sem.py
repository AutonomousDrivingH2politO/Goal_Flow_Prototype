"""Competition-conditions simulation (DEVIATIONS "Juno-conditions track", amendments 1-2; pre-registered 2026-11-28).

* Scene presets ``sem_course_w12`` / ``sem_course_w14`` (generic track): 25 m obstacle sector, 12 / 14 m wide, 8-12
  pins (radius 0.225 m, height 1.10 m; estimate), no cones as obstacles; orange edge-marker cones just outside the edge
  in a share of scenes (boundary, not obstacles); one stop line inside the sector with a stop-sign post and board at the
  side (seen by the LiDAR; the board's lower edge is 0.5-1.0 m above the track).
  Source: Shell Eco-marathon 2026 Autonomous Competition Rules, Chapter IV, Art. 406-408; sector size and width: Can.
* Speed policy ``slow_not_stop`` with Juno's valve dynamics (``JunoPolicySpeed``): nominal 6-8 km/h band when the plan is
  safe; 4 km/h while uncertain (the planner would brake) following the last accepted plan; emergency brake only if the
  followed path comes within 0.12 m of an observed obstacle circle inside the stopping distance.
* ``run_episode_sem``: closed loop with the mandatory stop at the stop line (stop within 3.5 m before it, hold 1 s), the
  30 s stationary limit (rule 407f) and the competition metrics. The frozen ``run_episode`` is untouched.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, replace

import numpy as np

from .config import CONE, NOISE_LEVELS, OTHER, NoiseLevel, SceneConfig, SimConfig
from .geometry import box_circle_clearance, footprint_corners, from_frame, to_frame
from .lidar import scan
from .scene import Scene, generate_scene
from .vehicle import VehicleState, pure_pursuit, step

SCENE_PRESETS = {"sem_course_w12": 12.0, "sem_course_w14": 14.0}


@dataclass(frozen=True)
class SemConfig:
    # trackside objects (estimates)
    p_edge_markers: float = 0.5           # share of scenes with orange edge-marker cones
    n_markers: tuple[int, int] = (1, 6)
    stop_frac: tuple[float, float] = (0.4, 0.6)   # stop line position as a fraction of the obstacle sector
    board_width: float = 0.6
    board_height: float = 0.6
    board_bottom: tuple[float, float] = (0.5, 1.0)
    board_offset: tuple[float, float] = (0.3, 1.0)  # post this far outside the edge (beyond the board's half width)
    post_radius: float = 0.03
    board_link: float = 0.05              # board modelled as a chain of circles of this radius
    # stop line and episode limits (rules)
    stop_window: float = 3.5              # complete stop within this distance before the line
    stop_target: float = 1.0              # the policy aims to stop with the front bumper this far before the line
    stop_hold: float = 1.0                # stationary time at the line before continuing
    stall_limit: float = 30.0             # failure if stationary longer than this at any point (rule 407f)
    time_limit: float = 120.0
    # speed policy (placeholders, assumptions)
    v_slow: float = 1.11                  # 4 km/h
    v_slow_lo: float = 0.97               # valve band in slow mode (3.5-4 km/h)
    slow_mode: str = "brake"              # "brake": light braking down to 4 km/h; "coast": valve closed only
    d_light: float = 0.5                  # m/s^2 light braking (assumption)
    scan_latency: float = 0.1             # s, perception latency in the stopping distance
    margin: float = 0.12                  # emergency-brake clearance
    track_path_len: float = 12.0          # "track direction" path when no plan was accepted yet


def sem_scene_config(preset: str, base: SceneConfig | None = None) -> SceneConfig:
    w = SCENE_PRESETS[preset]
    base = base or SceneConfig.from_yaml()
    return replace(base, track_width=w, field_length=25.0, n_bollards=(8, 12), n_cones=(0, 0))


def generate_sem_scene(seed: int, preset: str, sem: SemConfig = SemConfig()) -> Scene:
    """The generic scene generator with the preset's sector, then trackside objects and the stop line from a separate
    random stream (so the pin layout is the generator's own)."""
    sc = generate_scene(seed, sem_scene_config(preset))
    rng = np.random.default_rng([seed, 77])
    tr = sc.track
    h = tr.width / 2
    C, R, H, B, K = [], [], [], [], []
    s0, s1 = sc.s_field
    if rng.random() < sem.p_edge_markers:
        for _ in range(int(rng.integers(sem.n_markers[0], sem.n_markers[1] + 1))):
            s = float(rng.uniform(0.0, sc.s_goal + 5.0))
            d = float(rng.choice([-1.0, 1.0])) * (h + 0.25 + 0.02)          # just outside the edge
            C.append(tr.point(s, d)); R.append(0.25); H.append(0.40); B.append(0.0); K.append(CONE)
    s_stop = float(s0 + rng.uniform(*sem.stop_frac) * (s1 - s0))
    side = float(rng.choice([-1.0, 1.0]))
    d_post = side * (h + sem.board_width / 2 + float(rng.uniform(*sem.board_offset)))
    bottom = float(rng.uniform(*sem.board_bottom))
    top = bottom + sem.board_height
    C.append(tr.point(s_stop, d_post)); R.append(sem.post_radius); H.append(top); B.append(0.0); K.append(OTHER)
    n_link = int(round(sem.board_width / (2 * sem.board_link)))
    for dd in np.linspace(-sem.board_width / 2 + sem.board_link, sem.board_width / 2 - sem.board_link, n_link):
        C.append(tr.point(s_stop, d_post + dd)); R.append(sem.board_link); H.append(top); B.append(bottom)
        K.append(OTHER)
    sc.side = dict(centres=np.asarray(C, float).reshape(-1, 2), radii=np.asarray(R, float), heights=np.asarray(H, float),
                   bottoms=np.asarray(B, float), classes=np.asarray(K, np.int8))
    sc.s_stop = s_stop
    return sc


class JunoPolicySpeed:
    """Juno's valve bang-bang with modes: "nominal" (6-8 km/h band), "slow" (4 km/h; down there by light braking or by
    coasting), "brake" (full brake: emergency or stop line). Valve and brake commands pass through their delays."""

    def __init__(self, jc, sem: SemConfig, dt: float):
        self.c, self.s, self.dt = jc, sem, dt
        self.valve = [False] * max(1, round(jc.valve_delay / dt))
        self.brk = [0.0] * max(1, round(jc.brake_delay / dt)) if jc.brake_delay > 0 else None
        self.want_open = False
        self.braking = False
        self.cmd = None                                  # commanded braking this step: None / "light" / "full"

    def target(self, v: float, mode: str) -> float:
        c, s = self.c, self.s
        decel = 0.0
        if mode == "nominal":
            lo, hi = c.v_lo, c.v_hi
        elif mode == "slow":
            lo, hi = s.v_slow_lo, s.v_slow
            if v > s.v_slow and s.slow_mode == "brake":
                decel = s.d_light
        else:                                            # "brake"
            lo = hi = -1.0
            decel = c.d_brake
        if v >= hi:
            self.want_open = False
        elif v <= lo:
            self.want_open = True
        self.cmd = None if decel == 0.0 else ("full" if mode == "brake" else "light")
        self.valve.append(self.want_open and decel == 0.0)
        valve_on = self.valve.pop(0)
        if self.brk is None:
            d_on = decel
        else:
            self.brk.append(decel)
            d_on = self.brk.pop(0)
        self.braking = d_on > 0
        a = -d_on if d_on > 0 else (c.a_open if valve_on else -c.d_coast)
        return max(0.0, v + a * self.dt)


def _track_path(track, belief, length: float, step_m: float = 0.5) -> np.ndarray:
    """Track-direction path in the odom frame: parallel to the centreline at the current lateral offset."""
    s, d = track.frenet(belief[:2])
    ss = float(s) + np.arange(0.0, length + step_m, step_m)
    p = track.point(ss, np.full_like(ss, float(d)))
    yaw = track.heading(ss)
    return np.c_[p, yaw]


def _executed(path_odom, belief, v, steer, dist, ctl, veh, idx0=0) -> np.ndarray:
    """Pure pursuit + vehicle model along ``path_odom`` at constant speed ``v`` for ``dist`` m; poses (odom frame)."""
    st = VehicleState(belief[0], belief[1], belief[2], max(v, 0.3), steer)
    out, s, idx = [], 0.0, idx0
    for _ in range(int(math.ceil(dist / (max(v, 0.3) * ctl.dt))) + 1):
        delta, idx = pure_pursuit(st.x, st.y, st.yaw, path_odom, ctl.lookahead, veh.wheelbase, idx)
        nxt = step(st, max(v, 0.3), delta, ctl.dt, veh)
        s += math.hypot(nxt.x - st.x, nxt.y - st.y)
        st = nxt
        out.append((st.x, st.y, st.yaw))
        if s >= dist:
            break
    return np.asarray(out)


def _circles(planner, obs, scene, true_pose, ccfg, scfg):
    """Observed obstacle circles (ego frame) for the emergency check: the planner's own circle set if it has one,
    the true pins for the privileged teacher, else this scan's clusters."""
    inner = getattr(planner, "p", planner)
    if getattr(planner, "last_circles", None) is not None:
        return np.asarray(planner.last_circles, float).reshape(-1, 3)
    fp = getattr(inner, "filter_points", None)
    if fp is not None and getattr(inner, "circle_filter", False):
        return np.asarray(fp, float).reshape(-1, 3)
    if getattr(planner, "name", "") == "teacher" or getattr(inner, "mode", "") == "privileged":
        if not scene.n:
            return np.zeros((0, 3))
        return np.c_[to_frame(scene.centres, true_pose), scene.radii]
    from ..planners.corridor import cluster_obstacles
    C, R, _ = cluster_obstacles(obs, ccfg, scfg)
    return np.c_[np.asarray(C, float).reshape(-1, 2), np.asarray(R, float)] if len(C) else np.zeros((0, 3))


def run_episode_sem(scene: Scene, planner, noise: NoiseLevel | str = "L0", cfg: SimConfig | None = None,
                    sem: SemConfig = SemConfig(), noise_seed: int | None = None, record: bool = False,
                    drift_ref_ds: float = 0.30, odometry: str = "additive", maploc: str = "odom", maploc_sigma=None):
    """Closed loop under competition conditions (slow_not_stop + Juno dynamics + stop line + 30 s stall limit).
    ``odometry``: "additive" (simulator v1, the default for every existing caller) or "rigid" (simulator v2; see
    sim/odometry.py). ``maploc``: "odom" (v1 / v2, default) or "bounded" (simulator v3; sim/maploc.py): the goal line,
    stop line, ego_state and track-direction fallback go through the map pose; ``maploc_sigma`` overrides the level's
    sigmas (tests). Returns (EpisodeResult, metrics dict)."""
    from .maploc import MapLoc
    from .odometry import Odometry
    from ..planners.corridor import CorridorConfig
    from .closed_loop import EpisodeResult, poses_from_frame, side_signature
    cfg = cfg or SimConfig()
    noise = NOISE_LEVELS[noise] if isinstance(noise, str) else noise
    veh, ctl, track, jc = cfg.vehicle, cfg.control, scene.track, cfg.control.juno
    seed = scene.seed if noise_seed is None else noise_seed
    rng_scan = np.random.default_rng([seed, 1])
    rng_drift = np.random.default_rng([seed, 2])
    planner.reset()
    ccfg, scfg = CorridorConfig(), SceneConfig.from_yaml()
    spd = JunoPolicySpeed(jc, sem, ctl.dt)
    p0 = track.pose(0.0, 0.0, 0.0)
    st = VehicleState(p0[0], p0[1], p0[2], 0.0, 0.0)            # standing start
    odo = Odometry(odometry, noise, rng_drift, ref_ds=drift_ref_ds)
    mloc = MapLoc(maploc, noise, track, np.random.default_rng([seed, 3]), sigma=maploc_sigma)

    def track_path(belief_, map_pose_):                    # v3: placed from the map pose, followed in the odom frame
        if not mloc.bounded:
            return _track_path(track, belief_, sem.track_path_len)
        pw = _track_path(track, map_pose_, sem.track_path_len)
        xy = from_frame(to_frame(pw[:, :2], map_pose_), belief_)
        return np.c_[xy, pw[:, 2] - map_pose_[2] + belief_[2]]
    path_odom = np.zeros((0, 3))
    idx = 0
    s_obs = track.frenet(scene.centres)[0] if scene.n else np.zeros(0)
    x_rng = veh.body_x
    mode, prev_mode = "nominal", "nominal"
    plan_ok = False
    outcome, t = "timeout", 0.0
    min_clr = np.inf
    flips, last_side = 0, {}
    lat_prev, peak_lat, peak_jerk = None, 0.0, 0.0
    n_replans = n_brake = 0
    plan_time = 0.0
    m = dict(time_slow=0.0, dist_slow=0.0, emergency_brakes=0, stopline_brakes=0, light_brake_events=0,
             braking_events=0, speed_changes=0,
             stop_reached=False, stop_ok=False, stop_pos=float("nan"), stalled=False, collision_mode="",
             final_cause="", final_detail="", stall_followed_true_clearance=float("nan"),
             stall_circle_offset=float("nan"), stall_circle_radius=float("nan"))
    stationary = 0.0
    stop_state = "approach" if scene.s_stop is not None else "done"
    hold = 0.0
    emergency = False
    stop_brake = False
    last_brake_reason = None                  # reason of the last planner result if it was a brake, else None
    last_chk = None                           # last scan's emergency check: (followed path, circles, clearances, poses)
    was_braking = False
    prev_cmd = None
    traj, records = [], []
    n_steps = int(sem.time_limit / ctl.dt)
    for k in range(n_steps):
        t = k * ctl.dt
        true_pose = st.pose
        if k % ctl.replan_every == 0:
            belief = odo.replan(true_pose)
            map_pose = mloc.replan(true_pose, belief)
            yaw_rate = st.v * math.tan(st.steer) / veh.wheelbase
            obs = scan(scene, true_pose, noise, rng_scan, cfg.lidar, belief=belief,
                       speed=st.v, steer=st.steer, yaw_rate=yaw_rate, map_pose=map_pose if mloc.bounded else None)
            t0 = time.perf_counter()
            res = planner.plan(obs, scene, true_pose, st)
            plan_time += time.perf_counter() - t0
            n_replans += 1
            info = getattr(res, "info", None) or {}
            last_brake_reason = None if (not res.brake and len(res.path)) else str(info.get("reason") or info.get("trigger") or "brake")
            if not res.brake and len(res.path):
                path_odom = poses_from_frame(res.path, belief)
                idx = 0
                plan_ok = True
                path_w = poses_from_frame(res.path, true_pose)
                s_ego = float(track.frenet(true_pose[:2])[0])
                for j, sd in side_signature(path_w, scene.centres, s_obs, s_ego).items():
                    if j in last_side and last_side[j] != sd:
                        flips += 1
                    last_side[j] = sd
            else:
                n_brake += 1
                plan_ok = False
                if not len(path_odom):
                    path_odom = track_path(belief, map_pose)
                    idx = 0
            # emergency check on the followed path, inside the stopping distance at max(current speed, 4 km/h); active
            # also when stopped, so a blocked path keeps the car stopped (fix 2, smoke check 2026-11-28)
            v = st.v
            v_chk = max(v, sem.v_slow)
            d_stop = v_chk * (sem.scan_latency + jc.brake_delay) + v_chk * v_chk / (2 * jc.d_brake)
            emergency = False
            last_chk = None
            if len(path_odom):
                ex = _executed(path_odom, belief, v_chk, st.steer, d_stop + 0.3, ctl, veh, idx)
                circ = _circles(planner, obs, scene, true_pose, ccfg, scfg)
                if len(ex) and len(circ):
                    ex_e = np.c_[to_frame(ex[:, :2], belief), ex[:, 2] - belief[2]]
                    clr = box_circle_clearance(ex_e, circ[:, :2], circ[:, 2], x_rng, veh.width)
                    emergency = bool((clr < sem.margin).any())
                    last_chk = (ex_e, circ, clr, belief.copy(), true_pose.copy())
            # stop line (from the map through the believed pose, like the goal line)
            stop_brake = False
            if stop_state == "approach":
                front_b = from_frame(np.array([[x_rng[1], 0.0]]), map_pose)[0]       # map pose (= belief in v1 / v2)
                d_to = (scene.s_stop - sem.stop_target) - float(track.frenet(front_b)[0])
                d_line = v * (sem.scan_latency + jc.brake_delay) + v * v / (2 * jc.d_brake)   # at the current speed
                if d_to <= d_line + 0.2:
                    stop_brake = True
            elif stop_state == "hold":
                stop_brake = True
            new_mode = "brake" if (emergency or stop_brake) else ("nominal" if plan_ok else "slow")
            if new_mode == "brake" and mode != "brake":
                if emergency:
                    m["emergency_brakes"] += 1
                else:
                    m["stopline_brakes"] += 1
            if new_mode != mode:
                m["speed_changes"] += 1
            prev_mode, mode = mode, new_mode
            if record:
                records.append(dict(t=t, pose=true_pose.copy(), belief=belief.copy(), map_pose=map_pose.copy(), mode=mode, obs=obs,
                                    path=np.array(res.path), v=float(st.v)))
        belief_now = odo.now(st.pose)
        if len(path_odom):
            delta, idx = pure_pursuit(belief_now[0], belief_now[1], belief_now[2], path_odom,
                                      ctl.lookahead, veh.wheelbase, idx)
            if idx >= len(path_odom) - 2:                   # followed plan ran out: continue along the track
                path_odom = track_path(belief_now, mloc.now(st.pose, belief_now))
                idx = 0
        else:
            delta = 0.0
        v_new = spd.target(st.v, mode)
        if spd.braking and not was_braking:
            m["braking_events"] += 1                   # actuator onsets (any cause)
        was_braking = spd.braking
        if spd.cmd == "light" and prev_cmd != "light":
            m["light_brake_events"] += 1               # speed-policy light braking (slowing to 4 km/h)
        prev_cmd = spd.cmd
        v_prev = st.v
        st = step(st, v_new, delta, ctl.dt, veh)
        traj.append((st.x, st.y, st.yaw, st.v, st.steer))
        if mode == "slow":
            m["time_slow"] += ctl.dt
            m["dist_slow"] += 0.5 * (v_prev + st.v) * ctl.dt
        pose = st.pose
        if scene.n:
            clr = float(box_circle_clearance(pose[None], scene.centres, scene.radii, x_rng, veh.width).min())
            min_clr = min(min_clr, clr)
            if clr < 0:
                outcome = "collision"
                m["collision_mode"] = mode
                break
        cs = footprint_corners(pose[None], x_rng, veh.width)[0]
        _, dc = track.frenet(cs)
        if np.abs(dc).max() > track.width / 2:
            outcome = "exit"
            break
        lat = st.v ** 2 * math.tan(st.steer) / veh.wheelbase
        peak_lat = max(peak_lat, abs(lat))
        if lat_prev is not None:
            peak_jerk = max(peak_jerk, abs(lat - lat_prev) / ctl.dt)
        lat_prev = lat
        front_t = float(track.frenet(from_frame(np.array([[x_rng[1], 0.0]]), pose))[0][0])
        if stop_state == "approach" and front_t > scene.s_stop:
            stop_state = "done"                             # crossed the line without stopping
            m["stop_pos"] = front_t - scene.s_stop
        if st.v < ctl.stop_speed:
            stationary += ctl.dt
            if stop_state == "approach" and mode == "brake" and stop_brake:   # caused by the stop-line logic
                stop_state, hold = "hold", 0.0
                m["stop_reached"] = True
                m["stop_pos"] = front_t - scene.s_stop
                m["stop_ok"] = bool(-sem.stop_window <= front_t - scene.s_stop <= 0.0)
            if stop_state == "hold":
                hold += ctl.dt
                if hold >= sem.stop_hold:
                    stop_state = "done"
            if stationary > sem.stall_limit:
                outcome = "stalled"
                m["stalled"] = True
                t = (k + 1) * ctl.dt
                break
        else:
            stationary = 0.0
        if float(track.frenet(pose[:2])[0]) >= scene.s_goal:
            outcome = "success"
            t = (k + 1) * ctl.dt
            break
    if outcome in ("stalled", "timeout"):
        # what held the car at the end (last scan): the planner (or its safety filter) refusing while the speed policy
        # stopped the car on the last accepted plan, or a plan in hand with the emergency check braking, or other
        # (e.g. stop-line hold, not braking); separate from fail_cause, which lists every cause logged at any replan
        if last_brake_reason == "safety filter":
            m["final_cause"] = "filter_refusal"
        elif last_brake_reason is not None:
            m["final_cause"] = "planner_refusal"
        elif emergency:
            m["final_cause"] = "emergency_check_with_plan"
        else:
            m["final_cause"] = "other"
        m["final_detail"] = (f"planner: {last_brake_reason or 'plan'}; mode {mode}; emergency {emergency}; "
                             f"stop line {stop_brake} ({stop_state})")
        if last_chk is not None:              # stall diagnostics (all planners): is the held path truly blocked?
            ex_e, circ, clr, bel, tp = last_chk
            ex_true = np.c_[to_frame(from_frame(ex_e[:, :2], bel), tp), ex_e[:, 2] + bel[2] - tp[2]]
            pins = to_frame(scene.centres, tp) if scene.n else np.zeros((0, 2))
            if scene.n:
                tc = box_circle_clearance(ex_true, pins, scene.radii, x_rng, veh.width)
                m["stall_followed_true_clearance"] = round(float(np.min(tc)), 3)
            per_circle = np.asarray(clr).min(axis=0)
            j = int(np.argmin(per_circle))        # the observed circle closest to the held path (the blocker if < margin)
            if per_circle[j] < sem.margin:
                cj = from_frame(circ[j:j + 1, :2], bel)
                cj_true = to_frame(cj, tp)
                m["stall_circle_offset"] = (round(float(np.hypot(*(pins - cj_true).T).min()), 3) if scene.n
                                            else float("nan"))
                m["stall_circle_radius"] = round(float(circ[j, 2]), 3)
    r = EpisodeResult(scene.seed, getattr(planner, "name", "planner"), noise.name, scene.feasible, outcome, t,
                      float(min_clr), flips, peak_lat, peak_jerk, n_replans, n_brake,
                      1000 * plan_time / max(n_replans, 1), np.array(traj) if record else None, records)
    return r, m
