"""Course v2 (DEVIATIONS "COURSE V2 FINAL SPEC", Can 2026-12-07; written after the spec, before any run).

Presets ``sem_course_v2_w12`` / ``sem_course_v2_w14``: approach 15-20 m, obstacle sector 25-30 m with 8-12 pins, 30-70 m
of road to the stop line, a curvature profile over the whole course (proposed range, to be agreed), a rolling entry,
road mode (centreline follower) <-> obstacle planner handovers, a receding goal segment 12 m ahead, camera edges from a
ZED 2i model (no LiDAR road edges), success = sector clean + handovers + stop within 3.5 m. Course v1 (``sim/sem.py``)
is untouched.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial import cKDTree

from .config import BASE_LINK_X, BOLLARD, CONE, NOISE_LEVELS, OTHER, NoiseLevel, SceneConfig, SimConfig, VehicleConfig
from .geometry import box_circle_clearance, footprint_corners, from_frame, to_frame, wrap
from .lidar import scan
from .scene import Scene, _sample_layout, oracle_feasible
from .sem import JunoPolicySpeed, SemConfig, _circles, _executed, _track_path
from .vehicle import VehicleState, pure_pursuit, step

V2_PRESETS = {"sem_course_v2_w12": 12.0, "sem_course_v2_w14": 14.0}


# ----------------------------------------------------------------------------------------------------------- track
class ProfileTrack:
    """Centreline from a curvature profile kappa(s) (piecewise linear through knots), integrated on 0.1 m stations; pose
    (0, 0, 0) at s = 0. Same interface as ``geometry.Track`` (centre, heading, point, pose, frenet, edges, polygon,
    width, s_min, s_max); Frenet by the nearest station (KD-tree) and the local tangent."""

    def __init__(self, s_knots, k_knots, width: float, s_min: float, s_max: float, ds: float = 0.1):
        self.width, self.s_min, self.s_max, self.ds = float(width), float(s_min), float(s_max), ds
        self.s_knots, self.k_knots = np.asarray(s_knots, float), np.asarray(k_knots, float)
        n0 = int(round(-s_min / ds))
        s = (np.arange(int(round((s_max - s_min) / ds)) + 1) - n0) * ds
        k = np.interp(s, self.s_knots, self.k_knots)
        yaw = np.r_[0.0, np.cumsum(0.5 * (k[1:] + k[:-1]) * ds)]
        ym = 0.5 * (yaw[1:] + yaw[:-1])
        xy = np.c_[np.r_[0.0, np.cumsum(np.cos(ym) * ds)], np.r_[0.0, np.cumsum(np.sin(ym) * ds)]]
        y0, p0 = yaw[n0], xy[n0].copy()
        c, sn = math.cos(-y0), math.sin(-y0)
        d = xy - p0
        self.xy = np.c_[c * d[:, 0] - sn * d[:, 1], sn * d[:, 0] + c * d[:, 1]]
        self.yaw = yaw - y0
        self.s, self.k = s, k
        self.kappa = float("nan")                               # not constant; see curvature()
        self._tree = cKDTree(self.xy)
        self._t = np.c_[np.cos(self.yaw), np.sin(self.yaw)]
        # lookup table: nearest station per 0.5 m cell over the track's box + 12 m (initial guess, refined exactly)
        self._g = 0.5
        lo = self.xy.min(0) - 12.0
        n = np.ceil((self.xy.max(0) + 12.0 - lo) / self._g).astype(int) + 1
        gx, gy = np.meshgrid(lo[0] + self._g * np.arange(n[0]), lo[1] + self._g * np.arange(n[1]), indexing="ij")
        self._lo, self._n = lo, n
        self._lut = self._tree.query(np.c_[gx.ravel(), gy.ravel()])[1].reshape(n).astype(np.int64)

    def curvature(self, s):
        return np.interp(np.asarray(s, float), self.s, self.k)

    def centre(self, s):
        s = np.asarray(s, float)
        return np.stack([np.interp(s, self.s, self.xy[:, 0]), np.interp(s, self.s, self.xy[:, 1])], -1)

    def heading(self, s):
        return np.interp(np.asarray(s, float), self.s, self.yaw)

    def point(self, s, d):
        s, d = np.asarray(s, float), np.asarray(d, float)
        c, th = self.centre(s), self.heading(s)
        return c + np.stack([-np.sin(th) * d, np.cos(th) * d], -1)

    def pose(self, s, d=0.0, dpsi=0.0):
        p = self.point(s, d)
        return np.array([p[0], p[1], float(wrap(self.heading(s) + dpsi))])

    def frenet(self, pts):
        P = np.asarray(pts, float)
        shp = P.shape[:-1]
        Q = P.reshape(-1, 2)
        c = np.rint((Q - self._lo) / self._g).astype(np.int64)
        inside = (c >= 0).all(1) & (c[:, 0] < self._n[0]) & (c[:, 1] < self._n[1])
        i = np.empty(len(Q), np.int64)
        i[inside] = self._lut[c[inside, 0], c[inside, 1]]
        if not inside.all():
            i[~inside] = self._tree.query(Q[~inside])[1]
        n = len(self.s) - 1
        for _ in range(2):                                          # table guess, then refine on the 0.1 m grid
            dv = Q - self.xy[i]
            t = self._t[i]
            along = (dv * t).sum(1)
            lat = t[:, 0] * dv[:, 1] - t[:, 1] * dv[:, 0]
            s = self.s[i] + along / np.maximum(1.0 - self.k[i] * lat, 0.2)   # curvature-corrected arc offset
            i = np.clip(np.rint((s - self.s[0]) / self.ds).astype(np.int64), 0, n)
        return s.reshape(shp), lat.reshape(shp)

    def edges(self, s0: float, s1: float, spacing: float):
        s = np.arange(s0, s1 + 1e-9, spacing)
        h = self.width / 2
        return s, self.point(s, np.full_like(s, h)), self.point(s, np.full_like(s, -h))

    def polygon(self, spacing: float = 0.5) -> np.ndarray:
        _, left, right = self.edges(self.s_min, self.s_max, spacing)
        return np.concatenate([right, left[::-1]], 0)


@dataclass(frozen=True)
class CurvatureConfig:
    """PROPOSED curvature range (DEVIATIONS course v2 spec 2; to be agreed by Can): (p_straight, |kappa| min, max)."""
    seg_len: tuple[float, float] = (10.0, 30.0)
    transition: float = 5.0
    sector: tuple[float, float, float] = (0.5, 1.0 / 300.0, 1.0 / 100.0)     # approach + obstacle sector
    road: tuple[float, float, float] = (0.4, 1.0 / 200.0, 1.0 / 30.0)        # after the sector


def curvature_profile(rng: np.random.Generator, s_min: float, s_split: float, s_max: float,
                      cc: CurvatureConfig = CurvatureConfig()):
    """Knots (s, kappa): constant segments joined by linear transitions; the profile switches from the sector range to the
    road range at ``s_split`` (the sector end), where a transition starts."""
    S, K = [], []
    s, k_prev = s_min, None
    for region, end in (("sector", s_split), ("road", s_max + cc.seg_len[1])):
        p_str, kmin, kmax = getattr(cc, region)
        while True:
            start = s + (cc.transition if k_prev is not None else 0.0)
            if start >= end:                       # no room for a transition + segment: hold the curvature to the end
                if S and S[-1] < end:
                    S[-1] = end
                s = max(s, end)
                break
            k = 0.0 if rng.random() < p_str else float(rng.choice([-1.0, 1.0]) * rng.uniform(kmin, kmax))
            b = min(start + float(rng.uniform(*cc.seg_len)), end)
            S += [start, b]
            K += [k, k]
            s, k_prev = b, k
    return np.array(S), np.array(K)


# ----------------------------------------------------------------------------------------------------------- scene
@dataclass(frozen=True)
class V2Config:
    approach: tuple[float, float] = (15.0, 20.0)
    sector: tuple[float, float] = (25.0, 30.0)
    road: tuple[float, float] = (30.0, 70.0)
    after_stop: float = 10.0
    track_back: float = 10.0
    n_pins: tuple[int, int] = (8, 12)
    oracle_past_sector: float = 2.0
    entry_lat_sigma: float = 0.35
    entry_lat_clip: float = 0.7
    entry_yaw_sigma_deg: float = 2.0
    entry_yaw_clip_deg: float = 5.0
    p_edge_markers: float = 0.3
    curvature: CurvatureConfig = CurvatureConfig()
    # modes and handovers
    handover_range: float = 8.0           # exit handover: no pin ahead within this distance of the ego origin
    entry_range: float = 11.0             # planning handover: first pin within this distance of the FRONT BUMPER (Can)
    coast_range: float = 40.0             # road mode starts coasting: pin within this distance of the front bumper (Can)
    road_band_kmh: tuple[float, float] = (11.0, 13.0)   # road mode 12 km/h, valve band +-1 km/h (assumption)
    lidar_max_range: float = 45.0         # course v2 LiDAR range (v1: 40 m); a pin 40 m from the bumper is ~41.2 m away
    entry_scans: int = 2
    exit_scans: int = 5
    memory_merge: float = 0.5
    goal_ahead: float = 12.0
    goal_inset: float = 0.5
    follow_len: float = 12.0
    # limits (rules) and score
    time_base: float = 120.0
    time_per_m: float = 2.0
    time_free_m: float = 45.0


def v2_scene_config(preset: str, base: SceneConfig | None = None, v2: V2Config = V2Config()) -> SceneConfig:
    """The planners' / generator's scene config for a course v2 preset (width per preset, pins only)."""
    base = base or SceneConfig.from_yaml()
    return replace(base, track_width=V2_PRESETS[preset], n_bollards=v2.n_pins, n_cones=(0, 0))


def generate_v2_scene(seed: int, preset: str, v2: V2Config = V2Config(), sem: SemConfig = SemConfig(),
                      veh: VehicleConfig | None = None) -> Scene:
    veh = veh or VehicleConfig.from_yaml()
    r5 = np.random.default_rng([seed, 5])
    A = float(r5.uniform(*v2.approach))
    L = float(r5.uniform(*v2.sector))
    R = float(r5.uniform(*v2.road))
    d0 = float(np.clip(r5.normal(0, v2.entry_lat_sigma), -v2.entry_lat_clip, v2.entry_lat_clip))
    psi0 = math.radians(float(np.clip(r5.normal(0, v2.entry_yaw_sigma_deg), -v2.entry_yaw_clip_deg,
                                      v2.entry_yaw_clip_deg)))
    v0 = float(r5.uniform(*v2.road_band_kmh)) / 3.6                   # rolling entry at road-mode speed (11-13 km/h)
    s0, s1 = A, A + L
    s_stop = s1 + R
    Sk, Kk = curvature_profile(r5, -v2.track_back, s1, s_stop + v2.after_stop, v2.curvature)
    cfg = replace(v2_scene_config(preset, v2=v2), field_length=L)
    track = ProfileTrack(Sk, Kk, cfg.track_width, -v2.track_back, s_stop + v2.after_stop)
    s_or = s1 + v2.oracle_past_sector
    # layout: the generic generator's draws (stream = seed), on this course's sector
    rng = np.random.default_rng(seed)
    want_no_route = bool(rng.random() < cfg.p_no_route)
    use_wall = want_no_route and rng.random() < 0.5
    last = None
    for attempt in range(cfg.max_resample):
        if want_no_route and attempt >= 15:
            use_wall = True
        sd, cls, layout = _sample_layout(rng, cfg, s0, wall=use_wall)
        centres = track.point(sd[:, 0], sd[:, 1]).reshape(-1, 2)
        radii = np.where(cls == BOLLARD, cfg.bollard_radius, cfg.cone_radius)
        heights = np.where(cls == BOLLARD, cfg.bollard_height, cfg.cone_height)
        feas, path = oracle_feasible(track, centres, radii, s_or, cfg, veh, start=(0.0, d0, psi0), return_path=True)
        last = Scene(seed, track, centres, radii, heights, cls, (s0, s1), s_or, bool(feas), layout, path)
        if feas != want_no_route:
            break
    sc = last
    # trackside objects: edge-marker cones in 30% of scenes, stop line + sign (v1's stream and placement)
    rng7 = np.random.default_rng([seed, 77])
    h = track.width / 2
    C, Rr, H, B, Kc = [], [], [], [], []
    if rng7.random() < v2.p_edge_markers:
        for _ in range(int(rng7.integers(sem.n_markers[0], sem.n_markers[1] + 1))):
            s = float(rng7.uniform(0.0, s_stop + 5.0))
            d = float(rng7.choice([-1.0, 1.0])) * (h + 0.25 + 0.02)
            C.append(track.point(s, d)); Rr.append(0.25); H.append(0.40); B.append(0.0); Kc.append(CONE)
    side = float(rng7.choice([-1.0, 1.0]))
    d_post = side * (h + sem.board_width / 2 + float(rng7.uniform(*sem.board_offset)))
    bottom = float(rng7.uniform(*sem.board_bottom))
    top = bottom + sem.board_height
    C.append(track.point(s_stop, d_post)); Rr.append(sem.post_radius); H.append(top); B.append(0.0); Kc.append(OTHER)
    n_link = int(round(sem.board_width / (2 * sem.board_link)))
    for dd in np.linspace(-sem.board_width / 2 + sem.board_link, sem.board_width / 2 - sem.board_link, n_link):
        C.append(track.point(s_stop, d_post + dd)); Rr.append(sem.board_link); H.append(top); B.append(bottom)
        Kc.append(OTHER)
    sc.side = dict(centres=np.asarray(C, float).reshape(-1, 2), radii=np.asarray(Rr, float),
                   heights=np.asarray(H, float), bottoms=np.asarray(B, float), classes=np.asarray(Kc, np.int8))
    sc.s_stop = s_stop
    sc.course = "v2"
    sc.preset = preset
    sc.v2 = dict(approach=A, sector=L, road=R, entry_d=d0, entry_psi=psi0, entry_v=v0, s_knots=Sk, k_knots=Kk)
    return sc


def receding_goal(track, map_pose: np.ndarray, v2: V2Config = V2Config()) -> np.ndarray:
    """(2,2) ego-frame endpoints (right, left) of the segment ``goal_ahead`` m ahead of the map pose's arc position."""
    s_m = float(np.asarray(track.frenet(map_pose[:2])[0]))
    sg = s_m + v2.goal_ahead
    hh = track.width / 2 - v2.goal_inset
    pts = track.point(np.array([sg, sg]), np.array([-hh, hh]))
    return to_frame(pts, map_pose)


# ----------------------------------------------------------------------------------------------------------- camera
@dataclass(frozen=True)
class CameraConfig:
    """ZED 2i edge model (spec 6). Values from Can or labelled assumptions."""
    x: float = BASE_LINK_X + 1.1          # ego x of the camera (base_link + 1.1 m) = 2.30 m
    y: float = 0.0
    h: float = 1.0                        # above the ground (base_link at ground + 1.0 m)
    # AD-SEM rectified HD720 intrinsics (Can, 2026-12-07 decision 4): 100.4 deg horizontal (49.4 left / 51.0 right)
    fx: float = 532.655
    fy: float = 532.595
    cx: float = 621.155
    cy: float = 349.68
    width_px: int = 1280
    height_px: int = 720
    r_min: float = 2.0                    # reliable 2-12 m, degraded 12-15 m (Can)
    r_rel: float = 12.0
    r_max: float = 15.0
    spacing: float = 0.5
    px_sigma: float = 2.0                 # assumption
    px_sigma_far: float = 4.0             # assumption (12-15 m band)
    pitch_sigma_deg: float = 0.3          # per update (assumption)
    roll_sigma_deg: float = 0.3
    pitch_bias_deg: float = 0.2           # per episode (assumption)
    roll_bias_deg: float = 0.2
    p_seg: float = 0.1                    # per 1 m segment per update (assumption)
    p_seg_far: float = 0.3
    p_side: float = 0.02
    fps: tuple[float, float] = (24.0, 27.0)   # real frame rate (Can)
    every: int = 3                        # segmentation on every 3rd frame -> ~8.5 Hz
    latency: float = 0.06                 # inference (assumption until measured on the Orin)


def _rot(pitch: float, roll: float) -> np.ndarray:
    """Camera attitude error (vehicle axes x fwd, y left, z up): pitch about y, then roll about x."""
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Ry @ Rx


def project_ground(P: np.ndarray, cam: CameraConfig, pitch: float, roll: float, px_noise: np.ndarray | None):
    """Ground points relative to the camera (N,2: forward, left) -> what the flat-ground model (pitch 0, roll 0) recovers
    after imaging by a camera with attitude (pitch, roll) and pixel noise (N,2 in px or None). Returns (N,2) and a mask
    of points inside the image and below the horizon."""
    v = np.c_[P[:, 0], P[:, 1], np.full(len(P), -cam.h)]
    vc = v @ _rot(pitch, roll)                               # = R^T v per row
    X = vc[:, 0]
    ok = X > 1e-6
    Xs = np.where(ok, X, 1.0)
    u = -cam.fx * vc[:, 1] / Xs                              # px right of the centre
    w = -cam.fy * vc[:, 2] / Xs                              # px below the centre
    ok &= (u >= -cam.cx) & (u <= cam.width_px - cam.cx) & (w > 0) & (w <= cam.height_px - cam.cy)
    if px_noise is not None:
        u = u + px_noise[:, 0]
        w = w + px_noise[:, 1]
    ok &= w > 1e-3
    ws = np.where(ok, w, 1.0)
    Xg = cam.h * cam.fy / ws
    Yg = -u * Xg / cam.fx
    return np.c_[Xg, Yg], ok


class CameraEdges:
    """One episode's camera edge stream: captures on the frame schedule, latency, hold, odometry move."""

    def __init__(self, scene: Scene, cam: CameraConfig, rng: np.random.Generator, noise: NoiseLevel):
        self.sc, self.cam, self.rng = scene, cam, rng
        self.zero = noise.name == "L0"                           # L0: exact edges, no dropouts (as the LiDAR edges at L0)
        self.bias = (np.zeros(2) if self.zero else
                     np.radians([rng.normal(0, cam.pitch_bias_deg), rng.normal(0, cam.roll_bias_deg)]))
        self.next_t = 0.0
        self.updates = []                                      # dicts: t, ready, belief, pts (ego at capture), side
        side = getattr(scene, "side", None)
        C, R, H, B = [scene.centres.reshape(-1, 2)], [scene.radii], [scene.heights], [np.zeros(scene.n)]
        if side is not None and len(side["centres"]):
            C.append(side["centres"]); R.append(side["radii"]); H.append(side["heights"]); B.append(side["bottoms"])
        self.occ = (np.concatenate(C), np.concatenate(R), np.concatenate(H), np.concatenate(B))

    def due(self, t: float) -> bool:
        return t + 1e-9 >= self.next_t

    def capture(self, t: float, true_pose: np.ndarray, belief: np.ndarray):
        cam, rng, tr = self.cam, self.rng, self.sc.track
        self.next_t += cam.every / float(rng.uniform(*cam.fps))
        s_ego = float(np.asarray(tr.frenet(true_pose[:2])[0]))
        ss = np.arange(s_ego - 2.0, s_ego + cam.r_max + 3.0, cam.spacing)
        cw = from_frame(np.array([[cam.x, cam.y]]), true_pose)[0]
        if self.zero:
            att = np.zeros(2)
        else:
            att = self.bias + np.radians([rng.normal(0, cam.pitch_sigma_deg), rng.normal(0, cam.roll_sigma_deg)])
        h = tr.width / 2
        out_p, out_s = [], []
        for sd in (1, -1):
            pw = tr.point(ss, np.full_like(ss, sd * h))
            pe = to_frame(pw, true_pose) - np.array([cam.x, cam.y])           # relative to the camera, ego axes
            r = np.hypot(pe[:, 0], pe[:, 1])
            m = (r >= cam.r_min) & (r <= cam.r_max)
            # occlusion by objects between the camera and the ground point
            m &= ~self._occluded(cw, pw, r)
            far = r > cam.r_rel
            if self.zero:
                noise_px = None
            else:
                sig = np.where(far, cam.px_sigma_far, cam.px_sigma)[:, None]
                noise_px = rng.normal(0, 1, (len(pe), 2)) * sig
                seg = np.floor(ss).astype(int)
                us = {b: rng.random() for b in np.unique(seg)}
                ub = np.array([us[b] for b in seg])
                m &= ub >= np.where(far, cam.p_seg_far, cam.p_seg)
                if rng.random() < cam.p_side:
                    m &= False
            g, ok = project_ground(pe, cam, att[0], att[1], noise_px)
            m &= ok
            out_p.append(g[m] + np.array([cam.x, cam.y]))
            out_s.append(np.full(int(m.sum()), sd, np.int8))
        self.updates.append(dict(t=t, ready=t + cam.latency, belief=np.asarray(belief, float).copy(),
                                 pts=np.concatenate(out_p).reshape(-1, 2), side=np.concatenate(out_s)))
        if len(self.updates) > 8:
            self.updates.pop(0)

    def _occluded(self, cw: np.ndarray, pw: np.ndarray, T: np.ndarray) -> np.ndarray:
        C, R, H, B = self.occ
        if len(C) == 0:
            return np.zeros(len(pw), bool)
        dv = pw - cw
        Tn = np.hypot(dv[:, 0], dv[:, 1]).clip(1e-6)
        u = dv / Tn[:, None]
        oc = C - cw
        b = u @ oc.T
        q = (oc ** 2).sum(1) - R ** 2
        disc = b ** 2 - q[None, :]
        sq = np.sqrt(np.maximum(disc, 0.0))
        t_in, t_out = b - sq, b + sq
        hit = (disc >= 0) & (t_out > 0) & (t_in < Tn[:, None])
        t_in, t_out = np.clip(t_in, 0, None), np.minimum(t_out, Tn[:, None])
        z_hi = self.cam.h * (1 - t_in / Tn[:, None])            # ray height entering / leaving the object
        z_lo = self.cam.h * (1 - t_out / Tn[:, None])
        blk = hit & (z_lo <= H[None, :]) & (z_hi >= B[None, :])
        return blk.any(1)

    def current(self, t: float, belief_now: np.ndarray):
        """Latest update available at ``t`` moved into the current ego frame; (pts, side, age) or empty."""
        ready = [u for u in self.updates if u["ready"] <= t + 1e-9]
        if not ready:
            return np.zeros((0, 2), np.float32), np.zeros(0, np.int8), float("nan")
        u = ready[-1]
        p = to_frame(from_frame(u["pts"], u["belief"]), belief_now) if len(u["pts"]) else u["pts"]
        return np.asarray(p, np.float32).reshape(-1, 2), u["side"], t - u["t"]


# ----------------------------------------------------------------------------------------------------------- handover
class HandoverMonitor:
    """Road mode <-> obstacle planner (spec 4 + decisions 2, 6, 7). Pins = pin-class clusters of the LiDAR scan inside the
    track (map pose), tracked in the odometry frame: a detection matches last scan's within ``memory_merge``.
    - Coast trigger: a pin within ``coast_range`` of the front bumper at the same place on ``entry_scans`` consecutive
      scans (sticky until the planning handover).
    - Entry / hand-back: a pin ahead within ``entry_range`` of the FRONT BUMPER at the same place on ``entry_scans``
      consecutive scans (a single-scan clutter cluster never takes control). Such pins are remembered.
    - Exit: for ``exit_scans`` consecutive scans no raw pin ahead within ``handover_range`` of the ego origin, no
      remembered pin ahead within it, and every remembered pin behind the rear bumper."""

    def __init__(self, v2: V2Config, rear_x: float, front_x: float):
        self.v2, self.rear_x, self.front_x = v2, rear_x, front_x
        self.mem = np.zeros((0, 2))
        self.cand = []                                  # (world xy, consecutive scans within coast range, within entry range)
        self.n_clear = 0
        self.coast = False

    def _ahead_near(self, P: np.ndarray) -> np.ndarray:
        if not len(P):
            return np.zeros(0, bool)
        return (P[:, 0] > 0) & (np.hypot(P[:, 0], P[:, 1]) <= self.v2.handover_range)

    def update(self, pins_ego: np.ndarray, belief: np.ndarray, mode: str) -> str:
        v2 = self.v2
        P = np.asarray(pins_ego, float).reshape(-1, 2)
        db = np.hypot(P[:, 0] - self.front_x, P[:, 1]) if len(P) else np.zeros(0)       # distance from the front bumper
        keep = db <= v2.coast_range
        W = from_frame(P[keep], belief) if keep.any() else np.zeros((0, 2))
        new, entry_pins = [], []
        for w, d, p in zip(W, db[keep], P[keep]):
            n40 = 1
            n11 = 1 if d <= v2.entry_range else 0
            for (c, c40, c11) in self.cand:
                if math.hypot(*(c - w)) < v2.memory_merge:
                    n40 = max(n40, c40 + 1)
                    if d <= v2.entry_range:
                        n11 = max(n11, c11 + 1)
            new.append((w, n40, n11))
            if n40 >= v2.entry_scans:
                self.coast = True
            if n11 >= v2.entry_scans and p[0] > 0:
                entry_pins.append(w)
        self.cand = new
        for w in entry_pins:
            if not len(self.mem) or np.hypot(*(self.mem - w).T).min() >= v2.memory_merge:
                self.mem = np.vstack([self.mem, w])
        if mode == "road":
            if entry_pins:
                self.n_clear = 0
                return "obstacle"
            return "road"
        mem_e = to_frame(self.mem, belief) if len(self.mem) else np.zeros((0, 2))
        raw_ahead = bool(self._ahead_near(P).any())
        mem_ahead = bool(self._ahead_near(mem_e).any())
        past = (not len(mem_e)) or bool((mem_e[:, 0] < self.rear_x).all())
        self.n_clear = self.n_clear + 1 if (not raw_ahead and not mem_ahead and past) else 0
        if self.n_clear >= v2.exit_scans:
            self.n_clear = 0
            return "road"
        return "obstacle"


def _pins_in_track(obs, track, map_pose, ccfg, scfg):
    from ..planners.corridor import cluster_obstacles
    C, R, K = cluster_obstacles(obs, ccfg, scfg)
    C = np.asarray(C, float).reshape(-1, 2)
    if not len(C):
        return np.zeros((0, 2)), np.zeros((0, 3))
    circ = np.c_[C, np.asarray(R, float)]
    m = np.asarray(K) == BOLLARD
    if m.any():
        _, d = track.frenet(from_frame(C[m], map_pose))
        keep = np.abs(np.atleast_1d(d)) < track.width / 2
        return C[m][keep], circ
    return np.zeros((0, 2)), circ


class RoadSpeed(JunoPolicySpeed):
    """Juno's valve bang-bang with course v2's road modes (decision 7): "road" = the 11-13 km/h valve band (12 km/h);
    "coast" = drive cut, valve closed, no brake (coast deceleration ``d_coast``). The obstacle planner's modes
    ("nominal", "slow", "brake") are unchanged."""

    def __init__(self, jc, sem, dt, road_band_ms):
        super().__init__(jc, sem, dt)
        self.road = road_band_ms

    def target(self, v: float, mode: str) -> float:
        if mode not in ("road", "coast"):
            return super().target(v, mode)
        c = self.c
        if mode == "road":
            lo, hi = self.road
            if v >= hi:
                self.want_open = False
            elif v <= lo:
                self.want_open = True
        else:
            self.want_open = False
        self.cmd = None
        self.valve.append(self.want_open)
        valve_on = self.valve.pop(0)
        if self.brk is None:
            d_on = 0.0
        else:
            self.brk.append(0.0)
            d_on = self.brk.pop(0)
        self.braking = d_on > 0
        a = -d_on if d_on > 0 else (c.a_open if valve_on else -c.d_coast)
        return max(0.0, v + a * self.dt)


SCORE = {"collision": -100, "exit": -50, "stalled": -20, "timeout": -20, "stop_miss": -20, "success": 1}


# ----------------------------------------------------------------------------------------------------------- episode
def run_episode_v2(scene: Scene, planner, noise: NoiseLevel | str = "L0", cfg: SimConfig | None = None,
                   sem: SemConfig = SemConfig(), v2: V2Config = V2Config(), cam: CameraConfig = CameraConfig(),
                   noise_seed: int | None = None, record: bool = False, odometry: str = "rigid",
                   maploc: str = "bounded", maploc_sigma=None):
    """Course v2 closed loop (simulator v3 errors by default). Returns (EpisodeResult, metrics dict)."""
    from .maploc import MapLoc
    from .odometry import Odometry
    from ..planners.corridor import CorridorConfig
    from .closed_loop import EpisodeResult, poses_from_frame, side_signature
    cfg = cfg or SimConfig()
    cfg = replace(cfg, lidar=replace(cfg.lidar, max_range=v2.lidar_max_range))     # decision 8: 45 m on course v2
    noise = NOISE_LEVELS[noise] if isinstance(noise, str) else noise
    veh, ctl, track, jc = cfg.vehicle, cfg.control, scene.track, cfg.control.juno
    seed = scene.seed if noise_seed is None else noise_seed
    rng_scan = np.random.default_rng([seed, 1])
    rng_drift = np.random.default_rng([seed, 2])
    camera = CameraEdges(scene, cam, np.random.default_rng([seed, 6]), noise)
    planner.reset()
    ccfg = CorridorConfig()
    scfg = v2_scene_config(scene.preset, v2=v2)
    spd = RoadSpeed(jc, sem, ctl.dt, (v2.road_band_kmh[0] / 3.6, v2.road_band_kmh[1] / 3.6))
    e = scene.v2
    p0 = track.pose(0.0, e["entry_d"], e["entry_psi"])
    st = VehicleState(p0[0], p0[1], p0[2], e["entry_v"], 0.0)              # rolling entry
    odo = Odometry(odometry, noise, rng_drift)
    mloc = MapLoc(maploc, noise, track, np.random.default_rng([seed, 3]), sigma=maploc_sigma)
    x_rng = veh.body_x
    hand = HandoverMonitor(v2, x_rng[0], x_rng[1])
    h = track.width / 2

    def centre_path(belief_, map_pose_):                   # road mode: centreline ahead, placed through the map pose
        s_m = float(np.asarray(track.frenet(map_pose_[:2])[0]))
        ss = s_m + np.arange(0.0, v2.follow_len + 0.5, 0.5)
        pw = np.c_[track.point(ss, np.zeros_like(ss)), track.heading(ss)]
        xy = from_frame(to_frame(pw[:, :2], map_pose_), belief_)
        return np.c_[xy, pw[:, 2] - map_pose_[2] + belief_[2]]

    def track_path(belief_, map_pose_):
        if not mloc.bounded:
            return _track_path(track, belief_, sem.track_path_len)
        pw = _track_path(track, map_pose_, sem.track_path_len)
        xy = from_frame(to_frame(pw[:, :2], map_pose_), belief_)
        return np.c_[xy, pw[:, 2] - map_pose_[2] + belief_[2]]

    course_len = float(scene.s_stop)
    time_limit = v2.time_base + v2.time_per_m * max(0.0, course_len - v2.time_free_m)
    path_odom = np.zeros((0, 3))
    idx = 0
    s_obs = track.frenet(scene.centres)[0] if scene.n else np.zeros(0)
    ctrl = "road"                                           # who drives: road follower or the obstacle planner
    mode = "road"
    plan_ok = True
    outcome, t = "timeout", 0.0
    min_clr = np.inf
    flips, last_side = 0, {}
    lat_prev, peak_lat, peak_jerk = None, 0.0, 0.0
    n_replans = n_brake = 0
    plan_time = 0.0
    m = dict(time_slow=0.0, dist_slow=0.0, emergency_brakes=0, stopline_brakes=0, light_brake_events=0,
             braking_events=0, speed_changes=0, stop_reached=False, stop_ok=False, stop_pos=float("nan"), stalled=False,
             collision_mode="", final_cause="", final_detail="", entry_handover=False, entry_s=float("nan"),
             entry_t=float("nan"), entry_pin_dist=float("nan"), exit_handover=False, exit_s=float("nan"),
             exit_t=float("nan"), hand_backs=0, ctrl_at_end="", cam_age_mean=float("nan"), cam_age_max=float("nan"),
             cam_updates=0, coast_s=float("nan"), coast_t=float("nan"), coast_pin_dist=float("nan"),
             v_entry_kmh=float("nan"), v_first_pin_kmh=float("nan"), entry_above_8=False, first_pin_above_8=False,
             d_coast=jc.d_coast, course_len=round(course_len, 2), sector=list(map(float, scene.s_field)),
             entry_d=e["entry_d"], entry_psi_deg=math.degrees(e["entry_psi"]), entry_v=e["entry_v"], score=0)
    ages = []
    stationary = 0.0
    stop_state = "approach"
    hold = 0.0
    emergency = stop_brake = False
    last_brake_reason = None
    was_braking = False
    prev_cmd = None
    traj, records = [], []
    n_steps = int(time_limit / ctl.dt)
    pins_first_s = float(np.min(s_obs)) if scene.n else float("nan")
    for k in range(n_steps):
        t = k * ctl.dt
        true_pose = st.pose
        if camera.due(t):
            camera.capture(t, true_pose, odo.now(true_pose))
            m["cam_updates"] += 1
        if k % ctl.replan_every == 0:
            belief = odo.replan(true_pose)
            map_pose = mloc.replan(true_pose, belief)
            yaw_rate = st.v * math.tan(st.steer) / veh.wheelbase
            obs = scan(scene, true_pose, noise, rng_scan, cfg.lidar, belief=belief, speed=st.v, steer=st.steer,
                       yaw_rate=yaw_rate, map_pose=map_pose if mloc.bounded else None, road_edges=False)
            ep, es, age = camera.current(t, belief)
            obs.edge_points, obs.edge_side = ep, es
            if np.isfinite(age):
                ages.append(age)
            obs.goal_line = receding_goal(track, map_pose if mloc.bounded else belief, v2).astype(np.float32)
            pins, circ_scan = _pins_in_track(obs, track, map_pose, ccfg, scfg)
            was_coast = hand.coast
            new_ctrl = hand.update(pins, belief, ctrl)
            s_true = float(np.asarray(track.frenet(true_pose[:2])[0]))
            if hand.coast and not was_coast:
                m["coast_s"], m["coast_t"] = round(s_true, 2), round(t, 2)
                m["coast_pin_dist"] = round(pins_first_s - (s_true + x_rng[1]), 2) if scene.n else float("nan")
            if new_ctrl != ctrl:
                if new_ctrl == "obstacle":
                    if not m["entry_handover"]:
                        m["entry_handover"] = True
                        m["entry_s"], m["entry_t"] = round(s_true, 2), round(t, 2)
                        front = s_true + x_rng[1]
                        m["entry_pin_dist"] = round(pins_first_s - front, 2) if scene.n else float("nan")
                        m["v_entry_kmh"] = round(3.6 * st.v, 2)
                        m["entry_above_8"] = bool(3.6 * st.v > 8.0)
                        planner.reset()
                    else:
                        m["hand_backs"] += 1
                    path_odom = np.zeros((0, 3))
                else:
                    if not m["exit_handover"]:
                        m["exit_handover"] = True
                        m["exit_s"], m["exit_t"] = round(s_true, 2), round(t, 2)
                ctrl = new_ctrl
            res = None
            if ctrl == "obstacle":
                t0 = time.perf_counter()
                res = planner.plan(obs, scene, true_pose, st)
                plan_time += time.perf_counter() - t0
                n_replans += 1
                info = getattr(res, "info", None) or {}
                last_brake_reason = (None if (not res.brake and len(res.path))
                                     else str(info.get("reason") or info.get("trigger") or "brake"))
                if not res.brake and len(res.path):
                    path_odom = poses_from_frame(res.path, belief)
                    idx = 0
                    plan_ok = True
                    path_w = poses_from_frame(res.path, true_pose)
                    for j, sd in side_signature(path_w, scene.centres, s_obs, s_true).items():
                        if j in last_side and last_side[j] != sd:
                            flips += 1
                        last_side[j] = sd
                else:
                    n_brake += 1
                    plan_ok = False
                    if not len(path_odom):
                        path_odom = track_path(belief, map_pose)
                        idx = 0
            else:
                path_odom = centre_path(belief, map_pose)
                idx = 0
                plan_ok = True
                last_brake_reason = None
            v = st.v
            v_chk = max(v, sem.v_slow)
            d_stop = v_chk * (sem.scan_latency + jc.brake_delay) + v_chk * v_chk / (2 * jc.d_brake)
            emergency = False
            if len(path_odom):
                ex = _executed(path_odom, belief, v_chk, st.steer, d_stop + 0.3, ctl, veh, idx)
                circ = _circles(planner, obs, scene, true_pose, ccfg, scfg) if ctrl == "obstacle" else circ_scan
                if len(ex) and len(circ):
                    ex_e = np.c_[to_frame(ex[:, :2], belief), ex[:, 2] - belief[2]]
                    clr = box_circle_clearance(ex_e, circ[:, :2], circ[:, 2], x_rng, veh.width)
                    emergency = bool((clr < sem.margin).any())
            stop_brake = False
            if ctrl == "road" and m["exit_handover"]:
                if stop_state == "approach":
                    front_b = from_frame(np.array([[x_rng[1], 0.0]]), map_pose)[0]
                    d_to = (scene.s_stop - sem.stop_target) - float(np.asarray(track.frenet(front_b)[0]))
                    d_line = v * (sem.scan_latency + jc.brake_delay) + v * v / (2 * jc.d_brake)
                    stop_brake = d_to <= d_line + 0.2
                elif stop_state == "hold":
                    stop_brake = True
            if emergency or stop_brake:
                new_mode = "brake"
            elif ctrl == "road":
                new_mode = "coast" if (hand.coast and not m["entry_handover"]) else "road"
            else:
                new_mode = "nominal" if plan_ok else "slow"
            if new_mode == "brake" and mode != "brake":
                m["emergency_brakes" if emergency else "stopline_brakes"] += 1
            if new_mode != mode:
                m["speed_changes"] += 1
            mode = new_mode
            if record:
                records.append(dict(t=t, pose=true_pose.copy(), belief=belief.copy(), map_pose=map_pose.copy(), mode=mode,
                                    ctrl=ctrl, obs=obs, path=np.array(res.path) if res is not None else np.zeros((0, 3)),
                                    v=float(st.v)))
        belief_now = odo.now(st.pose)
        if len(path_odom):
            delta, idx = pure_pursuit(belief_now[0], belief_now[1], belief_now[2], path_odom, ctl.lookahead,
                                      veh.wheelbase, idx)
            if idx >= len(path_odom) - 2:
                mp_now = mloc.now(st.pose, belief_now)
                path_odom = centre_path(belief_now, mp_now) if ctrl == "road" else track_path(belief_now, mp_now)
                idx = 0
        else:
            delta = 0.0
        v_new = spd.target(st.v, mode)
        if spd.braking and not was_braking:
            m["braking_events"] += 1
        was_braking = spd.braking
        if spd.cmd == "light" and prev_cmd != "light":
            m["light_brake_events"] += 1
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
        if np.abs(dc).max() > h:
            outcome = "exit"
            break
        lat = st.v ** 2 * math.tan(st.steer) / veh.wheelbase
        peak_lat = max(peak_lat, abs(lat))
        if lat_prev is not None:
            peak_jerk = max(peak_jerk, abs(lat - lat_prev) / ctl.dt)
        lat_prev = lat
        front_t = float(np.asarray(track.frenet(from_frame(np.array([[x_rng[1], 0.0]]), pose))[0]).reshape(-1)[0])
        if scene.n and not np.isfinite(m["v_first_pin_kmh"]) and front_t >= pins_first_s:
            m["v_first_pin_kmh"] = round(3.6 * st.v, 2)
            m["first_pin_above_8"] = bool(3.6 * st.v > 8.0)
        if stop_state == "approach" and front_t > scene.s_stop:
            m["stop_pos"] = round(front_t - scene.s_stop, 3)
            outcome = "stop_miss"                             # crossed the line without a valid stop
            t = (k + 1) * ctl.dt
            break
        if st.v < ctl.stop_speed:
            stationary += ctl.dt
            if stop_state == "approach" and mode == "brake" and stop_brake:
                stop_state, hold = "hold", 0.0
                m["stop_reached"] = True
                m["stop_pos"] = round(front_t - scene.s_stop, 3)
                m["stop_ok"] = bool(-sem.stop_window <= front_t - scene.s_stop <= 0.0)
            if stop_state == "hold":
                hold += ctl.dt
                if hold >= sem.stop_hold:
                    ok = m["stop_ok"] and m["entry_handover"] and m["exit_handover"]
                    outcome = "success" if ok else "stop_miss"
                    t = (k + 1) * ctl.dt
                    break
            if stationary > sem.stall_limit:
                outcome = "stalled"
                m["stalled"] = True
                t = (k + 1) * ctl.dt
                break
        else:
            stationary = 0.0
    if outcome in ("stalled", "timeout"):
        if last_brake_reason == "safety filter":
            m["final_cause"] = "filter_refusal"
        elif last_brake_reason is not None:
            m["final_cause"] = "planner_refusal"
        elif emergency:
            m["final_cause"] = "emergency_check_with_plan"
        else:
            m["final_cause"] = "other"
        m["final_detail"] = (f"planner: {last_brake_reason or 'plan'}; ctrl {ctrl}; mode {mode}; emergency {emergency}; "
                             f"stop line {stop_brake} ({stop_state})")
    m["ctrl_at_end"] = ctrl
    m["score"] = SCORE[outcome]
    if ages:
        m["cam_age_mean"], m["cam_age_max"] = round(float(np.mean(ages)), 3), round(float(np.max(ages)), 3)
    r = EpisodeResult(scene.seed, getattr(planner, "name", "planner"), noise.name, scene.feasible, outcome, t,
                      float(min_clr), flips, peak_lat, peak_jerk, n_replans, n_brake,
                      1000 * plan_time / max(n_replans, 1), np.array(traj) if record else None, records)
    return r, m


# ----------------------------------------------------------------------------------------------------------- cache
def _code_hash() -> str:
    import hashlib
    from pathlib import Path
    here = Path(__file__).resolve().parent
    h = hashlib.sha256()
    for f in ("course_v2.py", "scene.py", "sem.py", "config.py", "geometry.py"):
        h.update((here / f).read_bytes())
    return h.hexdigest()[:16]


def v2_scene(seed: int, preset: str, cache: bool = True) -> Scene:
    """``generate_v2_scene`` with a disk cache (``data/scene_cache/course_v2/<code hash>/``, git-ignored): the oracle
    search on the longer course costs seconds per scene (minutes for some no-route scenes), and every level of a seed
    needs the same scene. The key includes a hash of the generator's source files, so a code change never reads a stale
    scene. ``cache=False`` regenerates (tests compare both)."""
    if not cache:
        return generate_v2_scene(seed, preset)
    import os
    import pickle
    from pathlib import Path
    from .config import REPO_ROOT
    d = Path(os.environ.get("GFSEM_SCENE_CACHE", REPO_ROOT / "data" / "scene_cache" / "course_v2")) / _code_hash()
    f = d / f"{preset}_{seed}.pkl"
    if f.exists():
        return pickle.loads(f.read_bytes())
    sc = generate_v2_scene(seed, preset)
    d.mkdir(parents=True, exist_ok=True)
    tmp = f.with_suffix(f".{os.getpid()}.tmp")
    tmp.write_bytes(pickle.dumps(sc))
    tmp.replace(f)                                        # atomic: parallel workers never read a partial file
    return sc
