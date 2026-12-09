"""Course v2 (DEVIATIONS "COURSE V2 FINAL SPEC", 2026-12-07): tests written before any run."""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from gfsem.sim.config import BASE_LINK_X, NOISE_LEVELS, VehicleConfig  # noqa: E402
from gfsem.sim.course_v2 import (CameraConfig, CameraEdges, HandoverMonitor, ProfileTrack, V2Config,  # noqa: E402
                                 curvature_profile, generate_v2_scene, project_ground, receding_goal, v2_scene)
from gfsem.sim.geometry import from_frame, to_frame  # noqa: E402

PRESET = "sem_course_v2_w12"


@pytest.fixture(scope="module")
def scenes():
    return {s: v2_scene(s, PRESET) for s in (800001, 800002, 800003)}


# ------------------------------------------------------------------------------------------------ course v1 unchanged
def test_course_v1_reproduces_logged_rows():
    """(a) on course v1, simulator v3 settings as `run_baselines_v3.sh`: outcome, time and replans equal the committed
    rows (the shared-module edits for course v2 leave course v1 bit for bit)."""
    import eval_corridor as E
    rows = {(r["seed"], r["noise"]): r for r in csv.DictReader(open(
        ROOT / "reports/lidar_demo/sem_course/baselines_v3/sem_course_w12_a/results.csv"))}
    for seed, lvl in ((800001, "L0"), (800002, "L2"), (800004, "L4")):
        E._scene.cache_clear()
        r = E.run_one(("observed_stubfix", seed, lvl, "roof", "juno_bangbang", None, "sem_course_w12", "brake", "emx",
                       "rigid", "bounded"))
        ref = rows[(str(seed), lvl)]
        assert r["outcome"] == ref["outcome"], (seed, lvl)
        assert abs(r["time"] - float(ref["time"])) < 1e-9 and r["n_replans"] == int(ref["n_replans"]), (seed, lvl)


# ------------------------------------------------------------------------------------------------ track
def test_profile_track_geometry():
    tr = ProfileTrack([-10, 30, 35, 60, 65, 130], [0, 0, 1 / 30, 1 / 30, -1 / 50, -1 / 50], 12.0, -10, 120)
    assert np.allclose(tr.pose(0.0), 0.0, atol=1e-12)
    rng = np.random.default_rng(0)
    s, d = rng.uniform(-8, 118, 5000), rng.uniform(-9, 9, 5000)
    s2, d2 = tr.frenet(tr.point(s, d))
    assert np.abs(s2 - s).max() < 2e-3 and np.abs(d2 - d).max() < 2e-3
    # heading = integral of curvature; arc length = station spacing (no gaps)
    assert np.allclose(np.diff(tr.yaw) / tr.ds, 0.5 * (tr.k[1:] + tr.k[:-1]), atol=1e-9)
    assert np.allclose(np.hypot(*np.diff(tr.xy, axis=0).T), tr.ds, atol=1e-9)
    sc, dc = tr.frenet(np.array([5.0, 1.0]))                         # single point -> scalars
    assert np.ndim(sc) == 0 and abs(float(sc) - 5.0) < 1e-6 and abs(float(dc) - 1.0) < 1e-6


def test_curvature_profile_ranges():
    cc = V2Config().curvature
    for seed in range(200):
        S, K = curvature_profile(np.random.default_rng(seed), -10.0, 45.0, 140.0, cc)
        assert np.all(np.diff(S) >= -1e-9)
        sec = np.abs(K[S <= 45.0 + 1e-9])
        road = np.abs(K[S > 45.0 + cc.transition - 1e-9])
        assert sec.max() <= cc.sector[2] + 1e-12 and road.max() <= cc.road[2] + 1e-12
        nz = sec[sec > 0]
        assert (nz >= cc.sector[1] - 1e-12).all()
        assert S[-1] >= 140.0


# ------------------------------------------------------------------------------------------------ scene
def test_scene_ranges_and_determinism(scenes):
    v2 = V2Config()
    for seed, sc in scenes.items():
        e = sc.v2
        assert v2.approach[0] <= e["approach"] <= v2.approach[1]
        assert v2.sector[0] <= e["sector"] <= v2.sector[1]
        assert v2.road[0] <= e["road"] <= v2.road[1]
        assert abs(e["entry_d"]) <= 0.7 and abs(math.degrees(e["entry_psi"])) <= 5.0 + 1e-9
        assert 11.0 / 3.6 <= e["entry_v"] <= 13.0 / 3.6                 # road-mode band (decision 7)
        s0, s1 = sc.s_field
        assert abs(s0 - e["approach"]) < 1e-9 and abs(s1 - s0 - e["sector"]) < 1e-9
        assert abs(sc.s_stop - s1 - e["road"]) < 1e-9
        assert 8 <= sc.n <= 12 if sc.layout != "wall" else sc.n >= 8
        s_p, d_p = sc.track.frenet(sc.centres)
        assert (s_p >= s0 - 0.3).all() and (s_p <= s1 + 0.3).all()
        assert (np.abs(d_p) <= sc.track.width / 2).all()
        assert sc.track.s_max >= sc.s_stop + 10.0 - 1e-6
        again = generate_v2_scene(seed, PRESET)
        assert np.array_equal(again.centres, sc.centres) and again.feasible == sc.feasible
        assert again.s_stop == sc.s_stop


def test_v1_presets_untouched_by_v2_streams():
    """Course v1's generator never sees the course v2 draws (separate module and streams)."""
    from gfsem.sim.sem import generate_sem_scene
    a, b = generate_sem_scene(800001, "sem_course_w12"), generate_sem_scene(800001, "sem_course_w12")
    assert np.array_equal(a.centres, b.centres) and a.course is None and a.v2 is None


# ------------------------------------------------------------------------------------------------ goal
def test_receding_goal(scenes):
    sc = scenes[800001]
    tr = sc.track
    for s in (0.0, 20.0, 50.0):
        p = tr.pose(s, 0.8, 0.05)
        g = receding_goal(tr, p)
        gw = from_frame(g, p)
        sg, dg = tr.frenet(gw)
        s_p = float(tr.frenet(p[:2])[0])
        assert np.allclose(sg, s_p + 12.0, atol=1e-3)
        assert np.allclose(np.sort(dg), [-(tr.width / 2 - 0.5), tr.width / 2 - 0.5], atol=1e-3)


# ------------------------------------------------------------------------------------------------ camera
def test_camera_constants():
    cam = CameraConfig()
    assert abs(cam.x - (BASE_LINK_X + 1.1)) < 1e-12 and abs(cam.x - 2.30) < 1e-12 and cam.h == 1.0
    left = math.degrees(math.atan(cam.cx / cam.fx))
    right = math.degrees(math.atan((cam.width_px - cam.cx) / cam.fx))
    assert abs(left - 49.4) < 0.1 and abs(right - 51.0) < 0.1 and abs(left + right - 100.4) < 0.1   # decision 4


def test_project_ground_exact_and_error_growth():
    cam = CameraConfig()
    P = np.c_[np.linspace(5.5, 15, 20), np.full(20, 6.0)]                 # left edge in view from x 5.1 m
    g, ok = project_ground(P, cam, 0.0, 0.0, None)
    assert ok.all() and np.allclose(g, P, atol=1e-9)
    # a pitch error moves the recovered point by ~x^2 (range) -> lateral shift grows with x
    g2, _ = project_ground(P, cam, math.radians(0.3), 0.0, None)
    err = np.abs(g2[:, 0] - P[:, 0])
    assert np.all(np.diff(err) > 0) and abs((err[-1] / err[0]) / (15.0 / 5.5) ** 2 - 1.0) < 0.1     # ~ x^2
    # outside the 110 deg field of view: not imaged
    _, ok = project_ground(np.array([[4.9, 6.0], [5.3, 6.0], [4.8, -6.0], [5.0, -6.0]]), cam, 0.0, 0.0, None)
    assert ok.tolist() == [False, True, False, True]                       # 49.4 deg left, 51.0 deg right


def test_camera_l0_exact_fov_range_occlusion(scenes):
    sc = scenes[800001]
    cam = CameraConfig()
    ce = CameraEdges(sc, cam, np.random.default_rng(0), NOISE_LEVELS["L0"])
    p = sc.track.pose(0.0, 0.0, 0.0)
    ce.capture(0.0, p, p)
    pts, side, _ = ce.current(1.0, p)
    _, d = sc.track.frenet(from_frame(pts.astype(float), p))
    assert np.allclose(np.abs(d), sc.track.width / 2, atol=1e-3)
    rel = pts - np.array([cam.x, cam.y])
    r = np.hypot(*rel.T)
    assert (r >= cam.r_min - 1e-6).all() and (r <= cam.r_max + 1e-6).all()
    ang = np.degrees(np.arctan2(rel[:, 1], rel[:, 0]))
    assert (ang <= 49.42).all() and (ang >= -51.02).all()
    # a pin between the camera and the left edge hides the line behind it
    sc2 = generate_v2_scene(800001, PRESET)
    sc2.centres = np.array(from_frame(np.array([[cam.x + 4.0, 4.6]]), p)).reshape(1, 2)
    sc2.radii, sc2.heights, sc2.classes = np.array([0.225]), np.array([1.10]), np.array([1], np.int8)
    ce2 = CameraEdges(sc2, cam, np.random.default_rng(0), NOISE_LEVELS["L0"])
    ce2.capture(0.0, p, p)
    p2, s2, _ = ce2.current(1.0, p)
    hidden = (side > 0) & (np.abs(np.arctan2(pts[:, 1], pts[:, 0] - cam.x) - math.atan2(4.6, 4.0)) < 0.02)
    assert hidden.any() and len(p2) < len(pts)


def test_camera_timing_latency_and_odometry_move(scenes):
    sc = scenes[800002]
    cam = CameraConfig()
    ce = CameraEdges(sc, cam, np.random.default_rng(3), NOISE_LEVELS["L0"])
    caps = []
    for k in range(400):                                       # 20 s at the 0.05 s step
        t = 0.05 * k
        if ce.due(t):
            p = sc.track.pose(2.0 * t, 0.0, 0.0)
            ce.capture(t, p, p)
            caps.append(t)
    dt = np.diff(caps)
    assert dt.min() >= 0.1 - 1e-9 and dt.max() <= 0.15 + 1e-9          # 3 / (24..27 fps) on the 0.05 s grid
    assert abs(len(caps) / 20.0 - 8.5) < 0.6
    # nothing before the latency; afterwards the latest ready update, moved into the current frame
    ce2 = CameraEdges(sc, cam, np.random.default_rng(3), NOISE_LEVELS["L0"])
    p0 = sc.track.pose(5.0, 0.0, 0.0)
    ce2.capture(0.0, p0, p0)
    assert len(ce2.current(0.05, p0)[0]) == 0
    p1 = sc.track.pose(5.3, 0.2, 0.01)
    pts, _, age = ce2.current(0.1, p1)
    assert abs(age - 0.1) < 1e-12
    W = from_frame(pts.astype(float), p1)
    _, d = sc.track.frenet(W)
    assert np.allclose(np.abs(d), sc.track.width / 2, atol=1e-3)     # same world line after the move


def test_camera_noise_and_dropouts_l2(scenes):
    sc = scenes[800001]
    cam = CameraConfig()
    p = sc.track.pose(0.0, 0.0, 0.0)
    n_exact = None
    counts, errs = [], []
    for i in range(200):
        ce = CameraEdges(sc, cam, np.random.default_rng(i), NOISE_LEVELS["L2"])
        ce.capture(0.0, p, p)
        pts, _, _ = ce.current(1.0, p)
        counts.append(len(pts))
        if len(pts):
            _, d = sc.track.frenet(from_frame(pts.astype(float), p))
            errs.append(np.abs(np.abs(d) - 6.0))
    ce0 = CameraEdges(sc, cam, np.random.default_rng(0), NOISE_LEVELS["L0"])
    ce0.capture(0.0, p, p)
    n_exact = len(ce0.current(1.0, p)[0])
    assert np.mean(counts) < n_exact                                   # dropouts
    assert sum(c == 0 for c in counts) < 10                            # whole-image loss is rare (p 0.02 per side)
    e = np.concatenate(errs)
    assert 0.0 < np.median(e) < 0.5


# ------------------------------------------------------------------------------------------------ odometry levels
def test_zed_odometry_levels():
    from gfsem.sim.odometry import Odometry
    from gfsem.sim.geometry import compose
    for lvl, frac, yaw in (("zed_spec", 0.0035, 0.005), ("zed_2x", 0.0070, 0.010)):
        nz = NOISE_LEVELS[lvl]
        assert nz.vio_trans == frac and nz.vio_yaw_deg_per_m == yaw and nz.drift_xy == 0.0
        pos, hd = [], []
        for i in range(1500):
            o = Odometry("rigid", nz, np.random.default_rng([i, 2]))
            for k in range(101):                                       # 50 m straight at 0.5 m per replan
                b = o.replan(np.array([0.5 * k, 0.0, 0.0]))
            pos.append(np.hypot(b[0] - 50.0, b[1]))
            hd.append(math.degrees(b[2]))
        # heading 1 sigma = yaw x distance; position error at least the translation part
        assert abs(np.std(hd) / (yaw * 50.0) - 1.0) < 0.1
        assert np.sqrt(np.mean(np.square(pos))) > 0.9 * frac * 50.0
    # L0-L4 unchanged (no VIO fields)
    for lvl in ("L0", "L1", "L2", "L3", "L4", "EMX"):
        assert NOISE_LEVELS[lvl].vio_trans is None


# ------------------------------------------------------------------------------------------------ handovers
def test_handover_state_machine():
    v2 = V2Config()
    FX = 2.2375                                                                # front bumper (ego x)
    hm = HandoverMonitor(v2, -0.6375, FX)
    b = np.zeros(3)
    assert hm.update(np.array([[FX + 10.0, 0.5]]), b, "road") == "road"       # 10 m from the bumper, once: not yet
    assert hm.update(np.array([[FX + 9.8, 0.5]]), b, "road") == "obstacle"    # same pin, 2nd scan: entry
    hm2 = HandoverMonitor(v2, -0.6375, FX)
    assert hm2.update(np.array([[FX + 6.0, 0.5]]), b, "road") == "road"
    assert hm2.update(np.array([[FX + 6.0, -3.0]]), b, "road") == "road"      # a different spot: no entry (debounce)
    assert hm2.update(np.array([[FX + 11.5, 0.0]]), b, "road") == "road"      # beyond 11 m from the bumper
    assert hm2.update(np.array([[FX + 11.5, 0.0]]), b, "road") == "road"      # ... even on 2 scans
    assert hm2.coast                                                           # but within 40 m on 2 scans: coasting
    # exit: pins remembered until the car is past them; 5 clear scans needed
    hm3 = HandoverMonitor(v2, -0.6375, FX)
    hm3.update(np.array([[4.0, 1.0]]), b, "road")
    hm3.update(np.array([[4.0, 1.0]]), b, "road")
    x = 0.0
    out = []
    for k in range(20):
        x += 0.5
        out.append(hm3.update(np.zeros((0, 2)), np.array([x, 0.0, 0.0]), "obstacle"))
    first = out.index("road")
    # the pin (world x 4.0) is behind the rear bumper once x > 4.64 -> scan 10 (x 5.0) is the first clear one
    assert first == 9 + v2.exit_scans - 1
    assert hm3.update(np.array([[5.0, 0.0]]), np.array([x, 0, 0]), "road") == "road"
    assert hm3.update(np.array([[4.8, 0.0]]), np.array([x + 0.2, 0, 0]), "road") == "obstacle"   # hand-back


def test_coast_trigger_range():
    v2 = V2Config()
    FX = 2.2375
    for d, want in ((39.5, True), (40.5, False)):
        hm = HandoverMonitor(v2, -0.6375, FX)
        hm.update(np.array([[FX + d, 0.0]]), np.zeros(3), "road")
        assert not hm.coast                                                    # one scan never triggers
        hm.update(np.array([[FX + d, 0.0]]), np.zeros(3), "road")
        assert hm.coast == want


def test_road_speed_modes_never_brake():
    from gfsem.sim.config import JunoSpeedConfig
    from gfsem.sim.course_v2 import RoadSpeed
    from gfsem.sim.sem import SemConfig
    jc = JunoSpeedConfig()
    sp = RoadSpeed(jc, SemConfig(), 0.05, (11 / 3.6, 13 / 3.6))
    v = 1.0
    for _ in range(400):                                                       # accelerate into the road band
        v = sp.target(v, "road")
        assert not sp.braking
    assert 10.5 / 3.6 <= v <= 13.5 / 3.6
    v0 = v
    for _ in range(200):                                                       # 10 s coasting
        v = sp.target(v, "coast")
        assert not sp.braking and sp.cmd is None
    assert abs((v0 - v) - jc.d_coast * 10.0) < 0.05 + jc.a_open * jc.valve_delay


def test_lidar_range_course_v2():
    assert V2Config().lidar_max_range >= 45.0


# ------------------------------------------------------------------------------------------------ end to end
@pytest.mark.parametrize("preset", ["sem_course_v2_w12", "sem_course_v2_w14"])
def test_episode_end_to_end_a(preset):
    import eval_corridor as E
    E._scene.cache_clear()
    r = E.run_one(("observed_stubfix", 800001, "L0", "roof", "juno_bangbang", None, preset, "brake", "emx", "rigid",
                   "bounded"))
    assert r["scene_preset"] == preset
    assert r["entry_handover"]
    assert r["outcome"] in ("success", "collision", "exit", "stalled", "timeout", "stop_miss")
    if r["outcome"] == "success":
        assert r["exit_handover"] and r["stop_ok"] and -3.5 <= r["stop_pos"] <= 0.0 and r["score"] == 1
    assert 0.06 <= r["cam_age_mean"] <= 0.25
