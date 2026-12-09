"""Simulator v3 "bounded map localisation" (DEVIATIONS 2026-12-07)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

from gfsem.sim.config import NOISE_LEVELS
from gfsem.sim.maploc import SIGMA, MapLoc

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))


def _track():
    import eval_corridor as E
    from gfsem.sim.sem import sem_scene_config
    E._SCFG[0] = sem_scene_config("sem_course_w12")
    return E._scene(800001, "sem_course_w12").track


def test_odom_mode_is_the_belief():
    m = MapLoc("odom", NOISE_LEVELS["L4"], None, np.random.default_rng(0))
    b = np.array([1.0, 2.0, 0.3])
    assert m.replan(np.zeros(3), b) is b and m.now(np.zeros(3), b) is b


def test_zero_error_is_true_pose_bit_for_bit():
    tr = _track()
    for lv in ("L0", "L4"):
        m = MapLoc("bounded", NOISE_LEVELS[lv], tr, np.random.default_rng(1), sigma=(0.0, 0.0, 0.0) if lv == "L4" else None)
        p = np.array([3.21, -0.4, 0.05])
        assert np.array_equal(m.replan(p, p + 1), p) and np.array_equal(m.now(p, p + 1), p)


def test_bounded_error_does_not_grow_with_distance():
    """L4, 2000 episodes along the centreline: lateral / along / heading error at 40 m has the same spread as at 5 m
    (constant offset + jitter), and stays within 5 sigma of the offset + jitter."""
    tr = _track()
    lat_s, alo_s, yaw_s = SIGMA["L4"]
    tot = math.sqrt(1 + (1 / 3) ** 2)
    E = {5.0: [], 40.0: []}
    for k in range(2000):
        m = MapLoc("bounded", NOISE_LEVELS["L4"], tr, np.random.default_rng(10_000 + k))
        for i in range(1, int(40 / 0.30) + 2):
            s = i * 0.30
            p = tr.pose(s, 0.0, 0.0)
            q = m.replan(p, p)
            for d in E:
                if abs(s - d) < 0.15:
                    sq, dq = (float(np.asarray(x).reshape(-1)[0]) for x in tr.frenet(q[None, :2]))
                    E[d].append((dq, sq - s, math.degrees(q[2] - p[2])))
    a, b = np.array(E[5.0]), np.array(E[40.0])
    for j, sig in enumerate((lat_s, alo_s, yaw_s)):
        ra = a[:, j].std() / (sig * tot)
        rb = b[:, j].std() / (sig * tot)
        assert 0.9 < ra < 1.1 and 0.9 < rb < 1.1, (j, ra, rb)
        assert np.abs(b[:, j]).max() < 5 * sig * tot


def test_l0_episode_identical_odom_vs_bounded():
    """L0 (no noise): the bounded map pose is the true pose and so is the odometry belief; full rows identical
    (baseline (a)+filter: stop line, fallback, kept plan, memory all exercised)."""
    import eval_corridor as E
    rows = {}
    for ml in ("odom", "bounded"):
        r = E.run_one(("observed_stubfix_filter", 800001, "L0", "roof", "juno_bangbang", None, "sem_course_w12", "brake",
                       "emx", "rigid", ml))
        rows[ml] = {k: v for k, v in r.items() if k not in ("plan_times", "plan_expansions", "plan_ms", "maploc")}
    a, b = rows["odom"], rows["bounded"]
    diff = {k: (a[k], b[k]) for k in a if not (a[k] == b[k] or (isinstance(a[k], float) and math.isnan(a[k]) and math.isnan(b[k])))}
    assert not diff, diff


def test_bounded_changes_l4():
    """Sanity: at L4 the bounded map pose differs from the odometry belief (goal line in the observation moves)."""
    tr = _track()
    m = MapLoc("bounded", NOISE_LEVELS["L4"], tr, np.random.default_rng(3))
    p = tr.pose(10.0, 0.0, 0.0)
    assert np.abs(m.replan(p, p) - p).max() > 1e-3
