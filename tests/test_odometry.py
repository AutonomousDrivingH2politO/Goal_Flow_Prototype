"""Simulator v2 "rigid odometry" (DEVIATIONS "SIMULATOR VERSION CHANGE rigid odometry", 2026-12-06)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

from gfsem.sim.config import NOISE_LEVELS
from gfsem.sim.geometry import compose, from_frame, to_frame
from gfsem.sim.odometry import Odometry, inverse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))


def _drive(n=120, seed=0):
    """A true trajectory (x, y, yaw) at 0.30 m per replan with gentle random curvature."""
    rng = np.random.default_rng(seed)
    p = np.array([0.0, 0.0, 0.0])
    out = [p.copy()]
    for _ in range(n):
        p = compose(p, np.array([0.30, 0.0, rng.uniform(-0.05, 0.05)]))
        out.append(p.copy())
    return out


def test_inverse():
    p = np.array([1.3, -0.4, 0.7])
    assert np.allclose(compose(p, inverse(p)), 0, atol=1e-12)
    assert np.allclose(compose(inverse(p), p), 0, atol=1e-12)


@pytest.mark.parametrize("level", ["L0", "L2", "L4"])
def test_zero_drift_beliefs_identical(level):
    """With no drift (drift sigmas 0) both models return the true pose bit for bit, at replans and between them."""
    from dataclasses import replace
    nz = replace(NOISE_LEVELS[level], drift_xy=0.0, drift_yaw_deg=0.0)
    A = Odometry("additive", nz, np.random.default_rng(1))
    R = Odometry("rigid", nz, np.random.default_rng(1))
    for p in _drive():
        a, r = A.replan(p), R.replan(p)
        assert np.array_equal(a, p) and np.array_equal(r, p)
        assert np.array_equal(A.now(p + 0.01), R.now(p + 0.01))


def test_rigid_increment_matches_spec():
    """belief_{k+1} = belief_k (+) inv(true_k) (+) true_{k+1} (+) n_k, with n_k = v1's (scaled) draw."""
    nz = NOISE_LEVELS["L4"]
    R = Odometry("rigid", nz, np.random.default_rng(7))
    twin = np.random.default_rng(7)                       # replays the same draws
    traj = _drive(60, seed=3)
    b_prev, t_prev = R.replan(traj[0]), traj[0]
    for _ in range(3):
        twin.normal()                                    # first replan's draw (ds = 0)
    for t in traj[1:]:
        n = np.array([twin.normal(0, nz.drift_xy), twin.normal(0, nz.drift_xy), twin.normal(0, math.radians(nz.drift_yaw_deg))])
        n = n * math.sqrt(float(np.hypot(*(t[:2] - t_prev[:2]))) / 0.30)
        want = compose(compose(b_prev, compose(inverse(t_prev), t)), n)
        b = R.replan(t)
        assert np.allclose(b[:2], want[:2], atol=1e-9) and abs(math.remainder(b[2] - want[2], 2 * math.pi)) < 1e-9
        b_prev, t_prev = b, t


def test_constant_heading_offset_points_fixed_in_world():
    """A pin remembered (odom frame) at one pose stays at its true place after driving 3 m: rigid yes, additive no."""
    nz = NOISE_LEVELS["L0"]
    delta = math.radians(3.0)
    traj = _drive(10, seed=5)                            # 3 m
    pin_w = from_frame(np.array([[2.0, 1.0]]), traj[0])  # 2 m ahead, 1 m left of the first pose
    err = {}
    for mode in ("rigid", "additive"):
        O = Odometry(mode, nz, np.random.default_rng(0), offset=(0.0, 0.0, delta))
        b0 = b = O.replan(traj[0])
        m_odom = from_frame(to_frame(pin_w, traj[0]), b0)          # stored from the sensor (true ego) via the belief
        for p in traj[1:]:
            b = O.replan(p)
        est = to_frame(m_odom, b)[0]
        true = to_frame(pin_w, traj[-1])[0]
        err[mode] = float(np.hypot(*(est - true)))
    assert err["rigid"] < 1e-9, err
    assert err["additive"] > 0.5 * delta * 3.0, err                # creeps ~ heading offset x distance driven


def test_episode_identical_at_zero_noise():
    """L0 (no noise of any kind): a full sem_course episode is identical in both models, with a planner that uses
    pose_odom (baseline (a)+filter: kept plan, fail cache, near-field circle memory)."""
    import eval_corridor as E
    rows = {}
    for mode in ("additive", "rigid"):
        job = ("observed_stubfix_filter", 800001, "L0", "roof", "juno_bangbang", None, "sem_course_w12", "brake", "emx",
               mode)
        r = E.run_one(job)
        rows[mode] = {k: v for k, v in r.items() if k not in ("plan_times", "plan_expansions", "plan_ms", "odometry")}  # timing differs
    a, b = rows["additive"], rows["rigid"]
    assert a.keys() == b.keys()
    diff = {k: (a[k], b[k]) for k in a if not (a[k] == b[k] or (isinstance(a[k], float) and math.isnan(a[k])
                                                                 and math.isnan(b[k])))}
    assert not diff, diff
