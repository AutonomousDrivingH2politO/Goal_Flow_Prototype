"""Slot 1 phantom fix (DEVIATIONS "SLOT 1 SPEC", 2026-12-06): scenario tests of GoalFlowPlanner._circles with
phantom_fix=True. No model is loaded; the clusters of each scan are scripted (cluster_obstacles is replaced), the car
drives straight along +x, roof mount. "Blocks" = a filter circle within 0.3 m of the object's ego-frame position."""
from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

import gfsem.planners.corridor as corridor
from gfsem.planners.goalflow_planner import GoalFlowPlanner
from gfsem.sim.config import LidarConfig, VehicleConfig

PIN_R = 0.225
STEP = 0.3            # m per scan (3 m/s at 0.1 s)


class _Mem(GoalFlowPlanner):
    def __init__(self, phantom_fix=True):     # noqa: D107 (no model)
        self.memory_range, self.memory_obs_range, self.circle_gate = 4.0, 4.0, 0.6
        self.rear_x = VehicleConfig.from_yaml().body_x[0]
        self.entry_scans, self.mem_fix, self.phantom_fix = 1, False, phantom_fix
        self.lidar = LidarConfig.with_mount("roof")
        self.circ, self.prev_C, self.n_cur, self.k = [], np.zeros((0, 2)), 0, 0


def _obs(lidar, x_car):
    return SimpleNamespace(pose_odom=np.array([x_car, 0.0, 0.0]), sensor_xy=(lidar.mount_x, lidar.mount_y),
                           ray_angles=lidar.ray_angles, scan_ranges=np.full(lidar.n_rays, np.inf),
                           blind_zone=lidar.blind_zone)


def _lidar_sees(lidar, ego_xy, r=PIN_R, max_range=15.0):
    dx, dy = ego_xy[0] - lidar.mount_x, ego_xy[1] - lidar.mount_y
    d = math.hypot(dx, dy)
    return lidar.blind_zone < d - r and d <= max_range and abs(math.atan2(dy, dx)) <= math.radians(lidar.hfov_deg) / 2


def _drive(monkeypatch, objects, n_scans, x0=0.0, step=STEP, phantom_fix=True):
    """objects: list of (world_xy, seen(k, ego_xy, lidar) -> bool). Returns per scan: list of (ego_xy, blocked) per object."""
    P = _Mem(phantom_fix)
    state = {}
    monkeypatch.setattr(corridor, "cluster_obstacles", lambda obs, c, s: state["clusters"])
    out = []
    for k in range(n_scans):
        x = x0 + k * step
        ego = [np.array(w, float) - np.array([x, 0.0]) for w, _ in objects]
        seen = [e for e, (_, f) in zip(ego, objects) if f(k, e, P.lidar)]
        state["clusters"] = (np.array(seen).reshape(-1, 2), [PIN_R] * len(seen), None)
        P.k = k
        F = P._circles(_obs(P.lidar, x))
        out.append([(e, bool(len(F)) and float(np.hypot(F[:, 0] - e[0], F[:, 1] - e[1]).min()) <= 0.3) for e in ego])
    return out


def test_single_scan_spurious_near_field_never_blocks(monkeypatch):
    # one cluster, seen in scan 5 only, at a visible near-field position (3.5 m ahead, 0.4 m left of the car)
    x5 = 5 * STEP
    obj = (np.array([x5 + 3.5, 0.4]), lambda k, e, L: k == 5)
    res = _drive(monkeypatch, [obj], 20)
    assert not any(r[0][1] for r in res)


def test_pin_approached_from_far_blocks_continuously(monkeypatch):
    obj = (np.array([14.0, 1.2]), lambda k, e, L: _lidar_sees(L, e))
    res = _drive(monkeypatch, [obj], 60)
    rear = VehicleConfig.from_yaml().body_x[0]
    first = next(k for k, r in enumerate(res) if r[0][1])
    assert first == 0                                      # seen far-field at once (current-scan circle, unchanged)
    for k, r in enumerate(res):
        e, blocked = r[0]
        if e[0] >= rear and math.hypot(*e) <= 12.0:
            assert blocked, f"scan {k}: pin at ego {e} not blocking"


def test_pin_first_seen_inside_4m_blocks_from_second_sighting(monkeypatch):
    k0 = 3
    xk0 = k0 * STEP
    obj = (np.array([xk0 + 3.5, 1.0]), lambda k, e, L: k >= k0 and _lidar_sees(L, e))
    res = _drive(monkeypatch, [obj], 12)
    assert not any(res[k][0][1] for k in range(k0 + 1))   # before and at the first sighting: no block
    assert res[k0 + 1][0][1]                               # 2nd consecutive sighting: blocks
    for k in range(k0 + 1, 12):
        assert res[k][0][1], f"scan {k}"


def test_unconfirmed_circle_dropping_into_blind_zone_blocks(monkeypatch):
    k0 = 2
    xk0 = k0 * STEP
    # first sighting 2.9 m ahead (near surface 1.65 m from the sensor: visible); next scan it is inside the blind zone
    obj = (np.array([xk0 + 2.9, 0.3]), lambda k, e, L: k == k0)
    res = _drive(monkeypatch, [obj], 6)
    L = LidarConfig.with_mount("roof")
    e1 = res[k0 + 1][0][0]
    assert math.hypot(e1[0] - L.mount_x, e1[1]) - PIN_R <= L.blind_zone   # precondition: in the blind zone
    assert not res[k0][0][1]                               # first sighting, visible, unconfirmed: no block
    assert res[k0 + 1][0][1]                               # can no longer be observed: fail-safe block


def test_confirmed_circle_in_blind_zone_never_removed(monkeypatch):
    # car creeps up to a pin, sees it 3 scans (confirmed), then stops with the pin in the blind zone for 30 scans
    xs = [0.0, 0.3, 0.6, 0.9] + [0.9] * 30
    pin = np.array([3.6, 0.2])
    P = _Mem(True)
    state = {}
    monkeypatch.setattr(corridor, "cluster_obstacles", lambda obs, c, s: state["clusters"])
    blocked = []
    for k, x in enumerate(xs):
        e = pin - np.array([x, 0.0])
        vis = k < 3
        state["clusters"] = (e[None] if vis else np.zeros((0, 2)), [PIN_R] if vis else [], None)
        P.k = k
        F = P._circles(_obs(P.lidar, x))
        blocked.append(bool(len(F)) and float(np.hypot(F[:, 0] - e[0], F[:, 1] - e[1]).min()) <= 0.3)
    L = P.lidar
    e_end = pin - np.array([0.9, 0.0])
    assert math.hypot(e_end[0] - L.mount_x, e_end[1]) - PIN_R <= L.blind_zone   # precondition
    assert all(blocked[1:]), blocked
    assert len(P.circ) == 1 and P.circ[0][4] == 1


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_flag_off_identical_to_current_memory(monkeypatch, seed):
    """phantom_fix=False runs the unchanged _circles path (random clusters, same outputs as a planner without the flag)."""
    rng = np.random.default_rng(seed)
    seq = [rng.uniform([1.0, -3.0], [12.0, 3.0], (rng.integers(0, 4), 2)) for _ in range(40)]
    outs = []
    for flag in (False, None):
        P = _Mem(False)
        if flag is None:
            del P.phantom_fix                              # a planner object without the attribute (as _CircleMemory)
        res = []
        for k, cl in enumerate(seq):
            monkeypatch.setattr(corridor, "cluster_obstacles", lambda obs, c, s, cl=cl: (cl, [PIN_R] * len(cl), None))
            P.k = k
            res.append(P._circles(_obs(P.lidar, 0.3 * k)).copy())
        outs.append(res)
    for a, b in zip(*outs):
        assert a.shape == b.shape and np.array_equal(a, b)
