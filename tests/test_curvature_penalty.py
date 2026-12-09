"""Auxiliary stage-B curvature penalty (pre-registered follow-up, DEVIATIONS "Curvature penalty: draft"): zero on
feasible (teacher-like) paths, positive on over-curved ones, and the default (off) training loss is unchanged."""
import argparse
import math

import numpy as np
import torch

from gfsem.models.common import Normalizer
from gfsem.models.goalflow import GoalFlow, ModelConfig
from gfsem.models.rollout import RolloutConfig, curvature_penalty
from gfsem.train import CURV_KAPPA_TOL, losses

KMAX = RolloutConfig().kappa_max            # tan(10 deg) / 1.60 m


def arc(kappa, n=16, step=0.75):            # distance waypoints: 16 x 0.75 m
    s = step * torch.arange(1, n + 1, dtype=torch.float32)
    if abs(kappa) < 1e-9:
        return torch.stack([s, torch.zeros_like(s)], -1)
    return torch.stack([torch.sin(kappa * s) / kappa, (1 - torch.cos(kappa * s)) / kappa], -1)


def test_kappa_max_is_juno_10_degree_limit():
    assert math.isclose(KMAX, math.tan(math.radians(10.0)) / 1.60, rel_tol=1e-9)


def test_zero_on_feasible_paths():
    for k in (0.0, 0.5 * KMAX, 0.95 * KMAX, -0.95 * KMAX):
        assert float(curvature_penalty(arc(k), KMAX)) == 0.0


def test_positive_and_growing_on_over_curved_paths():
    p15, p30 = float(curvature_penalty(arc(1.5 * KMAX), KMAX)), float(curvature_penalty(arc(3.0 * KMAX), KMAX))
    assert p15 > 0 and p30 > p15
    expected = (0.5 * KMAX) ** 2                        # every interior curvature ~1.5 kmax
    assert math.isclose(p15, expected, rel_tol=0.1)


def test_training_threshold_is_kappa_max_times_1_01():
    assert CURV_KAPPA_TOL == 1.01
    assert float(curvature_penalty(arc(1.005 * KMAX), CURV_KAPPA_TOL * KMAX)) == 0.0
    assert float(curvature_penalty(arc(1.05 * KMAX), CURV_KAPPA_TOL * KMAX)) > 0.0


def test_differentiable():
    xy = arc(2.0 * KMAX).clone().requires_grad_(True)
    curvature_penalty(xy, KMAX).backward()
    assert xy.grad is not None and torch.isfinite(xy.grad).all() and xy.grad.abs().sum() > 0


def _tiny():
    torch.manual_seed(0)
    V = np.random.default_rng(0).normal(size=(64, 3)).astype(np.float32)
    m = GoalFlow(ModelConfig(D=64, heads=4, scorer_layers=1, gen_layers=1), V, Normalizer((0.7, -3.6), (12, 3.6)))
    b = dict(bev=torch.randn(2, 6, 128, 128), ego=torch.randn(2, 5), traj=torch.stack([arc(0.05), arc(-0.05)]))
    b["goal"] = torch.cat([b["traj"][:, -1], torch.zeros(2, 1)], 1)
    return m, b


def test_flag_off_is_the_unchanged_flow_loss():
    m, b = _tiny()
    args = argparse.Namespace(T=0.5, w5=0.1, w_aux=1.0)          # no curv_lambda attribute: old behaviour
    torch.manual_seed(1)
    t1, o1 = losses(m, b, "B", args)
    args0 = argparse.Namespace(T=0.5, w5=0.1, w_aux=1.0, curv_lambda=0.0)
    torch.manual_seed(1)
    t0, o0 = losses(m, b, "B", args0)
    torch.manual_seed(1)
    F_bev, F_ego, _ = m.perceive(b["bev"], b["ego"])
    ref = m.flow_loss(F_bev.detach(), F_ego.detach(), b["traj"], b["goal"])
    assert torch.equal(t0, t1) and torch.equal(t0, ref) and "l_curv" not in o0


def test_flag_on_same_flow_term_plus_penalty():
    m, b = _tiny()
    torch.manual_seed(1)
    t0, o0 = losses(m, b, "B", argparse.Namespace(T=0.5, w5=0.1, w_aux=1.0, curv_lambda=0.0))
    torch.manual_seed(1)
    t1, o1 = losses(m, b, "B", argparse.Namespace(T=0.5, w5=0.1, w_aux=1.0, curv_lambda=2.0))
    assert torch.equal(o0["l_flow"], o1["l_flow"])                 # same random draws, same flow term
    assert torch.allclose(t1, o1["l_flow"] + 2.0 * o1["l_curv"])
