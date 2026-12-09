"""C++ rollout backend (RolloutConfig(backend="cpp"), DEVIATIONS 2026-12-06) vs the torch rollout_distance, as in
scripts/rollout_port/test_rollout_port.py (unit part): random candidate sets, float32 and float64. Needs the prebuilt
extension (scripts/build_rollout_ext.sh); skipped if it is not built."""
from __future__ import annotations

import numpy as np
import pytest
import torch

from gfsem.models.rollout import RolloutConfig, rollout

try:
    from gfsem.ext import load_rollout_cpp
    load_rollout_cpp()
    HAVE = True
except ImportError:
    HAVE = False

pytestmark = pytest.mark.skipif(not HAVE, reason="C++ rollout not built (scripts/build_rollout_ext.sh)")


def random_sets(n_total=10_000, batch=100, seed=0):
    rng = np.random.default_rng(seed)
    sets = []
    for _ in range(n_total // batch):
        T = 16
        h0 = rng.uniform(-0.5, 0.5, batch)
        k = rng.uniform(-0.12, 0.12, batch)
        ds = rng.uniform(0.4, 0.9, batch)
        s = np.arange(1, T + 1)[None] * ds[:, None]
        th = h0[:, None] + k[:, None] * s
        xy = np.stack([np.cumsum(ds[:, None] * np.cos(th), 1), np.cumsum(ds[:, None] * np.sin(th), 1)], -1)
        xy = xy + rng.normal(0, 0.05, xy.shape)
        sets.append((torch.tensor(xy, dtype=torch.float32), torch.tensor(rng.uniform(0.3, 4.0, batch), dtype=torch.float32),
                     torch.tensor(rng.uniform(-0.17, 0.17, batch), dtype=torch.float32)))
    return sets


@pytest.mark.parametrize("dtype,tol", [(torch.float32, 1e-4), (torch.float64, 1e-9)])
def test_cpp_matches_torch(dtype, tol):
    tc, cc = RolloutConfig(mode="distance"), RolloutConfig(mode="distance", backend="cpp")
    worst = 0.0
    for c, v, s in random_sets():
        c, v, s = c.to(dtype), v.to(dtype), s.to(dtype)
        a, b = rollout(c, v, s, tc), rollout(c, v, s, cc)
        assert a.shape == b.shape and b.dtype == dtype
        worst = max(worst, float((a - b).abs().max()))
    assert worst <= tol, worst


def test_default_backend_is_torch():
    assert RolloutConfig().backend == "torch" and RolloutConfig(mode="distance").backend == "torch"
