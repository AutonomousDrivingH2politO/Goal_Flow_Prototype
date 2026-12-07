"""Believed pose (odometry) for the closed loops (DEVIATIONS "SIMULATOR VERSION CHANGE rigid odometry", 2026-12-06).

``additive`` (simulator v1, everything up to R1 / R2 / R7 and the December baselines): ``belief = true pose + drift``, the
drift a world-frame random walk in (x, y, yaw). A heading error does not rotate the believed displacement, so the odom
frame is not rigid: a remembered point moves by about (heading error) x (distance driven) even with no new drift.

``rigid`` (simulator v2): ``belief_{k+1} = belief_k (+) (Delta_k (+) n_k)`` with ``Delta_k = inv(true_k) (+) true_{k+1}``
(the true motion in the car frame) and ``n_k`` the same per-level noise as v1 (same draws in the same order, same
sqrt(ds / ref_ds) scaling), applied in the car frame. Implemented as ``belief = E (+) true pose`` with the accumulated
rigid error ``E_{k+1} = E_k (+) true_{k+1} (+) n_k (+) inv(true_{k+1})``, which is the same transform; while E is the
identity and the noise is zero the belief IS the true pose (bit for bit), so zero-noise runs equal v1's exactly.
Between replans: ``belief_now = E (+) true_now`` (v1: ``true_now + drift``); no noise between replans in either version.
"""
from __future__ import annotations

import math

import numpy as np

from .geometry import compose

MODES = ("additive", "rigid")


def inverse(p) -> np.ndarray:
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([-(c * p[0] + s * p[1]), s * p[0] - c * p[1], -p[2]])


class Odometry:
    """One episode's believed pose. ``replan(true_pose)`` at every replan (draws the noise, returns the belief);
    ``now(true_pose)`` between replans. ``offset``: initial error (tests: a constant heading offset)."""

    def __init__(self, mode: str, noise, rng: np.random.Generator, ref_ds: float = 0.30, per_distance: bool = True,
                 offset=None):
        assert mode in MODES, mode
        self.mode, self.noise, self.rng, self.ref_ds, self.per_distance = mode, noise, rng, ref_ds, per_distance
        self.drift = np.zeros(3) if offset is None else np.asarray(offset, float).copy()     # additive
        self.E = None if offset is None or not np.any(offset) else np.asarray(offset, float).copy()   # rigid
        self.last_xy = None
        self.bias = None                                 # VIO levels: drawn at the first replan

    def _increment(self, true_pose):
        """v1's draw: per-replan increment (or None when no drift is configured), scaled by sqrt(ds / ref_ds)."""
        nz = self.noise
        inc = None
        if getattr(nz, "vio_trans", None):                # course v2 VIO levels: per-episode biases per metre driven
            if self.bias is None:
                st = nz.vio_trans / math.sqrt(2.0)
                self.bias = np.array([self.rng.normal(0, st), self.rng.normal(0, st),
                                      self.rng.normal(0, math.radians(nz.vio_yaw_deg_per_m or 0.0))])
            ds = float(np.hypot(*(true_pose[:2] - self.last_xy))) if self.last_xy is not None else 0.0
            self.last_xy = true_pose[:2].copy()
            return self.bias * ds
        if nz.drift_xy > 0 or nz.drift_yaw_deg > 0:
            inc = np.array([self.rng.normal(0, nz.drift_xy), self.rng.normal(0, nz.drift_xy),
                            self.rng.normal(0, math.radians(nz.drift_yaw_deg))])
            if self.per_distance:
                ds = float(np.hypot(*(true_pose[:2] - self.last_xy))) if self.last_xy is not None else 0.0
                inc = inc * math.sqrt(ds / self.ref_ds)
        self.last_xy = true_pose[:2].copy()
        return inc

    def replan(self, true_pose: np.ndarray) -> np.ndarray:
        inc = self._increment(true_pose)
        if self.mode == "additive":
            if inc is not None:
                self.drift = self.drift + inc
            return true_pose + self.drift
        if inc is not None and np.any(inc):
            b = compose(true_pose, inc)                  # true pose with the noise applied in the car frame
            if self.E is not None:
                b = compose(self.E, b)
            self.E = compose(b, inverse(true_pose))
        return self.now(true_pose)

    def now(self, true_pose: np.ndarray) -> np.ndarray:
        if self.mode == "additive":
            return true_pose + self.drift
        return true_pose.copy() if self.E is None else compose(self.E, true_pose)
