"""Map localisation for the closed loops (DEVIATIONS "SIMULATOR VERSION CHANGE bounded map localisation", 2026-12-07).

Everything placed from the map (the goal line, the stop line, ``ego_state``'s track-relative offset and heading, the
track-direction fallback path) goes through a believed *map pose*; everything in the odometry frame (memory, kept plans,
edge memory / tracker, the controller between scans) through the odometry belief (``sim/odometry.py``).

``odom`` (simulators v1 / v2): the map pose IS the odometry belief (map quantities drift with the odometry).
``bounded`` (simulator v3): map pose = true pose displaced in the track frame (along-track, lateral; heading added) by a
per-episode constant offset drawn once plus per-replan Gaussian jitter at 1/3 of the offset sigmas, held between replans.
Own random stream, so odometry and scan draws are unchanged. Sigmas are assumptions until measured on Juno. With zero
offset and jitter the map pose is the true pose bit for bit.
"""
from __future__ import annotations

import math

import numpy as np

MODES = ("odom", "bounded")
# 1 sigma of the per-episode offset: (lateral m, along-track m, heading deg); jitter = 1/3 of these. EMX = L1 (as drift).
SIGMA = {"L0": (0.0, 0.0, 0.0), "L1": (0.05, 0.10, 0.5), "L2": (0.10, 0.20, 1.0), "L3": (0.20, 0.40, 1.5),
         "L4": (0.30, 0.60, 2.0)}
SIGMA["EMX"] = SIGMA["L1"]
SIGMA["zed_spec"] = SIGMA["zed_2x"] = SIGMA["L1"]        # course v2 levels (assumption)
JITTER_FRAC = 1.0 / 3.0


class MapLoc:
    def __init__(self, mode: str, noise, track, rng: np.random.Generator, sigma=None):
        assert mode in MODES, mode
        self.mode, self.track, self.rng = mode, track, rng
        self.bounded = mode == "bounded"
        if not self.bounded:
            return
        lat, alo, yaw = SIGMA[noise.name] if sigma is None else sigma
        self.sig = np.array([lat, alo, math.radians(yaw)], float)
        self.off = rng.normal(0.0, 1.0, 3) * self.sig                 # (lateral, along, yaw), drawn once
        self.jit = np.zeros(3)

    def replan(self, true_pose: np.ndarray, belief: np.ndarray) -> np.ndarray:
        if not self.bounded:
            return belief
        self.jit = self.rng.normal(0.0, 1.0, 3) * (self.sig * JITTER_FRAC)
        return self._apply(true_pose)

    def now(self, true_pose: np.ndarray, belief_now: np.ndarray) -> np.ndarray:
        """Between replans: the last offset + jitter on the current true pose (no new draw)."""
        return belief_now if not self.bounded else self._apply(true_pose)

    def _apply(self, p: np.ndarray) -> np.ndarray:
        d = self.off + self.jit
        q = np.array(p, float).copy()
        if not d.any():
            return q
        s = self.track.frenet(q[None, :2])[0]
        h = float(np.asarray(self.track.heading(s)).reshape(-1)[0])
        c, sn = math.cos(h), math.sin(h)
        q[0] += d[1] * c - d[0] * sn
        q[1] += d[1] * sn + d[0] * c
        q[2] += d[2]
        return q
