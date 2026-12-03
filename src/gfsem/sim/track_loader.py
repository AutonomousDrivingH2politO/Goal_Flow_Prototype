"""Optional polyline track (DEVIATIONS "Juno-conditions track"): ready for a later export of the real course (e.g. from
CARLA by a teammate). Nothing depends on it; the generic constant-curvature ``Track`` stays the default.

File format (JSON, or CSV with the same column names, one row per station):

    {"source": "<where it was exported from>",
     "stations": [{"x": .., "y": .., "w_left": .., "w_right": .., "edge_left": "line|curb|grass",
                   "edge_right": "line|curb|grass"}, ...]}

x, y: centreline in metres (any local frame); w_left / w_right: distance from the centreline to each edge; edge types
per station. ``PolylineTrack`` offers the interface the simulator uses on ``Track`` (centre, heading, point, pose,
frenet, edges, polygon, width), with ``width`` = the narrowest total width (the exit check is conservative) and the
per-station widths in ``w_left`` / ``w_right``.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np


class PolylineTrack:
    def __init__(self, xy: np.ndarray, w_left: np.ndarray, w_right: np.ndarray, edge_left=None, edge_right=None,
                 source: str = ""):
        self.xy = np.asarray(xy, float)
        seg = np.diff(self.xy, axis=0)
        self.s = np.r_[0.0, np.cumsum(np.hypot(*seg.T))]
        self.yaw = np.unwrap(np.r_[np.arctan2(seg[:, 1], seg[:, 0]), np.arctan2(seg[-1, 1], seg[-1, 0])])
        self.w_left, self.w_right = np.asarray(w_left, float), np.asarray(w_right, float)
        self.edge_left, self.edge_right, self.source = edge_left, edge_right, source
        self.width = float(np.min(self.w_left + self.w_right))
        self.s_min, self.s_max = 0.0, float(self.s[-1])
        self.kappa = float("nan")                        # not constant; see curvature()

    def centre(self, s):
        s = np.asarray(s, float)
        return np.stack([np.interp(s, self.s, self.xy[:, 0]), np.interp(s, self.s, self.xy[:, 1])], -1)

    def heading(self, s):
        return np.interp(np.asarray(s, float), self.s, self.yaw)

    def point(self, s, d):
        c, h = self.centre(s), self.heading(s)
        d = np.asarray(d, float)
        return c + np.stack([-np.sin(h) * d, np.cos(h) * d], -1)

    def pose(self, s, d=0.0, dpsi=0.0):
        p = self.point(s, d)
        return np.array([p[0], p[1], float(self.heading(s)) + dpsi])

    def frenet(self, pts):
        """(s, d) of points: projection onto the nearest centreline segment."""
        P = np.atleast_2d(np.asarray(pts, float))
        a, b = self.xy[:-1], self.xy[1:]
        ab = b - a
        L2 = (ab ** 2).sum(1).clip(1e-12)
        t = np.clip(((P[:, None] - a[None]) * ab[None]).sum(-1) / L2[None], 0, 1)
        proj = a[None] + t[..., None] * ab[None]
        dist = np.hypot(*(P[:, None] - proj).transpose(2, 0, 1))
        i = dist.argmin(1)
        r = np.arange(len(P))
        s = self.s[i] + t[r, i] * np.sqrt(L2[i])
        cross = ab[i, 0] * (P[:, 1] - a[i, 1]) - ab[i, 1] * (P[:, 0] - a[i, 0])
        d = np.sign(cross) * dist[r, i]
        if np.ndim(pts) == 1:
            return float(s[0]), float(d[0])
        return s, d

    def edges(self, s0: float, s1: float, spacing: float):
        ss = np.arange(s0, s1 + 1e-9, spacing)
        wl = np.interp(ss, self.s, self.w_left)
        wr = np.interp(ss, self.s, self.w_right)
        return ss, self.point(ss, wl), self.point(ss, -wr)          # same as Track.edges: (s, left, right)

    def polygon(self, spacing: float = 0.5) -> np.ndarray:
        _, left, right = self.edges(self.s_min, self.s_max, spacing)
        return np.vstack([right, left[::-1]])

    def curvature(self) -> np.ndarray:
        """Curvature per station (1/m), from the heading change along the arc."""
        return np.gradient(self.yaw, self.s, edge_order=1)


def load_track(path: str | Path) -> PolylineTrack:
    path = Path(path)
    if path.suffix.lower() == ".json":
        d = json.loads(path.read_text())
        rows, source = d["stations"], d.get("source", "")
    else:
        with open(path) as f:
            rows = list(csv.DictReader(f))
        source = ""
    xy = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    wl = np.array([float(r["w_left"]) for r in rows])
    wr = np.array([float(r["w_right"]) for r in rows])
    el = [r.get("edge_left", "") for r in rows]
    er = [r.get("edge_right", "") for r in rows]
    return PolylineTrack(xy, wl, wr, el, er, source)
