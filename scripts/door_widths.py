#!/usr/bin/env python
"""Door widths and infeasible share: competition presets vs the current generator (scenes only, no planner).

    python scripts/door_widths.py --seeds 800000-800039 [--generic-seeds 0-39] [--out reports/lidar_demo/sem_course/door_widths.json]

Gaps = free width between neighbours: pin-pin Delaunay edges (centre distance - both radii) and pin-edge gaps (distance
from a pin's surface to the nearer track edge), inside the obstacle sector. A gap is a door if it fits Juno with the
door rule (>= 1.165 + 2 x 0.25 = 1.665 m). Reported per preset: infeasible share (oracle), gaps per scene, door share,
door-width percentiles.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np  # noqa: E402
from scipy.spatial import Delaunay  # noqa: E402

from gfsem.sim.scene import generate_scene  # noqa: E402
from gfsem.sim.sem import SCENE_PRESETS, generate_sem_scene  # noqa: E402

DOOR = 1.165 + 2 * 0.25


def gaps(sc):
    C, R = sc.centres, sc.radii
    s, d = sc.track.frenet(C) if len(C) else (np.zeros(0), np.zeros(0))
    out = []
    if len(C) >= 3:
        tri = Delaunay(C)
        E = set()
        for t in tri.simplices:
            for a, b in ((t[0], t[1]), (t[1], t[2]), (t[0], t[2])):
                E.add((min(a, b), max(a, b)))
        for a, b in E:
            g = float(np.hypot(*(C[a] - C[b])) - R[a] - R[b])
            if g < 6.0:
                out.append(g)
    elif len(C) == 2:
        out.append(float(np.hypot(*(C[0] - C[1])) - R[0] - R[1]))
    h = sc.track.width / 2
    for di, ri in zip(d, R):
        out.append(float(h - abs(di) - ri))
    return out


def stats(scenes):
    G = [gaps(sc) for sc in scenes]
    allg = np.concatenate([np.asarray(g) for g in G]) if G else np.zeros(0)
    doors = allg[allg >= DOOR]
    return dict(scenes=len(scenes), infeasible_share=round(float(np.mean([not sc.feasible for sc in scenes])), 3),
                pins_mean=round(float(np.mean([sc.n for sc in scenes])), 2),
                gaps_per_scene=round(len(allg) / len(scenes), 2), door_share=round(float(np.mean(allg >= DOOR)), 3),
                doors_per_scene=round(len(doors) / len(scenes), 2),
                door_width_p10_p50_p90=[round(float(x), 2) for x in np.percentile(doors, [10, 50, 90])] if len(doors) else None)


def rng(s):
    a, b = s.split("-")
    return range(int(a), int(b) + 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="800000-800039")
    ap.add_argument("--generic-seeds", default="0-39")
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/sem_course/door_widths.json"))
    a = ap.parse_args()
    res = {"generic (current generator)": stats([generate_scene(s) for s in rng(a.generic_seeds)])}
    for p in SCENE_PRESETS:
        res[p] = stats([generate_sem_scene(s, p) for s in rng(a.seeds)])
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=1))
    for k, v in res.items():
        print(k, v)


if __name__ == "__main__":
    main()
