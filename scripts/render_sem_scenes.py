#!/usr/bin/env python
"""Renders of the competition presets (fixed rule, RULE.txt): per preset the first 3 feasible dev seeds from 800000,
noise L0, roof mount: track edges, pins, edge-marker cones, stop-sign post and board, stop line, goal line, the oracle
path, and the LiDAR returns of one scan taken 6 m before the obstacle sector.

    python scripts/render_sem_scenes.py [--out reports/lidar_demo/sem_course/renders]
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from gfsem.sim.config import CONE, NOISE_LEVELS, OTHER, LidarConfig  # noqa: E402
from gfsem.sim.geometry import from_frame  # noqa: E402
from gfsem.sim.lidar import scan  # noqa: E402
from gfsem.sim.sem import SCENE_PRESETS, generate_sem_scene  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/sem_course/renders"))
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    rule = ["Rule: per preset, the first 3 feasible dev seeds from 800000 (oracle-feasible), noise L0, roof mount;",
            "LiDAR scan taken on the centreline 6 m before the obstacle sector. Chosen before rendering.", ""]
    lid = LidarConfig.with_mount("roof")
    for preset in SCENE_PRESETS:
        seeds, s = [], 800000
        while len(seeds) < 3:
            if generate_sem_scene(s, preset).feasible:
                seeds.append(s)
            s += 1
        rule.append(f"{preset}: seeds {seeds}")
        for seed in seeds:
            sc = generate_sem_scene(seed, preset)
            tr = sc.track
            fig, ax = plt.subplots(figsize=(11, 4.6))
            _, left, right = tr.edges(-2.0, sc.s_goal + 4.0, 0.5)
            ax.plot(*left.T, "k-", lw=1); ax.plot(*right.T, "k-", lw=1)
            for c, r in zip(sc.centres, sc.radii):
                ax.add_patch(plt.Circle(c, r, color="tab:blue"))
            sd = sc.side
            for c, r, k in zip(sd["centres"], sd["radii"], sd["classes"]):
                ax.add_patch(plt.Circle(c, max(r, 0.06), color="tab:orange" if k == CONE else "gold", ec="k", lw=0.4))
            h = tr.width / 2
            ax.plot(*tr.point(np.array([sc.s_stop] * 2), np.array([-h, h])).T, "r-", lw=2, label="stop line")
            ax.plot(*sc.goal_line.T, "g-", lw=2, label="goal line")
            if sc.oracle_path is not None:
                ax.plot(sc.oracle_path[:, 0], sc.oracle_path[:, 1], "-", color="tab:purple", lw=1, label="oracle path")
            pose = tr.pose(max(sc.s_field[0] - 6.0, 0.5), 0.0)
            obs = scan(sc, pose, NOISE_LEVELS["L0"], np.random.default_rng([seed, 1]), lid)
            pts = from_frame(np.asarray(obs.points, float).reshape(-1, 2), pose)
            lab = np.asarray(obs.labels)
            ax.plot(pts[lab != OTHER, 0], pts[lab != OTHER, 1], ".", ms=2, color="tab:cyan", label="LiDAR returns")
            if (lab == OTHER).any():
                ax.plot(pts[lab == OTHER, 0], pts[lab == OTHER, 1], "x", ms=4, color="k", label="returns on post / board")
            ax.plot(*pose[:2], "k^", ms=7)
            ax.set_aspect("equal"); ax.legend(loc="upper left", fontsize=7, ncol=3)
            ax.set_title(f"{preset}, seed {seed}: {sc.n} pins ({sc.layout}), stop line at s = {sc.s_stop:.1f} m, "
                         f"sector {sc.s_field[0]:.1f}-{sc.s_field[1]:.1f} m (blue pins, orange edge markers, "
                         f"yellow stop-sign post / board)", fontsize=8)
            fig.savefig(a.out / f"{preset}_seed{seed}.png", dpi=120, bbox_inches="tight")
            plt.close(fig)
    (a.out / "RULE.txt").write_text("\n".join(rule) + "\n")
    print("\n".join(rule))


if __name__ == "__main__":
    main()
