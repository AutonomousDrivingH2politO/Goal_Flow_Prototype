#!/usr/bin/env python
"""Odometry error per noise level (course v2 spec 8): rigid odometry (simulators v2 / v3), straight drive at 2.0 m/s,
replans every 0.1 s (0.2 m), Monte Carlo over episodes. Prints a markdown table: RMS position error and heading std after
25 m and 100 m, for L0-L4, EMX, zed_spec, zed_2x.

    python scripts/odometry_levels.py [--n 2000]
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np  # noqa: E402

from gfsem.sim.config import NOISE_LEVELS  # noqa: E402
from gfsem.sim.odometry import Odometry  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=2000)
    a = ap.parse_args()
    marks = (25.0, 100.0)
    print("| level | position RMS at 25 m [m] | heading std at 25 m [deg] | position RMS at 100 m [m] | "
          "heading std at 100 m [deg] | position RMS / distance at 100 m |")
    print("|---|---|---|---|---|---|")
    for lvl in ("L0", "L1", "L2", "L3", "L4", "EMX", "zed_spec", "zed_2x"):
        nz = NOISE_LEVELS[lvl]
        res = {m: ([], []) for m in marks}
        for i in range(a.n):
            o = Odometry("rigid", nz, np.random.default_rng([i, 2]))
            for k in range(501):
                x = 0.2 * k
                b = o.replan(np.array([x, 0.0, 0.0]))
                for m in marks:
                    if abs(x - m) < 1e-9:
                        res[m][0].append(math.hypot(b[0] - x, b[1]))
                        res[m][1].append(math.degrees(b[2]))
        cells = []
        for m in marks:
            p, h = np.asarray(res[m][0]), np.asarray(res[m][1])
            cells += [f"{np.sqrt(np.mean(p ** 2)):.3f}", f"{np.std(h):.2f}"]
        p100 = np.sqrt(np.mean(np.asarray(res[100.0][0]) ** 2))
        print(f"| {lvl} | " + " | ".join(cells) + f" | {100 * p100 / 100.0:.2f}% |")


if __name__ == "__main__":
    main()
