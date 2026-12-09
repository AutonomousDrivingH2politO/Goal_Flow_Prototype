#!/usr/bin/env python
"""Render course v2 scenes (layout, curvature, camera edges and the receding goal at sample poses) for review.

    python scripts/render_course_v2.py --preset sem_course_v2_w12 --seeds 800001,800002,800003 --level L2 --out DIR
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preset", default="sem_course_v2_w12")
    ap.add_argument("--seeds", default="800001,800002,800003")
    ap.add_argument("--level", default="L2")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    from gfsem.sim.config import NOISE_LEVELS
    from gfsem.sim.course_v2 import CameraConfig, CameraEdges, receding_goal, v2_scene
    from gfsem.sim.geometry import from_frame
    seeds = [int(s) for s in a.seeds.split(",")]
    fig, axs = plt.subplots(len(seeds), 2, figsize=(16, 4.2 * len(seeds)), gridspec_kw=dict(width_ratios=[3, 1]))
    axs = np.atleast_2d(axs)
    cam = CameraConfig()
    for row, seed in zip(axs, seeds):
        sc = v2_scene(seed, a.preset)
        tr, h = sc.track, sc.track.width / 2
        ss = np.linspace(tr.s_min, tr.s_max, 1500)
        ax = row[0]
        for d in (-h, h):
            e = tr.point(ss, np.full_like(ss, d))
            ax.plot(e[:, 0], e[:, 1], color="0.4", lw=1)
        c = tr.point(ss, np.zeros_like(ss))
        ax.plot(c[:, 0], c[:, 1], ":", color="0.7", lw=0.8)
        s0, s1 = sc.s_field
        for sl, col, lab in ((s0, "0.6", "sector start / end"), (s1, "0.6", None), (sc.s_stop, "tab:red", "stop line")):
            e = tr.point(np.array([sl, sl]), np.array([-h, h]))
            ax.plot(e[:, 0], e[:, 1], color=col, lw=1.4, label=lab)
        for cc, rr in zip(sc.centres, sc.radii):
            ax.add_patch(Circle(cc, rr, color="tab:blue"))
        for cc, rr in zip(sc.side["centres"], sc.side["radii"]):
            ax.add_patch(Circle(cc, max(rr, 0.08), color="tab:orange"))
        e0 = sc.v2
        p0 = tr.pose(0.0, e0["entry_d"], e0["entry_psi"])
        ax.plot(*p0[:2], "k>", ms=7, label="entry pose")
        for s_pose in (s0 - 6.0, s1 + 4.0):                      # camera + receding goal at two poses
            p = tr.pose(s_pose, 0.0, 0.0)
            ce = CameraEdges(sc, cam, np.random.default_rng([seed, 6]), NOISE_LEVELS[a.level])
            ce.capture(0.0, p, p)
            pts, side, _ = ce.current(1.0, p)
            if len(pts):
                W = from_frame(pts.astype(float), p)
                ax.plot(W[:, 0], W[:, 1], ".", color="tab:green", ms=3)
            g = from_frame(receding_goal(tr, p), p)
            ax.plot(g[:, 0], g[:, 1], "-", color="tab:purple", lw=2)
            ax.plot(*p[:2], "ks", ms=4)
        ax.set_aspect("equal")
        ax.set_title(f"{a.preset} {seed}: approach {e0['approach']:.1f} m, sector {e0['sector']:.1f} m, road "
                     f"{e0['road']:.1f} m; {sc.n} pins, {sc.layout}, feasible {sc.feasible}; entry d {e0['entry_d']:+.2f} m, "
                     f"{np.degrees(e0['entry_psi']):+.1f} deg, {e0['entry_v'] * 3.6:.1f} km/h. Green: camera edges ({a.level}) "
                     f"at two poses (squares); purple: receding goal", fontsize=7)
        ax.tick_params(labelsize=6)
        ax.legend(fontsize=6, loc="upper left")
        r = row[1]
        r.plot(ss, 1000 * tr.curvature(ss), color="k", lw=1)
        r.axvspan(s0, s1, color="tab:blue", alpha=0.1)
        r.axvline(sc.s_stop, color="tab:red", lw=1)
        r.set_xlabel("s [m]", fontsize=7)
        r.set_ylabel("curvature [1/km]", fontsize=7)
        r.tick_params(labelsize=6)
    fig.tight_layout()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    f = out / f"{a.preset}_{a.level}.png"
    fig.savefig(f, dpi=90)
    print("wrote", f)


if __name__ == "__main__":
    main()
