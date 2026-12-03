#!/usr/bin/env python
"""Check the Juno-conditions data generator on a few training seeds (no full generation).

    python scripts/check_juno_data.py [--seeds 600000-600004] [--out reports/lidar_demo/sem_course/data_check]

Per scene: preset, noise level, teacher outcome, stop-line stop (within 3.5 m), frames, recovery share, modes per frame
(driven + alternatives), target arc lengths (should be 12.0 m), teacher speed range while driving. Renders (fixed rule:
per scene the first frame and the first recovery frame after the stop line, if any): true pins, the frame's pose, and
all its targets in the world frame.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from gfsem.data.sim_dataset import DatasetConfig, generate_scene_frames, juno_preset, pack_shard, scene_for_seed  # noqa: E402
from gfsem.sim.geometry import poses_from_frame  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="600000-600004")
    ap.add_argument("--out", type=Path, default=Path("reports/lidar_demo/sem_course/data_check"))
    a = ap.parse_args()
    s0, s1 = map(int, a.seeds.split("-"))
    a.out.mkdir(parents=True, exist_ok=True)
    dcfg = DatasetConfig(competition=True, waypoints="distance")
    rows, scenes = [], []
    rule = ["Rule: per scene the first frame and the first recovery frame after the stop line (if any). Fixed before "
            "rendering."]
    for seed in range(s0, s1 + 1):
        sd = generate_scene_frames(seed, dcfg=dcfg)
        scenes.append(sd)
        F = sd["frames"]
        arcs = [float(np.hypot(*np.diff(np.vstack([[0, 0], t[:, :2]]), axis=0).T).sum()) for f in F for t in f["targets"]]
        sp = sd["speeds"]
        moving = sp[sp > 0.3]
        sem = sd["sem"]
        rows.append(dict(seed=seed, preset=juno_preset(seed), level=sd["level"], feasible=sd["feasible"],
                         outcome=sd["outcome"], stop_reached=sem["stop_reached"], stop_ok=sem["stop_ok"],
                         stop_pos=round(sem["stop_pos"], 2) if sem["stop_pos"] == sem["stop_pos"] else None,
                         frames=len(F), recovery_share=round(float(np.mean([f["recovery"] for f in F])), 3) if F else None,
                         modes_per_frame=round(float(np.mean([len(f["targets"]) for f in F])), 2) if F else None,
                         multi_mode_frames=round(float(np.mean([len(f["targets"]) > 1 for f in F])), 3) if F else None,
                         target_arc_min_med_max=[round(float(x), 2) for x in (np.min(arcs), np.median(arcs), np.max(arcs))] if arcs else None,
                         speed_moving_p5_p50_p95=[round(float(x), 2) for x in np.percentile(moving, [5, 50, 95])] if len(moving) else None,
                         speed_max=round(float(sp.max()), 2)))
        print(json.dumps(rows[-1]), flush=True)
        sc = scene_for_seed(seed)
        picks = [0] if F else []
        after = [i for i, f in enumerate(F) if f["recovery"] and sc.track.frenet(np.asarray(f["pose"][:2]))[0] > sc.s_stop]
        if after:
            picks.append(after[0])
        rule.append(f"seed {seed}: frames {picks}")
        for i in picks:
            f = F[i]
            fig, ax = plt.subplots(figsize=(10, 4))
            _, L, R = sc.track.edges(-2.0, sc.s_goal + 4.0, 0.5)
            ax.plot(*L.T, "k-", lw=1); ax.plot(*R.T, "k-", lw=1)
            for c, r in zip(sc.centres, sc.radii):
                ax.add_patch(plt.Circle(c, r, color="tab:blue"))
            h = sc.track.width / 2
            ax.plot(*sc.track.point(np.array([sc.s_stop] * 2), np.array([-h, h])).T, "r-", lw=2)
            pose = np.asarray(f["pose"], float)
            for k, t in enumerate(f["targets"]):
                w = poses_from_frame(np.asarray(t, float), pose)
                ax.plot(w[:, 0], w[:, 1], ".-", ms=3, lw=1.2 if k == 0 else 0.8,
                        color="tab:red" if k == 0 else "tab:purple", label=("recovery plan" if f["recovery"] else "driven (mode 0)") if k == 0 else None)
            ax.plot(*pose[:2], "k^", ms=7)
            ax.set_aspect("equal"); ax.legend(loc="upper left", fontsize=7)
            ax.set_title(f"seed {seed} ({juno_preset(seed)}, {sd['level']}), frame {i}{' (recovery)' if f['recovery'] else ''}: "
                         f"{len(f['targets'])} targets (red driven, purple alternatives / recovery plan), 16 points over 12 m",
                         fontsize=8)
            fig.savefig(a.out / f"seed{seed}_frame{i}.png", dpi=120, bbox_inches="tight")
            plt.close(fig)
    arr = pack_shard(scenes)
    (a.out / "RULE.txt").write_text("\n".join(rule) + "\n")
    summary = dict(rows=rows, frames_total=int(len(arr["seed"])), shard_bytes_uncompressed=int(sum(v.nbytes for v in arr.values())),
                   has_sensor=bool("sensor" in arr), sensor_x=float(arr["sensor"][0][0]), scan_rays=int(arr["scan"].shape[1]))
    (a.out / "data_check.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: v for k, v in summary.items() if k != "rows"}))


if __name__ == "__main__":
    main()
