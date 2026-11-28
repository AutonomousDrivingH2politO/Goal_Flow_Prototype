#!/usr/bin/env python
"""Generate given seeds into one shard file (identity check across platforms, e.g. Mac vs Kaggle).

    python scripts/gen_seed_shard.py --seeds 600000-600002 --out shard.npz
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np  # noqa: E402

from gfsem.data.sim_dataset import DatasetConfig, generate_scene_frames, is_juno_seed, pack_shard  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--seeds", required=True)
ap.add_argument("--out", type=Path, required=True)
a = ap.parse_args()
s0, s1 = map(int, a.seeds.split("-"))
seeds = list(range(s0, s1 + 1))
dcfg = DatasetConfig(competition=True, waypoints="distance") if is_juno_seed(seeds[0]) else DatasetConfig()
np.savez_compressed(a.out, **pack_shard([generate_scene_frames(s, dcfg=dcfg) for s in seeds]))
print("wrote", a.out)
