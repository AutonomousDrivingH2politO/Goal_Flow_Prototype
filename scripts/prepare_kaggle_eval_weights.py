"""Private Kaggle dataset folder with the GoalFlow Juno checkpoints for the CPU evaluation notebook (kaggle/eval_juno.ipynb).

    python scripts/prepare_kaggle_eval_weights.py --seeds 0 [--out data/kaggle_upload/gfsem-juno-eval-weights]

Copies runs/l2_juno_seed{N}/{goalflow_B_best.pt, goalflow_B.pt, vocab.npy, norm.npy} to <out>/seed{N}/, writes MANIFEST.json
(bytes + SHA-256 per file) and a dataset-metadata.json with isPrivate true and id KAGGLE_USERNAME/gfsem-juno-eval-weights
(replace KAGGLE_USERNAME before a CLI upload). Weights never go anywhere public (repo, public dataset or notebook).
Adding a seed later: rerun with all seeds, then upload a new dataset version.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from pathlib import Path

FILES = ("goalflow_B_best.pt", "goalflow_B.pt", "vocab.npy", "norm.npy")


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="0", help="comma-separated training seeds")
    ap.add_argument("--runs", type=Path, default=Path("runs"))
    ap.add_argument("--out", type=Path, default=Path("data/kaggle_upload/gfsem-juno-eval-weights"))
    a = ap.parse_args()
    man = {}
    for s in a.seeds.split(","):
        src = a.runs / f"l2_juno_seed{s}"
        dst = a.out / f"seed{s}"
        dst.mkdir(parents=True, exist_ok=True)
        for f in FILES:
            if not (src / f).exists():
                raise SystemExit(f"missing {src / f}")
            shutil.copy2(src / f, dst / f)
            man[f"seed{s}/{f}"] = dict(bytes=(dst / f).stat().st_size, sha256=sha256(dst / f))
    (a.out / "MANIFEST.json").write_text(json.dumps(man, indent=1))
    meta = {"title": "GoalFlow Juno evaluation weights", "id": "KAGGLE_USERNAME/gfsem-juno-eval-weights",
            "licenses": [{"name": "other"}], "isPrivate": True}
    (a.out / "dataset-metadata.json").write_text(json.dumps(meta, indent=1))
    print(f"{a.out}: {len(man)} files, {sum(v['bytes'] for v in man.values()) / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
