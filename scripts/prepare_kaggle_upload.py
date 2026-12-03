#!/usr/bin/env python
"""Upload folders for Kaggle training (PRIVATE datasets; Can uploads them). Outside git (data/ is git-ignored).

    python scripts/prepare_kaggle_upload.py [--data data/sim_juno] [--init runs/l2_full_seed0] [--out data/kaggle_upload]

Writes two folders, each a Kaggle dataset with dataset-metadata.json (private) and MANIFEST.json (file sizes, SHA-256):
  gfsem-juno-data/  : mm_juno_train/, mm_juno_val/ (memmaps), scenes_juno_train.npz, scenes_juno_val.npz
  gfsem-juno-init/  : goalflow_B_best.pt, vocab.npy, norm.npy from the seed-0 run (initialisation)
Upload with the Kaggle CLI (`kaggle datasets create -p <folder> --dir-mode zip`) or the web UI; keep them private.
"""
import argparse
import hashlib
import json
import shutil
from pathlib import Path


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def copy_tree(src: Path, dst: Path):
    if src.is_dir():
        shutil.copytree(src, dst, dirs_exist_ok=True)
    else:
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)


def finish(folder: Path, slug: str, title: str):
    files = sorted(p for p in folder.rglob("*") if p.is_file() and p.name not in ("MANIFEST.json", "dataset-metadata.json"))
    man = {str(p.relative_to(folder)): dict(bytes=p.stat().st_size, sha256=sha256(p)) for p in files}
    (folder / "MANIFEST.json").write_text(json.dumps(man, indent=1))
    (folder / "dataset-metadata.json").write_text(json.dumps(
        {"title": title, "id": f"KAGGLE_USERNAME/{slug}", "licenses": [{"name": "other"}], "isPrivate": True}, indent=1))
    print(f"{folder}: {len(files)} files, {sum(p.stat().st_size for p in files) / 1e9:.2f} GB")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, default=Path("data/sim_juno"))
    ap.add_argument("--init", type=Path, default=Path("runs/l2_full_seed0"))
    ap.add_argument("--out", type=Path, default=Path("data/kaggle_upload"))
    a = ap.parse_args()
    d = a.out / "gfsem-juno-data"
    for name in ("mm_juno_train", "mm_juno_val", "scenes_juno_train.npz", "scenes_juno_val.npz"):
        assert (a.data / name).exists(), f"missing {a.data / name} (run prepare_training.py --root {a.data} first)"
        copy_tree(a.data / name, d / name)
    finish(d, "gfsem-juno-data", "GoalFlow Juno-conditions training data")
    i = a.out / "gfsem-juno-init"
    for name in ("goalflow_B_best.pt", "vocab.npy", "norm.npy"):
        copy_tree(a.init / name, i / name)
    finish(i, "gfsem-juno-init", "GoalFlow seed-0 initialisation")
    print("Replace KAGGLE_USERNAME in each dataset-metadata.json before a CLI upload; keep both datasets private.")


if __name__ == "__main__":
    main()
