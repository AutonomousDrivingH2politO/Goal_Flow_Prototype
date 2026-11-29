"""Check that gfsem.train's multi-GPU gradient averaging equals the single-device gradient (DEVIATIONS
"Juno-conditions track", Kaggle T4 x2).

Single-device reference (stage A, accum 2 = two micro-batches of half the batch, as the pre-registered setting):

    python scripts/check_ddp_equivalence.py --ref OUT.npz

Two ranks on CPU (gloo), each with one half, gradients averaged by gfsem.train._allreduce_grads:

    python -m torch.distributed.run --standalone --nproc_per_node 2 scripts/check_ddp_equivalence.py --ref OUT.npz

Both use the same fixed batch (saved by the first call) and the seed-0 weights; the second prints the max gradient
difference per stage (A: encoder + scorer, B: generator).
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path

import numpy as np
import torch

from gfsem.train import _allreduce_grads, losses, stage_params
from gfsem.data.sim_torch import MemmapSplit, SimFrames
from gfsem.models.common import Normalizer
from gfsem.models.goalflow import GoalFlow, ModelConfig


def model_and_batch(ref: Path, init: Path, data: str, n: int):
    ck = torch.load(init / "goalflow_B_best.pt", map_location="cpu", weights_only=False)
    vocab = np.asarray(ck["vocab"], np.float32)
    nl = np.load(init / "norm.npy")
    m = GoalFlow(ModelConfig(), vocab, Normalizer(tuple(nl[0]), tuple(nl[1])))
    m.load_state_dict(ck["state"])
    bfile = ref.with_suffix(".batch.pt")
    if not bfile.exists():
        torch.manual_seed(0)
        np.random.seed(0)
        ds = SimFrames([MemmapSplit(data)], vocab=vocab)
        items = [ds[i] for i in range(0, 40 * n, 40)]
        b = {k: torch.stack([torch.as_tensor(it[k]) for it in items]) for k in items[0] if torch.is_tensor(items[0][k])
             or isinstance(items[0][k], np.ndarray)}
        torch.save(b, bfile)
    return m, torch.load(bfile)


def grads(m, b, stage, args, parts):
    params = stage_params(m, stage)
    for p in m.parameters():
        p.requires_grad_(False)
        p.grad = None
    for p in params:
        p.requires_grad_(True)
    m.train()
    if stage == "B":
        m.bev.eval()
    n = b["bev"].shape[0]
    for sl in parts(n):
        torch.manual_seed(1)                       # same flow noise per micro-batch on both paths
        mb = {k: v[sl] for k, v in b.items()}
        loss, _ = losses(m, mb, stage, args)
        (loss / (1 if os.environ.get("WORLD_SIZE") else 2)).backward()
    _allreduce_grads(params)
    return torch.cat([p.grad.reshape(-1) for p in params if p.grad is not None]).numpy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", type=Path, required=True)
    ap.add_argument("--init", type=Path, default=Path("runs/l2_full_seed0"))
    ap.add_argument("--data", default="data/sim/mm_val")
    ap.add_argument("--n", type=int, default=16)
    a = ap.parse_args()
    torch.set_num_threads(1)
    args = argparse.Namespace(T=0.5, w5=0.1, w_aux=1.0)
    world = int(os.environ.get("WORLD_SIZE", "1"))
    if world > 1:
        import torch.distributed as dist
        dist.init_process_group("gloo")
        r = dist.get_rank()
    out = {}
    for stage in ("A", "B"):
        # fresh seed-0 weights per stage: stage A in train mode updates BatchNorm running statistics (twice on one device,
        # once per half on each rank), which stage B (BatchNorm frozen, eval mode) would then read
        m, b = model_and_batch(a.ref, a.init, a.data, a.n)
        if world == 1:
            parts = lambda n: [slice(0, n // 2), slice(n // 2, n)]        # noqa: E731 (micro-batches, accum 2)
        else:
            parts = lambda n: [slice(r * n // 2, (r + 1) * n // 2)]       # noqa: E731 (this rank's half)
        out[stage] = grads(m, b, stage, args, parts)
    if world == 1:
        np.savez(a.ref, **out)
        print("reference written", {k: v.shape for k, v in out.items()})
    elif r == 0:
        ref = np.load(a.ref)
        for k, g in out.items():
            d = np.abs(g - ref[k]).max()
            print(f"stage {k}: {g.size} gradient entries, max |diff| {d:.3e} (max |grad| {np.abs(ref[k]).max():.3e})")


if __name__ == "__main__":
    main()
