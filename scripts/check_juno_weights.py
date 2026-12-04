"""Completeness and load check of a Juno-track training run before its closed-loop evaluation (DEVIATIONS "GoalFlow dev
evaluation on the Mac"). Same check for every seed:

    .venv/bin/python scripts/check_juno_weights.py --seed 1

1. files: every file of the registered seed-0 run present and non-empty (checkpoints A_best / A / B_best / B, state_A /
   state_B, vocab, norm, summary.json, log.csv, train.log);
2. summary.json: stages A and B, stage A ran its fixed 1976 steps, stage B ended at or before its fixed 19945 steps,
   final validation present; train.log has no traceback (except in the sample plots after the final
   validation, as in seed 0's run);
3. goalflow_B_best.pt and goalflow_B.pt load (gfsem.train.load), their vocabulary equals vocab.npy, and each runs one
   closed-loop dev episode as goalflow_juno (800001, w12, L0, roof, juno_bangbang, EMX), any outcome accepted.
Writes runs/l2_juno_seed{N}/WEIGHTS_CHECK.json (ok, SHA-256 of both checkpoints, details); scripts/goalflow_eval.sh
refuses to start a run whose seed has no passing check or whose checkpoint changed since.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

FILES = ("goalflow_A_best.pt", "goalflow_A.pt", "goalflow_B_best.pt", "goalflow_B.pt", "state_A.pt", "state_B.pt",
         "vocab.npy", "norm.npy", "summary.json", "log.csv", "train.log")
STEPS_A, STEPS_B = 1976, 19945
EPISODE = ("goalflow_juno", 800001, "L0", "roof", "juno_bangbang", None, "sem_course_w12", "brake", "emx")


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--runs", type=Path, default=Path("runs"))
    a = ap.parse_args()
    d = a.runs / f"l2_juno_seed{a.seed}"
    res: dict = dict(seed=a.seed, folder=str(d), time=time.strftime("%Y-%m-%d %H:%M:%S"), problems=[])
    bad = res["problems"]
    missing = [f for f in FILES if not (d / f).exists() or (d / f).stat().st_size == 0]
    if missing:
        bad.append(f"missing or empty: {missing}")
    if (d / "summary.json").exists():
        s = json.loads((d / "summary.json").read_text())
        st = s.get("stages", {})
        res["summary"] = dict(world_size=s.get("world_size"), A_last_step=st.get("A", {}).get("last", {}).get("step"),
                              B_last_step=st.get("B", {}).get("last", {}).get("step"),
                              ADE_driven=s.get("final_val", {}).get("trajectory", {}).get("ADE_driven"))
        if res["summary"]["A_last_step"] != STEPS_A - 1:
            bad.append(f"stage A last step {res['summary']['A_last_step']} != {STEPS_A - 1}")
        if res["summary"]["B_last_step"] is None or res["summary"]["B_last_step"] > STEPS_B - 1:
            bad.append(f"stage B last step {res['summary']['B_last_step']} (expected <= {STEPS_B - 1})")
        if "final_val" not in s:
            bad.append("summary.json has no final_val")
    if (d / "train.log").exists():
        log = (d / "train.log").read_text(errors="replace")
        if "Traceback" in log:
            # the one tolerated traceback: the sample plots after training and the final validation (seed 0's run,
            # DEVIATIONS as-run; MPLBACKEND=Agg since); anything else fails the check
            if "plot_samples(" in log and "final_val" in json.loads((d / "summary.json").read_text()):
                res["note"] = "train.log: traceback in plot_samples after training and final validation (tolerated)"
            else:
                bad.append("train.log contains a traceback")
    res["checkpoints"] = {}
    if not missing:
        import torch
        from gfsem.train import load
        vocab = np.load(d / "vocab.npy")
        spec = importlib.util.spec_from_file_location("eval_corridor", Path(__file__).with_name("eval_corridor.py"))
        assert spec is not None and spec.loader is not None
        ev = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ev)
        ev._PRESET[0] = EPISODE[6]
        for f in ("goalflow_B_best.pt", "goalflow_B.pt"):
            c: dict = dict(sha256=sha256(d / f))
            m = load(d / f, torch.device("cpu"))
            ck = torch.load(d / f, map_location="cpu", weights_only=False)
            c["params_M"] = round(sum(p.numel() for p in m.parameters()) / 1e6, 3)
            c["vocab_equal"] = bool(np.array_equal(np.asarray(ck["vocab"], np.float32), vocab.astype(np.float32)))
            if not c["vocab_equal"]:
                bad.append(f"{f}: vocabulary differs from vocab.npy")
            os.environ["GFSEM_GF_CKPT"] = str((d / f).resolve())
            os.environ["GFSEM_GF_CKPT_LABEL"] = f"check/seed{a.seed}/{f}"
            ev._GF = None                                     # fresh planner for this checkpoint
            t0 = time.time()
            try:
                r = ev.run_one(EPISODE)
                c["episode"] = dict(seed=EPISODE[1], level=EPISODE[2], outcome=r["outcome"],
                                    n_replans=r["n_replans"], seconds=round(time.time() - t0, 1))
            except Exception as e:                            # noqa: BLE001 (reported, check fails)
                bad.append(f"{f}: closed-loop episode failed: {e!r}")
            res["checkpoints"][f] = c
    res["ok"] = not bad
    (d / "WEIGHTS_CHECK.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    print("WEIGHTS CHECK", "PASSED" if res["ok"] else "FAILED", d)
    raise SystemExit(0 if res["ok"] else 1)


if __name__ == "__main__":
    main()
