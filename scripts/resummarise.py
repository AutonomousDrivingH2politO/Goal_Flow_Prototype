"""Rebuild summary.md of eval_corridor runs from their results.csv / plan_times.csv (no episodes are rerun).

    python scripts/resummarise.py reports/lidar_demo/sem_course/baselines/*/

Seeds and levels come from the rows; the wall time from the existing summary.md. The old summary is kept as
summary_before_resummarise.md the first time. Planning-time statistics come from plan_times.csv, which stores ms with
2 decimals, so their last digit can differ from the original summary.
"""
from __future__ import annotations

import csv
import re
import shutil
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import eval_corridor as ec  # noqa: E402
from gfsem.sim.config import NOISE_LEVELS  # noqa: E402


def _val(v: str):
    if v in ("True", "False"):
        return v == "True"
    for t in (int, float):
        try:
            return t(v)
        except ValueError:
            pass
    return v


def load_rows(d: Path) -> list[dict]:
    text = ("layout", "fail_cause", "kappa_levels", "outcome", "planner", "noise", "events", "triggers")
    rows = [{k: (v if k in text else _val(v)) for k, v in r.items()} for r in csv.DictReader(open(d / "results.csv"))]
    for r in rows:
        tr = str(r.get("triggers", "") or "")
        r["triggers"] = {k: int(v) for k, v in (t.rsplit(":", 1) for t in tr.split())} if tr else {}
    pt = defaultdict(list)
    if (d / "plan_times.csv").exists():
        for p in csv.DictReader(open(d / "plan_times.csv")):
            pt[(p["planner"], p["noise"], int(p["seed"]))].append((p["trigger"], float(p["ms"])))
    for r in rows:
        r["plan_times"] = pt.get((r["planner"], r["noise"], r["seed"]), [])
    return rows


def main():
    for arg in sys.argv[1:]:
        d = Path(arg)
        if not (d / "results.csv").exists():
            continue
        old = (d / "summary.md").read_text() if (d / "summary.md").exists() else ""
        m = re.search(r"wall time ([0-9.]+) min", old)
        elapsed = 60 * float(m.group(1)) if m else float("nan")
        rows = load_rows(d)
        seeds = sorted({r["seed"] for r in rows})
        present = list(dict.fromkeys(r["noise"] for r in rows))
        levels = [lv for lv in NOISE_LEVELS if lv in present] + [lv for lv in present if lv not in NOISE_LEVELS]
        ec._PRESET[0] = (rows[0].get("scene_preset") or None) if rows else None
        if old and not (d / "summary_before_resummarise.md").exists():
            shutil.copy(d / "summary.md", d / "summary_before_resummarise.md")
        ec.summarise(rows, d, seeds, levels, elapsed)
        print(f"{d}: {len(rows)} rows rebuilt")


if __name__ == "__main__":
    main()
