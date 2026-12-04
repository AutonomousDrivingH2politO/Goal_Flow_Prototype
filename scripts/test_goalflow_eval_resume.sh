#!/bin/bash
# usage: scripts/test_goalflow_eval_resume.sh [--compare-only]   (output: goalflow_eval/_resume_test/)
# kill/resume test of scripts/goalflow_eval.sh: R1's settings on 12 episodes (w12 L4, 800001-800012)
cd "$(dirname "$0")/.." || exit 1
T=reports/lidar_demo/sem_course/goalflow_eval/_resume_test
export SEEDS=800001-800012 LEVELS=L4
if [ "$1" != "--compare-only" ]; then
waitdone() { until [ -f "$1/summary.md" ] || ! OUTDIR=$1 scripts/goalflow_eval.sh alive R1 >/dev/null; do sleep 5; done; }
echo "uninterrupted start $(date +%T)"
OUTDIR=$T/uninterrupted scripts/goalflow_eval.sh start R1; waitdone $T/uninterrupted
echo "uninterrupted end $(date +%T): $(wc -l < $T/uninterrupted/rows.jsonl) rows"
echo "killed start $(date +%T)"
OUTDIR=$T/killed scripts/goalflow_eval.sh start R1
until [ "$(cat $T/killed/rows.jsonl 2>/dev/null | wc -l)" -ge 5 ]; do sleep 2; done
OUTDIR=$T/killed scripts/goalflow_eval.sh stop R1
echo "rows after kill: $(wc -l < $T/killed/rows.jsonl); eval processes left: $(pgrep -f scripts/eval_corridor.py | wc -l)"
OUTDIR=$T/killed scripts/goalflow_eval.sh start R1; waitdone $T/killed
echo "resumed end $(date +%T): $(wc -l < $T/killed/rows.jsonl) rows"
fi
.venv/bin/python - "$T" <<'PY'
import json, math, sys
T = sys.argv[1]
WALL = {"plan_ms", "plan_times"}            # planning wall time
def rows(d):
    r = [json.loads(l) for l in open(f"{T}/{d}/rows.jsonl")]
    return {(x["seed"], x["noise"]): {k: v for k, v in x.items() if k not in WALL} for x in r}, len(r)
a, na = rows("uninterrupted"); b, nb = rows("killed")
nan = lambda x: isinstance(x, float) and math.isnan(x)        # NaN stall fields of non-stalled episodes are equal
diff = [(k, c) for k in a for c in a[k] if k in b and a[k][c] != b[k].get(c) and not (nan(a[k][c]) and nan(b[k].get(c)))]
print(f"uninterrupted {na} rows, killed+resumed {nb} rows (unique {len(b)}), duplicates {nb - len(b)}, "
      f"same episodes {set(a) == set(b)}, columns compared {len(next(iter(a.values())))}, differing values {len(diff)}")
print("RESUME TEST", "PASSED" if not diff and set(a) == set(b) and nb == len(b) == na else "FAILED", diff[:5])
PY
grep -h "" $T/killed/times.txt
