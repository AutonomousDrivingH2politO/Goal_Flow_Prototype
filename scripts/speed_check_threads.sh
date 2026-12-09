#!/bin/bash
# Mac thread-setting speed check before R1 (DEVIATIONS "Mac thread setting"): seed 0 B_best, w12 L4, 800000-800023,
# three settings one at a time through scripts/goalflow_eval.sh; output goalflow_eval/_speed_check/{A,B,C}
cd "$(dirname "$0")/.." || exit 1
D=reports/lidar_demo/sem_course/goalflow_eval/_speed_check
export SEEDS=800000-800023 LEVELS=L4
for cfg in "A 1 6" "B default 5" "C 2 4"; do
  set -- $cfg
  if [ -f "$D/$1/summary.md" ]; then echo "$1 already complete"; continue; fi
  if OUTDIR=$D/$1 scripts/goalflow_eval.sh alive R1 > /dev/null; then echo "$1 already running: waiting"
  else
    echo "$1 start $(date +%T): torch threads $2, workers $3"
    OUTDIR=$D/$1 TORCH_THREADS=$2 WORKERS=$3 scripts/goalflow_eval.sh start R1 || exit 1
  fi
  until [ -f "$D/$1/summary.md" ] || ! OUTDIR=$D/$1 scripts/goalflow_eval.sh alive R1 > /dev/null; do sleep 5; done
  echo "$1 end $(date +%T): $(wc -l < $D/$1/rows.jsonl) rows"
done
.venv/bin/python - "$D" <<'PY'
import json, math, sys, statistics as st
D = sys.argv[1]
def times(v):
    ln = open(f"{D}/{v}/times.txt").read().split("\n")
    s = next(l for l in ln if l.startswith("start")).split(); e = next(l for l in ln if l.startswith("end")).split()
    t0 = int(s[s.index("epoch") + 1])
    import datetime
    t1 = datetime.datetime.strptime(" ".join(e[1:3]), "%Y-%m-%d %H:%M:%S").timestamp()
    return t1 - t0
res = {}
nan = lambda x: isinstance(x, float) and math.isnan(x)
R = {}
for v in "ABC":
    rows = [json.loads(l) for l in open(f"{D}/{v}/rows.jsonl")]
    R[v] = {r["seed"]: r for r in rows}
    env = json.loads(open(f"{D}/{v}/run_env.jsonl").read().splitlines()[-1])["env_worker"]
    ms = [m for r in rows for _, m in r["plan_times"]]
    el = times(v)
    res[v] = dict(episodes=len(rows), wall_min=round(el / 60, 1), episodes_per_h=round(3600 * len(rows) / el, 1),
                  ms_per_plan_mean=round(st.mean(ms), 1), ms_per_plan_median=round(st.median(ms), 1),
                  plans=len(ms), torch_threads_in_worker=env["torch_threads_in_worker"],
                  outcomes={o: sum(r["outcome"] == o for r in rows) for o in sorted({r["outcome"] for r in rows})})
for v in "BC":
    d = [(s, k) for s in R["A"] for k in R["A"][s] if k not in ("plan_ms", "plan_times")
         and R["A"][s][k] != R[v][s].get(k) and not (nan(R["A"][s][k]) and nan(R[v][s].get(k)))]
    res[v]["vs_A"] = dict(episodes_differing=len({s for s, _ in d}), values_differing=len(d),
                          outcome_changes=[(s, R["A"][s]["outcome"], R[v][s]["outcome"]) for s in R["A"]
                                           if R["A"][s]["outcome"] != R[v][s]["outcome"]], first=d[:6])
json.dump(res, open(f"{D}/speed_check.json", "w"), indent=1)
print(json.dumps(res, indent=1))
PY
