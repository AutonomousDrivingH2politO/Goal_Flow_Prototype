#!/bin/bash
# GoalFlow dev evaluation on the Mac, one independent run at a time (DEVIATIONS "GoalFlow dev evaluation on the Mac";
# commands in reports/lidar_demo/sem_course/goalflow_eval/RUNBOOK.md).
#
#   scripts/goalflow_eval.sh start  R<k>   start, or resume after a kill / sleep / restart (skips finished episodes)
#   scripts/goalflow_eval.sh status R<k>   episodes done / total, rate, ETA, alive or not
#   scripts/goalflow_eval.sh alive  R<k>   the run's processes (exit 0 if running)
#   scripts/goalflow_eval.sh stop   R<k>   stop the whole process group, verify nothing is left
#   scripts/goalflow_eval.sh list          the 12 runs and their state
#
# Runs (preregistered table): R1-R6 goalflow_B_best.pt, R7-R12 goalflow_B.pt; per checkpoint seed 0 w12, seed 0 w14,
# seed 1 w12, seed 1 w14, seed 2 w12, seed 2 w14. Each: goalflow_juno, dev seeds 800000-800499 x L0-L4 (2,500 episodes),
# roof mount, juno_bangbang, light braking (slow_mode brake), EMX beams.
# A started run is detached (own session and process group, `caffeinate -i`, no terminal): it survives Claude Code or the
# terminal closing and needs no network. It never starts another run. One run at a time: start refuses while any
# eval_corridor.py process exists. Test overrides (not for R1-R12): SEEDS, LEVELS, OUTDIR, WORKERS, TORCH_THREADS, GF_DEVICE.
# Simulator v3 reference (DEVIATIONS 2026-12-07): runs V3w12 / V3w14 = seed 0, B_best, --odometry rigid --maploc bounded;
# PLANNER (goalflow_juno_fast if the v3 equivalence gate passed, else goalflow_juno) must be given:
#   PLANNER=goalflow_juno_fast scripts/goalflow_eval.sh start V3w12
# R1-R12 stay simulator v1 (--odometry additive --maploc odom, passed explicitly), planner goalflow_juno.
# Gate / test folders: OUTDIR=... SEEDS=... PLANNER=... scripts/goalflow_eval.sh start V3w12 (OUTDIR: no auto-commit).
SELF="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
cd "$(dirname "$SELF")/.." || exit 1
ROOT=reports/lidar_demo/sem_course/goalflow_eval
PY=.venv/bin/python
W=${WORKERS:-6}                      # 8-core Mac: 6 workers keep >= 5% CPU idle (house rule)
TT=${TORCH_THREADS:-1}               # torch threads per worker (number or "default"); fixed in DEVIATIONS
DEV=${GF_DEVICE:-split}              # E: network on MPS, rollout / scoring / critics / filter on CPU (auto = all MPS, cpu = all CPU); fixed in DEVIATIONS
SEEDS=${SEEDS:-800000-800499}
LEVELS=${LEVELS:-L0,L1,L2,L3,L4}

spec() {   # R<k> | V3w12 | V3w14 -> K SEED CK PRESET DIR CKFILE TOTAL ODO ML PL
  case "$1" in
  V3w12|V3w14)
    K=$1; SEED=0; CK=B_best; CKFILE=goalflow_B_best.pt; ODO=rigid; ML=bounded
    PRESET=sem_course_${1#V3}
    PL=${PLANNER:?"V3 runs need PLANNER=goalflow_juno_fast or goalflow_juno (equivalence gate)"}
    case "$PL" in goalflow_juno|goalflow_juno_fast) ;; *) echo "PLANNER must be goalflow_juno or goalflow_juno_fast"; exit 2;; esac
    DIR=${OUTDIR:-$ROOT/V3_seed0_B_best_${PRESET#sem_course_}_${PL}}
    ;;
  *)
    K=${1#R}
    case "$K" in [1-9]|1[0-2]) ;; *) echo "run must be R1..R12, V3w12 or V3w14 (got '$1')"; exit 2;; esac
    local i=$(( (K - 1) % 6 ))
    SEED=$(( i / 2 ))
    if [ "$K" -le 6 ]; then CK=B_best; CKFILE=goalflow_B_best.pt; else CK=B; CKFILE=goalflow_B.pt; fi
    if [ $(( i % 2 )) -eq 0 ]; then PRESET=sem_course_w12; else PRESET=sem_course_w14; fi
    ODO=additive; ML=odom; PL=goalflow_juno
    DIR=${OUTDIR:-$ROOT/R${K}_seed${SEED}_${CK}_${PRESET#sem_course_}}
    K=R$K
    ;;
  esac
  local a=${SEEDS%-*} b=${SEEDS#*-}
  local nl; nl=$(echo "$LEVELS" | tr ',' '\n' | grep -c .)
  TOTAL=$(( (b - a + 1) * nl ))
}

done_rows() { [ -f "$DIR/rows.jsonl" ] && wc -l < "$DIR/rows.jsonl" | tr -d ' ' || echo 0; }   # complete lines only
pgid_of() { [ -f "$DIR/PGID" ] && cat "$DIR/PGID"; }
group_alive() { local g; g=$(pgid_of); [ -n "$g" ] && pgrep -g "$g" > /dev/null 2>&1; }

cmd=$1; run=$2
case "$cmd" in
start)
  spec "$run"
  if [ -f "$DIR/summary.md" ]; then echo "$K already complete ($DIR/summary.md)"; exit 0; fi
  if pgrep -f "scripts/eval_corridor.py" > /dev/null; then
    echo "an evaluation is already running (one run at a time); not starting $K:"; pgrep -fl "scripts/eval_corridor.py" | cut -c1-200; exit 1; fi
  W0=runs/l2_juno_seed$SEED
  if ! grep -q '"ok": true' "$W0/WEIGHTS_CHECK.json" 2>/dev/null; then
    echo "seed $SEED has no passing weights check: run  $PY scripts/check_juno_weights.py --seed $SEED"; exit 1; fi
  SHA=$(shasum -a 256 "$W0/$CKFILE" | cut -d' ' -f1)
  if ! grep -q "$SHA" "$W0/WEIGHTS_CHECK.json"; then
    echo "$W0/$CKFILE changed since its weights check; rerun the check"; exit 1; fi
  mkdir -p "$DIR"
  # new session + process group (python os.setsid: macOS has no setsid command), caffeinate -i keeps the Mac awake
  nohup "$PY" -c 'import os, sys; os.setsid(); os.execvp(sys.argv[1], sys.argv[1:])' \
    caffeinate -i /bin/bash "$SELF" _run "$run" < /dev/null > /dev/null 2>&1 &
  sleep 3
  if group_alive; then echo "$K started: $DIR (process group $(pgid_of)); $(done_rows)/$TOTAL episodes already done"
  else echo "$K did not start; see $DIR/run.log"; exit 1; fi
  ;;
_run)   # inside the detached group (called by start)
  spec "$run"
  ps -o pgid= -p $$ | tr -d ' ' > "$DIR/PGID"
  echo "start $(date '+%Y-%m-%d %H:%M:%S') epoch $(date +%s) done $(done_rows) total $TOTAL head $(git rev-parse --short HEAD) pgid $(cat "$DIR/PGID") workers $W torch_threads $TT device $DEV" >> "$DIR/times.txt"
  echo "=== start $(date '+%Y-%m-%d %H:%M:%S') $K seed$SEED/$CK $PRESET planner $PL odometry $ODO maploc $ML" >> "$DIR/run.log"
  if [ "$TT" = default ]; then export GFSEM_TORCH_THREADS=default; unset OMP_NUM_THREADS OPENBLAS_NUM_THREADS MKL_NUM_THREADS VECLIB_MAXIMUM_THREADS  # library defaults
  else export GFSEM_TORCH_THREADS=$TT OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1; fi
  export GFSEM_GF_DEVICE=$DEV
  PYTHONUNBUFFERED=1 MPLBACKEND=Agg \
    "$PY" scripts/eval_corridor.py --planners "$PL" --levels "$LEVELS" --seeds "$SEEDS" --workers "$W" \
    --mount roof --speed-mode juno_bangbang --scene-preset "$PRESET" --slow-mode brake --beams emx \
    --odometry "$ODO" --maploc "$ML" \
    --gf-ckpt "runs/l2_juno_seed$SEED/$CKFILE" --gf-ckpt-label "seed$SEED/$CK" --out "$DIR" >> "$DIR/run.log" 2>&1
  rc=$?
  echo "end $(date '+%Y-%m-%d %H:%M:%S') exit $rc done $(done_rows) total $TOTAL$([ -f "$DIR/summary.md" ] && echo ' COMPLETE')" >> "$DIR/times.txt"
  # a finished run commits its summary.md, results.csv and times.txt at once (local commit of these three files only,
  # whatever else is staged; not pushed). Not for test folders (OUTDIR). Result in run.log.
  if [ "$rc" -eq 0 ] && [ -f "$DIR/summary.md" ] && [ -z "$OUTDIR" ]; then
    F=("$DIR/summary.md" "$DIR/results.csv" "$DIR/times.txt")
    if git add -- "${F[@]}" && git commit -q -m "GoalFlow dev evaluation $K (seed$SEED/$CK, $PRESET): $(done_rows)/$TOTAL episodes, summary, results.csv, times

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_015KCxHAWvRZ6hok54h3DnPn" -- "${F[@]}" >> "$DIR/run.log" 2>&1; then
      echo "=== committed $(date '+%Y-%m-%d %H:%M:%S') $(git rev-parse --short HEAD) (local, not pushed)" >> "$DIR/run.log"
    else
      echo "=== COMMIT FAILED $(date '+%Y-%m-%d %H:%M:%S'): commit the three files by hand (RUNBOOK)" >> "$DIR/run.log"
    fi
  fi
  ;;
status)
  spec "$run"
  n=$(done_rows)
  st="not running"; group_alive && st="RUNNING (process group $(pgid_of))"
  [ -f "$DIR/summary.md" ] && st="COMPLETE"
  echo "$K seed$SEED/$CK $PRESET: $n/$TOTAL episodes ($(( 100 * n / TOTAL ))%), $st"
  [ "$st" = COMPLETE ] && { grep '^=== commit\|^=== COMMIT' "$DIR/run.log" 2>/dev/null | tail -1 | sed 's/^/  /'; }
  last=$(grep '^start' "$DIR/times.txt" 2>/dev/null | tail -1)
  if [ -n "$last" ] && [ "$st" != COMPLETE ]; then
    t0=$(echo "$last" | awk '{for(i=1;i<NF;i++) if($i=="epoch") print $(i+1)}')
    n0=$(echo "$last" | awk '{for(i=1;i<NF;i++) if($i=="done") print $(i+1)}')
    el=$(( $(date +%s) - t0 ))
    echo "  last start: $(echo "$last" | cut -d' ' -f2-3); this session $(( n - n0 )) episodes in $(( el / 60 )) min"
    if [ $(( n - n0 )) -gt 0 ] && [ "$el" -gt 0 ] && [ "$st" != "not running" ]; then
      eta=$(( (TOTAL - n) * el / (n - n0) ))
      echo "  rate $(( 3600 * (n - n0) / el )) episodes/h; ETA $(( eta / 3600 )) h $(( eta % 3600 / 60 )) min (~$(date -v+${eta}S '+%a %H:%M'))"
    fi
  fi
  [ -f "$DIR/times.txt" ] && { echo "  times.txt:"; sed 's/^/    /' "$DIR/times.txt" | tail -6; }
  ;;
alive)
  spec "$run"
  if group_alive; then echo "$K RUNNING, process group $(pgid_of):"; ps -o pid,pgid,etime,%cpu,command -p "$(pgrep -g "$(pgid_of)" | paste -sd, -)" | cut -c1-150; exit 0
  else echo "$K not running"; pgrep -fl "scripts/eval_corridor.py" | cut -c1-150; exit 1; fi
  ;;
stop)
  spec "$run"
  g=$(pgid_of)
  if [ -z "$g" ] || ! pgrep -g "$g" > /dev/null; then echo "$K not running"; else
    kill -TERM -- "-$g"
    for _ in $(seq 20); do pgrep -g "$g" > /dev/null || break; sleep 1; done
    pgrep -g "$g" > /dev/null && { echo "still alive after 20 s: SIGKILL"; kill -KILL -- "-$g"; sleep 2; }
    echo "stop $(date '+%Y-%m-%d %H:%M:%S') done $(done_rows) total $TOTAL" >> "$DIR/times.txt"
  fi
  rm -f "$DIR/RUNNING.lock"
  left=$(pgrep -fl "eval_corridor.py.*$DIR" ; [ -n "$g" ] && pgrep -g "$g")
  if [ -n "$left" ]; then echo "WARNING: processes left:"; echo "$left"; exit 1; fi
  echo "$K stopped; no processes left; $(done_rows)/$TOTAL episodes kept in rows.jsonl"
  ;;
list)
  for k in $(seq 12); do "$SELF" status "R$k" | head -1; done
  ;;
*)
  sed -n '2,17p' "$SELF"; exit 2
  ;;
esac
