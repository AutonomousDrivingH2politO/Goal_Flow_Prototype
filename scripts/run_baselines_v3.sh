#!/bin/bash
# Simulator v3 classical baselines (DEVIATIONS "SIMULATOR VERSION CHANGE bounded map localisation", 2026-12-07): (a), (a)+filter, (c) at
# w12 and w14, dev seeds 800000-800499 x L0-L4, roof mount, juno_bangbang, brake slow mode, EMX beams, --odometry rigid --maploc bounded;
# same settings as run_phase2_baselines.sh (v1) otherwise. One config at a time; resumable (configs with summary.md are
# skipped). Run detached:  nohup ./scripts/run_baselines_v3.sh > /dev/null 2>&1 &
cd "$(dirname "$0")/.."
D=reports/lidar_demo/sem_course/baselines_v3; LOG=$D/chain.log; mkdir -p $D
W=${WORKERS:-6}
if [ -f $D/RUNNING.lock ] && kill -0 "$(cut -d' ' -f1 $D/RUNNING.lock)" 2>/dev/null; then
  echo "chain already running (pid $(cut -d' ' -f1 $D/RUNNING.lock)); not starting"; exit 1; fi
echo "$$ $(date)" > $D/RUNNING.lock
trap 'rm -f $D/RUNNING.lock' EXIT
echo "start $(date) head $(git rev-parse --short HEAD) workers $W" >> $LOG
run() {  # preset config planner
  local out=$D/$1_$2
  [ -f $out/summary.md ] && { echo "$1_$2 already done" >> $LOG; return; }
  echo "$1_$2 ($3) start $(date)" >> $LOG
  OMP_NUM_THREADS=1 .venv/bin/python scripts/eval_corridor.py --planners $3 --levels L0,L1,L2,L3,L4 --seeds 800000-800499 \
      --workers $W --mount roof --speed-mode juno_bangbang --scene-preset $1 --slow-mode brake --beams emx \
      --odometry rigid --maploc bounded --out $out > $out.log 2>&1
  echo "$1_$2 exit $? end $(date)" >> $LOG
}
for cfg in "a observed_stubfix" "a_filter observed_stubfix_filter" "c observed_l3_noedge"; do
  set -- $cfg
  for p in sem_course_w12 sem_course_w14; do run $p $1 $2; done
done
echo "end $(date)" >> $LOG
