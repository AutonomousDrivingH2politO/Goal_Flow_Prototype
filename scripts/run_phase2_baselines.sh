#!/bin/bash
# Phase 2 baselines (DEVIATIONS "Phase 2 baselines: pre-registration amendment"): dev seeds 800000-800499 x L0-L4, both
# presets, roof mount, juno_bangbang, slow_not_stop, EMX beams; one config at a time; resumable (finished configs, i.e.
# with summary.md, are skipped; each eval holds RUNNING.lock in its folder). Run detached:
#   nohup ./scripts/run_phase2_baselines.sh > /dev/null 2>&1 &
cd "$(dirname "$0")/.."
D=reports/lidar_demo/sem_course/baselines; LOG=$D/chain.log; mkdir -p $D
W=${WORKERS:-6}
if [ -f $D/RUNNING.lock ] && kill -0 "$(cut -d' ' -f1 $D/RUNNING.lock)" 2>/dev/null; then
  echo "chain already running (pid $(cut -d' ' -f1 $D/RUNNING.lock)); not starting"; exit 1; fi
echo "$$ $(date)" > $D/RUNNING.lock
trap 'rm -f $D/RUNNING.lock' EXIT
echo "start $(date) head $(git rev-parse --short HEAD) workers $W" >> $LOG
run() {  # preset config planner slow_mode levels
  local out=$D/$1_$2
  [ -f $out/summary.md ] && { echo "$1_$2 already done" >> $LOG; return; }
  echo "$1_$2 ($3, $4) start $(date)" >> $LOG
  .venv/bin/python scripts/eval_corridor.py --planners $3 --levels $5 --seeds 800000-800499 --workers $W \
      --mount roof --speed-mode juno_bangbang --scene-preset $1 --slow-mode $4 --beams emx --out $out > $out.log 2>&1
  echo "$1_$2 exit $? end $(date)" >> $LOG
}
L=L0,L1,L2,L3,L4
for cfg in "a_filter observed_stubfix_filter" "a observed_stubfix" "b observed_l3" "c observed_l3_noedge" "teacher teacher"; do
  set -- $cfg
  for p in sem_course_w12 sem_course_w14; do run $p $1 $2 brake $L; done
done
for p in sem_course_w12 sem_course_w14; do run $p a_filter_coast observed_stubfix_filter coast $L; done
echo "end $(date)" >> $LOG
